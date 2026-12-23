#include "duo_math.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* ============================================================
 * 初始化
 * 配置参数由调用者保证合法，这里只做空指针检查。
 * 运行时切换控制参数直接赋值 Duo_Chassis->control_conf 即可。
 * ============================================================ */

uint8_t Duo_Math_Init(Duo_Chassis_t *Duo_Chassis,
                      const Duo_Bsc_Conf_t *Duo_Bsc,
                      const Duo_Control_Conf_t *Duo_Control)
{
    if (Duo_Chassis == NULL || Duo_Bsc == NULL || Duo_Control == NULL)
    {
        return Duo_Error;
    }

    memset(Duo_Chassis, 0, sizeof(*Duo_Chassis));
    Duo_Chassis->bsc_conf = Duo_Bsc;
    Duo_Chassis->control_conf = *Duo_Control;
    return Duo_OK;
}

/* ============================================================
 * 舵轮解算
 *
 * 流程：逆运动学合成轮速矢量 -> 整车死区判断 -> 等比限速
 *       -> 逐轮算舵角、就近优弧翻转、舵角误差降速
 * ============================================================ */

/**
 * @
 * @brief 舵轮角度误差减速
 * @param Duo_Control 控制参数
 * @param angle_err 角度差值绝对值
 * @return 速度缩放系数
 */
 
float Duo_Angle_Slowdown(const Duo_Control_Conf_t *Duo_Control,
                           float angle_err)
{
    if (Duo_Control == NULL || Duo_Control -> angle_slow_flag == 0u) {return 1.0f;}
    else if (angle_err > Duo_Control->far_rad) {return Duo_Control->far_scale;}
    else if (angle_err > Duo_Control->near_rad) {return Duo_Control->near_scale;}
    return 1.0f;      //1.0f代表不进行减速
} 

/* 死区角度决策，在没有新角度时保持上一个角度，如果为第一帧时保持0度 */
static float Duo_Hold_Angle(const Duo_Chassis_t *Duo_Chassis, uint8_t i,
                            float current_angle)
{
    if (Duo_Chassis->Duo_Last_Status.last_status != 0u)
    {
        return Duo_Chassis->Duo_Last_Status.last_angle[i];
    }
    return isfinite(current_angle) ? Math_Angle_to_pi(current_angle) : 0.0f;    //isfinite判断括号内条件是否为真
}

/* 整车死区：四轮轮速清零，舵角保持。任一实测舵角异常时返回 Duo_Error 保证同时有四个舵角存在*/
static uint8_t Duo_Stop_All(Duo_Chassis_t *Duo_Chassis,
                            const float angle_a[Duo_Wheel_Num],
                            Duo_Out_Data_t *out)
{
    uint8_t result = Duo_OK;

    for (uint8_t i = 0; i < Duo_Wheel_Num; i++)
    {
        float hold_angle = Duo_Hold_Angle(Duo_Chassis, i, angle_a[i]);
        out->angle[i] = hold_angle;
        out->duo_vt[i] = 0.0f;
        Duo_Chassis->Duo_Last_Status.last_angle[i] = hold_angle;

        if (!isfinite(angle_a[i]))
        {
            result = Duo_Error;
        }
    }

    Duo_Chassis->Duo_Last_Status.last_status = 1u;     //也可以代表对第一帧解算处理
    return result;
}

/*
 * 就近优弧：目标舵角与当前舵角误差超过 90 度时，
 * 把舵角翻转 180 度并把轮速取反，舵向电机少转半圈。
 * 返回翻转后的舵角误差，供误差降速使用。
 */
static float Duo_Plan_Wheel(float current_angle, float *angle, float *speed)
{
    float angle_err = Math_Angle_to_pi(*angle - current_angle);

    if (angle_err > Duo_Pi * 0.5f + 0.00005f)
    {
        *angle = Math_Angle_to_pi(*angle + Duo_Pi);
        *speed = -*speed;
        angle_err = Math_Angle_to_pi(*angle - current_angle);
    }
    else if (angle_err < -Duo_Pi * 0.5f - 0.00005f)
    {
        *angle = Math_Angle_to_pi(*angle - Duo_Pi);
        *speed = -*speed;
        angle_err = Math_Angle_to_pi(*angle - current_angle);
    }

    return angle_err;
}

uint8_t Duo_Math_Solve(Duo_Chassis_t *Duo_Chassis,
                       float duo_vx,
                       float duo_vy,
                       float duo_w,
                       const float angle_a[Duo_Wheel_Num],
                       Duo_Out_Data_t *out)
{
    if (Duo_Chassis == NULL || Duo_Chassis->bsc_conf == NULL ||
        angle_a == NULL || out == NULL)
    {
        return Duo_Error;
    }

    /* 指令异常时轮速清零，舵角不动 */
    if (!isfinite(duo_vx) || !isfinite(duo_vy) || !isfinite(duo_w))
    {
        for (uint8_t i = 0; i < Duo_Wheel_Num; i++)
        {
            out->duo_vt[i] = 0.0f;
        }
        return Duo_Error;
    }

    /*在初始化中存入了实例，这里是又将实例取了出来*/

    const Duo_Bsc_Conf_t *Duo_Bsc = Duo_Chassis->bsc_conf;
    const Duo_Control_Conf_t *Duo_Control = &Duo_Chassis->control_conf;

    /* 第一步：逆运动学，合成每轮速度矢量 v_i = v + w x r_i */

    float wheel_vx[Duo_Wheel_Num];
    float wheel_vy[Duo_Wheel_Num];
    float wheel_speed[Duo_Wheel_Num];
    float max_speed = 0.0f;

    for (uint8_t i = 0; i < Duo_Wheel_Num; i++)
    {
        wheel_vx[i] = duo_vx - duo_w * Duo_Bsc->wheel_pos[i].y;
        wheel_vy[i] = duo_vy + duo_w * Duo_Bsc->wheel_pos[i].x;
        wheel_speed[i] = hypotf(wheel_vx[i], wheel_vy[i]);

        if (wheel_speed[i] > max_speed)
        {
            max_speed = wheel_speed[i];
        }
    }

    /* 第二步：整车死区，四轮最大速度不高于死区时整车停住 */
    if (max_speed <= Duo_Control->v_die)
    {
        return Duo_Stop_All(Duo_Chassis, angle_a, out);
    }

    /* 第三步：等比限速，超限时四轮同比例缩小，保持运动方向不变 */
    float limit_scale = 1.0f;
    if (max_speed > Duo_Control->v_max)
    {
        limit_scale = Duo_Control->v_max / max_speed;
    }

    /* 第四步：逐轮算目标舵角和轮速 */
    uint8_t result = Duo_OK;

    for (uint8_t i = 0; i < Duo_Wheel_Num; i++)
    {
        float speed = wheel_speed[i] * limit_scale;

        /* 单轮死区或实测舵角异常：该轮停住，舵角保持 */
        if (speed <= Duo_Control->v_die || !isfinite(angle_a[i]))
        {
            float hold_angle = Duo_Hold_Angle(Duo_Chassis, i, angle_a[i]);
            out->angle[i] = hold_angle;
            out->duo_vt[i] = 0.0f;
            Duo_Chassis->Duo_Last_Status.last_angle[i] = hold_angle;

            if (!isfinite(angle_a[i]))
            {
                result = Duo_Error;
            }
            continue;
        }

        float angle = atan2f(wheel_vy[i], wheel_vx[i]);
        float angle_err = Duo_Plan_Wheel(angle_a[i], &angle, &speed);

        speed *= Duo_Angle_Slowdown(Duo_Control, fabsf(angle_err));        //轮向电机减速

        out->angle[i] = angle;
        out->duo_vt[i] = speed;
        Duo_Chassis->Duo_Last_Status.last_angle[i] = angle;
    }

    Duo_Chassis->Duo_Last_Status.last_status = 1u;
    return result;
}

/* ============================================================
 * 电机侧换算
 * 解算输出是底盘坐标系的舵角(rad)和轮速(m/s)，
 * 方向符号、零点偏移、减速比在这里才参与换算。
 * 获取轮向电机转速
 * ============================================================ */

float Duo_Wheel_Motor_Rpm(const Duo_Chassis_t *Duo_Chassis,
                          uint8_t wheel_idx,
                          float duo_vt_mps)
{
    if (Duo_Chassis == NULL || Duo_Chassis->bsc_conf == NULL || wheel_idx >= Duo_Wheel_Num)
    {
        return 0.0f;
    }

    const Duo_Bsc_Conf_t *Duo_Bsc = Duo_Chassis->bsc_conf;
    float wheel_radius_m = Duo_Bsc->duo_wheel_r_mm * 0.001f;
    float wheel_rpm = duo_vt_mps / (2.0f * Duo_Pi * wheel_radius_m) * 60.0f;

    return (float)Duo_Bsc->duo_wheel_dic[wheel_idx] * wheel_rpm * Duo_Bsc->duo_wheel_gro;       //减速比换算
}

/*由舵轮底盘解算出来的舵向角度，转换到实际电机的角度*/

float Duo_Rudder_Motor_Angle(const Duo_Chassis_t *Duo_Chassis,
                             uint8_t wheel_idx,
                             float target_angle_rad)
{
    if (Duo_Chassis == NULL || Duo_Chassis->bsc_conf == NULL || wheel_idx >= Duo_Wheel_Num)
    {
        return 0.0f;
    }

    const Duo_Bsc_Conf_t *Duo_Bsc = Duo_Chassis->bsc_conf;
    float steer_angle = Math_Angle_to_pi(target_angle_rad -
                                         Duo_Bsc->duo_rudder_offset[wheel_idx]);

    return (float)Duo_Bsc->duo_rudder_dic[wheel_idx] * steer_angle * Duo_Bsc -> duo_rudder_gro;
}

/*电机角度转换到舵向角度*/

float Duo_Rudder_Chassis_Angle(const Duo_Chassis_t *Duo_Chassis,
                               uint8_t wheel_idx,
                               float motor_angle_rad)
{
    if (Duo_Chassis == NULL || Duo_Chassis->bsc_conf == NULL || wheel_idx >= Duo_Wheel_Num)
    {
        return 0.0f;
    }

    const Duo_Bsc_Conf_t *Duo_Bsc = Duo_Chassis->bsc_conf;
    float steer_angle = (float)Duo_Bsc->duo_rudder_dic[wheel_idx] *
                        motor_angle_rad / Duo_Bsc->duo_rudder_gro;

    return Math_Angle_to_pi(steer_angle + Duo_Bsc->duo_rudder_offset[wheel_idx]);
}
