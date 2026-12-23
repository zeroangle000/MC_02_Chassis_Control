#ifndef DUO_MATH_H
#define DUO_MATH_H

#include <stdint.h>

#include "math_util.h"

/*
 * 舵轮解算接口约定：
 *   坐标系：x 向前为正，y 向左为正，duo_w 逆时针为正；
 *   舵角：0 rad 指向车头，逆时针为正，范围 (-pi, pi]；
 *   Duo_Math_Solve() 的 angle_a 为当前舵角（底盘坐标系，rad）；
 *   输出 angle 为目标舵角（底盘坐标系，rad），duo_vt 为目标轮速（m/s）。
 *
 * 本模块不做动态注册、不使用 malloc。调用者静态分配 Duo_Chassis_t，
 * 上下文只保存配置引用、控制参数副本和解算状态。
 */

#define Duo_Wheel_Num     4u        //舵轮数量

#define Duo_Pi            Pi

#define Duo_OK            1u
#define Duo_Error         0u

typedef struct
{
    float x;                                          //相对底盘中心 X 坐标(m),前为正
    float y;                                          //相对底盘中心 Y 坐标(m),左为正
}Duo_Wheel_Pos_t;

/* 基础定值：机械几何、标定与动力学参数 */
typedef struct
{
    Duo_Wheel_Pos_t wheel_pos [Duo_Wheel_Num];        //四轮安装坐标

    int8_t duo_wheel_dic [Duo_Wheel_Num];             //轮向电机方向符号,+1/-1
    int8_t duo_rudder_dic[Duo_Wheel_Num];             //舵向电机方向符号,+1/-1
    float duo_rudder_offset[Duo_Wheel_Num];           //舵角零点偏移(rad)

    float duo_wheel_r_mm;                             //轮子有效半径(mm)
    float duo_wheel_gro;                              //轮向减速比,电机转速/轮轴转速
    float duo_rudder_gro;                             //舵向减速比,电机转速/舵轴转速

    float duo_m_kg;                                   //舵轮底盘质量(kg),纯解算不使用
    float duo_com_x_m;                                //质心 X 坐标(m),动力学使用
    float duo_com_y_m;                                //质心 Y 坐标(m),动力学使用
    float duo_yaw_inertia;                            //绕 Z 轴转动惯量(kg*m^2),动力学使用
}Duo_Bsc_Conf_t;

/* 控制参数：可调参，也可按运行模式切换 */
typedef struct
{
    float v_max;                                      //单轮最大线速度(m/s),超限则等比缩放
    float v_die;                                      //速度死区(m/s),低于死区轮速归零、舵角保持

    uint8_t angle_slow_flag;                          //1启用0关闭,舵向旋转时轮向减速,防止打滑
    float far_rad;                                    //大误差阈值(rad)
    float near_rad;                                   //小误差阈值(rad),须小于 far_rad
    float far_scale;                                  //误差>far_rad 时的速度缩放系数,0~1
    float near_scale;                                 //near_rad<误差<=far_rad 时的缩放系数,0~1
}Duo_Control_Conf_t;

/* 解算输出结果，由调用者提供存储空间 */
typedef struct
{
    float angle  [Duo_Wheel_Num];                     //目标舵角(rad),底盘坐标系
    float duo_vt [Duo_Wheel_Num];                     //目标轮速(m/s),沿目标舵角方向
}Duo_Out_Data_t;

/* 解算状态：只保存上一周期结果等内部状态 */
typedef struct
{
    float last_angle [Duo_Wheel_Num];                 //上一周期目标舵角(rad)
    uint8_t last_status;                              //last_angle 是否有效
}Duo_Last_Status_t;

/* 解算上下文：调用者静态分配，不做动态注册 */
typedef struct
{
    const Duo_Bsc_Conf_t *bsc_conf;                   //基础定值引用,可放在 Flash
    Duo_Control_Conf_t control_conf;                  //控制参数副本,可运行时更新
    Duo_Last_Status_t Duo_Last_Status;                                //解算状态
}Duo_Chassis_t;

/* 兼容旧命名；新代码建议使用 Duo_Chassis_t */
typedef Duo_Chassis_t Duo_Instance_t;

/* 初始化上下文。bsc_conf 的生命周期须覆盖整个使用过程。 */
uint8_t Duo_Math_Init (Duo_Chassis_t *ctx,
                       const Duo_Bsc_Conf_t *bsc_conf,
                       const Duo_Control_Conf_t *control_conf);

/* 角度归一化统一使用 math_util.h 中的 Math_Angle_to_pi() */

/* 按舵角误差计算轮速缩放系数 */
float Duo_Angle_Slowdown (const Duo_Control_Conf_t *control_conf,
                            float abs_angle_err_rad);

/*
 * 舵轮解算：
 *   duo_vx/duo_vy：底盘线速度(m/s)，duo_w：底盘角速度(rad/s)
 *   angle_a：当前舵角(rad)，底盘坐标系
 *   out：目标舵角与目标轮速
 */

uint8_t Duo_Math_Solve (Duo_Chassis_t *ctx,
                        float duo_vx,
                        float duo_vy,
                        float duo_w,
                        const float angle_a [Duo_Wheel_Num],
                        Duo_Out_Data_t *out);

/* 电机侧换算辅助函数 */
float Duo_Wheel_Motor_Rpm (const Duo_Chassis_t *ctx,
                           uint8_t wheel_idx,
                           float duo_vt_mps);

float Duo_Rudder_Motor_Angle (const Duo_Chassis_t *ctx,
                              uint8_t wheel_idx,
                              float target_angle_rad);

float Duo_Rudder_Chassis_Angle (const Duo_Chassis_t *ctx,
                                uint8_t wheel_idx,
                                float motor_angle_rad);

#endif /* DUO_MATH_H */
