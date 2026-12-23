#include "chassis_control.h"
#include "sbus.h"
#include <math.h>
#include <string.h>

/**
 * 当前总线占用情况，大疆电机，电流环一拖四发送500hz，外环速度环 250hz，固定回报1000hz * 4
 * 达妙电机控制环 250hz，收发总共，2000hz
 * 总共6500hz
 */                               

/*
 * 静态配置：所有 TODO 都是占位示例，改成实测值之前不要上车测试。
 * 模块顺序统一为 左前、右前、右后、左后。
 * 达妙量程必须与调试助手里电机设定一致
 */

/**
 * @brief 以下函数配置的参数包括，can总线，电机型号，达妙电机mit模式基本约束，达妙电机模式
 * 大疆达妙电机canid，达妙电机接收校验id。
 * 
 * @brief 轮子方位，轮向，舵向电机方向，舵向电机初始零偏（主要是对机械结构进行补偿），轮子半径，轮向电机，舵向电机外部齿轮减速比，
 * 舵轮底盘重量，质心坐标，转动惯量
 */

const Chassis_Init_Conf_t chassis_init_conf =
{
    .Module_Conf =
    {
        {   /* 左前 TODO: 总线、ID 按实际接线改 */
            .Dji_Init_Conf = { .Dji_Can_Wire = &hfdcan1, .Dji_Class = Dji_3508,
                               .Can_id = 1u },
            .Dm_Init_Conf  = { .Dm_Can_Wire = &hfdcan1, .Dm_Class = Dm_2325,
                               .Dm_Mode_Class = Dm_Mit_Mode,
                               .Dm_Class_Limit = { .P_MAX = 12.5f, .P_MIN = -12.5f,
                                                   .V_MAX = 30.0f, .V_MIN = -30.0f,
                                                   .T_MAX = 10.0f, .T_MIN = -10.0f,
                                                   .Kp_MAX = 500.0f, .Kd_MAX = 5.0f },
                               .Can_id = 5u, .MST_id = 0x05u },
        },
        {   /* 右前 */
            .Dji_Init_Conf = { .Dji_Can_Wire = &hfdcan1, .Dji_Class = Dji_3508,
                               .Can_id = 2u },
            .Dm_Init_Conf  = { .Dm_Can_Wire = &hfdcan1, .Dm_Class = Dm_2325,
                               .Dm_Mode_Class = Dm_Mit_Mode,
                               .Dm_Class_Limit = { .P_MAX = 12.5f, .P_MIN = -12.5f,
                                                   .V_MAX = 30.0f, .V_MIN = -30.0f,
                                                   .T_MAX = 10.0f, .T_MIN = -10.0f,
                                                   .Kp_MAX = 500.0f, .Kd_MAX = 5.0f },
                               .Can_id = 6u, .MST_id = 0x06u },
        },
        {   /* 右后 */
            .Dji_Init_Conf = { .Dji_Can_Wire = &hfdcan1, .Dji_Class = Dji_3508,
                               .Can_id = 3u },
            .Dm_Init_Conf  = { .Dm_Can_Wire = &hfdcan1, .Dm_Class = Dm_2325,
                               .Dm_Mode_Class = Dm_Mit_Mode,
                               .Dm_Class_Limit = { .P_MAX = 12.5f, .P_MIN = -12.5f,
                                                   .V_MAX = 30.0f, .V_MIN = -30.0f,
                                                   .T_MAX = 10.0f, .T_MIN = -10.0f,
                                                   .Kp_MAX = 500.0f, .Kd_MAX = 5.0f },
                               .Can_id = 7u, .MST_id = 0x07u },
        },
        {   /* 左后 */
            .Dji_Init_Conf = { .Dji_Can_Wire = &hfdcan1, .Dji_Class = Dji_3508,
                               .Can_id = 4u },
            .Dm_Init_Conf  = { .Dm_Can_Wire = &hfdcan1, .Dm_Class = Dm_2325,
                               .Dm_Mode_Class = Dm_Mit_Mode,
                               .Dm_Class_Limit = { .P_MAX = 12.5f, .P_MIN = -12.5f,
                                                   .V_MAX = 30.0f, .V_MIN = -30.0f,
                                                   .T_MAX = 10.0f, .T_MIN = -10.0f,
                                                   .Kp_MAX = 500.0f, .Kd_MAX = 5.0f },
                               .Can_id = 8u, .MST_id = 0x08u },
        },
    },
    /* 舵轮机械定值 TODO 全部实测 */
    .Duo_Bsc_Conf =
    {
        .wheel_pos = { { 0.25f,  0.25f}, { 0.25f, -0.25f},
                       {-0.25f, -0.25f}, {-0.25f,  0.25f} },
        .duo_wheel_dic     = {1, 1, 1, 1},                    //轮向电机方向
        .duo_rudder_dic    = {1, 1, 1, 1},                    //舵向电机方向
        .duo_rudder_offset = {0.0f, 0.0f, 0.0f, 0.0f},        //舵向初始零偏，默认为0
        .duo_wheel_r_mm    = 50.0f,                           //轮子半径
        .duo_wheel_gro     = 1.0f,                            //轮向减速比
        .duo_rudder_gro    = 1.0f,                            //舵向减速比
        .duo_m_kg = 0.0f, .duo_com_x_m = 0.0f,
        .duo_com_y_m = 0.0f, .duo_yaw_inertia = 0.0f,         //舵轮底盘重量，质心坐标，转动惯量
    },
};

/*轮向电机转速限制，死区设置，同时开启舵向电机旋转，轮向减速优化*/

Duo_Control_Conf_t duo_control_conf =
{
    .v_max = 1.5f, .v_die = 0.02f,              //最大速度，速度死区，单位m/s
    .angle_slow_flag = 1u,                      //开启旋转优化
    .far_rad = 1.0f, .near_rad = 0.3f,          //舵角误差限额，单位弧度：超过near、小于far时轮向减速，超过far减速更多
    .far_scale = 0.2f, .near_scale = 0.6f,
};

/*sbus手柄基本参数标定板*/

Chassis_Remote_Conf_t chassis_remote_conf =
{
    .Sbus_Center = 992, .Sbus_Range = 819, .Sbus_Deadband = 0.05f,         //TODO实测
};

/*舵轮底盘最大线速度，角速度限制，斜坡加速度配置*/

Chassis_Cmd_Conf_t chassis_cmd_conf =
{
    .Vx_Max = 1.0f, .Vy_Max = 1.0f, .Wz_Max = 1.0f,         /* TODO */
    .Acc_Max = 2.0f, .Wacc_Max = 3.0f,                      /* 斜坡 TODO */
};

/*大疆速度环控制*/

Chassis_Control_t chassis_dji_control =
{
    .Chassis_div = { .Chassis_Dji_div = 2u },     //发送分频，现在默认大疆电机一拖四500hz控制环，
    .Duo_Pid_Conf =
    {
        .Kp = 0.0f, .Ki = 0.0f, .Kd = 0.0f,                             //内层电流环自动闭环，这里只用管速度环
        .OutMax = 8000.0f, .OutMin = -8000.0f,
        .Improve = PID_INTEGRAL_LIMIT | PID_ANTI_WINDUP,
    },
};

/*达妙mit控制配置参数*/

Chassis_Control_t chassis_dm_control =
{
    .Chassis_div = { .Chassis_Dm_div = 4u },      //mit控制不需要多层闭环,此处设定达妙250hz控制环
    .Duo_Pid_Conf = { .Kp = 0.0f, .Kd = 0.0f },   //MIT kp / kd，后续可能考虑在mit控制的基础上加入优化算法 
};

/* ---- 运行状态 ---- */
Chassis_Module_t chassis_module[Duo_Wheel_Num];
Chassis_Run_t chassis_run;                        //解算必要的数值


Chassis_Conf_Status_t Chassis_Control_Init(void)
{
    memset(chassis_module, 0, sizeof(chassis_module));

    for (uint8_t i = 0; i < Duo_Wheel_Num; i++)
    {
        Dji_Init_conf_t dji_conf = chassis_init_conf.Module_Conf[i].Dji_Init_Conf;     //获取达妙大疆电机的初始化配置
        Dm_Init_conf_t  dm_conf  = chassis_init_conf.Module_Conf[i].Dm_Init_Conf;

        chassis_module[i].wheel  = Dji_Can_Init(&dji_conf);
        chassis_module[i].rudder = Dm_Can_Init(&dm_conf);

        if (chassis_module[i].wheel == NULL || chassis_module[i].rudder == NULL)
        {
            return Chassis_Conf_NO_OK;
        }

        /* 四个轮速 PID 共用同一份参数地址，改参数一处全部生效 */
        PID_Init(&chassis_module[i].wheel_pid, &chassis_dji_control.Duo_Pid_Conf);
    }

    /*将底盘配置绑定底盘，完成初始化*/

    if (Duo_Math_Init(&chassis_run.Duo_Chassis, &chassis_init_conf.Duo_Bsc_Conf,
                      &duo_control_conf) != Duo_OK)
    {
        return Chassis_Conf_NO_OK;
    }

    can_Init();                               //全部电机注册完最后启动总线
    return Chassis_Conf_OK;
}

/*
 * 第 i 个模块舵向电机的目标位置（电机侧角度，rad）。
 * 解算给的是底盘坐标系舵角，先换算到电机侧；
 * 再取与当前 dm_pos 最近的等效角：同一个舵向每转一圈角度差一个
 * 周期（2pi * 舵向减速比），选离当前位置最近的那个，
 * 避免目标跨 ±pi 时电机反向转一整圈。
 * dm_pos 没有加圈累计时这一步必需。
 */
static float Chassis_Rudder_Target_Pos(uint8_t i)
{
    float target = Duo_Rudder_Motor_Angle(&chassis_run.Duo_Chassis, i,
                                          chassis_run.Duo_Out_Data.angle[i]);   //告知电机实际需要转的角度
    float period = 2.0f * Pi * chassis_init_conf.Duo_Bsc_Conf.duo_rudder_gro;
    float now    = chassis_module[i].rudder->Dm_Rx_Data.dm_pos;

    return target + period * roundf((now - target) / period);
}

void Chassis_Control_Update(const Chassis_Cmd_t *cmd)
{
    /*不发控制帧的时候全部置零*/
    if (cmd == NULL || cmd->Chassis_Enable == 0u)
    {
        chassis_run.Div_Tick++;
        for (uint8_t i = 0; i < Duo_Wheel_Num; i++)
        {
            Dji_Set_Current(chassis_module[i].wheel, 0);
            PID_Clear_Integral(&chassis_module[i].wheel_pid);
        }
        if (chassis_run.Div_Tick % chassis_dji_control.Chassis_div.Chassis_Dji_div == 0u)
        {
            Dji_Can_Tx_Data();                      //零电流也按发送分频发，不在等待使能时占满总线
        }
        return;
    }

    chassis_run.Div_Tick++;

    /* 解算参数可运行时修改，每拍同步；PID 参数是共用地址，不用同步 */
    chassis_run.Duo_Chassis.control_conf = duo_control_conf;

    /* 控制计算：算出电流和 MIT 指令先缓存 */
    {
        float angle_a[Duo_Wheel_Num];
        for (uint8_t i = 0; i < Duo_Wheel_Num; i++)
        {
            angle_a[i] = Duo_Rudder_Chassis_Angle(
                &chassis_run.Duo_Chassis, i, chassis_module[i].rudder->Dm_Rx_Data.dm_pos);
        }

        uint8_t ok = Duo_Math_Solve(&chassis_run.Duo_Chassis, cmd->Chassis_vx, cmd->Chassis_vy, cmd->Chassis_w,
                                    angle_a, &chassis_run.Duo_Out_Data);

        for (uint8_t i = 0; i < Duo_Wheel_Num; i++)
        {
            Chassis_Module_t *Moudle_Instense = &chassis_module[i];
            float vt = (ok == Duo_OK) ? chassis_run.Duo_Out_Data.duo_vt[i] : 0.0f;

            /* 轮向，速度环 250Hz
             * 中间不算，发送时重发缓存里的上一帧的电流。 */
            if (chassis_run.Div_Tick % CHASSIS_DJI_SPEED_DIV == 0u)                           //通过chassis_run.Div_Tick++，与分频系数实现250hz速度环控制
            {
                Moudle_Instense->wheel_pid.Target = Duo_Wheel_Motor_Rpm(&chassis_run.Duo_Chassis, i, vt);
                Moudle_Instense->wheel_pid.Actual = (float)Moudle_Instense->wheel->Dji_Rx_Data.dji_speed;

                if (Moudle_Instense->wheel_pid.Target == 0) {PID_Clear_Integral (&Moudle_Instense->wheel_pid);}    //目标速度为零的时候积分清零，防止停车后积分残留

                PID_Update(&Moudle_Instense->wheel_pid);
                Dji_Set_Current(Moudle_Instense->wheel, (int16_t)Moudle_Instense->wheel_pid.Out);
            }

            /* 舵向 MIT 指令：目标位置 + kp/kd，速度和前馈力矩不用 */
            Moudle_Instense->mit.p_des  = Chassis_Rudder_Target_Pos(i);
            Moudle_Instense->mit.v_des  = 0.0f;
            Moudle_Instense->mit.mit_kp = chassis_dm_control.Duo_Pid_Conf.Kp;
            Moudle_Instense->mit.mit_kd = chassis_dm_control.Duo_Pid_Conf.Kd;
            Moudle_Instense->mit.mit_tff = 0.0f;
        }
    }

    /* 大疆电流帧：按 dji_tx_div 分频统一发送 */
    if (chassis_run.Div_Tick % chassis_dji_control.Chassis_div.Chassis_Dji_div == 0u)
    {
        Dji_Can_Tx_Data();
    }

    /* 达妙 MIT 帧：按 dm_tx_div 分频，四电机错相发送，
     * 避免同一毫秒四帧挤在一条总线上排队。 */
    for (uint8_t i = 0; i < Duo_Wheel_Num; i++)
    {
        if ((chassis_run.Div_Tick + i) % chassis_dm_control.Chassis_div.Chassis_Dm_div == 0u)
        {
            Dm_Can_Mit_Tx_Data(chassis_module[i].rudder, &chassis_module[i].mit);
        }
    }
}

/**
 * 以下均是功能函数，可以自行扩展
 */

void Chassis_Control_Stop(void)
{
    for (uint8_t i = 0; i < Duo_Wheel_Num; i++)
    {
        Dji_Set_Current(chassis_module[i].wheel, 0);
        PID_Clear_Integral(&chassis_module[i].wheel_pid);
    }
    Dji_Can_Tx_Data();
    Chassis_Control_Rudder_Cmd(Dm_Disable);
}

/*达妙电机发送各种帧，使能帧，失能帧等*/

void Chassis_Control_Rudder_Cmd(Dm_Class_Byte_t cmd)
{
    for (uint8_t i = 0; i < Duo_Wheel_Num; i++)
    {
        Dm_Send_Class_Byte(chassis_module[i].rudder, cmd);
    }
}

uint8_t Chassis_Control_Rudder_Ok(void)
{
    for (uint8_t i = 0; i < Duo_Wheel_Num; i++)
    {
        if (chassis_module[i].rudder->Dm_Rx_Data.dm_status != Dm_OK)
        {
            return 0u;
        }
    }
    return 1u;
}

/**
 * 底盘控制故障函数，
 * 判断是否发生故障
 */

uint8_t Chassis_Control_Rudder_Fault(void)
{
    for (uint8_t i = 0; i < Duo_Wheel_Num; i++)
    {
        if (chassis_module[i].rudder->Dm_Rx_Data.dm_status >= Dm_Overvoltage)
        {
            return 1u;
        }
    }
    return 0u;
}

//通道值归一化到-1~1，带死区
float Chassis_Sbus_Norm(uint8_t Ch)
{
    Chassis_Remote_Conf_t *Remote = &chassis_remote_conf;
    float Value = (float)(g_sbus_channels[Ch] - Remote->Sbus_Center) / (float)Remote->Sbus_Range;

    if (Value > 1.0f) Value = 1.0f;
    if (Value < -1.0f) Value = -1.0f;
    if (fabsf(Value) < Remote->Sbus_Deadband) Value = 0.0f;
    return Value;
}
