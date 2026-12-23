#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H

#include "main.h"
#include <stdint.h>
#include "Dji_Can.h"
#include "Dm_Can.h"
#include "duo_math.h"
#include "pid_util.h"
#include "sbus_map.h"

#define CHASSIS_DJI_SPEED_DIV 4u   //大疆轮速 PID 分频：Div_Tick 每拍＋1，除尽才算一次 PID

/*底盘状态，后续可以继续补充*/

typedef enum
{
    Chassis_Conf_OK = 0,              //配置完成
    Chassis_Conf_NO_OK,               //未配置完成

} Chassis_Conf_Status_t;

/* 单个舵轮模块的电机配置 */
typedef struct
{
    Dji_Init_conf_t Dji_Init_Conf;    /* 轮向电机 */
    Dm_Init_conf_t  Dm_Init_Conf;     /* 舵向电机 */
} Chassis_Module_Conf_t;

/*两种电机初始化，舵向底盘初始化*/

typedef struct
{
    Chassis_Module_Conf_t Module_Conf[Duo_Wheel_Num];        //初始化四个舵轮的轮向和舵向电机
    Duo_Bsc_Conf_t        Duo_Bsc_Conf;                      //舵轮底盘初始化

} Chassis_Init_Conf_t;

/*舵向轮向控制环分频系数*/

typedef struct
{
    uint8_t Chassis_Dji_div;                                  //大疆一拖四电流帧发送分频，2就是500hz，注意电调回报频率固定1khz，改这里不影响回报
    uint8_t Chassis_Dm_div;                                   //达妙MIT帧发送分频，4就是每台250hz，回报频率由发送频率决定
} Chassis_Frequency_div_t;

/*遥控通道配置*/

typedef struct
{
    int16_t Sbus_Center;                                      //摇杆回中值，TODO实测
    int16_t Sbus_Range;                                       //中心到满行程，TODO实测
    float   Sbus_Deadband;                                    //摇杆死区
} Chassis_Remote_Conf_t;

/*指令速度上限和斜坡，注意至少vx，vy要小于轮子的速度，具体余量根据实际情况决定*/

typedef struct
{
    float Vx_Max;                                             //前后最大速度，单位m/s
    float Vy_Max;                                             //左右最大速度，单位m/s
    float Wz_Max;                                             //旋转最大速度，单位rad/s

    /*速度斜坡，就是让速度以固定加速度爬升*/
    float Acc_Max;                                            //线速度斜坡，单位m/s^2
    float Wacc_Max;                                           //角速度斜坡，单位rad/s^2
} Chassis_Cmd_Conf_t;

/*
 * 电机控置初始化，在 chassis_control.c 里大疆、达妙各注册一份实例：
 */
typedef struct
{
    Chassis_Frequency_div_t Chassis_div;                       //继承两种电机分频

    PID_Conf_t Duo_Pid_Conf;                                   //pid参数配置
} Chassis_Control_t;

/**
 * 舵轮正解与逆解需要的结构体
 */

/* 单个舵轮模块的运行状态 */
typedef struct
{
    Dji_Instense_t *wheel;
    Dm_Instense_t  *rudder;
    PID_t wheel_pid;
    Dm_Tx_Mit_t mit;                  /* 最近一次算出的 MIT 指令，发帧时取用 */
} Chassis_Module_t;

extern Chassis_Module_t chassis_module[Duo_Wheel_Num];

/* 底盘控制运行状态 */
typedef struct
{
    Duo_Chassis_t  Duo_Chassis;       /* 舵轮解算上下文 */
    Duo_Out_Data_t Duo_Out_Data;      /* 最近一次解算输出 */
    uint32_t       Div_Tick;          /* 1ms 基准计数，分频用 */
} Chassis_Run_t;

extern Chassis_Run_t chassis_run;

extern Chassis_Control_t chassis_dji_control;     //大疆控制实例
extern Chassis_Control_t chassis_dm_control;      //达妙控制实例

/* 主要是方便Chassis_task在状态机中调用 */
extern Duo_Control_Conf_t    duo_control_conf;      //舵轮底盘控制参数初始化，速度限制，转向减速策略
extern Chassis_Remote_Conf_t chassis_remote_conf;   //遥控通道配置，外部可调用
extern Chassis_Cmd_Conf_t    chassis_cmd_conf;      //指令速度上限和斜坡

/* 状态机给控制核心的指令 */
typedef struct
{
    float Chassis_vx, Chassis_vy, Chassis_w;
    uint8_t Chassis_Enable;           /* 0 时轮速电流清零、舵向保持 */
} Chassis_Cmd_t;

extern const Chassis_Init_Conf_t chassis_init_conf;

#define CHASSIS_LOOP_MS 1u            //状态机调用周期，单位ms

Chassis_Conf_Status_t Chassis_Control_Init(void);
void Chassis_Control_Update(const Chassis_Cmd_t *cmd);
void Chassis_Control_Stop(void);

void Chassis_Control_Rudder_Cmd(Dm_Class_Byte_t cmd);
uint8_t Chassis_Control_Rudder_Ok(void);
uint8_t Chassis_Control_Rudder_Fault(void);

//通道值归一化到-1~1，带死区，中心值和行程在chassis_remote_conf里面
float Chassis_Sbus_Norm(uint8_t Ch);

#endif
