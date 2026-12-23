#ifndef LIFT_H
#define LIFT_H

#include "main.h"
#include "Dm_Can.h"
#include "pid_util.h"

#define Lift_MX_Motor    6

typedef enum
{
    Lift_Motor_1 = 0,
    Lift_Motor_2,
    Lift_Motor_3,
    Lift_Motor_4,
    Lift_Motor_5,
    Lift_Motor_6,
}Lift_Motor_Num_t;

typedef enum
{
    Lift_Conf_Error = 0,
    Lift_Conf_Ok,

}Lift_Status_t;

typedef struct 
{
    Dm_Init_conf_t Dm_Init_conf;

    int8_t Rota_dirc;                //电机旋转方向

    PID_Conf_t Pid_Conf;             //Pid初始化配置

    Dm_Tx_Mit_t Mit_conf;

}Lift_Init_conf_t;

extern Lift_Init_conf_t Lift_Init_Conf;




#endif 
