#include "main.h"
#include "pid_util.h"
#include "Lift.h"
#include "Dm_Can.h"

/* 升降电机初始化配置。TODO 电机型号/ID/量程按实际接线改，
 * 与达妙调试助手里设定的量程必须一致。 */

Lift_Init_conf_t Lift_Init_Conf [Lift_MX_Motor] = {0};

Lift_Status_t Lift_Init(void)
{
    for (uint8_t i = 0; i < Lift_MX_Motor; i++)
    {
        Lift_Init_Conf[i] = (Lift_Init_conf_t){
            .Dm_Init_conf =
            {
                .Dm_Can_Wire   = &hfdcan2,
                .Dm_Class      = Dm_4310,
                .Dm_Mode_Class = Dm_Mit_Mode,
                .Dm_Class_Limit = { .P_MAX = 12.5f, .P_MIN = -12.5f,
                                    .V_MAX = 30.0f, .V_MIN = -30.0f,
                                    .T_MAX = 10.0f, .T_MIN = -10.0f,
                                    .Kp_MAX = 500.0f, .Kd_MAX = 5.0f },
                .Can_id        = (uint16_t)(i + 1u),
                .MST_id        = (uint16_t)(i + 1u),
            },                                   
            .Mit_conf  = { .mit_kp = 0.0f, .mit_kd = 0.0f, .mit_tff = 0.0f, 
                            .p_des = 0.0f, .v_des = 0.0f },  //PID 参数由于是整体的升降结构，pid参数尽量保持一致
        };
    }
    /*配置六台电机的安装方向*/

    Lift_Init_Conf [Lift_Motor_1].Rota_dirc = 1;
    Lift_Init_Conf [Lift_Motor_2].Rota_dirc = 1;
    Lift_Init_Conf [Lift_Motor_3].Rota_dirc = 1;
    Lift_Init_Conf [Lift_Motor_4].Rota_dirc = 1;
    Lift_Init_Conf [Lift_Motor_5].Rota_dirc = 1;
    Lift_Init_Conf [Lift_Motor_6].Rota_dirc = 1;

    
    if (Lift_Init_Conf == NULL) {return Lift_Conf_Error;}
    else {return Lift_Conf_Ok;}
    
}

