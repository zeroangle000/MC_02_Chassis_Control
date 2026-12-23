#ifndef _CHASSIS_TASK_H
#define _CHASSIS_TASK_H


#include "main.h"
#include <stdint.h>


typedef enum
{
    Chassis_Run = 0,    //运行：关LCD，遥控控制
    Chassis_Stop = 1,   //停止：主动失能，或者运行中出现问题后失能
    Chassis_Debug = 2,  //调试：开LCD，在屏幕上面设置各种参数，电机失能
    Chassis_MX_Status   //状态总数，状态表大小用
}Chassis_Status_t;

//状态表，每个状态两个函数：Init进状态做一次，Move状态里每拍跑
typedef struct
{
    void (*Mode_Init) (void);
    void (*Mode_Move) (void);

}Chassis_Status_Table_t;

extern Chassis_Status_t Current_Mode;   //当前状态
extern Chassis_Status_t Next_Mode;      //下一个状态

uint8_t Chassis_Task_Init(void);   //初始化，MX_FDCANx_Init之后、启动1ms定时器之前调用
void Chassis_Task_Tick_1ms(void);  //专用定时器1ms中断调用，只推进时基，不在中断里跑状态机
void Chassis_Task_Loop(void);      //主循环调用，有新的1ms节拍才跑一拍，没有就直接返回
uint32_t Chassis_Task_Get_Tick(void); //读取专用定时器时基，单位ms


#endif
