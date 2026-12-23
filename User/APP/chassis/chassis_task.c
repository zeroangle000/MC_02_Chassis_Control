#include "chassis_task.h"
#include "chassis_control.h"
#include "sbus.h"
#include "sbus_map.h"
#include "lcd.h"
#include "lcd_key.h"
#include "ui.h"
#include <math.h>
#include <stdint.h>

//状态机只跑状态，配置和控制算法都在chassis_control里面

Chassis_Status_t Current_Mode = Chassis_Stop;           //当前状态
Chassis_Status_t Next_Mode = Chassis_Stop;              //下一个状态

static volatile uint32_t Chassis_Tick_Ms;               //专用定时器提供的1ms时基
static uint32_t Chassis_Last_Tick;                      //状态机已经处理到的节拍
static uint32_t Chassis_Timeout_Tick;                   //当前等待阶段的开始时间
static uint8_t Fault_Flag;                              //停机标志位，需要手动清零，才能进入run
static uint8_t Debug_Key_Flag;                          //按键进入调试标志位，中心键进出debug
static uint8_t Rudder_Enable_Sent;                      //达妙使能帧是否已发送，清错后非阻塞等50ms再发
static Chassis_Cmd_t Chassis_Cmd;                       //舵轮底盘指令

/**
 * 提前声明状态机要使用的六个函数，Init和move是各自单独的，方便管理，
 * 简单逻辑的clear，三个状态共用一个函数
 */

static void Chassis_Run_Init(void);
static void Chassis_Run_Move(void);
static void Chassis_Stop_Init(void);
static void Chassis_Stop_Move(void);
static void Chassis_Debug_Init(void);
static void Chassis_Debug_Move(void);

//静态函数表，后续还可以进行扩充Chassis_Status_Table_t，通过编辑该结构体，扩充里面的成员
static Chassis_Status_Table_t Chassis_Status_table[Chassis_MX_Status] = {

    {Chassis_Run_Init,   Chassis_Run_Move},     //Chassis_Run
    {Chassis_Stop_Init,  Chassis_Stop_Move},    //Chassis_Stop
    {Chassis_Debug_Init, Chassis_Debug_Move}    //Chassis_Debug

};

/**
 * 舵轮底盘任务初始化，
 * 如果其他部分要使用该状态机，就可以先调用这个初始化函数，
 * 后面再调用舵轮底盘任务本体Chassis_Task_Loop ()
 */

void Chassis_Task_Tick_1ms(void)
{
    Chassis_Tick_Ms++;                                  //定时器中断只推进时基，状态机仍在主循环跑
}

uint32_t Chassis_Task_Get_Tick(void)
{
    return Chassis_Tick_Ms;
}

uint8_t Chassis_Task_Init(void)
{
    if (Chassis_Control_Init() != Chassis_Conf_OK)         //进init的条件是舵轮底盘的基本初始化已经完成
    {
        return 0;                                          //基本配置未初始化，置0退出
    }
    LCD_init();                                         //屏幕初始化，只在启动调度定时器前阻塞一次
    LcdKey_init();                                      //屏幕按键初始化
    Ui_App_Init();                                      //调试UI初始化
    Chassis_Tick_Ms = 0;                                //专用定时器时基清零，初始化完成后再启动定时器
    Chassis_Last_Tick = 0;
    Fault_Flag = 0;                                     //标志位保持零，上电优先会进入stop状态
    Debug_Key_Flag = 0;                                 //按键调试进入标志位
    Rudder_Enable_Sent = 0;                             //达妙使能帧尚未发送
    Current_Mode = Chassis_Stop;                        //上电状态初始化
    Next_Mode = Chassis_Stop;
    Chassis_Status_table[Current_Mode].Mode_Init();     //调用状态机init函数
    return 1;
}

/**
 *  斜坡速度计算功能函数
 * @param Target 目标速度
 * @param Now 当前速度
 * @param Max_Step 速度增量 
 */

static float Chassis_Ramp(float Now, float Target, float Max_Step)
{
    if (Target > Now + Max_Step) return Now + Max_Step;       //速度为正时
    if (Target < Now - Max_Step) return Now - Max_Step;       //速度为负时
    return Target;
}

/**
 * run状态的init函数和move函数
 */

static void Chassis_Run_Init(void)
{
    LCD_ALL_off();                                //底盘运行时关屏幕，非阻塞请求，LCD_CheckLoop负责收尾
    Chassis_Control_Rudder_Cmd(Dm_Clear_Error);   //先清错
    Chassis_Timeout_Tick = Chassis_Tick_Ms;       //记录清错时刻，Move里等满50ms再使能，不阻塞主循环
    Rudder_Enable_Sent = 0;
    Chassis_Cmd.Chassis_Enable = 0;               //轮向清零舵向保持上一个状态
}

static void Chassis_Run_Move(void)
{
    Chassis_Cmd_Conf_t *Cmd_Conf = &chassis_cmd_conf;        //底盘指令配置，主要包括最大线速度角速度限制，速度斜坡配置（后续可能会和pid配置合并）
    float Dt = (float)CHASSIS_LOOP_MS * 0.001f;              //单位时间

    if (!Rudder_Enable_Sent)                        //清错后等50ms再使能，等待期间状态机照常跑
    {
        if (Chassis_Tick_Ms - Chassis_Timeout_Tick >= 50u)
        {
            Chassis_Control_Rudder_Cmd(Dm_Enable);  //再使能，注意大疆电机上电之后直接发送电流即可，无需单独发送使能帧
            Rudder_Enable_Sent = 1;
            Chassis_Timeout_Tick = Chassis_Tick_Ms; //使能超时从发完使能帧开始算
        }
        Chassis_Control_Update(&Chassis_Cmd);       //Enable为0，等待期间周期发零电流
        return;
    }

    if (Chassis_Control_Rudder_Fault())             //差四个舵向电机，本身存不存在过压的情况
    {
        Fault_Flag = 1;                             //舵向电机报故障，停机
        Next_Mode = Chassis_Stop;
        return;
    }

    //四台都使能正常了才开始控制，1s还没好就停机
    else if (!Chassis_Control_Rudder_Ok())               //判断是否已经完成四台达妙电机的使能，使能未完成超时1s，直接退出
    {
        if (Chassis_Tick_Ms - Chassis_Timeout_Tick >= 1000u)
        {
            Fault_Flag = 1;                          //使能超时，停机
            Next_Mode = Chassis_Stop;                //舵向电机未初始化进入stop
        }
        Chassis_Control_Update(&Chassis_Cmd);       //Enable为0，等待使能期间周期发零电流
        return;
    }

    /*已经通过Chassis_Sbus_Norm 将通道数值映射到了-1到1，相当于是比例运算 ，Cmd_Conf->Acc_Max * Dt单位时间增加的速度 */

    Chassis_Cmd.Chassis_vx = Chassis_Ramp(Chassis_Cmd.Chassis_vx,
        Chassis_Sbus_Norm(Sbus_Ch_Map.Ch_Ly) * Cmd_Conf->Vx_Max, Cmd_Conf->Acc_Max * Dt);
    Chassis_Cmd.Chassis_vy = Chassis_Ramp(Chassis_Cmd.Chassis_vy,
        Chassis_Sbus_Norm(Sbus_Ch_Map.Ch_Lx) * Cmd_Conf->Vy_Max, Cmd_Conf->Acc_Max * Dt);
    Chassis_Cmd.Chassis_w = Chassis_Ramp(Chassis_Cmd.Chassis_w,
        Chassis_Sbus_Norm(Sbus_Ch_Map.Ch_Rx) * Cmd_Conf->Wz_Max, Cmd_Conf->Wacc_Max * Dt);
    Chassis_Cmd.Chassis_Enable = 1;

    Chassis_Control_Update(&Chassis_Cmd);           //将底盘控制指令传入控制层
}


/*---------- Stop ----------*/

static void Chassis_Stop_Init(void)
{
    Chassis_Control_Stop();
}

static void Chassis_Stop_Move(void)
{
    //停止状态，debug状态使用LCD按键进入
    LcdKey_Scan();
    if (LcdKey_ReadKey() == LCD_KEY_CENTER)
    {
        Debug_Key_Flag = 1;       //请求进入debug
    }
}


/*---------- Debug ----------*/

static void Chassis_Debug_Init(void)
{
    Chassis_Control_Stop();     //失能舵轮底盘控制
    LCD_ALL_on ();              //非阻塞开屏幕，退出睡眠的120ms由LCD_CheckLoop等
    Ui_App_Enter();             //进入调试UI，默认回到主菜单并清屏
}

static void Chassis_Debug_Move(void)
{
    if (Ui_App_Loop() != 0u)
    {
        Debug_Key_Flag = 0;       //UI选择退出，下一拍回到开关状态
    }
}


/*---------- 状态机 ----------*/

//当前模式和下一个模式不相等时调用：清除旧状态的量，信息交换后进新状态
static void Chassis_Mode_Clear(void)
{
    //清除旧状态的量
    switch (Current_Mode)
    {
    case Chassis_Run:
        Chassis_Control_Stop();     //退出运行,失能电机
        break;
    case Chassis_Debug:
        LCD_ALL_off();           //退出调试关屏幕
        break;
    case Chassis_Stop:
    default:
        break;
    }

    Chassis_Cmd.Chassis_Enable = 0; //使能不带过去，进新状态重新决定

    Current_Mode = Next_Mode;       //更新当前状态
    Chassis_Status_table[Current_Mode].Mode_Init();    //进入模式之前先初始化
}

//状态机本体
void Chassis_Task_Loop(void)
{
    Chassis_Remote_Conf_t *Remote = &chassis_remote_conf;                 //传入遥控器配置
    int16_t Switch_Value;
    uint32_t Tick_Now = Chassis_Tick_Ms;

    if (Tick_Now == Chassis_Last_Tick)              //没有新的1ms节拍就直接返回，主循环不阻塞
    {
        return;
    }
    if (Tick_Now - Chassis_Last_Tick > 5u)          //主循环卡住太久就丢弃旧节拍，避免补跑时连续发帧
    {
        Chassis_Last_Tick = Tick_Now - 1u;
    }
    Chassis_Last_Tick++;                            //每次调用只处理一拍，积压节拍下一轮主循环再补

    SBUS_Handle();
    LCD_CheckLoop();                                //推进LCD唤醒、关屏和DMA发送，关屏完成后不再占SPI

    //两段开关决定run和stop，信号丢失直接Stop，debug靠LCD按键进入
    Switch_Value = g_sbus_channels[Sbus_Ch_Map.Ch_L1] - Remote->Sbus_Center;      //一号拨动开关切换，运行停止
    switch (failsafe_status)
    {
    case SBUS_SIGNAL_OK:
        switch (Switch_Value > 200 ? 1 : 0)
        {
        case 1:
            Next_Mode = Chassis_Run;        //开关高位运行
            break;
        default:
            Next_Mode = Chassis_Stop;       //开关低位停止
            break;
        }
        break;
    default:
        Next_Mode = Chassis_Stop;           //信号丢失停止
        break;
    }

    //故障停机之后开关还停在Run不许重新使能，拨走再拨回来才行
    switch (Fault_Flag)
    {
    case 1:
        if (Next_Mode != Chassis_Run)
        {
            Fault_Flag = 0;
        }
        else
        {
            Next_Mode = Chassis_Stop;
        }
        break;
    default:
        break;
    }

    //按键debug优先于遥控开关，退出debug前拨开关也不会使能
    if (Debug_Key_Flag)
    {
        Next_Mode = Chassis_Debug;
    }

    //当前模式和下一个模式不相等，进clear清除旧状态并做信息交换
    if (Current_Mode != Next_Mode)
    {
        Chassis_Mode_Clear();
    }

    //当前状态每拍跑Move，Move里面可以改Next_Mode，下一拍切换
    switch (Current_Mode)
    {
    case Chassis_Run:
    case Chassis_Stop:
    case Chassis_Debug:
        Chassis_Status_table[Current_Mode].Mode_Move();
        break;
    default:
        Next_Mode = Chassis_Stop;
        break;
    }
}

//TIM6每1ms进一次更新中断，只推进时基，状态机在主循环里跑
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        Chassis_Task_Tick_1ms();
    }
}
