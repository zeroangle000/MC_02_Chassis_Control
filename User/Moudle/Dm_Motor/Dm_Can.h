#ifndef DM_CAN_H
#define DM_CAN_H

#include "main.h"
#include <stdint.h>

#define Dm_MX_Device      8u        // 最大达妙设备数量

#define Tx_OK       1u
#define Tx_Error    0u

typedef enum
{
    Dm_Clear_Error = 0xFB,
    Dm_Enable      = 0xFC,
    Dm_Disable     = 0xFD,
    Dm_Set_Zero    = 0xFE,

} Dm_Class_Byte_t;

typedef enum
{
    Dm_2325 = 0,
    Dm_4310,
} Dm_Class_t;

typedef enum
{
    Dm_Mit_Mode            = 0x000u,  // MIT模式
    Dm_Position_Mode       = 0x100u,  // 位置速度模式
    Dm_Speed_Mode          = 0x200u,  // 速度模式
    Dm_Force_Position_Mode = 0x300u,  // 力位混控模式
} Dm_Mode_Class_t;

typedef enum
{
    Dm_No_Ok         = 0x0u,          // 失能
    Dm_OK            = 0x1u,          // 使能正常
    Dm_Overvoltage   = 0x8u,          // 超压
    Dm_Undervoltage  = 0x9u,          // 欠压
    Dm_Overcurrent   = 0xAu,          // 过电流
    Dm_Mos_Overtemp  = 0xBu,          // MOS 过温
    Dm_Coil_Overtemp = 0xCu,          // 电机线圈过温
    Dm_Comm_Loss     = 0xDu,          // 通讯丢失
    Dm_Overload      = 0xEu,          // 过载
} Dm_Status_t;

/*需要认为初始化的时候进行标定，后续考虑换成静态表*/

typedef struct
{
    float P_MAX;
    float P_MIN;

    float V_MAX;
    float V_MIN;

    float T_MAX;
    float T_MIN;

    float Kp_MAX;                     // 默认下限为 0.0f
    float Kd_MAX;                     // 默认下限为 0.0f
} Dm_Class_Limit_t;

/* MIT 发送参数 */
typedef struct
{
    float p_des;
    float v_des;
    float mit_kp;
    float mit_kd;
    float mit_tff;
} Dm_Tx_Mit_t;

/* 反馈帧原始解包数据 */
typedef struct
{
    volatile uint8_t  dm_status;      // 状态/故障码,具体可见上面的枚举
    volatile uint8_t  dm_id;          // 反馈帧ID (0 ~ 15)
    volatile float dm_pos;            // 原始位置
    volatile float dm_vel;            // 原始速度
    volatile float dm_tff;            // 原始力矩
    volatile uint8_t  dm_t_mos;       // MOS 平均温度
    volatile uint8_t  dm_t_roter;     // 线圈平均温度
} Dm_Rx_Data_t;

typedef struct
{
    FDCAN_HandleTypeDef *Dm_Can_Wire;             // CAN 总线句柄
    Dm_Class_t           Dm_Class;                // 电机种类
    Dm_Mode_Class_t      Dm_Mode_Class;           // 电机控制模式
    Dm_Class_Limit_t     Dm_Class_Limit;          // 电机量程参数（需与调试助手设定一致）

    uint16_t Can_id;                              // CAN_ID
    uint16_t Tx_id;                               // 实际发送帧 ID（初始化内部算：Dm_Mode_Class + Can_id）
    uint16_t MST_id;                              // Master ID（反馈接收帧 ID）
} Dm_Init_conf_t;

typedef struct
{
    Dm_Init_conf_t        Dm_Init;                 // 继承实例初始化
    FDCAN_TxHeaderTypeDef Dm_Tx_Header;            // 发送配置
    Dm_Rx_Data_t          Dm_Rx_Data;              // 原始反馈数据

    void *id;

    uint8_t Tx_buffer[8];                          // 发送缓冲区（若用 CAN FD 可改回 64）
    uint8_t Rx_buffer[8];                          // 接收缓冲区（若用 CAN FD 可改回 64）
} Dm_Instense_t;

Dm_Instense_t *Dm_Can_Init (Dm_Init_conf_t *Init_conf);
uint8_t Dm_Can_Mit_Tx_Data (Dm_Instense_t *Dm_Instense, Dm_Tx_Mit_t *Dm_Tx_Mit_Data);
uint8_t Dm_Send_Class_Byte (Dm_Instense_t *Dm_Instense, Dm_Class_Byte_t Dm_Class_Byte);
uint8_t Dm_Rx_Callback (FDCAN_HandleTypeDef *hfdcan,
                        const FDCAN_RxHeaderTypeDef *RxHeader,
                        const uint8_t rx_buffer [8]);

#endif