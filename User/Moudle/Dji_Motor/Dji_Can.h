#ifndef DJI_CAN_H
#define DJI_CAN_H

#include "main.h"
#include <stdint.h>

#define Dji_MX_Can_Wire    2        //最大can线数量
#define Dji_MX_Tx_id_class 2        //最大发送帧头数量

#define Dji_MX_Device      8        //最大大疆设备数量

typedef enum
{
    Dji_3508 = 0,
    Dji_2006 = 1,

}Dji_Class_t;

typedef struct 
{
    volatile int32_t round_cnt;         //电机圈数
    volatile int32_t tar_angle;         //累计总角度（编码器刻度）

    volatile uint16_t dji_angle;        //电机角度
    volatile uint16_t dji_lastangle;    //电机上一个角度

    volatile int16_t dji_speed;         //电机速度
    volatile int16_t dji_current;       //电机电流
    volatile uint8_t dji_temp;          //电机温度

    uint8_t dji_first_angle_flag;       //电机第一圈标志位

}Dji_Rx_Data_t;

typedef struct 
{
    FDCAN_HandleTypeDef *Dji_Can_Wire;   //can总线
    Dji_Class_t Dji_Class;               //电机种类

    uint16_t Can_id;                     //canid
    uint16_t Tx_id;                      //发送帧头
    uint16_t Rx_id;                      //接收帧头

}Dji_Init_conf_t;

typedef struct
{
    Dji_Init_conf_t Dji_Init;            //继承初始化配置

    void *id;                            //指向实例地址

    Dji_Rx_Data_t Dji_Rx_Data;           //继承接收数据帧结构体

    uint8_t *Tx_buffer;                  //指向 Dji_Tx_Table 中该电机对应的 2 字节发送槽位
    uint8_t Rx_buffer [8];               //软件接收缓冲区

}Dji_Instense_t;

void can_Init (void);

HAL_StatusTypeDef Can_Config_Std_Filter (FDCAN_HandleTypeDef *hfdcan, uint16_t rx_id, uint16_t can_id);

Dji_Instense_t *Dji_Can_Init (Dji_Init_conf_t* Init_conf);

void Dji_Set_Current (Dji_Instense_t* Dji_Instense, int16_t Current);

uint8_t Dji_Can_Tx_Data (void);

uint8_t Dji_Rx_Dispatch (FDCAN_HandleTypeDef *hfdcan,
                         const FDCAN_RxHeaderTypeDef *RxHeader,
                         const uint8_t rx_buffer [8]);

void Dji_RxCallback (FDCAN_HandleTypeDef *hfdcan, uint32_t Rxfifox);

#endif
