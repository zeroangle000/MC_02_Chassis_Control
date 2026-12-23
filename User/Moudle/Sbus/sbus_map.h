#ifndef SBUS_MAP_H
#define SBUS_MAP_H

#include "main.h"

//sbus通道映射，填的是g_sbus_channels的下标，0开始
typedef struct
{
    uint8_t Ch_Lx;    //左摇杆左右
    uint8_t Ch_Ly;    //左摇杆上下
    uint8_t Ch_Rx;    //右摇杆左右
    uint8_t Ch_Ry;    //右摇杆上下

    uint8_t Ch_L1;    //开关1
    uint8_t Ch_L2;    //开关2
    uint8_t Ch_L3;    //开关3
    uint8_t Ch_L4;    //开关4

}Sbus_Ch_Map_t;

extern Sbus_Ch_Map_t Sbus_Ch_Map;



#endif
