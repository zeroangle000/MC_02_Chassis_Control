#include "main.h"
#include "sbus_map.h"

//通道映射实例，TODO按实际遥控改
Sbus_Ch_Map_t Sbus_Ch_Map =
{
    .Ch_Lx = 0u,    //左摇杆左右
    .Ch_Ly = 1u,    //左摇杆上下
    .Ch_Rx = 3u,    //右摇杆左右
    .Ch_Ry = 2u,    //右摇杆上下

    .Ch_L1 = 4u,    //开关1，三段开关切状态
    .Ch_L2 = 5u,    //开关2
    .Ch_L3 = 6u,    //开关3
    .Ch_L4 = 7u,    //开关4
};
