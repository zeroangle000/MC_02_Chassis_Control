#ifndef SBUS_H_
#define SBUS_H_

#include "main.h"
#include <stdint.h>

#define SBUS_RECV_MAX           25u         // 一帧固定 25 字节
#define SBUS_RX_RING_SIZE       128u        // SPSC 接收环缓（2 的幂，可存 5 帧）
#define SBUS_START              0x0Fu       // 帧头
#define SBUS_END                0x00u       // 标准 SBUS 帧尾（SBUS2 也兼容 x4）
#define SBUS_TIMEOUT_MS         100u        // 超过该时间无有效好帧判失联

/* 失联去抖: 预留 3 个坏帧（连续第 4 帧坏帧/丢帧才正式触发失联保护）。
 * 接收机偶发置"帧丢失"位或单帧错包时保持上一帧好指令，避免顿挫。 */
#define SBUS_FS_DEBOUNCE        3u          // 容忍的连续坏帧数

#define SBUS_SIGNAL_OK          0x00u
#define SBUS_SIGNAL_LOST        0x01u
#define SBUS_SIGNAL_FAILSAFE    0x03u

/* 链路诊断统计（Watch 窗口直接查看丢包来源） */
typedef struct
{
    volatile uint32_t rx_bytes;             // 累计接收字节数
    volatile uint32_t ok_frames;            // 累计有效好帧数
    volatile uint32_t bad_frames;           // 帧校验失败数（帧头/保留位/帧尾错）
    volatile uint32_t lost_flag_frames;     // flags 置 LOST 或 FAILSAFE 的帧数
    volatile uint32_t ring_overflow;        // 环缓溢出丢字节数
    volatile uint32_t uart_errors;          // UART ORE/FE/NE/PE 错误恢复次数
    volatile uint8_t  consec_bad_cnt;       // 当前连续坏帧/丢帧计数（0..SBUS_FS_DEBOUNCE）
    volatile uint32_t last_ok_tick;         // 最近一帧好帧时间戳 ms
} Sbus_Stat_t;

extern int16_t     g_sbus_channels [18];    // [0..15] 为比例通道，[16..17] 为 CH17/CH18
extern uint8_t     failsafe_status;
extern Sbus_Stat_t g_sbus_stat;

void SBUS_Init (void);
void SBUS_Receive (uint8_t data);
void SBUS_Receive_Buf (const uint8_t *buf, uint16_t len);
void SBUS_Handle (void);

/* UART 空闲中断接收与错误自恢复接口（配合 HAL_UARTEx_RxEventCallback / ErrorCallback 调用） */
HAL_StatusTypeDef SBUS_Start_UART_IT (UART_HandleTypeDef *huart);
void SBUS_UART_RxEventCallback (UART_HandleTypeDef *huart, uint16_t size);
void SBUS_UART_ErrorCallback (UART_HandleTypeDef *huart);

#endif /* SBUS_H_ */
