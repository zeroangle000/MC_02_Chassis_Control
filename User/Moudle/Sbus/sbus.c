#include "sbus.h"
#include <string.h>

#define SBUS_RING_MASK    (SBUS_RX_RING_SIZE - 1u)
#define SBUS_UART_RX_BUF  64u

/* 对外兼容的全局状态 */
uint8_t     failsafe_status = SBUS_SIGNAL_FAILSAFE;     // 默认为失联状态
int16_t     g_sbus_channels [18] = {0};                 // [0..15] 比例通道 + [16..17] 数字通道
Sbus_Stat_t g_sbus_stat = {0};                          // 链路丢包诊断统计

/* 无锁 SPSC 环形缓冲区（中断只写 s_ring_w，主循环只读 s_ring_r） */
static volatile uint8_t  s_rx_ring [SBUS_RX_RING_SIZE];
static volatile uint16_t s_ring_w = 0u;
static volatile uint16_t s_ring_r = 0u;

/* 主循环帧组装缓冲与状态 */
static uint8_t s_frame [SBUS_RECV_MAX];
static uint8_t s_fill       = 0u;
static uint8_t s_fs_bad_cnt = 0u;                       // 连续坏帧/丢帧计数
static uint8_t s_sbus_seen  = 0u;                       // 是否已收到过至少一帧好帧

/* UART ReceiveToIdle 回调绑定缓冲 */
static UART_HandleTypeDef *s_sbus_huart = NULL;
static uint8_t             s_uart_rx_buf [SBUS_UART_RX_BUF];

/**
- 判断 SBUS 帧尾是否合法（兼容标准 0x00 与 SBUS2 的 0x04/0x14/0x24/0x34）
 */
static uint8_t SBUS_Tail_OK (uint8_t tail)
{
    return (uint8_t)(tail == SBUS_END || tail == 0x04u ||
                     tail == 0x14u    || tail == 0x24u || tail == 0x34u);
}

/**
- 坏帧后滑窗重同步：在 [1..24] 中找下一个 0x0F，避免假帧头吞掉后续真帧
 */
static void SBUS_Resync_Frame (void)
{
    for (uint8_t i = 1u; i < SBUS_RECV_MAX; i++)
    {
        if (s_frame [i] == SBUS_START)
        {
            uint8_t left = (uint8_t)(SBUS_RECV_MAX - i);
            memmove (s_frame, &s_frame [i], left);
            s_fill = left;
            return;
        }
    }
    s_fill = 0u;
}

/**
- 坏帧/丢帧容错计数：预留 SBUS_FS_DEBOUNCE (3) 帧，第 4 帧才触发失联
 */
static void SBUS_Record_Bad (uint8_t raw_fs)
{
    if (s_fs_bad_cnt < SBUS_FS_DEBOUNCE)
    {
        s_fs_bad_cnt++;
    }
    else
    {
        failsafe_status = raw_fs;
    }
    g_sbus_stat.consec_bad_cnt = s_fs_bad_cnt;
}

/**
- 解析一帧通过校验的 SBUS 数据，更新全部 16 比例通道与 CH17/CH18
 */
static void SBUS_Decode_Channels (const uint8_t f [SBUS_RECV_MAX])
{
    g_sbus_channels [0]  = (int16_t)(((uint16_t)f [1]        | ((uint16_t)f [2]  << 8))                           & 0x07FFu);
    g_sbus_channels [1]  = (int16_t)((((uint16_t)f [2] >> 3) | ((uint16_t)f [3]  << 5))                           & 0x07FFu);
    g_sbus_channels [2]  = (int16_t)((((uint16_t)f [3] >> 6) | ((uint16_t)f [4]  << 2) | ((uint16_t)f [5] << 10)) & 0x07FFu);
    g_sbus_channels [3]  = (int16_t)((((uint16_t)f [5] >> 1) | ((uint16_t)f [6]  << 7))                           & 0x07FFu);
    g_sbus_channels [4]  = (int16_t)((((uint16_t)f [6] >> 4) | ((uint16_t)f [7]  << 4))                           & 0x07FFu);
    g_sbus_channels [5]  = (int16_t)((((uint16_t)f [7] >> 7) | ((uint16_t)f [8]  << 1) | ((uint16_t)f [9] << 9))  & 0x07FFu);
    g_sbus_channels [6]  = (int16_t)((((uint16_t)f [9] >> 2) | ((uint16_t)f [10] << 6))                           & 0x07FFu);
    g_sbus_channels [7]  = (int16_t)((((uint16_t)f [10] >> 5)| ((uint16_t)f [11] << 3))                           & 0x07FFu);
    g_sbus_channels [8]  = (int16_t)(((uint16_t)f [12]       | ((uint16_t)f [13] << 8))                           & 0x07FFu);
    g_sbus_channels [9]  = (int16_t)((((uint16_t)f [13] >> 3)| ((uint16_t)f [14] << 5))                           & 0x07FFu);
    g_sbus_channels [10] = (int16_t)((((uint16_t)f [14] >> 6)| ((uint16_t)f [15] << 2) | ((uint16_t)f [16] << 10))& 0x07FFu);
    g_sbus_channels [11] = (int16_t)((((uint16_t)f [16] >> 1)| ((uint16_t)f [17] << 7))                           & 0x07FFu);
    g_sbus_channels [12] = (int16_t)((((uint16_t)f [17] >> 4)| ((uint16_t)f [18] << 4))                           & 0x07FFu);
    g_sbus_channels [13] = (int16_t)((((uint16_t)f [18] >> 7)| ((uint16_t)f [19] << 1) | ((uint16_t)f [20] << 9)) & 0x07FFu);
    g_sbus_channels [14] = (int16_t)((((uint16_t)f [20] >> 2)| ((uint16_t)f [21] << 6))                           & 0x07FFu);
    g_sbus_channels [15] = (int16_t)((((uint16_t)f [21] >> 5)| ((uint16_t)f [22] << 3))                           & 0x07FFu);
    g_sbus_channels [16] = (int16_t)( f [23] & 0x01u);
    g_sbus_channels [17] = (int16_t)((f [23] >> 1) & 0x01u);
}

/**
- 逐字节喂入主循环帧解析状态机
 */
static void SBUS_Feed_Byte (uint8_t byte)
{
    if (s_fill == 0u && byte != SBUS_START) { return; }

    s_frame [s_fill++] = byte;
    if (s_fill < SBUS_RECV_MAX) { return; }

    if (s_frame [0] != SBUS_START ||
        (s_frame [23] & 0xF0u) != 0u ||
        SBUS_Tail_OK (s_frame [SBUS_RECV_MAX - 1u]) == 0u)
    {
        g_sbus_stat.bad_frames++;
        SBUS_Record_Bad (SBUS_SIGNAL_LOST);
        SBUS_Resync_Frame ();
        return;
    }

    uint8_t raw_fs;
    if ((s_frame [23] & (1u << 3)) != 0u)      { raw_fs = SBUS_SIGNAL_FAILSAFE; }
    else if ((s_frame [23] & (1u << 2)) != 0u) { raw_fs = SBUS_SIGNAL_LOST; }
    else                                       { raw_fs = SBUS_SIGNAL_OK; }

    if (raw_fs == SBUS_SIGNAL_OK)
    {
        SBUS_Decode_Channels (s_frame);
        s_fs_bad_cnt               = 0u;
        g_sbus_stat.consec_bad_cnt = 0u;
        failsafe_status            = SBUS_SIGNAL_OK;
        g_sbus_stat.ok_frames++;
        g_sbus_stat.last_ok_tick   = HAL_GetTick ();
        s_sbus_seen                = 1u;
    }
    else
    {
        /* 丢帧/失控帧不覆盖上一帧好通道值，仅累计坏帧计数 */
        g_sbus_stat.lost_flag_frames++;
        SBUS_Record_Bad (raw_fs);
    }

    s_fill = 0u;
}

/**
- 初始化 SBUS 接收环缓与诊断状态
 */
void SBUS_Init (void)
{
    s_ring_w     = 0u;
    s_ring_r     = 0u;
    s_fill       = 0u;
    s_fs_bad_cnt = 0u;
    s_sbus_seen  = 0u;
    failsafe_status = SBUS_SIGNAL_FAILSAFE;

    memset (g_sbus_channels, 0, sizeof (g_sbus_channels));
    memset (&g_sbus_stat, 0, sizeof (g_sbus_stat));
    memset (s_frame, 0, sizeof (s_frame));
}

/**
- 中断/回调单字节入队（无锁 SPSC 环缓，避免主循环覆盖新帧）
 */
void SBUS_Receive (uint8_t data)
{
    uint16_t w    = s_ring_w;
    uint16_t next = (uint16_t)((w + 1u) & SBUS_RING_MASK);

    g_sbus_stat.rx_bytes++;
    if (next == s_ring_r)
    {
        g_sbus_stat.ring_overflow++;
        return;
    }

    s_rx_ring [w] = data;
    __DMB ();
    s_ring_w = next;
}

/**
- 中断/回调批量字节入队（配合 ReceiveToIdle 或 DMA）
 */
void SBUS_Receive_Buf (const uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len == 0u) { return; }

    for (uint16_t i = 0u; i < len; i++)
    {
        SBUS_Receive (buf [i]);
    }
}

/**
- 主循环周期调用：抽干环缓完成解帧，并执行超时失联保护
 */
void SBUS_Handle (void)
{
    while (s_ring_r != s_ring_w)
    {
        uint16_t r = s_ring_r;
        uint8_t  b = s_rx_ring [r];
        __DMB ();
        s_ring_r = (uint16_t)((r + 1u) & SBUS_RING_MASK);
        SBUS_Feed_Byte (b);
    }

    if (s_sbus_seen != 0u &&
        (uint32_t)(HAL_GetTick () - g_sbus_stat.last_ok_tick) > SBUS_TIMEOUT_MS)
    {
        failsafe_status = SBUS_SIGNAL_FAILSAFE;
    }
}

/**
- 启动 UART 空闲中断接收（接收完一帧或满缓冲自动回调，减少单字节中断开销）
 */
HAL_StatusTypeDef SBUS_Start_UART_IT (UART_HandleTypeDef *huart)
{
    if (huart == NULL) { return HAL_ERROR; }

    s_sbus_huart = huart;
    return HAL_UARTEx_ReceiveToIdle_IT (huart, s_uart_rx_buf, SBUS_UART_RX_BUF);
}

/**
- 在 HAL_UARTEx_RxEventCallback 中调用：写入新字节并立即重新挂起接收
 */
void SBUS_UART_RxEventCallback (UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart == NULL || huart != s_sbus_huart) { return; }

    if (size > 0u && size <= SBUS_UART_RX_BUF)
    {
        SBUS_Receive_Buf (s_uart_rx_buf, size);
    }
    (void)HAL_UARTEx_ReceiveToIdle_IT (huart, s_uart_rx_buf, SBUS_UART_RX_BUF);
}

/**
- 在 HAL_UART_ErrorCallback 中调用：清除 ORE/FE/NE/PE 错误标志并自动重启接收
 */
void SBUS_UART_ErrorCallback (UART_HandleTypeDef *huart)
{
    if (huart == NULL || huart != s_sbus_huart) { return; }

    g_sbus_stat.uart_errors++;
    __HAL_UART_CLEAR_OREFLAG (huart);
    __HAL_UART_CLEAR_FEFLAG (huart);
    __HAL_UART_CLEAR_NEFLAG (huart);
    __HAL_UART_CLEAR_PEFLAG (huart);
    (void)HAL_UARTEx_ReceiveToIdle_IT (huart, s_uart_rx_buf, SBUS_UART_RX_BUF);
}

