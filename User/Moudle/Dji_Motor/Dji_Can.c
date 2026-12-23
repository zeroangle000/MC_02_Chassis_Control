#include "main.h"
#include "Dji_Can.h"
#include "Dm_Can.h"
#include <stdint.h>
#include <string.h>
#include <stdlib.h>

/*定义了一份静态表，方便兼容大疆电机一拖四的协议*/

typedef struct 
{
    FDCAN_HandleTypeDef *Dji_Can_Wire;      //can总线
    uint16_t Tx_id;                         //发送帧头
    uint8_t Tx_buffer [8];                  //公共发送缓存
    uint8_t add_ok;                         //使用标志
}Dji_Tx_Table_t;

/*静态表的个数，由总线和发送帧头共同决定*/

static Dji_Tx_Table_t Dji_Tx_Table [Dji_MX_Can_Wire * Dji_MX_Tx_id_class] = {
    { &hfdcan1, 0x200u, {0}, 0u },
    { &hfdcan1, 0x1FFu, {0}, 0u },
    { &hfdcan2, 0x200u, {0}, 0u },
    { &hfdcan2, 0x1FFu, {0}, 0u },
};

/*存储实例指针数组，主要用于回调处理查找设备*/

Dji_Instense_t *Dji_Save [Dji_MX_Device] = {NULL};
static uint16_t Dji_Zero_Angle [Dji_MX_Device] = {0}; // [改] 记录上电初始机械角度
static volatile uint8_t Dji_Save_idx = 0;             // [改] 加volatile防止中断读取缓存旧值

static uint8_t Can1_Filter_idx = 0;
static uint8_t Can2_Filter_idx = 0;

/**
- 统一分配 CAN1 / CAN2 标准 ID 滤波器索引并下发配置（大疆与达妙共用，防止相互覆盖）
 */
HAL_StatusTypeDef Can_Config_Std_Filter (FDCAN_HandleTypeDef *hfdcan, uint16_t rx_id, uint16_t can_id)
{
    uint8_t *filter_idx = NULL;

    if (hfdcan == NULL || rx_id > 0x7FFu) { return HAL_ERROR; }

    /*给不同can线分配独立的filter*/
    if (hfdcan == &hfdcan1)      { filter_idx = &Can1_Filter_idx; }
    else if (hfdcan == &hfdcan2) { filter_idx = &Can2_Filter_idx; }
    else                         { return HAL_ERROR; }

    if (*filter_idx >= hfdcan -> Init.StdFiltersNbr) { return HAL_ERROR; }

    FDCAN_FilterTypeDef FilterConfig = {0};                                  // 初始化结构体
    FilterConfig.IdType       = FDCAN_STANDARD_ID;                           // 标准帧
    FilterConfig.FilterType   = FDCAN_FILTER_MASK;                           // 掩码模式
    FilterConfig.FilterConfig = (can_id & 0x01u) ? FDCAN_FILTER_TO_RXFIFO1 : FDCAN_FILTER_TO_RXFIFO0; // 奇数ID进FIFO1，偶数进FIFO0
    FilterConfig.FilterID1    = rx_id;                                       // 允许指定反馈帧通过
    FilterConfig.FilterID2    = 0x7FFu;                                      // 全掩码逐个ID校验
    FilterConfig.FilterIndex  = *filter_idx;

    HAL_StatusTypeDef Filter_Status = HAL_FDCAN_ConfigFilter (hfdcan, &FilterConfig);
    if (Filter_Status == HAL_OK)
    {
        (*filter_idx)++;
    }
    return Filter_Status;
}

/**
- filter初始化处理，传入实例配置（含已计算好的 Rx_id）进行过滤器初始化
 */
static HAL_StatusTypeDef Filter_Init (Dji_Init_conf_t* Init_conf)
{
    if (Init_conf == NULL) { return HAL_ERROR; }
    return Can_Config_Std_Filter (Init_conf -> Dji_Can_Wire, Init_conf -> Rx_id, Init_conf -> Can_id);
}

/**
- 对can整体进行初始化操作。
 */

void can_Init (void)
{
    /* [改] 增加 FDCAN_IT_BUS_OFF，便于总线异常时自动恢复 */
    const uint32_t rx_its = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_NEW_MESSAGE |
                            FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_RX_FIFO1_MESSAGE_LOST |
                            FDCAN_IT_BUS_OFF;

    HAL_FDCAN_ConfigGlobalFilter (&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                  FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
    HAL_FDCAN_Start (&hfdcan1);
    HAL_FDCAN_ActivateNotification (&hfdcan1, rx_its, 0u);
    HAL_FDCAN_ConfigGlobalFilter (&hfdcan2, FDCAN_REJECT, FDCAN_REJECT,
                                  FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
    HAL_FDCAN_Start (&hfdcan2);
    HAL_FDCAN_ActivateNotification (&hfdcan2, rx_its, 0u);
}

/**
- 注册大疆电机实例
 */

Dji_Instense_t *Dji_Can_Init (Dji_Init_conf_t* Init_conf)
{
    /*判断空，且开辟动态空间，作为注册的公共空间*/

    if (Init_conf == NULL || Dji_Save_idx >= Dji_MX_Device || Init_conf -> Dji_Can_Wire == NULL ||
        Init_conf -> Can_id == 0u || Init_conf -> Can_id > 8u) { return NULL; }

    uint16_t tx_id = (Init_conf -> Can_id <= 4u) ? 0x200u : 0x1FFu;
    uint16_t rx_id = (uint16_t)(0x200u + Init_conf -> Can_id);

    /*遍历静态表进行匹配，匹配成功的将数据传入*/
    Dji_Tx_Table_t *Tx_Table = NULL;
    for (uint8_t i = 0u; i < (Dji_MX_Can_Wire * Dji_MX_Tx_id_class); i++)
    {
        if (Dji_Tx_Table[i].Dji_Can_Wire == Init_conf -> Dji_Can_Wire &&
            Dji_Tx_Table[i].Tx_id == tx_id)
        {
            Tx_Table = &Dji_Tx_Table[i];
            break;
        }
    }
    if (Tx_Table == NULL) { return NULL; }

    /*防止同一条总线上重复注册相同的 Rx_id*/

    for (uint8_t i = 0u; i < Dji_Save_idx; i++)
    {
        if (Dji_Save[i] != NULL
             && Dji_Save[i] -> Dji_Init.Dji_Can_Wire == Init_conf -> Dji_Can_Wire &&
            Dji_Save[i] -> Dji_Init.Rx_id == rx_id)
        {
            return NULL;
        }
    }

    Dji_Instense_t *Dji_Instense = malloc (sizeof (Dji_Instense_t));
    if (Dji_Instense == NULL) { return NULL; }
    memset (Dji_Instense, 0, sizeof (Dji_Instense_t));

    Dji_Init_conf_t* Dji_Init_conf = &Dji_Instense -> Dji_Init;

    /*将初始化的数据拷贝入实例中*/

    Dji_Init_conf -> Can_id = Init_conf -> Can_id;
    Dji_Init_conf -> Dji_Can_Wire = Init_conf -> Dji_Can_Wire;
    Dji_Init_conf -> Dji_Class = Init_conf -> Dji_Class;
    Dji_Init_conf -> Rx_id = rx_id;
    Dji_Init_conf -> Tx_id = tx_id;

    Dji_Instense -> Dji_Rx_Data.dji_first_angle_flag = 1u;

    /*判断filter初始化是否成功（传入已填入 Rx_id 的实例配置）*/

    if (Filter_Init (Dji_Init_conf) != HAL_OK)
    {
        free (Dji_Instense);
        return NULL;
    }

    /*将实例中的缓冲区，绑定静态表的缓冲区，并置已使用这一行的标志位*/

    uint8_t Dji_id_to_addr = (uint8_t)(((Init_conf -> Can_id - 1u) % 4u) * 2u);
    Dji_Instense -> Tx_buffer = &Tx_Table -> Tx_buffer[Dji_id_to_addr];
    Tx_Table -> add_ok = 1u;

    /* [改] 先发布指针并加内存屏障，再递增计数，避免中断读到未初始化完的槽位 */

    Dji_Instense -> id = Dji_Instense;              //将id绑定实例地址
    Dji_Save [Dji_Save_idx] = Dji_Instense;         //将实例存入数组
    __DMB ();
    Dji_Save_idx ++;

    return Dji_Instense;
}

/**
- 将单个电机的电流直接写入静态表对应的 2 字节槽位
 */

void Dji_Set_Current (Dji_Instense_t* Dji_Instense, int16_t Current)
{
    if (Dji_Instense == NULL || Dji_Instense -> Tx_buffer == NULL) { return; }

    /*按电机型号限幅：M2006/C610 为 ±10000，M3508/C620 为 ±16384*/

    int16_t Current_Mx = (Dji_Instense -> Dji_Init.Dji_Class == Dji_2006) ? 10000 : 16384;
    if (Current > Current_Mx) { Current = Current_Mx; }
    else if (Current < -Current_Mx) { Current = -Current_Mx; }

    /* [改] 关中断保护 2 字节原子写入，避免发送时读到高低字节撕裂 */

    uint32_t primask = __get_PRIMASK ();
    __disable_irq ();
    Dji_Instense -> Tx_buffer[0] = (uint8_t)((uint16_t)Current >> 8);
    Dji_Instense -> Tx_buffer[1] = (uint8_t)((uint16_t)Current & 0xFFu);
    __set_PRIMASK (primask);
}

/**
- 发送数据，返回1表示成功，0表示失败
 */

uint8_t Dji_Can_Tx_Data (void)
{
    FDCAN_TxHeaderTypeDef tx_header = {0};
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;                //不使用fdcan，关闭brs
    tx_header.DataLength = FDCAN_DLC_BYTES_8;               //经典can每帧8字节
    tx_header.FDFormat = FDCAN_CLASSIC_CAN;                 //经典can
    tx_header.IdType = FDCAN_STANDARD_ID;                   //标准帧
    tx_header.TxFrameType = FDCAN_DATA_FRAME;               //数据帧

    uint8_t all_ok = 1u;

    for (uint8_t i = 0u; i < (Dji_MX_Can_Wire * Dji_MX_Tx_id_class); i++)
    {
        if (!Dji_Tx_Table[i].add_ok) { continue; }

        /* [改] 原子拷贝 8 字节快照后再发送，配合 Dji_Set_Current 消除并发竞态 */
        uint8_t tx_buf [8];
        uint32_t primask = __get_PRIMASK ();
        __disable_irq ();
        memcpy (tx_buf, Dji_Tx_Table[i].Tx_buffer, 8u);
        __set_PRIMASK (primask);

        tx_header.Identifier = Dji_Tx_Table[i].Tx_id;
        if (HAL_FDCAN_AddMessageToTxFifoQ (Dji_Tx_Table[i].Dji_Can_Wire, &tx_header, tx_buf) != HAL_OK)
        {
            all_ok = 0u;
        }
    }

    return all_ok;
}

/**
- 分发单帧大疆反馈数据；匹配并解析成功返回 1，未匹配返回 0，这个之后需要改名为大疆的回调函数
 */
uint8_t Dji_Rx_Dispatch (FDCAN_HandleTypeDef *hfdcan,
                         const FDCAN_RxHeaderTypeDef *RxHeader,
                         const uint8_t rx_buffer [8])
{
    if (hfdcan == NULL || RxHeader == NULL || rx_buffer == NULL) { return 0u; }
    if (RxHeader -> IdType != FDCAN_STANDARD_ID ||
        RxHeader -> DataLength != FDCAN_DLC_BYTES_8)
    {
        return 0u;
    }

    for (uint8_t i = 0u; i < Dji_Save_idx; i++)
    {
        if (Dji_Save [i] == NULL) { continue; }

        /*can总线与rx_id同时匹配*/
        if (Dji_Save [i] -> Dji_Init.Dji_Can_Wire == hfdcan &&
            Dji_Save [i] -> Dji_Init.Rx_id == RxHeader -> Identifier)
        {
            uint8_t *Dji_Rx_buff = Dji_Save [i] -> Rx_buffer;
            memcpy (Dji_Rx_buff, rx_buffer, 8u);                  // 搬运进入实例rx_buffer

            /*数据帧拼帧处理，按照顺序分别是角度，速度，电流，温度，其中注意角度是13位的*/
            Dji_Rx_Data_t *Rx_Data = &Dji_Save [i] -> Dji_Rx_Data;
            uint16_t angle = (uint16_t)((((uint16_t)Dji_Rx_buff [0] << 8) | Dji_Rx_buff [1]) & 0x1FFFu);
            Rx_Data -> dji_angle   = angle;
            Rx_Data -> dji_speed   = (int16_t)(((uint16_t)Dji_Rx_buff [2] << 8) | Dji_Rx_buff [3]);
            Rx_Data -> dji_current = (int16_t)(((uint16_t)Dji_Rx_buff [4] << 8) | Dji_Rx_buff [5]);
            Rx_Data -> dji_temp    = Dji_Rx_buff [6];

            /*标定初始位置为0点*/
            if (Rx_Data -> dji_first_angle_flag != 0u)
            {
                Rx_Data -> dji_lastangle        = angle;
                Dji_Zero_Angle [i]              = angle;          // [改] 记录初始零点偏移
                Rx_Data -> dji_first_angle_flag = 0u;
            }

            int16_t diff = (int16_t)(angle - Rx_Data -> dji_lastangle);
            if (diff > 4095)       { Rx_Data -> round_cnt--; }
            else if (diff < -4095) { Rx_Data -> round_cnt++; }

            /* [改] 减去初始零点偏移，上电时 tar_angle 为 0 */
            Rx_Data -> tar_angle     = (int32_t)Rx_Data -> round_cnt * 8192 + (int32_t)angle - (int32_t)Dji_Zero_Angle [i];
            Rx_Data -> dji_lastangle = angle;
            return 1u;
        }
    }

    return 0u;
}

/**
- 统一排空指定 Rx FIFO，并按顺序分发给大疆 / 达妙驱动，这些需要放到app层进行统一回调处理
 */
static void Can_Drain_Rx_Fifo (FDCAN_HandleTypeDef *hfdcan, uint32_t Rxfifox)
{
    if (hfdcan == NULL) { return; }
    FDCAN_RxHeaderTypeDef RxHeader = {0};
    uint8_t rx_buffer [64] = {0};
    uint8_t max_cnt = 64u;                                        // [改] 单次中断读取上限

    while (HAL_FDCAN_GetRxFifoFillLevel (hfdcan, Rxfifox) != 0u && max_cnt-- > 0u)
    {
        if (HAL_FDCAN_GetRxMessage (hfdcan, Rxfifox, &RxHeader, rx_buffer) != HAL_OK)
        {
            break;                                                // [改] 读取失败必须退出，防死循环
        }
        if (Dji_Rx_Dispatch (hfdcan, &RxHeader, rx_buffer) == 0u)
        {
            /* 不是大疆帧就交给达妙解析（原名 Dm_Rx_Dispatch，实际函数叫 Dm_Rx_Callback） */
            (void)Dm_Rx_Callback (hfdcan, &RxHeader, rx_buffer);
        }
    }
}

/**
- 兼容保留：仅分发给大疆电调的 FIFO 排空回调
 */
void Dji_RxCallback (FDCAN_HandleTypeDef *hfdcan, uint32_t Rxfifox)
{
    if (hfdcan == NULL) { return; }
    FDCAN_RxHeaderTypeDef RxHeader = {0};
    uint8_t rx_buffer [64] = {0};
    uint8_t max_cnt = 64u;                                        // [改] 单次读取上限

    while (HAL_FDCAN_GetRxFifoFillLevel (hfdcan, Rxfifox) != 0u && max_cnt-- > 0u)
    {
        if (HAL_FDCAN_GetRxMessage (hfdcan, Rxfifox, &RxHeader, rx_buffer) != HAL_OK)
        {
            break;                                                // [改] 读取失败退出，防死循环
        }
        (void)Dji_Rx_Dispatch (hfdcan, &RxHeader, rx_buffer);
    }
}

/*开启fifo0，fifo1回调（同时处理新消息与溢出丢帧，统一分发 DJI 与 DM）*/

void HAL_FDCAN_RxFifo0Callback (FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & (FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST)) != 0u)
    {
        Can_Drain_Rx_Fifo (hfdcan, FDCAN_RX_FIFO0);
    }
}

void HAL_FDCAN_RxFifo1Callback (FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
    if ((RxFifo1ITs & (FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_MESSAGE_LOST)) != 0u)
    {
        Can_Drain_Rx_Fifo (hfdcan, FDCAN_RX_FIFO1);
    }
}

/* [改] Bus-Off 自动恢复回调（如其他文件已定义同名回调，请合并） */
void HAL_FDCAN_ErrorStatusCallback (FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0u)
    {
        FDCAN_ProtocolStatusTypeDef protocol_status = {0};
        if (HAL_FDCAN_GetProtocolStatus (hfdcan, &protocol_status) == HAL_OK &&
            protocol_status.BusOff != 0u)
        {
            CLEAR_BIT (hfdcan -> Instance -> CCCR, FDCAN_CCCR_INIT);
        }
    }
}
