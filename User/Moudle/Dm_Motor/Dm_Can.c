#include "main.h"
#include "Dm_Can.h"
#include "Dji_Can.h"
#include <stdlib.h>
#include <string.h>
#include "math_util.h"

static Dm_Instense_t *Dm_Save[Dm_MX_Device] = {NULL};                     //达妙电机电机实例存储
__volatile static uint8_t Dm_Save_idx = 0u;

static HAL_StatusTypeDef Dm_Filter_Init(Dm_Init_conf_t *Init_conf)
{
    if (Init_conf == NULL || Init_conf->Dm_Can_Wire == NULL ||
        Init_conf->MST_id == 0u || Init_conf->MST_id > 0x7FFu)
    {
        return HAL_ERROR;
    }

    return Can_Config_Std_Filter(Init_conf->Dm_Can_Wire, Init_conf->MST_id, Init_conf->Can_id);
}

Dm_Instense_t *Dm_Can_Init(Dm_Init_conf_t *Init_conf)
{
    if (Init_conf == NULL || Dm_Save_idx >= Dm_MX_Device ||
        Init_conf->Dm_Can_Wire == NULL ||
        Init_conf->Can_id == 0u || Init_conf->Can_id > 0xFFu ||
        Init_conf->MST_id == 0u || Init_conf->MST_id > 0x7FFu)
    {
        return NULL;
    }

    if (Init_conf->Dm_Mode_Class != Dm_Mit_Mode &&
        Init_conf->Dm_Mode_Class != Dm_Position_Mode &&
        Init_conf->Dm_Mode_Class != Dm_Speed_Mode &&
        Init_conf->Dm_Mode_Class != Dm_Force_Position_Mode)
    {
        return NULL;
    }

    uint16_t tx_id = (uint16_t)((uint16_t)Init_conf->Dm_Mode_Class + Init_conf->Can_id);
    if (tx_id > 0x7FFu) { return NULL; }

    /* 查重：同一总线不允许重复的 MST_id 或 Tx_id */
    for (uint8_t i = 0u; i < Dm_Save_idx; i++)
    {
        if (Dm_Save[i] != NULL &&
            Dm_Save[i]->Dm_Init.Dm_Can_Wire == Init_conf->Dm_Can_Wire &&
            (Dm_Save[i]->Dm_Init.MST_id == Init_conf->MST_id ||
             Dm_Save[i]->Dm_Init.Tx_id == tx_id))
        {
            return NULL;
        }
    }

    Dm_Instense_t *Dm_Instense = malloc(sizeof(Dm_Instense_t));
    if (Dm_Instense == NULL) { return NULL; }
    memset(Dm_Instense, 0, sizeof(Dm_Instense_t));

    /* 拷贝完整配置字段到实例 */
    Dm_Init_conf_t *Dm_Instense_Init = &Dm_Instense->Dm_Init;
    Dm_Instense_Init->Dm_Can_Wire    = Init_conf->Dm_Can_Wire;
    Dm_Instense_Init->Dm_Class       = Init_conf->Dm_Class;
    Dm_Instense_Init->Dm_Mode_Class  = Init_conf->Dm_Mode_Class;
    Dm_Instense_Init->Dm_Class_Limit = Init_conf->Dm_Class_Limit;
    Dm_Instense_Init->Can_id         = Init_conf->Can_id;
    Dm_Instense_Init->MST_id         = Init_conf->MST_id;
    Dm_Instense_Init->Tx_id          = tx_id;

    /* 存入实例自身的 tx_header（不能取局部变量的指针） */
    FDCAN_TxHeaderTypeDef tx_header = {0};
    tx_header.Identifier    = tx_id;
    tx_header.IdType        = FDCAN_STANDARD_ID;
    tx_header.TxFrameType   = FDCAN_DATA_FRAME;
    tx_header.DataLength    = FDCAN_DLC_BYTES_8;
    tx_header.FDFormat      = FDCAN_CLASSIC_CAN;
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;
    tx_header.MessageMarker = 0u;
    Dm_Instense->Dm_Tx_Header = tx_header;

    if (Dm_Filter_Init(Dm_Instense_Init) != HAL_OK)
    {
        free(Dm_Instense);
        return NULL;
    }

    Dm_Instense->id = Dm_Instense;
    Dm_Save[Dm_Save_idx++] = Dm_Instense;

    return Dm_Instense;
}

/**
 * 需要发送的特殊帧，比如使能帧，失能帧
 */

uint8_t Dm_Send_Class_Byte (Dm_Instense_t *Dm_Instense, Dm_Class_Byte_t Dm_Class_Byte)
{
    if (Dm_Instense == NULL || Dm_Instense->Dm_Init.Dm_Can_Wire == NULL)
    {
        return Tx_Error;
    }

    uint8_t Tx_Buff[8];

    memset(Tx_Buff, 0xFFu, 8u);

    Tx_Buff [7] = Dm_Class_Byte;

    FDCAN_TxHeaderTypeDef tx_header = Dm_Instense->Dm_Tx_Header;
    tx_header.Identifier = Dm_Instense->Dm_Init.Can_id;

    if (HAL_FDCAN_AddMessageToTxFifoQ(Dm_Instense->Dm_Init.Dm_Can_Wire,
                                      &tx_header, Tx_Buff) == HAL_OK)
    {
        return Tx_OK;
    }
    return Tx_Error;
}

uint8_t Dm_Can_Mit_Tx_Data(Dm_Instense_t *Dm_Instense, Dm_Tx_Mit_t *Dm_Tx_Mit_Data)
{
    uint8_t Tx_Buff[8] = {0};

    if (Dm_Instense == NULL || Dm_Tx_Mit_Data == NULL ||
        Dm_Instense->Dm_Init.Dm_Can_Wire == NULL)
    {
        return Tx_Error;
    }

    if (Dm_Instense->Dm_Init.Dm_Mode_Class != Dm_Mit_Mode)
    {
        return Tx_Error;
    }

    const Dm_Class_Limit_t *Dm_Limit = &Dm_Instense->Dm_Init.Dm_Class_Limit;

    uint16_t p_int  = Math_Float_to_Uint(Dm_Tx_Mit_Data->p_des,   Dm_Limit->P_MIN, Dm_Limit->P_MAX,  16u);
    uint16_t v_int  = Math_Float_to_Uint(Dm_Tx_Mit_Data->v_des,   Dm_Limit->V_MIN, Dm_Limit->V_MAX,  12u);
    uint16_t kp_int = Math_Float_to_Uint(Dm_Tx_Mit_Data->mit_kp,  0.0f,            Dm_Limit->Kp_MAX, 12u);
    uint16_t kd_int = Math_Float_to_Uint(Dm_Tx_Mit_Data->mit_kd,  0.0f,            Dm_Limit->Kd_MAX, 12u);
    uint16_t t_int  = Math_Float_to_Uint(Dm_Tx_Mit_Data->mit_tff, Dm_Limit->T_MIN, Dm_Limit->T_MAX,  12u);

    Tx_Buff[0] = (uint8_t)(p_int >> 8);
    Tx_Buff[1] = (uint8_t)(p_int & 0xFFu);
    Tx_Buff[2] = (uint8_t)(v_int >> 4);
    Tx_Buff[3] = (uint8_t)(((v_int & 0x0Fu) << 4) | (kp_int >> 8));
    Tx_Buff[4] = (uint8_t)(kp_int & 0xFFu);
    Tx_Buff[5] = (uint8_t)(kd_int >> 4);
    Tx_Buff[6] = (uint8_t)(((kd_int & 0x0Fu) << 4) | (t_int >> 8));
    Tx_Buff[7] = (uint8_t)(t_int & 0xFFu);

    /* 留一份最新发送帧到实例缓冲区，方便调试时在 Watch 窗口查看 */
    memcpy(Dm_Instense->Tx_buffer, Tx_Buff, 8u);

    if (HAL_FDCAN_AddMessageToTxFifoQ(Dm_Instense->Dm_Init.Dm_Can_Wire,
                                      &Dm_Instense->Dm_Tx_Header,
                                      Tx_Buff) == HAL_OK)
    {
        return Tx_OK;
    }

    return Tx_Error;
}

/**
- 分发单帧达妙反馈数据；匹配并解析成功返回 1，未匹配返回 0
 */
uint8_t Dm_Rx_Callback(FDCAN_HandleTypeDef *hfdcan,
                       const FDCAN_RxHeaderTypeDef *RxHeader,
                       const uint8_t rx_buffer[8])
{
    if (hfdcan == NULL || RxHeader == NULL || rx_buffer == NULL) { return 0u; }
    if (RxHeader->IdType != FDCAN_STANDARD_ID ||
        RxHeader->DataLength != FDCAN_DLC_BYTES_8)
    {
        return 0u;
    }

    for (uint8_t i = 0u; i < Dm_Save_idx; i++)
    {
        if (Dm_Save[i] == NULL) { continue; }

        if (Dm_Save[i]->Dm_Init.Dm_Can_Wire == hfdcan &&
            Dm_Save[i]->Dm_Init.MST_id == RxHeader->Identifier)
        {
            memcpy(Dm_Save[i]->Rx_buffer, rx_buffer, 8u);

            /* 解包并转换为浮点物理量：状态、ID、位置、速度、力矩、MOS温度、线圈温度 */
            Dm_Rx_Data_t *Rx_Data = &Dm_Save[i]->Dm_Rx_Data;
            const Dm_Class_Limit_t *Dm_Limit = &Dm_Save[i]->Dm_Init.Dm_Class_Limit;

            uint16_t pos_int = (uint16_t)(((uint16_t)rx_buffer[1] << 8) | rx_buffer[2]);
            uint16_t vel_int = (uint16_t)(((uint16_t)rx_buffer[3] << 4) | (rx_buffer[4] >> 4));
            uint16_t tff_int = (uint16_t)((((uint16_t)rx_buffer[4] & 0x0Fu) << 8) | rx_buffer[5]);

            Rx_Data->dm_status  = (uint8_t)((rx_buffer[0] >> 4) & 0x0Fu);
            Rx_Data->dm_id      = (uint8_t)(rx_buffer[0] & 0x0Fu);
            Rx_Data->dm_pos     = Math_Uint_to_Float(pos_int, Dm_Limit->P_MAX, Dm_Limit->P_MIN, 16u);
            Rx_Data->dm_vel     = Math_Uint_to_Float(vel_int, Dm_Limit->V_MAX, Dm_Limit->V_MIN, 12u);
            Rx_Data->dm_tff     = Math_Uint_to_Float(tff_int, Dm_Limit->T_MAX, Dm_Limit->T_MIN, 12u);
            Rx_Data->dm_t_mos   = rx_buffer[6];
            Rx_Data->dm_t_roter = rx_buffer[7];
            return 1u;
        }
    }

    return 0u;
}
