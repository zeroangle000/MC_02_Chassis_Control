/**
  ******************************************************************************
  * @file    adc.h
  * @brief   This file contains all the function prototypes for
  *          the adc.c file
  ******************************************************************************
  */
#ifndef __ADC_H__
#define __ADC_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ADC1 句柄和 MX_ADC1_Init() 都在 main.c 里（CubeMX 生成风格），
 * 这里只把句柄声明暴露给驱动层（lcd_key.c 用 hadc1）。 */
extern ADC_HandleTypeDef hadc1;
extern DMA_HandleTypeDef hdma_adc1;

#ifdef __cplusplus
}
#endif

#endif /* __ADC_H__ */
