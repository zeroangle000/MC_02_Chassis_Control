/**
  ******************************************************************************
  * @file    spi.h
  * @brief   This file contains all the function prototypes for
  *          the spi.c file
  ******************************************************************************
  */
#ifndef __SPI_H__
#define __SPI_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* SPI1 句柄定义和 MX_SPI1_Init() 都在 main.c 里（CubeMX 生成风格），
 * 这里只把头文件需要的句柄声明暴露给驱动层（lcd.c 用 hspi1）。 */
extern SPI_HandleTypeDef hspi1;

#ifdef __cplusplus
}
#endif

#endif /* __SPI_H__ */
