/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    adc.h
  * @brief   This file contains all the function prototypes for
  *          the adc.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __ADC_H__
#define __ADC_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern ADC_HandleTypeDef hadc1;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_ADC1_Init(void);

/* USER CODE BEGIN Prototypes */

/* ADC1 规则组三通道（与 MX_ADC1_Init 的 Rank 顺序一致）：
 *   [0] PC0 / ADC1_IN10  模拟光照传感器（0~10V 经 20k/10k 分压）
 *   [1] PC1 / ADC1_IN11  模拟烟雾传感器（4~20mA 经 160Ω）
 *   [2] PC2 / ADC1_IN12  板载 ADC 按键
 * DMA1_Channel1 循环搬运，Adc_Sensor_Init() 里校准后启动，之后缓冲自动刷新，
 * 业务层只读不启动转换（避免与 HAL_ADC_ConfigChannel 的运行时改动冲突）。
 */
#define ADC_DMA_CH_NUM      3U

extern volatile uint16_t g_adc_dma_buf[ADC_DMA_CH_NUM];

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __ADC_H__ */

