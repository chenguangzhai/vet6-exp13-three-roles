/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define RC522_CS_Pin GPIO_PIN_2
#define RC522_CS_GPIO_Port GPIOE
#define RC522_SCK_Pin GPIO_PIN_3
#define RC522_SCK_GPIO_Port GPIOE
#define RC522_MOSI_Pin GPIO_PIN_4
#define RC522_MOSI_GPIO_Port GPIOE
#define RC522_MISO_Pin GPIO_PIN_5
#define RC522_MISO_GPIO_Port GPIOE
#define RC522_RST_Pin GPIO_PIN_6
#define RC522_RST_GPIO_Port GPIOE
#define KEY2_Pin GPIO_PIN_13
#define KEY2_GPIO_Port GPIOC
#define KEY1_Pin GPIO_PIN_3
#define KEY1_GPIO_Port GPIOC
#define ETH_CS_Pin GPIO_PIN_4
#define ETH_CS_GPIO_Port GPIOA
#define ETH_CLK_Pin GPIO_PIN_5
#define ETH_CLK_GPIO_Port GPIOA
#define ETH_MISO_Pin GPIO_PIN_6
#define ETH_MISO_GPIO_Port GPIOA
#define ETH_MOSI_Pin GPIO_PIN_7
#define ETH_MOSI_GPIO_Port GPIOA
#define ETH_INT_Pin GPIO_PIN_4
#define ETH_INT_GPIO_Port GPIOC
#define ETH_RST_Pin GPIO_PIN_5
#define ETH_RST_GPIO_Port GPIOC
#define SEL_WIFI_BLE_Pin GPIO_PIN_0
#define SEL_WIFI_BLE_GPIO_Port GPIOB
#define SEL_ZIGBEE_LORA_Pin GPIO_PIN_1
#define SEL_ZIGBEE_LORA_GPIO_Port GPIOB
#define SEL_4G_NB_Pin GPIO_PIN_2
#define SEL_4G_NB_GPIO_Port GPIOB
#define WIFI_RST_Pin GPIO_PIN_7
#define WIFI_RST_GPIO_Port GPIOE
#define BLE_RST_Pin GPIO_PIN_8
#define BLE_RST_GPIO_Port GPIOE
#define LORA_RST_Pin GPIO_PIN_9
#define LORA_RST_GPIO_Port GPIOE
#define ZIGBEE_RST_Pin GPIO_PIN_10
#define ZIGBEE_RST_GPIO_Port GPIOE
#define NB_RST_Pin GPIO_PIN_12
#define NB_RST_GPIO_Port GPIOE
#define LED1_Pin GPIO_PIN_13
#define LED1_GPIO_Port GPIOE
#define LED2_Pin GPIO_PIN_14
#define LED2_GPIO_Port GPIOE
#define LED3_Pin GPIO_PIN_15
#define LED3_GPIO_Port GPIOE
#define I2C2_SCL_Pin GPIO_PIN_10
#define I2C2_SCL_GPIO_Port GPIOB
#define I2C2_SDA_Pin GPIO_PIN_11
#define I2C2_SDA_GPIO_Port GPIOB
#define FLASH_CS_Pin GPIO_PIN_12
#define FLASH_CS_GPIO_Port GPIOB
#define FLASH_CLK_Pin GPIO_PIN_13
#define FLASH_CLK_GPIO_Port GPIOB
#define FLASH_MOSI_Pin GPIO_PIN_14
#define FLASH_MOSI_GPIO_Port GPIOB
#define FLASH_MISO_Pin GPIO_PIN_15
#define FLASH_MISO_GPIO_Port GPIOB
#define LCD_PEN_Pin GPIO_PIN_10
#define LCD_PEN_GPIO_Port GPIOD
#define LCD_CS2_Pin GPIO_PIN_11
#define LCD_CS2_GPIO_Port GPIOD
#define LCD_CS1_Pin GPIO_PIN_12
#define LCD_CS1_GPIO_Port GPIOD
#define LCD_MISO_Pin GPIO_PIN_13
#define LCD_MISO_GPIO_Port GPIOD
#define LCD_BLK_Pin GPIO_PIN_14
#define LCD_BLK_GPIO_Port GPIOD
#define LCD_DC_Pin GPIO_PIN_15
#define LCD_DC_GPIO_Port GPIOD
#define LCD_RES_Pin GPIO_PIN_6
#define LCD_RES_GPIO_Port GPIOC
#define LCD_MOSI_Pin GPIO_PIN_7
#define LCD_MOSI_GPIO_Port GPIOC
#define LCD_CLK_Pin GPIO_PIN_8
#define LCD_CLK_GPIO_Port GPIOC
#define BEEP_Pin GPIO_PIN_9
#define BEEP_GPIO_Port GPIOC
#define WD_FEED_Pin GPIO_PIN_8
#define WD_FEED_GPIO_Port GPIOA
#define CAN_RX_Pin GPIO_PIN_0
#define CAN_RX_GPIO_Port GPIOD
#define CAN_TX_Pin GPIO_PIN_1
#define CAN_TX_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */
/* CubeMX 对 4G_RST 标签不认，PE11 生成成裸 GPIO_PIN_11；这里补回名字。 */
#define RST_4G_Pin GPIO_PIN_11
#define RST_4G_GPIO_Port GPIOE
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
