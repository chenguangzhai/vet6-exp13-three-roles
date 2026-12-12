/**
 * @file    board_module.c
 * @brief   VET6 模块通道选择/复位实现
 */
#include "board_module.h"
#include "main.h"
#include "board.h"

/* 选择脚的有效电平：按原理图网络名先约定“高=后一个”，实测后再改。 */
static void sel_wifi_ble(uint8_t level)
{
    HAL_GPIO_WritePin(SEL_WIFI_BLE_GPIO_Port, SEL_WIFI_BLE_Pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void sel_zigbee_lora(uint8_t level)
{
    HAL_GPIO_WritePin(SEL_ZIGBEE_LORA_GPIO_Port, SEL_ZIGBEE_LORA_Pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void sel_4g_nb(uint8_t level)
{
    HAL_GPIO_WritePin(SEL_4G_NB_GPIO_Port, SEL_4G_NB_Pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Board_ModuleSelect(BoardModule_t module)
{
    switch (module)
    {
    case BOARD_MODULE_WIFI:
        sel_wifi_ble(1);   /* WIFI/BLE_EN = 1 -> WiFi */
        break;
    case BOARD_MODULE_BLE:
        sel_wifi_ble(0);   /* 0 -> 蓝牙 */
        break;

    case BOARD_MODULE_LORA:
        sel_zigbee_lora(0); /* 0 -> LoRa */
        break;
    case BOARD_MODULE_ZIGBEE:
        sel_zigbee_lora(1); /* 1 -> ZigBee */
        break;

    case BOARD_MODULE_4G:
        sel_4g_nb(0);       /* 0 -> 4G */
        break;
    case BOARD_MODULE_NB:
        sel_4g_nb(1);       /* 1 -> NB-IoT */
        break;

    default:
        break;
    }
}

static void pulse_reset(GPIO_TypeDef *port, uint16_t pin)
{
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
    Delay_Ms(10);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
    Delay_Ms(20);
}

void Board_ModuleReset(BoardModule_t module)
{
    switch (module)
    {
    case BOARD_MODULE_WIFI:
        pulse_reset(WIFI_RST_GPIO_Port, WIFI_RST_Pin);
        break;
    case BOARD_MODULE_BLE:
        pulse_reset(BLE_RST_GPIO_Port, BLE_RST_Pin);
        break;
    case BOARD_MODULE_LORA:
        pulse_reset(LORA_RST_GPIO_Port, LORA_RST_Pin);
        break;
    case BOARD_MODULE_ZIGBEE:
        pulse_reset(ZIGBEE_RST_GPIO_Port, ZIGBEE_RST_Pin);
        break;
    case BOARD_MODULE_4G:
        pulse_reset(RST_4G_GPIO_Port, RST_4G_Pin);
        break;
    case BOARD_MODULE_NB:
        pulse_reset(NB_RST_GPIO_Port, NB_RST_Pin);
        break;
    default:
        break;
    }
}

void Board_ModuleSafeDefault(void)
{
    /* 复位脚全高（不复位），三组选择回到 WiFi / LoRa / 4G。 */
    HAL_GPIO_WritePin(WIFI_RST_GPIO_Port,   WIFI_RST_Pin,   GPIO_PIN_SET);
    HAL_GPIO_WritePin(BLE_RST_GPIO_Port,    BLE_RST_Pin,    GPIO_PIN_SET);
    HAL_GPIO_WritePin(LORA_RST_GPIO_Port,   LORA_RST_Pin,   GPIO_PIN_SET);
    HAL_GPIO_WritePin(ZIGBEE_RST_GPIO_Port, ZIGBEE_RST_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(RST_4G_GPIO_Port,     RST_4G_Pin,     GPIO_PIN_SET);
    HAL_GPIO_WritePin(NB_RST_GPIO_Port,     NB_RST_Pin,     GPIO_PIN_SET);

    sel_wifi_ble(1);
    sel_zigbee_lora(0);
    sel_4g_nb(0);
}