#ifndef __UART_APP_H
#define __UART_APP_H

#include <stdint.h>
#include "stdio.h"

/* VET6 五路串口逻辑通道。
 * 物理映射：
 *   UART_Debug  USART1 PA9/PA10   115200  USB-TTL / CH340
 *   UART_4G     UART4  PC10/PC11  115200  ML307C / EC600M
 *   UART_RS485  UART5  PC12/PD2    9600   RS485（中断逐字节收，不占 DMA）
 *   UART_LORA   USART3 PD8/PD9    115200   LoRa(255mesh)/ZigBee，经 SGM3157 切换
 *   UART_WIFI   USART2 PA2/PA3    115200  WiFi/蓝牙模块
 */
typedef enum
{
	UART_Debug = 0,
	UART_4G = 1,
	UART_RS485 = 2,
	UART_LORA = 3,
	UART_WIFI = 4,
	UART_CH_NUM			/* 通道总数，必须放最后 */
} uart_ch_t;

/* 每个串口接收环形缓冲的字节数。
   必须是 2 的幂（内部用 & 取模，比 % 快）。 */
#define UART_RX_BUF_SIZE    1024
#define UART_TX_TIMEOUT     1000 //发送超时（毫秒）
#define UART_ECHO_DEBUG     0 //是否开启调试回显
#define UART_DEBUG          &huart1/* 调试日志输出到哪个通道。 */

/* 函数返回值 */
#define UART_OK             0
#define UART_ERR_PARAM      (-1)    /* 参数为空 */
#define UART_ERR_STATE      (-3)    /* HAL 状态异常，启动接收失败 */

int8_t   Uart_Init(void);
void     Uart_DeInit(uart_ch_t ch);

uint16_t Uart_Available(uart_ch_t ch);
uint8_t  Uart_FrameReady(uart_ch_t ch);
uint16_t Uart_Read(uart_ch_t ch, uint8_t *buf, uint16_t len);
void     Uart_FlushRx(uart_ch_t ch);
uint32_t Uart_GetOverflow(uart_ch_t ch);

void     Uart_Write(uart_ch_t ch, const uint8_t *buf, uint16_t len);
void     Uart_Printf(uart_ch_t ch, const char *format, ...);

/* 非阻塞回显：主循环每轮调一次，把 ch 收到的数据原样搬到日志口 UART_Debug。
   返回本次转发的字节数，0 = 没有新数据。比赛现场测串口用，测完删主循环调用。 */
uint16_t Uart_EchoPoll(uart_ch_t ch);

#endif