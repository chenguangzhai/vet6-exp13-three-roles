/**
  * 板级基础服务：节拍、延时、非阻塞定时、指示灯
  *
  * 为什么要有这一层：
  *   上层（Middle / App）只要一碰 HAL_GetTick、HAL_Delay、HAL_GPIO_WritePin，
  *   就得 include 整个 HAL，分层立刻被打穿，换底板时还要跟着改。
  *   这里把「毫秒从哪来」「延时多久」「哪颗灯代表什么」收成几个函数，
  *   上层只认函数名，不认引脚号和寄存器。
  *
  * 本文件依赖 <stdint.h> 与 STM32 HAL 头：Board_GPIO_ReadPin 返回 GPIO_PinState，
  * 该类型定义在 stm32f1xx_hal.h，必须在声明前引入，否则编译器按隐式 int 解析，
  * 与 board.c 中的定义冲突（unknown type name + conflicting types）。
  * 副作用：包含本头即带入 HAL 类型与宏，编译开销略增，上层可见 HAL 名字空间。
  */
#ifndef __BOARD_H
#define __BOARD_H

#include <stdint.h>
#include "stdbool.h"         /* bool */
#include "stm32f1xx_hal.h"   /* GPIO_PinState 的来源，须先于函数声明出现 */

typedef enum
{
  LED1 = 0,
  LED2 = 1,
  LED3 = 2,
  BEEP = 3,
  WD_FEED = 4,           /* VET6 PA8：TPL5010 的 DONE 喂狗脉冲，高有效 */
  Board_OUTPUT_CH_NUM    /* 输出通道总数，必须放最后 */
} Board_OUTPUT_ch_t;

typedef enum
{
  KEY1 = 0,              /* VET6 PC3 */
  KEY2 = 1,              /* VET6 PC13（板载 LED 脚，作按键输入） */
  Board_INPUT_CH_NUM     /* 输入通道总数，必须放最后；当前 2 个键 */
} Board_INPUT_ch_t;

void Board_GPIO_WritePin(Board_OUTPUT_ch_t ch, bool on);
void Board_GPIO_Toggle(Board_OUTPUT_ch_t ch);
GPIO_PinState Board_GPIO_ReadPin(Board_INPUT_ch_t ch);
/* 一、节拍：判超时、算间隔统一用这个，差值法，不怕回绕 */
uint32_t Board_Millis(void);
/* 二、延时：基于 DWT 周期计数器，中断里也能用（但别在中断里长延时） */
void Delay_Ms(uint32_t ms);
void Delay_Us(uint32_t us);

/* 四、非阻塞定时：主循环每圈调一次，到点才返回 1，不睡、不占 CPU
 *
 *      static uint32_t t;                            // 状态必须由调用方保存
 *      if (Timer_Expired(&t, 500U)) {                // 每 500ms 执行一次
 *          Board_GPIO_Toggle(LED1);
 *      }
 *
 *   注意：Delay_* 是硬件时序用的忙等，业务上的「等一会儿」一律用这两个函数。
 */
void    Timer_Reset(uint32_t *last);
uint8_t Timer_Expired(uint32_t *last, uint32_t period);
uint8_t Timer_Timeout(uint32_t *last, uint32_t timeout);

/* 五、看门狗：主循环末尾每圈喂一次
 *
 *    新板是 TPL5010 外部看门狗，PA8 发一个约 10us 的高脉冲到 DONE 即喂狗；
 *    周期若为 1s，主循环任何 >1s 的阻塞都会导致复位。
 *    若将来 CubeMX 生成 iwdg.c，则同时刷新 IWDG（当前未生成，走 TPL5010 分支）。
 *
 *    注意：喂狗放在主循环**末尾**，这样它同时证明「这一圈所有任务都跑完了」，
 *          而不是「开头跑了一下就卡死」。
 */
void Board_Watchdog_Feed(void);

/* 六、定点格式化：nano 库没有浮点 printf（`--specs=nano.specs` 且未加
 *     `-u _printf_float`），任何 `%f/%.1f` 都会打印出空串/乱码。上层要打印
 *     或组包浮点量时一律先转成字符串，再按 %s 用：
 *
 *         char buf[12];
 *         Board_FmtFixed1(buf, (uint16_t)sizeof(buf), 25.34f);   // "25.3"
 *         printf("temp=%s\r\n", buf);
 *
 *     实现上按 1 位小数四舍五入成整数再拆位，不依赖 libm，约 200 字节。
 */
void Board_FmtFixed1(char *dst, uint16_t cap, float v);

#endif
