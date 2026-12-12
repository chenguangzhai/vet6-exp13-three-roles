/**
  * 蜂鸣器底层实现
  *
  * 引脚依据：智能节点原理图 B1 Buzzer + R68(2.2K) → PB9；官方同板例程
  * `相关例程/STM32控制PWM信号设备（调速风扇）/HARDWARE/BEEP/` 用同一个脚且低有效。
  * PB9 已由 CubeMX 在 .ioc 里配成 GPIO_Output（标签 BEEP），MX_GPIO_Init() 生成。
  *
  * 2026-12-11：改为走板级输出表（board.c 的 s_outport[BEEP]），不再直接操作 HAL。
  * 好处与 LED 完全一致：极性集中在表里一处，业务层只关心"响 / 不响，
  * 换板子只改 board.c 那一行，本文件一个字不用动。
  */
#include "buzzer.h"
#include "board.h"          /* Board_GPIO_WritePin / Toggle + Millis + Timer */

static uint8_t s_inited;

/**
  * 函    数：把蜂鸣器置为空闲电平（不响）
  * 参    数：无
  * 返 回 值：无
  * 注    意：引脚模式已由 MX_GPIO_Init() 配好，这里只写电平；
  *           slot 保留 s_inited 是为了防止 MX_GPIO_Init 未调用时误操作。
  */
void Buzzer_Init(void)
{
  Board_GPIO_WritePin(BEEP, false);   /* false = 不响（具体电平由表里的极性决定） */
  s_inited = 1U;
}

/**
  * 函    数：让蜂鸣器响
  * 参    数：无
  * 返 回 值：无
  * 注    意：未初始化时直接返回，不会操作未配置的引脚。
  */
void Buzzer_On(void)
{
  if (s_inited == 0U) { return; }
  Board_GPIO_WritePin(BEEP, true);
}

/**
  * 函    数：让蜂鸣器停
  * 参    数：无
  * 返 回 值：无
  * 注    意：未初始化时直接返回。
  */
void Buzzer_Off(void)
{
  if (s_inited == 0U) { return; }
  Board_GPIO_WritePin(BEEP, false);
}

/**
  * 函    数：翻转蜂鸣器电平
  * 参    数：无
  * 返 回 值：无
  * 注    意：底层测试用；业务上请用 Buzzer_On/Off，语义更清楚。
  */
void Buzzer_Toggle(void)
{
  if (s_inited == 0U) { return; }
  Board_GPIO_Toggle(BEEP);
}

/* 非阻塞蜂鸣状态：次数 + 当前阶段 + 阶段起点 */
static struct
{
  uint8_t  left;        /* 还剩几声 */
  uint8_t  phase;       /* 0=闲 1=响 2=停 */
  uint32_t t0;
  uint16_t on_ms;
  uint16_t off_ms;
} s_beep;

/**
  * 函    数：启动非阻塞蜂鸣 N 声
  * 参    数：on_ms 响的毫秒；off_ms 停的毫秒；times 响几次（0 视为 1）
  * 返 回 值：无
  * 注    意：只置状态、立即返回；真正的电平翻转在 Buzzer_Task() 里做。
  */
void Buzzer_Beep(uint16_t on_ms, uint16_t off_ms, uint8_t times)
{
  if (s_inited == 0U) { return; }

  s_beep.on_ms  = on_ms;
  s_beep.off_ms = off_ms;
  s_beep.left   = (times == 0U) ? 1U : times;
  s_beep.t0     = Board_Millis();
  s_beep.phase  = 1U;
  Buzzer_On();
}

/**
  * 函    数：推进非阻塞蜂鸣状态机（主循环每轮调一次）
  * 参    数：无
  * 返 回 值：无
  * 注    意：不阻塞、不占用定时器外设，只用 Board_Millis 判超时。
  *           新一轮 Buzzer_Beep 会覆盖上一轮未播完的状态（后调用优先）。
  */
void Buzzer_Task(void)
{
  uint32_t period;

  if ((s_inited == 0U) || (s_beep.phase == 0U)) { return; }

  period = (s_beep.phase == 1U) ? s_beep.on_ms : s_beep.off_ms;
  if (!Timer_Timeout(&s_beep.t0, period)) { return; }

  if (s_beep.phase == 1U)
  {
    /* 响够了 → 转停 */
    Buzzer_Off();
    s_beep.phase = 2U;
    s_beep.t0 = Board_Millis();
  }
  else
  {
    /* 停够了 → 一声结束，看还有没有剩余 */
    if (s_beep.left > 1U)
    {
      s_beep.left--;
      s_beep.phase = 1U;
      s_beep.t0 = Board_Millis();
      Buzzer_On();
    }
    else
    {
      s_beep.phase = 0U;   /* 全部播完 */
    }
  }
}
