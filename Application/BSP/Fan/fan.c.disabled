/**
  * 风扇 PWM 底层实现（TIM8_CH1 / PC6）
  *
  * 引脚与时基现在全部来自 CubeMX 生成代码：
  *   - MX_TIM8_Init() 在 tim.c 里配好 TIM8（PSC71/ARR999/PWM1/CH1）
  *   - HAL_TIM_MspPostInit() 把 PC6 配成 GPIO_MODE_AF_PP
  * 本文件只负责「启动 PWM + 设占空比」，不再自己开时钟/配引脚/配时基，
  * 以免与生成代码重复配置同一个外设（符合"从 .ioc 加"的项目规矩）。
  */
#include "fan.h"
#include "stm32f1xx_hal.h"
#include "tim.h"            /* 生成代码提供的 htim8 */

static uint8_t s_duty;
static uint8_t s_started;

/**
  * 函    数：启动 TIM8_CH1 的 PWM 输出（占空比初始为 0，风扇停）
  * 参    数：无
  * 返 回 值：无
  * 注    意：必须在 MX_TIM8_Init() 之后调用。HAL_TIM_PWM_Start 内部会自动
  *           开高级定时器主输出 MOE，无需手动调 TIM_CtrlPWMOutputs。
  */
void Fan_Init(void)
{
  s_started = 0U;
  if (HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1) == HAL_OK)
  {
    s_started = 1U;
  }
  Fan_Off();                /* 上电默认停，避免上电瞬间猛转一下 */
}

/**
  * 函    数：设置风扇占空比
  * 参    数：duty 0~100（0 停、100 全速；>100 按 100 处理）
  * 返 回 值：无
  * 注    意：只改 CCR 寄存器，不停 PWM——避免停启瞬间的抖动；
  *          未启动成功时静默返回，不会操作无效句柄。
  */
void Fan_SetDuty(uint8_t duty)
{
  if (s_started == 0U) { return; }

  if (duty > 100U) { duty = 100U; }
  s_duty = duty;

  /* duty 0..100 线性映射到 CCR 0..ARR；整数运算，不引入浮点。
     ARR 从生成配置读（htim8.Init.Period），不写死 999，避免 .ioc 改了这里忘改。 */
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1,
                        (uint32_t)duty * ((uint32_t)htim8.Init.Period + 1U) / 100U);
}

/**
  * 函    数：读取当前风扇占空比
  * 参    数：无
  * 返 回 值：上次 Fan_SetDuty 设置的百分比 0~100
  * 注    意：返回的是软件记录值，不是回读硬件寄存器——避免误判 PWM 实际波形。
  */
uint8_t Fan_GetDuty(void)
{
  return s_duty;
}

/**
  * 函    数：风扇全速运转
  * 参    数：无
  * 返 回 值：无
  * 注    意：等价于 Fan_SetDuty(100)。
  */
void Fan_On(void)
{
  Fan_SetDuty(100U);
}

/**
  * 函    数：风扇停止
  * 参    数：无
  * 返 回 值：无
  * 注    意：等价于 Fan_SetDuty(0)；PWM 波形仍在输出、只是占空比为 0。
  */
void Fan_Off(void)
{
  Fan_SetDuty(0U);
}
