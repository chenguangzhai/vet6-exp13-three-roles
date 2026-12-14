/**
 * @file    pwm_light.c
 * @brief   PA0(TIM2_CH1) 0~10V 调光输出实现
 *
 * 与例程 05_实验5-PWM可调灯 的对应关系：
 *   例程 timer.c:76-107  TIM2_PWM_Init(999, 71)   -> 1kHz，PWM2
 *   例程 main.c:38-39    TIM_SetCompare1(1000)    -> 0% 亮度
 *   例程 adc_key.c:120-149  CCR = 1000 - 亮度*10
 * HAL 侧：tim.c 由 CubeMX 生成，默认是 PWM1（ARR=999）；本模块在 Init 里把
 *         CH1 重新配成 PWM2 并保持 10% 步进公式不变 —— 这样即使以后用 CubeMX
 *         重新生成 tim.c，调光极性也不会被悄悄改反。
 */
#include "pwm_light.h"

#include "main.h"
#include "tim.h"

/* CCR 满量程：取 ARR+1，写成 1000 使“亮度 0%”正好是 CCR=1000（>ARR，PWM2 恒低）。 */
#define PWM_LIGHT_CCR_FULL   1000U
#define PWM_LIGHT_STEP       10U    /* 1% 亮度 = 10 个计数 */
#define PWM_LIGHT_MAX        100U

static uint8_t s_percent;

void PwmLight_Init(void)
{
  TIM_OC_InitTypeDef oc;

  s_percent = 0U;

  /* 显式定成 PWM2：CCR=1000(>ARR) 恒低 = 0V = 关灯；CCR 越小占空比越高 = 越亮。
     若 tim.c 生成的是 PWM1，同样的 CCR 语义会整体反相（0% 变满亮）。 */
  oc.OCMode = TIM_OCMODE_PWM2;
  oc.Pulse = PWM_LIGHT_CCR_FULL;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  oc.OCIdleState = TIM_OCIDLESTATE_RESET;
  oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &oc, TIM_CHANNEL_1) != HAL_OK)
  {
    /* HAL_BUSY（定时器正被占用）时不能静默留在 PWM1，否则 0% 会变成满亮：
       直接写 CCMR1 的 OC1M 位兜底（这是唯一写极性语义的地方）。 */
    uint32_t ccmr = htim2.Instance->CCMR1;

    ccmr &= ~TIM_CCMR1_OC1M;
    ccmr |= ((uint32_t)TIM_OCMODE_PWM2 << TIM_CCMR1_OC1M_Pos);
    htim2.Instance->CCMR1 = ccmr;
  }

  /* HAL 的 PWM 配置会打开 OC1PE（影子寄存器），Start 后首周期仍用旧 CCR=0：
     关掉预装载让下面的 CCR 立即生效，避免上电/切换时约 1ms 的满亮毛刺。 */
  htim2.Instance->CCMR1 &= ~TIM_CCMR1_OC1PE;

  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, PWM_LIGHT_CCR_FULL);
  (void)HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
}

uint8_t PwmLight_Set(uint8_t percent)
{
  if (percent > PWM_LIGHT_MAX)
  {
    percent = PWM_LIGHT_MAX;
  }
  s_percent = percent;
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1,
                        (uint32_t)(PWM_LIGHT_CCR_FULL - ((uint16_t)percent * PWM_LIGHT_STEP)));
  return s_percent;
}

uint8_t PwmLight_Get(void)
{
  return s_percent;
}
