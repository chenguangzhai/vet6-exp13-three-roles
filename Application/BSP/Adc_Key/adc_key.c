/**
  * ADC 矩阵按键（PC2 / ADC1_IN12）
  *
  * 官方依据：节点工程 HARDWARE/ADC_KEY/adc_key.c 与任务书电压分档
  *   UP 0.40~0.70V / DOWN 0.80~1.10V / LEFT 1.15~1.35V / RIGHT 1.36~1.90V
  *
  * 消抖策略（官方 delay_ms(50) 再采一次，这里改成非阻塞）：
  *   20ms 采样一次 → 命中某档先记「候选键 + 时刻」→ 50ms 后复采，
  *   仍是同档才算一次按键；事件被 AdcKey_Get() 取走后清候选，
  *   所以按住不放只报一次，长按/连发由上层按需要实现。
  */
#include "adc_key.h"
#include "adc_sensor.h"
#include "board.h"
#include "uart_app.h"

#if ADC_KEY_ENABLE

#define ADC_KEY_TICK_MS     20U

static adc_key_t s_key;          /* 已确认、待取走的按键事件 */
static adc_key_t s_cand;         /* 候选键 */
static uint32_t  s_cand_ms;      /* 候选出现时刻 */
static bool      s_cand_arm;     /* 候选是否在等复采 */
static adc_key_t s_last_confirmed; /* 上一次确认过的键，用于"按住只报一次" */
static uint32_t  s_last_tick;

adc_key_t AdcKey_FromMv(uint16_t mv)
{
    if (mv >= ADC_KEY_UP_MIN && mv <= ADC_KEY_UP_MAX)
    {
        return ADC_KEY_UP;
    }
    if (mv >= ADC_KEY_DOWN_MIN && mv <= ADC_KEY_DOWN_MAX)
    {
        return ADC_KEY_DOWN;
    }
    if (mv >= ADC_KEY_LEFT_MIN && mv <= ADC_KEY_LEFT_MAX)
    {
        return ADC_KEY_LEFT;
    }
    if (mv >= ADC_KEY_RIGHT_MIN && mv <= ADC_KEY_RIGHT_MAX)
    {
        return ADC_KEY_RIGHT;
    }
    return ADC_KEY_NONE;
}

const char *AdcKey_Str(adc_key_t key)
{
    switch (key)
    {
    case ADC_KEY_UP:    return "UP";
    case ADC_KEY_DOWN:  return "DOWN";
    case ADC_KEY_LEFT:  return "LEFT";
    case ADC_KEY_RIGHT: return "RIGHT";
    default:            return "NONE";
    }
}

void AdcKey_Init(void)
{
    s_key = ADC_KEY_NONE;
    s_cand = ADC_KEY_NONE;
    s_cand_ms = 0;
    s_cand_arm = false;
    s_last_confirmed = ADC_KEY_NONE;
    s_last_tick = Board_Millis();
}

void AdcKey_Task(void)
{
    uint32_t now = Board_Millis();
    adc_key_t cur;

    if ((now - s_last_tick) < ADC_KEY_TICK_MS)
    {
        return;
    }
    s_last_tick = now;

    cur = AdcKey_FromMv(Adc_Sensor_Mv(ADC_IDX_KEY));

    if (!s_cand_arm)
    {
        if (cur != ADC_KEY_NONE && cur != s_last_confirmed)
        {
            /* 第一次看到这个键：记下来，等 50ms 复采 */
            s_cand = cur;
            s_cand_ms = now;
            s_cand_arm = true;
        }
        else if (cur == ADC_KEY_NONE)
        {
            s_last_confirmed = ADC_KEY_NONE;   /* 松开，允许下次再报 */
        }
        return;
    }

    /* 候选等待期：到点复采 */
    if ((now - s_cand_ms) < ADC_KEY_DEBOUNCE_MS)
    {
        return;
    }
    s_cand_arm = false;
    if (cur == s_cand && cur != ADC_KEY_NONE)
    {
        s_key = cur;
        s_last_confirmed = cur;
#if 0
        Uart_Printf(UART_Debug, "[KEY] %s\r\n", AdcKey_Str(cur));
#endif
    }
}

adc_key_t AdcKey_Get(void)
{
    adc_key_t k = s_key;
    s_key = ADC_KEY_NONE;
    return k;
}

adc_key_t AdcKey_Peek(void)
{
    return s_key;
}

#else  /* ADC_KEY_ENABLE == 0 */

adc_key_t AdcKey_FromMv(uint16_t mv) { (void)mv; return ADC_KEY_NONE; }
const char *AdcKey_Str(adc_key_t key) { (void)key; return "NONE"; }
void AdcKey_Init(void) { }
void AdcKey_Task(void) { }
adc_key_t AdcKey_Get(void) { return ADC_KEY_NONE; }
adc_key_t AdcKey_Peek(void) { return ADC_KEY_NONE; }

#endif /* ADC_KEY_ENABLE */