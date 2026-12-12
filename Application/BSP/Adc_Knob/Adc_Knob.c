#include "Adc_Knob.h"

#include "adc.h"        /* CubeMX 生成的 hadc1 */
#include "board.h"      /* Board_Millis / Timer_Expired */

/* 采样周期。20ms = 每秒 50 次，人手转旋钮足够跟手，
   也不会让串口日志刷得太快（每次采样才 40us）。 */
#define ADC_KNOB_PERIOD_MS   20U

/* 单通道转换超时。55.5+12.5 = 68 周期 @12MHz ≈ 5.7us，
   给 5ms 是余量 1000 倍 —— 真超时说明外设没起来，不是慢。 */
#define ADC_KNOB_POLL_MS     5U

#define ADC_VREF_MV          3300U
#define ADC_FULL_SCALE       4095U

/* 逻辑通道 -> CubeMX 配置的 Rank 顺序：0=CH10(PC0)、1=CH11(PC1)、2=CH12(PC2)。
   与 adc.c 里 ConfigChannel 的先后一致，改这里要同步改那边。 */
static const uint32_t s_knob_ch[ADC_KNOB_NUM] = {
    ADC_CHANNEL_10,
    ADC_CHANNEL_11,
    ADC_CHANNEL_12
};

static uint16_t s_raw[ADC_KNOB_NUM];
static uint32_t s_filt[ADC_KNOB_NUM];
static uint8_t  s_primed;
static uint32_t s_last;

/**
  * 函    数：旋钮采样通道初始化
  * 参    数：无
  * 返 回 值：无
  * 注    意：必须在 MX_ADC1_Init() 之后调用，这里要做一次 ADC 校准。
  *           校准失败不拦，顶多读数偏一点，总比整个功能不跑起来好查。
  */
void Adc_Knob_Init(void)
{
    uint8_t i;

    for(i = 0U; i < ADC_KNOB_NUM; i++)
    {
        s_raw[i]  = 0U;
        s_filt[i] = 0U;
    }

    /* 第一次采样直接把原始值灌进滤波器，避免从 0 慢慢爬上来。
       否则上电后头几秒读数是「假的低电压」，容易误判成接错线。 */
    s_primed = 0U;
    s_last   = Board_Millis();

    /* 运行时关掉扫描模式：CubeMX 生成的 adc.c 开了 SCAN + 3 通道，
       但 F1 的 EOC 在扫描模式下只在整序列结束时置一次（见 stm32f1xx_hal_adc.c:1227），
       PollForConversion 逐个等会失效，导致两路都读到 Rank1(PA0) 的值。
       两个慢速旋钮用「逐通道单次转换」更可靠，这里把 ADC 重配回单通道模式。
       副作用：运行时配置与 CubeMX 生成值不同，重新 Generate Code 不影响本处（在 USER 模块里）。 */
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.NbrOfConversion = 1U;
    if(HAL_ADC_Init(&hadc1) != HAL_OK)
    {
        /* 重配失败就带着原配置继续，顶多读数不准，不让整个功能挂掉 */
    }

    /* F1 必须在启动转换前校准一次 */
    (void)HAL_ADCEx_Calibration_Start(&hadc1);
}

/**
  * 函    数：按周期采样一次，并做一阶低通滤波
  * 参    数：无
  * 返 回 值：1 本轮采到了新值，0 还没到采样时刻（或转换超时）
  * 注    意：非阻塞，20ms 一次，没到点立刻返回。
  *           超时时保留上一次的值，不让读数突变成 0。
  */
uint8_t Adc_Knob_Task(void)
{
    ADC_ChannelConfTypeDef ch_cfg;
    uint8_t  i;
    uint16_t raw;

    if(Timer_Expired(&s_last, ADC_KNOB_PERIOD_MS) == 0U)
    {
        return 0U;
    }

    /* 逐通道单次转换：每轮先 ConfigChannel 指定通道，再 Start/Poll/Get/Stop。
       单通道模式下 EOC 每次转换都置位，PollForConversion 能正确等到，
       不会像扫描模式那样两个通道都读到 Rank1(PA0)。 */
    ch_cfg.Rank = ADC_REGULAR_RANK_1;
    ch_cfg.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;

    for(i = 0U; i < ADC_KNOB_NUM; i++)
    {
        ch_cfg.Channel = s_knob_ch[i];
        if(HAL_ADC_ConfigChannel(&hadc1, &ch_cfg) != HAL_OK)
        {
            break;
        }

        HAL_ADC_Start(&hadc1);
        if(HAL_ADC_PollForConversion(&hadc1, ADC_KNOB_POLL_MS) != HAL_OK)
        {
            HAL_ADC_Stop(&hadc1);
            break;      /* 超时：保留上一次的值，不让读数跳成 0 */
        }

        raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
        HAL_ADC_Stop(&hadc1);

        s_raw[i] = raw;

        if(s_primed == 0U)
        {
            s_filt[i] = raw;
        }
        else
        {
            /* 一阶低通：新值权重 1/4。整数实现，不用浮点，
               也就不用为它链一套 double 运算库。 */
            s_filt[i] = (s_filt[i] * 3U + (uint32_t)raw) / 4U;
        }
    }

    s_primed = 1U;
    return 1U;
}

/**
  * 函    数：取滤波后的原始 ADC 码值
  * 参    数：idx 通道号，0 = PA0 旋钮1，1 = PC3 旋钮2
  * 返 回 值：0~4095；idx 越界返回 0
  */
uint16_t Adc_Knob_Raw(uint8_t idx)
{
    if(idx >= ADC_KNOB_NUM)
    {
        return 0U;
    }
    return (uint16_t)s_filt[idx];
}

/**
  * 函    数：把 ADC 码值换算成毫伏
  * 参    数：idx 通道号，0 = PA0 旋钮1，1 = PC3 旋钮2
  * 返 回 值：毫伏（0~3300）；idx 越界返回 0
  * 注    意：按 3.3V 满量程 4095 线性换算，没有逐点校准系数。
  *           整数运算，不引浮点库。
  */
uint16_t Adc_Knob_MilliVolt(uint8_t idx)
{
    if(idx >= ADC_KNOB_NUM)
    {
        return 0U;
    }
    return (uint16_t)((s_filt[idx] * (uint32_t)ADC_VREF_MV) / (uint32_t)ADC_FULL_SCALE);
}
