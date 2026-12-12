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

/* ========== PC2（ADC1_IN12）上的 ADC 矩阵按键：电压分档参数 ==========
   参考例程（新平台 VET6 竞赛板）：
     参考/竞赛硬件资料/竞赛资料/STM32/智能物联实训硬件平台-实验例程/
     05_实验5-PWM可调灯与ADC按键控制/实验5-PWM可调灯与ADC按键控制实验/
     HARDWARE/ADC_KEY/adc_key.c
   例程把 PC2=ADC1_IN12 的电压按区间分成 4 档（键1 adc_key.c:70/75、
   键2 :81/86、键3 :92/97、键4 :103/108），本模块沿用同一组区间：
     键1：0.40 V < v < 0.70 V
     键2：0.80 V < v < 1.10 V
     键3：1.15 V < v < 1.35 V
     键4：1.36 V < v < 1.90 V
   例程用 float 伏特比较（adc_key.c:67 的 `adc_val * 3.3f / 4095.0f`），
   本模块全程整型、不引浮点库，所以把伏值乘 1000 写成毫伏整数，判定结果一一对应。
   注意：不要用 STM32基础实验例程/12-KEY-ADC实验 里 558/807/1042… 那组原始值，
   那是正点原子板电阻网络的值，与本板不是一回事。 */
#define ADC_KEY_V1_MIN_MV    400U     /* 0.40 V */
#define ADC_KEY_V1_MAX_MV    700U     /* 0.70 V */
#define ADC_KEY_V2_MIN_MV    800U     /* 0.80 V */
#define ADC_KEY_V2_MAX_MV    1100U    /* 1.10 V */
#define ADC_KEY_V3_MIN_MV    1150U    /* 1.15 V */
#define ADC_KEY_V3_MAX_MV    1350U    /* 1.35 V */
#define ADC_KEY_V4_MIN_MV    1360U    /* 1.36 V */
#define ADC_KEY_V4_MAX_MV    1900U    /* 1.90 V */

/* 二次采样间隔：例程命中区间后 delay_ms(50) 再采一次（adc_key.c:72、83、94、105）。
   本模块不能阻塞主循环，改成「先记候选 + 时间戳，50ms 后再判一次」。 */
#define ADC_KEY_DEBOUNCE_MS  50U

/* 按键那一路的下标：PC2 = ADC_CHANNEL_12 = 第 3 路（索引 2） */
#define ADC_KNOB_KEY_IDX     2U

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

/* ADC 按键状态：s_key 是对外结果，s_key_cand / s_key_t 是 50ms 复采消抖的候选与时间戳 */
static uint8_t  s_key;
static uint8_t  s_key_cand;
static uint32_t s_key_t;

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

    /* 按键状态一并复位，避免上电后第一次取键就带出旧档位 */
    s_key      = 0U;
    s_key_cand = 0U;
    s_key_t    = Board_Millis();

#if 0   /* 2026-12-12 关掉：adc.c 已改成「3 通道扫描 + 循环 DMA」供 Adc_Sensor 使用，
           这里再改 hadc1 的 ScanConvMode/NbrOfConversion 会让 DMA 按 1 通道搬运
           3 元素缓冲（错位/冻结）。本模块 EN_KEY_ADC 默认 0，保留代码仅作参考。 */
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
#endif  /* 0 */
}

/**
  * 函    数：原始码值 -> 毫伏
  * 参    数：raw 12 位 ADC 原始值
  * 返 回 值：毫伏（0~3300 mV）
  * 注    意：与 Adc_Knob_MilliVolt 同一套换算（3.3V 满量程 4095，整数截断），
  *           抽出来给按键判定复用，避免两处阈值基准漂移。
  */
static uint16_t Adc_Knob_MvFromRaw(uint16_t raw)
{
    return (uint16_t)(((uint32_t)raw * ADC_VREF_MV) / ADC_FULL_SCALE);
}

/**
  * 函    数：毫伏 -> 按键档位
  * 参    数：mv 毫伏
  * 返 回 值：0 = 不在任何档（无键），1~4 = 键 1~4
  * 注    意：区间与例程 adc_key.c 完全一致（严格大于/小于，档与档之间留死区）。
  */
static uint8_t Adc_Knob_KeyFromMv(uint16_t mv)
{
    if((mv > ADC_KEY_V1_MIN_MV) && (mv < ADC_KEY_V1_MAX_MV))
    {
        return 1U;
    }
    if((mv > ADC_KEY_V2_MIN_MV) && (mv < ADC_KEY_V2_MAX_MV))
    {
        return 2U;
    }
    if((mv > ADC_KEY_V3_MIN_MV) && (mv < ADC_KEY_V3_MAX_MV))
    {
        return 3U;
    }
    if((mv > ADC_KEY_V4_MIN_MV) && (mv < ADC_KEY_V4_MAX_MV))
    {
        return 4U;
    }

    return 0U;
}

/**
  * 函    数：ADC 按键消抖状态机（Adc_Knob_Task 每采完一轮调一次）
  * 参    数：raw 本轮 PC2 的原始采样值
  * 返 回 值：无（结果写静态变量 s_key）
  * 注    意：非阻塞版的「50ms 二次采样」，对应例程 adc_key.c:73-78 的
  *           `delay_ms(50); 再采一次; 仍在同一区间才 return 键码`：
  *           1) 首次落在某档 → 只记候选档位和时间戳，不认定；
  *           2) 之后每次采样仍停在同一档，且距首次命中已满 50ms → 认定该档；
  *           3) 中途跳到别的档 → 候选重置、重新计时；
  *           4) 掉出所有档 → 立即清 0。例程本来就是「不在区间就返回 0」，
  *              松手不需要再等 50ms；松开时的触点抖动只会让候选在 50ms 内被
  *              重置，不会误判成按下。
  *           为什么不用 s_filt[]（滤波值）：一阶低通从无键电压摆到按键电压要
  *           跨过中间全部区间，滤波值会沿途在每个档停留若干拍，50ms 复采可能
  *           先误判成相邻键；原始值只有 ±1~2 LSB 抖动（约 ±2mV），而档与档之间
  *           留了 100mV 左右死区，够用。这也与例程「直接采原始值」一致。
  */
static void Adc_Knob_KeyUpdate(uint16_t raw)
{
    uint8_t band;

    band = Adc_Knob_KeyFromMv(Adc_Knob_MvFromRaw(raw));

    if(band == 0U)
    {
        s_key      = 0U;
        s_key_cand = 0U;
        return;
    }

    if(band != s_key_cand)
    {
        /* 新的候选：记时间戳，等 50ms 后仍在同一档才认定 */
        s_key_cand = band;
        Timer_Reset(&s_key_t);
        return;
    }

    if(s_key == band)
    {
        return;     /* 已确认，按住期间保持该档位 */
    }

    if(Timer_Timeout(&s_key_t, ADC_KEY_DEBOUNCE_MS))
    {
        s_key = band;
    }
}

/**
  * 函    数：按周期采样一次，并做一阶低通滤波
  * 参    数：无
  * 返 回 值：1 本轮采到了新值，0 还没到采样时刻（或转换超时）
  * 注    意：非阻塞，20ms 一次，没到点立刻返回。
  *           超时时保留上一次的值，不让读数突变成 0。
  *           同时驱动 PC2 上的 ADC 矩阵按键：三路采完后跑一次 50ms 复采消抖
  *           （Adc_Knob_KeyUpdate），结果供 Adc_Knob_KeyScan() 取。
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

    /* 三路都采成功才做按键判定：中途超时 break 时 s_raw[2] 可能是上一轮的旧值，
       拿旧值做消抖没有意义。 */
    if(i >= ADC_KNOB_NUM)
    {
        Adc_Knob_KeyUpdate(s_raw[ADC_KNOB_KEY_IDX]);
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
    return Adc_Knob_MvFromRaw((uint16_t)s_filt[idx]);
}

/**
  * 函    数：扫描 PC2 上的 ADC 矩阵按键
  * 参    数：无
  * 返 回 值：0 = 无键，1~4 = 对应档位（与例程 05 的电压区间一一对应）
  * 注    意：非阻塞。真正的采样与 50ms 复采消抖在 Adc_Knob_Task() 里完成（20ms 一拍），
  *           本函数只取最近一次判定结果，可随时调用。
  *           语义是「电平」：按住不放期间持续返回同一档位；
  *           要「按下一次只触发一次」的调用方，自己比对上一次的返回值即可。
  */
uint8_t Adc_Knob_KeyScan(void)
{
    return s_key;
}
