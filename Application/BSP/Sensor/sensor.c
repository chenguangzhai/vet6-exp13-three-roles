/**
  * RS485 多从站传感器 + 4 路继电器（UART5 / Modbus RTU）的非阻塞采集层
  *
  * 官方依据：
  *   节点工程 HARDWARE/SENSOR/sensor.c —— 6 条传感器读命令与解析
  *   网关工程 HARDWARE/SENSOR/sensor.c —— 继电器 DI/DO 读、COM0~COM3 写
  *   方案文档 §7.3（模拟量换算）/ §7.6（本文件）
  *
  * 与官方实现最本质的区别：
  *   官方是「发一帧 → delay_ms(300) 死等 → 解析」的阻塞轮询；
  *   这里把「等应答」整个交给 Modbus 主站的设备表状态机：
  *     · Sensor_Init() 只注册表项（地址/寄存器/数量/周期/解析回调）；
  *     · 主循环里的 Modbus_Poll() 负责发帧、收帧、CRC 校验、超时重试；
  *     · 解析全部在各自的 on_read 回调里做，回调上下文里不发新事务；
  *     · Sensor_Task() 只做三件事：同步模拟量、1000ms 继电器 DO 读回、
  *       续做 Sensor_RelayWriteMask() 的多通道写事务。
  *   本文件里没有 delay_ms()，任一从站掉线只增加自己的错误计数，
  *   不会卡住 UART5，也不会影响温湿度这种关键量。
  *
  * 数据布局约定（很重要）：
  *   modbus_rtu.c 的 on_read 回调拿到的 data 已经剥掉了「地址/功能码/字节数」
  *   和 CRC，直接指向寄存器数据区，且按 Modbus 大端排列。所以官方 raw 帧里的
  *   data[3..6] 在这里是 data[0..3]：
  *     温湿度：data[0..1] = 湿度×10（无符号），data[2..3] = 温度×10（有符号）
  *     光照  ：4 字节，取后两字节 = 16bit 原始值（高字节在前）
  *   CO2/O2/气压/PM 同理，详见各回调。
  *
  * 继电器「读 DO」为什么注册成 enabled=false 的一次性表项：
  *   modbus_rtu.h 只提供「设备表自动轮询」和「0x10 写队列」，没有「随手提交
  *   一次读」的接口。所以 DO 表项平时关着，Sensor_RelayReadDO()（以及
  *   Sensor_Task() 的 1000ms 节拍）把它打开一次，读成功后在 Sensor_Task() 里
  *   再关掉，等价于一次非阻塞的「提交读事务」；读失败则保持打开，下个周期
  *   自动重试，不会丢状态。DI 则常开轮询（官方也是 1s 读一次 DI）。
  *
  * 日志：SENSOR_LOG=1 时往 UART_Debug 打注册结果和解析值；默认 0 静默。
  */
#include "sensor.h"
#include "modbus_rtu.h"     /* Modbus_AddDevice / Modbus_SetEnabled / Modbus_WriteRegs */
#include "adc_sensor.h"     /* Adc_Sensor_Task / Lux / SmokePpm（PC0/PC1 模拟量） */
#include "board.h"          /* Board_Millis / Timer_Expired */
#include "uart_app.h"       /* Uart_Printf(UART_Debug, ...) */

/* 1 = 调试日志；0 = 静默（定版默认） */
#define SENSOR_LOG              0

#if SENSOR_LOG
#define SENSOR_PRINTF(...)      Uart_Printf(UART_Debug, __VA_ARGS__)
#else
#define SENSOR_PRINTF(...)      ((void)0)
#endif

/* 继电器写事务超时兜底：正常情况下 0x10 应答在 300ms 内回来。
   真出现「回调永远不来」的异常时，不能让继电器控制永久卡死。 */
#define SENSOR_WR_TIMEOUT_MS    5000U

/* ==================== 数据模型 ==================== */
/* 放在 SENSOR_ENABLE 之外：模块关闭时 Sensor_Data() 也要返回一个合法指针，
   调用方（CLI / 上报）不必做 NULL 判断。 */
static sensor_data_t s_data;

#if SENSOR_ENABLE

/* ==================== 设备表索引 ==================== */
/* Modbus_AddDevice() 返回的下标，<0 表示注册失败；运行时一律先判有效。 */
static int8_t  s_dev_air       = -1;
static int8_t  s_dev_relay_di  = -1;
static int8_t  s_dev_relay_do  = -1;
#if SENSOR_EN_LIGHT_RS485
static int8_t  s_dev_light     = -1;
#endif
#if SENSOR_EN_CO2
static int8_t  s_dev_co2       = -1;
#endif
#if SENSOR_EN_O2
static int8_t  s_dev_o2        = -1;
#endif
#if SENSOR_EN_PRESS
static int8_t  s_dev_press     = -1;
#endif
#if SENSOR_EN_PM
static int8_t  s_dev_pm        = -1;
#endif

/* ==================== 继电器缓存 ==================== */
static uint16_t s_relay_di;          /* 最近一次读回 DI，bit0=COM0 */
static uint16_t s_relay_do;          /* 最近一次读回/写成功的 DO，bit0=COM0 */
static bool     s_relay_di_ok;
static bool     s_relay_do_ok;
static bool     s_do_need_disarm;    /* DO 一次性表项已读成功，等 Sensor_Task 关掉 */
static uint32_t s_t_do;              /* DO 周期读节拍 */

/* 单个 0x10 写事务的上下文。
   mb_write_cb_t 只带 bool ok、没有用户参数，所以「这次回调是哪一路写」只能
   由我们自己在提交时记住。总线同一时刻只有一个事务，记一个就够。 */
static bool     s_wr_busy;
static uint8_t  s_wr_com;
static bool     s_wr_on;
static uint16_t s_wr_val;            /* 给 Modbus_WriteRegs 的指针，静态存储更安全 */
static uint32_t s_wr_t0;

/* RelayWriteMask 的多通道写状态机：一次只放一个事务进总线，回调完成后再放下一位 */
static bool     s_mask_active;
static uint8_t  s_mask_value;
static uint8_t  s_mask_com;

/* ==================== 内部工具：换算与解析 ==================== */

/**
  * 函    数：温湿度数据区解析（官方 sensor.c:232-237 的口径）
  * 参    数：d/len 回调数据区；temp_c / humi_pct 输出（℃ / %RH）
  * 返 回 值：true = 解析成功（长度够）
  * 说    明：必须按有符号解释温度：负数在 Modbus 里是 0xFFxx，直接当 uint16
  *           会变成 6553.5℃，这正是官方要用 int16_t 强制转换的原因。
  *           这里用「取 16 位 → 若最高位置位再减 0x10000」的写法，避免
  *           int16_t 转换在严格 C11 下属于 implementation-defined 的歧义。
  */
static bool s_decode_air(const uint8_t *d, uint16_t len,
                         float *temp_c, float *humi_pct)
{
    int32_t traw;

    if ((d == NULL) || (len < 4U) || (temp_c == NULL) || (humi_pct == NULL))
    {
        return false;
    }

    /* 湿度：无符号，单位 0.1%RH */
    *humi_pct = (float)(uint16_t)(((uint16_t)d[0] << 8) | (uint16_t)d[1]) / 10.0f;

    /* 温度：有符号，单位 0.1℃。先当 32 位正数读，再手工符号扩展 */
    traw = (int32_t)(((uint16_t)d[2] << 8) | (uint16_t)d[3]);
    if ((traw & 0x8000L) != 0L)
    {
        traw -= 0x10000L;
    }
    *temp_c = (float)traw / 10.0f;

    return true;
}

/**
  * 函    数：16bit ADC/RS485 原始值 → 光照 lux（方案 §7.3 公式）
  * 公    式：vol = raw × 3.3 / 4095
  *           lux = vol × 3 × (200000 / 10)   ← ×3 是板上 20k/10k 分压还原
  * 返 回 值：0 ~ 200000
  * 说    明：raw=4095 时约 198000 lx；限幅只是防断线时出现离谱大数。
  */
static uint32_t s_lux_from_raw(uint16_t raw)
{
    float vol;
    float lux;

    vol = (float)raw * 3.3f / 4095.0f;
    lux = vol * 3.0f * (200000.0f / 10.0f);

    if (lux < 0.0f)
    {
        lux = 0.0f;
    }
    if (lux > 200000.0f)
    {
        lux = 200000.0f;
    }

    return (uint32_t)lux;
}

/**
  * 函    数：16bit ADC 原始值 → 烟雾 ppm（方案 §7.3 公式）
  * 公    式：vol = raw × 3.3 / 4095
  *           mA  = vol / 160 × 1000       ← 160Ω 采样电阻
  *           ppm = (mA - 4) × 10000 / (20 - 4)
  * 返 回 值：0 ~ 10000
  * 说    明：4mA 对应 0ppm、20mA 对应 10000ppm；
  *           断线（0mA）会算出负数，靠下限限幅压回 0。
  */
static uint16_t s_smoke_ppm_from_raw(uint16_t raw)
{
    float vol;
    float ma;
    float ppm;

    vol = (float)raw * 3.3f / 4095.0f;
    ma = vol / 160.0f * 1000.0f;
    ppm = (ma - 4.0f) * 10000.0f / (20.0f - 4.0f);

    if (ppm < 0.0f)
    {
        ppm = 0.0f;
    }
    if (ppm > 10000.0f)
    {
        ppm = 10000.0f;
    }

    return (uint16_t)(ppm + 0.5f);
}

/**
  * 函    数：继电器 DI/DO 应答 → 4 路状态位（官方 RELAY_Parse_DI/DO 口径）
  * 参    数：d/len 回调数据区（4 个寄存器 = 8 字节）
  * 返 回 值：bit0=COM0 … bit3=COM3，1 = 闭合
  * 说    明：官方判据是「寄存器值 == 1」而不是「非 0」，这里保持一致；
  *           寄存器不够 4 个时只解析已收到的通道，不会越界读。
  */
static uint16_t s_relay_mask_from_regs(const uint8_t *d, uint16_t len)
{
    uint16_t mask = 0U;
    uint8_t  i;

    if (d == NULL)
    {
        return 0U;
    }

    for (i = 0U; i < RELAY_CH_NUM; i++)
    {
        uint16_t v;

        if (len < (uint16_t)(((uint16_t)i + 1U) * 2U))
        {
            break;
        }
        v = (uint16_t)(((uint16_t)d[i * 2U] << 8) | (uint16_t)d[i * 2U + 1U]);
        if (v == 1U)
        {
            mask |= (uint16_t)(1U << i);
        }
    }

    return mask;
}

/**
  * 函    数：COM 通道 → DO 寄存器地址（0x014C + com）
  * 说    明：官方网关版 CMD_COM0_ON 的起始寄存器就是 0x014C，COM1~COM3
  *           依次 +1。地址做成函数而不是表，自检和写操作共用同一处逻辑。
  */
static uint16_t s_relay_do_reg(uint8_t com)
{
    return (uint16_t)(RELAY_REG_DO + (uint16_t)com);
}

/* ==================== Modbus 解析回调 ==================== */

/**
  * 函    数：温湿度读成功回调
  * 说    明：官方解析见 sensor.c:232-237；失败（长度不够）时保留上一次好值，
  *           不置 valid 位，避免把 0 当成真实温湿度。
  */
static void s_cb_air(uint8_t dev_idx, const uint8_t *data, uint16_t len)
{
    float temp_c = 0.0f;
    float humi_pct = 0.0f;

    (void)dev_idx;

    if (!s_decode_air(data, len, &temp_c, &humi_pct))
    {
        SENSOR_PRINTF("sensor: air len=%u bad\r\n", (unsigned)len);
        return;
    }

    s_data.temp_c  = temp_c;
    s_data.humi_pct = humi_pct;
    s_data.valid_mask |= SENSOR_VALID_AIR;
    s_data.timestamp_ms = Board_Millis();

    SENSOR_PRINTF("sensor: air %.1fC %.1f%%RH\r\n",
                  (double)temp_c, (double)humi_pct);
}

#if SENSOR_EN_LIGHT_RS485
/**
  * 函    数：RS485 光照读成功回调（从站 2，寄存器 0x0002，2 个寄存器）
  * 说    明：官方应答是 4 字节，前两字节为 0、真正的 16bit 原始值在 data[2..3]；
  *           官方把它当 32bit 拼（sensor.c:254），这里按任务书口径取后两字节，
  *           再走统一的 lux 换算。若从站只回 2 字节则直接用它。
  */
static void s_cb_light(uint8_t dev_idx, const uint8_t *data, uint16_t len)
{
    uint16_t raw;

    (void)dev_idx;

    if ((data == NULL) || (len < 2U))
    {
        return;
    }

    if (len >= 4U)
    {
        raw = (uint16_t)(((uint16_t)data[2] << 8) | (uint16_t)data[3]);
    }
    else
    {
        raw = (uint16_t)(((uint16_t)data[0] << 8) | (uint16_t)data[1]);
    }

    s_data.lux = s_lux_from_raw(raw);
    s_data.valid_mask |= SENSOR_VALID_LIGHT;
    s_data.timestamp_ms = Board_Millis();

    SENSOR_PRINTF("sensor: light raw=%u lux=%lu\r\n",
                  (unsigned)raw, (unsigned long)s_data.lux);
}
#endif /* SENSOR_EN_LIGHT_RS485 */

#if SENSOR_EN_CO2
/** 函    数：CO2 读成功回调（从站 3，寄存器 0x0002，1 个寄存器，直接 ppm） */
static void s_cb_co2(uint8_t dev_idx, const uint8_t *data, uint16_t len)
{
    (void)dev_idx;

    if ((data == NULL) || (len < 2U))
    {
        return;
    }

    s_data.co2_ppm = (uint16_t)(((uint16_t)data[0] << 8) | (uint16_t)data[1]);
    s_data.valid_mask |= SENSOR_VALID_CO2;
    s_data.timestamp_ms = Board_Millis();
}
#endif /* SENSOR_EN_CO2 */

#if SENSOR_EN_O2
/** 函    数：O2 读成功回调（从站 4，寄存器 0x0002，1 个寄存器，÷10 得 %） */
static void s_cb_o2(uint8_t dev_idx, const uint8_t *data, uint16_t len)
{
    uint16_t raw;

    (void)dev_idx;

    if ((data == NULL) || (len < 2U))
    {
        return;
    }

    raw = (uint16_t)(((uint16_t)data[0] << 8) | (uint16_t)data[1]);
    s_data.o2_pct = (float)raw / 10.0f;
    s_data.valid_mask |= SENSOR_VALID_O2;
    s_data.timestamp_ms = Board_Millis();
}
#endif /* SENSOR_EN_O2 */

#if SENSOR_EN_PRESS
/** 函    数：气压读成功回调（从站 5，寄存器 0x0000，1 个寄存器，÷10 得 hPa）
  * 说    明：官方 Atmospheric_CRC16() 就是 data[3..4] 拼 16 位再 /10，不是
  *           4 字节 float；这里严格按官方口径，注册数量也固定为 1。 */
static void s_cb_press(uint8_t dev_idx, const uint8_t *data, uint16_t len)
{
    uint16_t raw;

    (void)dev_idx;

    if ((data == NULL) || (len < 2U))
    {
        return;
    }

    raw = (uint16_t)(((uint16_t)data[0] << 8) | (uint16_t)data[1]);
    s_data.pressure = (float)raw / 10.0f;
    s_data.valid_mask |= SENSOR_VALID_PRESS;
    s_data.timestamp_ms = Board_Millis();
}
#endif /* SENSOR_EN_PRESS */

#if SENSOR_EN_PM
/** 函    数：PM2.5/PM10 读成功回调（从站 6，寄存器 0x0002，2 个寄存器）
  * 说    明：官方 PM25_PM10_CRC16() 拆 data[3..4]=PM2.5、data[5..6]=PM10。 */
static void s_cb_pm(uint8_t dev_idx, const uint8_t *data, uint16_t len)
{
    (void)dev_idx;

    if ((data == NULL) || (len < 4U))
    {
        return;
    }

    s_data.pm25 = (uint16_t)(((uint16_t)data[0] << 8) | (uint16_t)data[1]);
    s_data.pm10 = (uint16_t)(((uint16_t)data[2] << 8) | (uint16_t)data[3]);
    s_data.valid_mask |= SENSOR_VALID_PM;
    s_data.timestamp_ms = Board_Millis();
}
#endif /* SENSOR_EN_PM */

/**
  * 函    数：继电器 DI 读成功回调（0x012C，4 个寄存器）
  * 说    明：DI 是常开轮询表项，每秒自动刷新；RELAY 有效位的判据是
  *           「DI 和 DO 都至少成功读回一次」——只读到一边时继电器状态不完整。
  */
static void s_cb_relay_di(uint8_t dev_idx, const uint8_t *data, uint16_t len)
{
    (void)dev_idx;

    if ((data == NULL) || (len < (uint16_t)(RELAY_CH_NUM * 2U)))
    {
        return;
    }

    s_relay_di = s_relay_mask_from_regs(data, len);
    s_relay_di_ok = true;
    if (s_relay_do_ok)
    {
        s_data.valid_mask |= SENSOR_VALID_RELAY;
    }
    s_data.timestamp_ms = Board_Millis();
}

/**
  * 函    数：继电器 DO 读成功回调（0x014C，4 个寄存器）
  * 说    明：DO 表项是一次性的（见文件头说明），读完在这里记个标志，
  *           由 Sensor_Task() 在回调之外关掉它——回调里不改设备表，
  *           避免和多从站轮询状态机抢状态。
  */
static void s_cb_relay_do(uint8_t dev_idx, const uint8_t *data, uint16_t len)
{
    (void)dev_idx;

    if ((data == NULL) || (len < (uint16_t)(RELAY_CH_NUM * 2U)))
    {
        return;
    }

    s_relay_do = s_relay_mask_from_regs(data, len);
    s_relay_do_ok = true;
    s_do_need_disarm = true;

    if (s_relay_di_ok)
    {
        s_data.valid_mask |= SENSOR_VALID_RELAY;
    }
    s_data.timestamp_ms = Board_Millis();
}

/**
  * 函    数：0x10 写完成回调
  * 参    数：ok = 从站按 0x10 正常应答
  * 说    明：写成功说明这一路的 DO 状态已经被从站确认，可以直接更新缓存并
  *           置 RELAY 有效位（任务书要求）；写失败保留旧缓存，等下一次读回。
  */
static void s_cb_relay_write(bool ok)
{
    if (ok)
    {
        if (s_wr_on)
        {
            s_relay_do |= (uint16_t)(1U << s_wr_com);
        }
        else
        {
            s_relay_do &= (uint16_t)~(1U << s_wr_com);
        }
        s_relay_do_ok = true;
        s_data.valid_mask |= SENSOR_VALID_RELAY;
        s_data.timestamp_ms = Board_Millis();
    }

    s_wr_busy = false;
}

/* ==================== 内部工具：注册与写事务 ==================== */

/**
  * 函    数：往 Modbus 设备表加一个只读从站
  * 返 回 值：>=0 设备下标；<0 失败（表满）
  * 说    明：func 固定 0x03（本模块没有用 0x04 输入寄存器的设备）。
  */
static int8_t s_add_dev(const char *name, uint8_t addr, uint16_t reg,
                        uint16_t count, uint16_t period_ms, bool en,
                        mb_read_cb_t cb)
{
    mb_read_dev_t dev;
    int           idx;

    dev.name      = name;
    dev.addr      = addr;
    dev.func      = 0x03U;
    dev.reg       = reg;
    dev.count     = count;
    dev.period_ms = period_ms;
    dev.enabled   = en;
    dev.on_read   = cb;

    idx = Modbus_AddDevice(&dev);
    if (idx < 0)
    {
        SENSOR_PRINTF("sensor: add %s FAIL (%d)\r\n", name, idx);
        return -1;
    }

    SENSOR_PRINTF("sensor: add %s addr=0x%02X reg=0x%04X n=%u period=%ums -> %d\r\n",
                  name, (unsigned)addr, (unsigned)reg, (unsigned)count,
                  (unsigned)period_ms, idx);
    return (int8_t)idx;
}

/**
  * 函    数：提交一路继电器 0x10 写（内部，非阻塞）
  * 参    数：com 0~3；on true = 吸合
  * 返 回 值：true = 已入队
  * 说    明：同一时刻只允许一个写事务在飞（mb_write_cb_t 没有用户参数，
  *           靠 s_wr_com 记住这一次是哪一路）。地址 = 0x014C + com。
  */
static bool s_submit_relay_write(uint8_t com, bool on)
{
    uint16_t reg;

    if (com >= RELAY_CH_NUM)
    {
        return false;
    }
    if (s_wr_busy)
    {
        return false;
    }

    reg = s_relay_do_reg(com);
    s_wr_val = on ? 1U : 0U;

    /* 先记录事务上下文再入队：万一主站实现改成同步回调，回调里也能看到正确通道；
       入队失败再整体回滚。s_wr_val 用静态变量，保证队列里的指针一直有效。 */
    s_wr_com  = com;
    s_wr_on   = on;
    s_wr_busy = true;
    s_wr_t0   = Board_Millis();

    if (!Modbus_WriteRegs(RELAY_ADDR, reg, &s_wr_val, 1U, s_cb_relay_write))
    {
        s_wr_busy = false;
        return false;
    }

    SENSOR_PRINTF("sensor: relay COM%u %s (reg=0x%04X)\r\n",
                  (unsigned)com, on ? "ON" : "OFF", (unsigned)reg);
    return true;
}

/**
  * 函    数：推进 RelayWriteMask 的逐位写状态机
  * 说    明：一次只往总线放一个事务；上一个写完（回调）后由 Sensor_Task()
  *           再次调用本函数放下一位，绝不同时挂多个写请求。
  */
static void s_kick_mask(void)
{
    while (s_mask_active && !s_wr_busy)
    {
        uint8_t com;
        bool    on;

        if (s_mask_com >= RELAY_CH_NUM)
        {
            s_mask_active = false;
            return;
        }

        com = s_mask_com;
        on  = (((s_mask_value >> com) & 0x01U) != 0U);

        if (!s_submit_relay_write(com, on))
        {
            /* 写队列满/总线忙：保持状态，下个主循环再试 */
            return;
        }
        s_mask_com++;
    }
}

#endif /* SENSOR_ENABLE */

/* ==================== 对外接口 ==================== */

/**
  * 函    数：初始化：注册设备表项，并提交第一次继电器 DI/DO 读
  * 说    明：必须在 Modbus_Init() 之后调用（本函数不重复初始化主站）。
  *           默认只注册温湿度 + 继电器 DI/DO；可选从站由 sensor.h 的
  *           SENSOR_EN_* 宏逐个打开。注册失败只打印不阻塞——比如继电器
  *           地址拨错时，温湿度仍然能正常采。
  */
void Sensor_Init(void)
{
#if SENSOR_ENABLE
    s_data = (sensor_data_t){0};

    /* 温湿度：0x01 / 0x0000 / 2 个寄存器 / 1s（官方 5s 上报，1s 读一次足够）
       只有采集节点这条总线挂温湿度；网关挂的是继电器。没挂的从站照旧注册进表，
       但 enabled=false，Modbus_Poll() 直接跳过，不占总线也不会每轮白等超时。
       宏的来源与覆盖方法见 sensor.h。 */
    s_dev_air = s_add_dev("air", SENSOR_ADDR_AIR, 0x0000U, 2U,
                          SENSOR_POLL_MS, SENSOR_EN_AIR_ON_NODE, s_cb_air);

    /* 继电器 DI：0x01 / 0x012C / 4 个寄存器 / 1s，常开轮询（只在网关板上有效） */
    s_dev_relay_di = s_add_dev("relay_di", RELAY_ADDR, RELAY_REG_DI,
                               (uint16_t)RELAY_CH_NUM, RELAY_POLL_MS,
                               SENSOR_EN_RELAY_ON_NODE, s_cb_relay_di);

    /* 继电器 DO：0x01 / 0x014C / 4 个寄存器 / 1s，先关着，由 Task 按需打开 */
    s_dev_relay_do = s_add_dev("relay_do", RELAY_ADDR, RELAY_REG_DO,
                               (uint16_t)RELAY_CH_NUM, RELAY_POLL_MS, false,
                               s_cb_relay_do);

#if SENSOR_EN_LIGHT_RS485
    s_dev_light = s_add_dev("light", SENSOR_ADDR_LIGHT, 0x0002U, 2U,
                            SENSOR_POLL_OPT_MS, true, s_cb_light);
#endif
#if SENSOR_EN_CO2
    s_dev_co2 = s_add_dev("co2", SENSOR_ADDR_CO2, 0x0002U, 1U,
                          SENSOR_POLL_OPT_MS, true, s_cb_co2);
#endif
#if SENSOR_EN_O2
    s_dev_o2 = s_add_dev("o2", SENSOR_ADDR_O2, 0x0002U, 1U,
                         SENSOR_POLL_OPT_MS, true, s_cb_o2);
#endif
#if SENSOR_EN_PRESS
    s_dev_press = s_add_dev("press", SENSOR_ADDR_PRESS, 0x0000U, 1U,
                            SENSOR_POLL_OPT_MS, true, s_cb_press);
#endif
#if SENSOR_EN_PM
    s_dev_pm = s_add_dev("pm", SENSOR_ADDR_PM, 0x0002U, 2U,
                         SENSOR_POLL_OPT_MS, true, s_cb_pm);
#endif

    /* 继电器缓存与节拍清零 */
    s_relay_di = 0U;
    s_relay_do = 0U;
    s_relay_di_ok = false;
    s_relay_do_ok = false;
    s_do_need_disarm = false;
    s_wr_busy = false;
    s_mask_active = false;
    s_mask_com = 0U;
    Timer_Reset(&s_t_do);

    /* 上电先读一次 DO，和 DI 的首轮轮询一起把继电器状态补齐（本节点没继电器就跳过） */
#if SENSOR_EN_RELAY_ON_NODE
    (void)Sensor_RelayReadDO();
#endif
#endif /* SENSOR_ENABLE */
}

/**
  * 函    数：周期任务（主循环每轮调用）
  * 说    明：三件事，全部非阻塞：
  *           1) 驱动/同步模拟量光照与烟雾（PC0/PC1，Adc_Sensor 模块）；
  *           2) 每 RELAY_POLL_MS 提交一次继电器 DO 读（0x014C）；
  *           3) 续做 RelayWriteMask 的多通道写、清理一次性 DO 表项。
  */
void Sensor_Task(void)
{
#if SENSOR_ENABLE
    /* ---- 1) 模拟量：光照(PC0) / 烟雾(PC1) ----
       Adc_Sensor_Task 自带 20ms 节拍，重复调用无害；这里调一次是为了保证
       「只调了 Sensor_Task 的工程」模拟量也会更新（主循环若另外调了也安全）。 */
#if ADC_SENSOR_ENABLE
    Adc_Sensor_Task();

    s_data.smoke_ppm = Adc_Sensor_SmokePpm();
    s_data.valid_mask |= SENSOR_VALID_SMOKE;   /* ADC 由 DMA 连续更新，恒有效 */

#if !SENSOR_EN_LIGHT_RS485
    /* 光照主用 PC0 模拟量；接了 RS485 光照变送器时改用从站 2 的值，
       两者不要互相覆盖（RS485 回调已置 VALID_LIGHT）。 */
    s_data.lux = Adc_Sensor_Lux();
    s_data.valid_mask |= SENSOR_VALID_LIGHT;
#endif
#endif /* ADC_SENSOR_ENABLE */

    /* ---- 2) 一次性 DO 表项读完后关掉（放在重新提交之前，避免刚挂上就被关） ---- */
    if (s_do_need_disarm && (s_dev_relay_do >= 0))
    {
        Modbus_SetEnabled((uint8_t)s_dev_relay_do, false);
        s_do_need_disarm = false;
    }

    /* ---- 3) 每 1s 提交一次继电器 DO 读（采集/电机节点的总线上没有继电器，跳过） ---- */
#if SENSOR_EN_RELAY_ON_NODE
    if (Timer_Expired(&s_t_do, RELAY_POLL_MS))
    {
        (void)Sensor_RelayReadDO();
    }
#endif

    /* ---- 4) 继电器写事务兜底：回调迟迟不来时解除卡死 ---- */
    if (s_wr_busy && Timer_Timeout(&s_wr_t0, SENSOR_WR_TIMEOUT_MS))
    {
        SENSOR_PRINTF("sensor: relay write timeout, clear busy\r\n");
        s_wr_busy = false;
    }

    /* ---- 5) 续做 RelayWriteMask 剩余通道 ---- */
    s_kick_mask();
#endif /* SENSOR_ENABLE */
}

/**
  * 函    数：当前传感器数据（只读指针）
  * 说    明：读取失败时保留上一次好值；valid_mask 区分「读到 0」和「没读到」。
  *           timestamp_ms 是最近一次收到从站应答（或继电器写成功）的时刻，
  *           可用作总线健康心跳；ADC 模拟量走主循环同步，不刷新该时间戳。
  */
const sensor_data_t *Sensor_Data(void)
{
    return &s_data;
}

/**
  * 函    数：提交「读 DI」事务（0x012C）
  * 返 回 值：true = 已启用该表项（DI 本来常开，这里再打开是幂等的）
  * 说    明：非阻塞；结果在 s_cb_relay_di 里落到缓存。
  */
bool Sensor_RelayReadDI(void)
{
#if (SENSOR_ENABLE && SENSOR_EN_RELAY_ON_NODE)
    if (s_dev_relay_di < 0)
    {
        return false;
    }
    Modbus_SetEnabled((uint8_t)s_dev_relay_di, true);
    return true;
#else
    return false;
#endif
}

/**
  * 函    数：提交「读 DO」事务（0x014C）
  * 返 回 值：true = 表项已打开，下一次 Modbus_Poll() 会发这一帧
  * 说    明：DO 表项是一次性的：读成功后 Sensor_Task() 会把它关掉，
  *           所以每次调用都等价于「再读一次」；读失败则保持打开自动重试。
  */
bool Sensor_RelayReadDO(void)
{
#if (SENSOR_ENABLE && SENSOR_EN_RELAY_ON_NODE)
    if (s_dev_relay_do < 0)
    {
        return false;
    }
    s_do_need_disarm = false;   /* 新一轮提交，等这次回调回来再谈关闭 */
    Modbus_SetEnabled((uint8_t)s_dev_relay_do, true);
    return true;
#else
    return false;
#endif
}

/**
  * 函    数：写 COM 通道（0~3）
  * 参    数：com 0~3；on true = 吸合
  * 返 回 值：true = 已入队；false = 参数错/上一笔还没完成
  * 说    明：地址 = RELAY_REG_DO + com = 0x014C + com，写 1 个寄存器。
  *           若此时正有一组 WriteMask 在排队，这里会取消剩余位（后写优先）。
  */
bool Sensor_RelayWrite(uint8_t com, bool on)
{
#if (SENSOR_ENABLE && SENSOR_EN_RELAY_ON_NODE)
    if (com >= RELAY_CH_NUM)
    {
        return false;
    }

    s_mask_active = false;      /* 单路写优先，丢掉未完成的 mask 序列 */
    return s_submit_relay_write(com, on);
#else
    (void)com;
    (void)on;
    return false;
#endif
}

/**
  * 函    数：一次写四路（bit0=COM0 … bit3=COM3）
  * 返 回 值：true = 已受理（逐位后台执行）
  * 说    明：每一位单独一个 0x10 事务，靠 s_kick_mask() 串行推进，
  *           不会把 4 个写请求同时压进总线。
  */
bool Sensor_RelayWriteMask(uint8_t mask)
{
#if (SENSOR_ENABLE && SENSOR_EN_RELAY_ON_NODE)
    s_mask_value = mask;
    s_mask_com = 0U;
    s_mask_active = true;
    s_kick_mask();
    return true;
#else
    (void)mask;
    return false;
#endif
}

/**
  * 函    数：最近读回的 DI 状态（bit0=COM0…，1=闭合）
  */
uint16_t Sensor_RelayDI(void)
{
#if SENSOR_ENABLE
    return s_relay_di;
#else
    return 0U;
#endif
}

/**
  * 函    数：最近读回/写成功的 DO 状态（bit0=COM0…，1=闭合）
  */
uint16_t Sensor_RelayDO(void)
{
#if SENSOR_ENABLE
    return s_relay_do;
#else
    return 0U;
#endif
}

/**
  * 函    数：继电器状态是否可用（DI、DO 都至少成功读回一次）
  */
bool Sensor_RelayValid(void)
{
#if SENSOR_ENABLE
    return ((s_data.valid_mask & SENSOR_VALID_RELAY) != 0U);
#else
    return false;
#endif
}

/**
  * 函    数：自检（纯计算，不碰串口/设备表）
  * 返 回 值：0 = 全过；非 0 = 首个失败项编号：
  *             1 温湿度正温解析     2 温湿度负温解析    3 温湿度满量程解析
  *             4 光照 raw=0         5 光照 raw=2048    6 光照 raw=4095
  *             7 烟雾 4mA           8 烟雾 20mA
  *             9 继电器 DO 通道地址（0x014C+0…3）
  *            10 继电器 DI 地址（0x012C）
  * 说    明：参数用官方口径的典型值；负温与满量程是最容易写错的两处
  *           （负温必须符号扩展，满量程看有没有限幅错误）。
  */
int Sensor_SelfTest(void)
{
#if SENSOR_ENABLE
    float t = 0.0f;
    float h = 0.0f;

    /* ---- 1) 正温：50.0%RH、+25.0℃ ---- */
    {
        static const uint8_t pos[4] = { 0x01U, 0xF4U, 0x00U, 0xFAU };

        if (!s_decode_air(pos, 4U, &t, &h))
        {
            return 1;
        }
        if ((t < 24.95f) || (t > 25.05f) || (h < 49.95f) || (h > 50.05f))
        {
            return 1;
        }
    }

    /* ---- 2) 负温：0%RH、-5.0℃（0xFFCE / 10） ---- */
    {
        static const uint8_t neg[4] = { 0x00U, 0x00U, 0xFFU, 0xCEU };

        if (!s_decode_air(neg, 4U, &t, &h))
        {
            return 2;
        }
        if ((t < -5.05f) || (t > -4.95f) || (h > 0.05f))
        {
            return 2;
        }
    }

    /* ---- 3) 满量程：100.0%RH、+125.0℃ ---- */
    {
        static const uint8_t full[4] = { 0x03U, 0xE8U, 0x04U, 0xE2U };

        if (!s_decode_air(full, 4U, &t, &h))
        {
            return 3;
        }
        if ((t < 124.95f) || (t > 125.05f) || (h < 99.95f) || (h > 100.05f))
        {
            return 3;
        }
    }

    /* ---- 4) 光照 raw=0 → 0 lx ---- */
    if (s_lux_from_raw(0U) != 0U)
    {
        return 4;
    }

    /* ---- 5) 光照 raw=2048 → 1.650V×3×20000 ≈ 99024 lx ---- */
    {
        uint32_t v = s_lux_from_raw(2048U);

        if ((v < 98900U) || (v > 99200U))
        {
            return 5;
        }
    }

    /* ---- 6) 光照 raw=4095 → 3.3V×3×20000 = 198000 lx（限幅内） ---- */
    {
        uint32_t v = s_lux_from_raw(4095U);

        if ((v < 197900U) || (v > 200000U))
        {
            return 6;
        }
    }

    /* ---- 7) 烟雾 4mA：raw≈794 → 0 ppm（未到 4mA 也压到 0） ---- */
    if (s_smoke_ppm_from_raw(794U) > 5U)
    {
        return 7;
    }

    /* ---- 8) 烟雾 20mA：raw≈3971 → 约 9998 ppm ---- */
    {
        uint16_t v = s_smoke_ppm_from_raw(3971U);

        if ((v < 9900U) || (v > 10000U))
        {
            return 8;
        }
    }

    /* ---- 9) 继电器 DO 通道地址：0x014C + 0…3 ---- */
    if ((s_relay_do_reg(0U) != 0x014CU) || (s_relay_do_reg(1U) != 0x014DU) ||
        (s_relay_do_reg(2U) != 0x014EU) || (s_relay_do_reg(3U) != 0x014FU))
    {
        return 9;
    }

    /* ---- 10) 继电器 DI 地址：0x012C ---- */
    if (RELAY_REG_DI != 0x012CU)
    {
        return 10;
    }

    return 0;
#else
    return 0;
#endif
}
