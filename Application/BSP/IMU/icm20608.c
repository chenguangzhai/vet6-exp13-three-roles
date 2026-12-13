/**
 * @file    icm20608.c
 * @brief   ICM20608 六轴姿态驱动（软件 I2C2，非阻塞定时采样）
 *
 * 寄存器依据（ICM20608 数据手册 / MPU6500 家族通用表）：
 *   0x19 SMPLRT_DIV     采样率分频：1kHz/(1+4) = 200Hz
 *   0x1A CONFIG         DLPF_CFG=3 -> 加速度 44Hz / 陀螺 42Hz
 *   0x1B GYRO_CONFIG    FS_SEL=0   -> ±250°/s
 *   0x1C ACCEL_CONFIG   AFS_SEL=0  -> ±2g
 *   0x23 FIFO_EN        0 = 关 FIFO
 *   0x3B ACCEL_XOUT_H   数据区起点，连读 14 字节
 *   0x6B PWR_MGMT_1     bit7 软复位、bit6 睡眠、bit2..0 时钟源
 *   0x75 WHO_AM_I
 *
 * 控制流：Icm_Init() 一次把器件配好；之后只靠 Icm_Task() 按 Timer_Expired
 *         的节拍突发读一次，不做任何等待，主循环不会被这颗芯片拖住。
 */
#include "icm20608.h"
#include "i2c2_bus.h"       /* I2C2_Init / Probe / ReadReg / WriteReg */
#include "board.h"          /* Board_Millis / Timer_Expired / Delay_Ms */
#include "uart_app.h"       /* Uart_Printf(UART_Debug, ...) */
#include <stdio.h>          /* snprintf：只做内存格式化，不往 stdout 打 */

/* ==================== 器件常量 ==================== */

#define ICM_ADDR_PRIMARY    0x68u   /* AD0=0 */
#define ICM_ADDR_ALT        0x69u   /* AD0=1 */

#define ICM_REG_SMPLRT_DIV  0x19u
#define ICM_REG_CONFIG      0x1Au
#define ICM_REG_GYRO_CONFIG 0x1Bu
#define ICM_REG_ACCEL_CONFIG 0x1Cu
#define ICM_REG_FIFO_EN     0x23u
#define ICM_REG_ACCEL_XOUT_H 0x3Bu
#define ICM_REG_PWR_MGMT_1  0x6Bu
#define ICM_REG_WHO_AM_I    0x75u

#define ICM_RAW_LEN         14u     /* ax,ay,az,temp,gx,gy,gz 各 2 字节 */
#define ICM_RESET_WAIT_MS   100u    /* 软复位后器件静默时间，只在 Init 里等 */

/* 换算系数：±2g 满量程 = 16384 LSB/g；±250°/s 满量程 = 131 LSB/(°/s) */
#define ICM_ACC_SCALE       (2.0f / 32768.0f)
#define ICM_GYR_SCALE       (250.0f / 32768.0f)
#define ICM_TEMP_SCALE      (1.0f / 326.8f)
#define ICM_TEMP_OFFSET     25.0f

#define ICM_SAMPLE_MS_DEF   20u     /* 默认采样周期 */
#define ICM_SAMPLE_MS_MIN   2u
#define ICM_SAMPLE_MS_MAX   1000u

#define ICM_PROBE_TRY       2u      /* 每个地址探测次数：软件 I2C 偶发拉低 */
#define ICM_BUS_TRY         3u      /* 初始化阶段读写重试次数（一次性开销） */
#define ICM_FAIL_MAX        3u      /* 连续失败多少次判 i2c_err */
#define ICM_OK_MAX          2u      /* 恢复期连续成功多少次判 ready */
#define ICM_RETRY_FAST_MS   3u      /* 失败后补采间隔 */
#define ICM_RETRY_MS        500u    /* i2c_err 后的降频重试间隔 */
#define ICM_RECOVER_MS      50u     /* 恢复期第二次确认的间隔 */

#define ICM_INFO_LEN        48u

/* ==================== 内部状态 ==================== */

typedef enum
{
    ICM_ST_OFF = 0,     /* 还没初始化 */
    ICM_ST_READY,       /* 已配置，采样正常 */
    ICM_ST_I2CERR,      /* 总线读写失败 */
    ICM_ST_NOCHIP,      /* 地址无应答 / 型号不认识 */
    ICM_ST_CFGERR       /* 配置回读与写入不一致 */
} icm_state_t;

static icm_state_t s_state = ICM_ST_OFF;
static uint8_t     s_addr;          /* 命中的 7 位地址，0 = 未探测 */
static uint8_t     s_whoami;        /* 0x75 原始值 */
static const char *s_model = "unknown";
static char        s_info[ICM_INFO_LEN];
static uint16_t    s_sample_ms = ICM_SAMPLE_MS_DEF;
static uint32_t    s_t_sample;
static uint8_t     s_fail_cnt;
static uint8_t     s_ok_cnt;
static bool        s_have_data;
static ICM20608_Data s_data;

/* ==================== 内部工具 ==================== */

/**
  * 函    数：把大端两字节拼成有符号 16 位
  * 参    数：p 指向高低字节
  * 返 回 值：-32768 ~ 32767
  */
static int16_t s_be16(const uint8_t *p)
{
    uint16_t u = (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);

    return (int16_t)((u & 0x8000u) ? ((int32_t)u - 65536) : ((int32_t)u));
}

/**
  * 函    数：浮点转两位小数定点字符串（nano 库没有浮点格式化）
  * 参    数：dst 输出缓冲；cap 缓冲长度，至少 12；v 数值
  * 返 回 值：无
  */
static void s_fmt2(char *dst, uint8_t cap, float v)
{
    char    tmp[12];
    int32_t x;
    int32_t ip;
    int32_t fp;
    uint8_t n = 0u;
    uint8_t i = 0u;
    bool    neg;

    if ((dst == 0) || (cap < 12u))
    {
        if ((dst != 0) && (cap > 0u))
        {
            dst[0] = '\0';
        }
        return;
    }

    x = (int32_t)(v * 100.0f + ((v >= 0.0f) ? 0.5f : -0.5f));
    neg = (x < 0);
    if (neg)
    {
        x = -x;
    }
    ip = x / 100;
    fp = x % 100;

    do
    {
        tmp[n++] = (char)('0' + (char)(ip % 10));
        ip /= 10;
    } while ((ip > 0) && (n < 8u));

    if (neg)
    {
        dst[i++] = '-';
    }
    while (n > 0u)
    {
        dst[i++] = tmp[--n];
    }
    dst[i++] = '.';
    dst[i++] = (char)('0' + (char)(fp / 10));
    dst[i++] = (char)('0' + (char)(fp % 10));
    dst[i] = '\0';
}

/**
  * 函    数：带重试的寄存器读
  * 参    数：reg 起始寄存器；buf/len 目的缓冲；tries 最多尝试次数
  * 返 回 值：true = 某次成功
  */
static bool s_rd(uint8_t reg, uint8_t *buf, uint16_t len, uint8_t tries)
{
    uint8_t i;

    if (s_addr == 0u)
    {
        return false;
    }
    for (i = 0u; i < tries; i++)
    {
        if (I2C2_ReadReg(s_addr, reg, buf, len) == 0)
        {
            return true;
        }
    }
    return false;
}

/**
  * 函    数：带重试的单寄存器写
  * 参    数：reg 寄存器；val 写入值；tries 最多尝试次数
  * 返 回 值：true = 某次成功
  */
static bool s_wr8(uint8_t reg, uint8_t val, uint8_t tries)
{
    uint8_t i;

    if (s_addr == 0u)
    {
        return false;
    }
    for (i = 0u; i < tries; i++)
    {
        if (I2C2_WriteReg(s_addr, reg, &val, 1u) == 0)
        {
            return true;
        }
    }
    return false;
}

/**
  * 函    数：探测总线上的两个候选地址，记住命中的那个
  * 参    数：无
  * 返 回 值：true = 找到器件
  */
static bool s_find_addr(void)
{
    static const uint8_t cand[2] = {ICM_ADDR_PRIMARY, ICM_ADDR_ALT};
    uint8_t i;
    uint8_t k;

    for (i = 0u; i < 2u; i++)
    {
        for (k = 0u; k < ICM_PROBE_TRY; k++)
        {
            if (I2C2_Probe(cand[i]) == 0)
            {
                s_addr = cand[i];
                return true;
            }
        }
    }
    return false;
}

/**
  * 函    数：写「型号 + 地址 + WHO_AM_I」信息串
  * 参    数：无
  * 返 回 值：无
  */
static void s_info_ok(void)
{
    (void)snprintf(s_info, sizeof(s_info), "%s addr=0x%02X id=0x%02X",
                   s_model, (unsigned)s_addr, (unsigned)s_whoami);
}

/**
  * 函    数：写错误信息串（英文短语，CLI 一行显示）
  * 参    数：what 说明
  * 返 回 值：无
  */
static void s_info_err(const char *what)
{
    (void)snprintf(s_info, sizeof(s_info), "%s", what);
}

/* ==================== 采样 ==================== */

/**
  * 函    数：立刻读一次 14 字节并换算
  * 参    数：无
  * 返 回 值：true = 成功；false = 总线失败（已置 i2c_err 信息）
  */
bool Icm_SampleNow(void)
{
    uint8_t b[ICM_RAW_LEN];

    if (s_addr == 0u)
    {
        return false;
    }
    if (!s_rd(ICM_REG_ACCEL_XOUT_H, b, ICM_RAW_LEN, 1u))
    {
        s_info_err("i2c_err: read 0x3B");
        return false;
    }

    s_data.ax = s_be16(&b[0]);
    s_data.ay = s_be16(&b[2]);
    s_data.az = s_be16(&b[4]);
    s_data.temp_raw = s_be16(&b[6]);
    s_data.gx = s_be16(&b[8]);
    s_data.gy = s_be16(&b[10]);
    s_data.gz = s_be16(&b[12]);

    s_data.ax_g = (float)s_data.ax * ICM_ACC_SCALE;
    s_data.ay_g = (float)s_data.ay * ICM_ACC_SCALE;
    s_data.az_g = (float)s_data.az * ICM_ACC_SCALE;
    s_data.gx_dps = (float)s_data.gx * ICM_GYR_SCALE;
    s_data.gy_dps = (float)s_data.gy * ICM_GYR_SCALE;
    s_data.gz_dps = (float)s_data.gz * ICM_GYR_SCALE;
    s_data.temp_c = (float)s_data.temp_raw * ICM_TEMP_SCALE + ICM_TEMP_OFFSET;

    s_have_data = true;
    return true;
}

/* ==================== 初始化 ==================== */

/**
  * 函    数：探测器件并完成复位与量程配置
  * 参    数：无
  * 返 回 值：0 = 成功；负 = 错误码
  */
int Icm_Init(void)
{
    uint8_t id = 0u;
    uint8_t chk[4];

    I2C2_Init();                    /* 软件 I2C 引脚配置，重复调用无副作用 */

    s_state = ICM_ST_OFF;
    s_addr = 0u;
    s_whoami = 0u;
    s_model = "unknown";
    s_have_data = false;
    s_fail_cnt = 0u;
    s_ok_cnt = 0u;
    s_data = (ICM20608_Data){0};
    s_info_err("init");

    if (!s_find_addr())
    {
        s_state = ICM_ST_NOCHIP;
        s_info_err("no ack at 0x68/0x69");
        return ICM_ERR_NOCHIP;
    }

    if (!s_rd(ICM_REG_WHO_AM_I, &id, 1u, ICM_BUS_TRY))
    {
        s_state = ICM_ST_I2CERR;
        s_info_err("i2c_err: read 0x75");
        return ICM_ERR_I2C;
    }
    s_whoami = id;

    switch (id)
    {
        case 0xAFu: s_model = "icm20608"; break;
        case 0x12u: s_model = "icm20602"; break;
        case 0x70u: s_model = "mpu6500";  break;
        default:
            s_state = ICM_ST_NOCHIP;
            (void)snprintf(s_info, sizeof(s_info), "id=0x%02X not supported",
                           (unsigned)id);
            return ICM_ERR_ID;
    }

    /* 软复位 → 等 100ms；这是本模块唯一一次忙等，只在上电阶段发生 */
    if (!s_wr8(ICM_REG_PWR_MGMT_1, 0x80u, ICM_BUS_TRY))
    {
        s_state = ICM_ST_I2CERR;
        s_info_err("i2c_err: reset 0x6B");
        return ICM_ERR_I2C;
    }
    Delay_Ms(ICM_RESET_WAIT_MS);

    if (!s_wr8(ICM_REG_PWR_MGMT_1, 0x01u, ICM_BUS_TRY) ||    /* 唤醒，时钟 PLL */
        !s_wr8(ICM_REG_ACCEL_CONFIG, 0x00u, ICM_BUS_TRY) ||  /* ±2g */
        !s_wr8(ICM_REG_GYRO_CONFIG, 0x00u, ICM_BUS_TRY) ||   /* ±250°/s */
        !s_wr8(ICM_REG_SMPLRT_DIV, 0x04u, ICM_BUS_TRY) ||    /* 1kHz/5 */
        !s_wr8(ICM_REG_CONFIG, 0x03u, ICM_BUS_TRY) ||        /* DLPF 44/42Hz */
        !s_wr8(ICM_REG_FIFO_EN, 0x00u, ICM_BUS_TRY))         /* 关 FIFO */
    {
        s_state = ICM_ST_I2CERR;
        s_info_err("i2c_err: cfg write");
        return ICM_ERR_I2C;
    }

    /* 回读 0x19~0x1C 校验：只比可写位，避免克隆片把保留位读成 1 */
    if (!s_rd(ICM_REG_SMPLRT_DIV, chk, 4u, ICM_BUS_TRY))
    {
        s_state = ICM_ST_I2CERR;
        s_info_err("i2c_err: cfg readback");
        return ICM_ERR_I2C;
    }
    if ((chk[0] != 0x04u) || ((chk[1] & 0x07u) != 0x03u) ||
        ((chk[2] & 0x18u) != 0x00u) || ((chk[3] & 0x18u) != 0x00u))
    {
        s_state = ICM_ST_CFGERR;
        (void)snprintf(s_info, sizeof(s_info), "cfg 0x19..1C=%02X,%02X,%02X,%02X",
                       (unsigned)chk[0], (unsigned)chk[1],
                       (unsigned)chk[2], (unsigned)chk[3]);
        return ICM_ERR_CFG;
    }

    s_state = ICM_ST_READY;
    s_info_ok();
    Timer_Reset(&s_t_sample);

    if (!Icm_SampleNow())
    {
        s_fail_cnt = 1u;            /* 首采失败计入次数，Task 下一拍补采 */
    }
    return ICM_OK;
}

/**
  * 函    数：非阻塞采样任务，主循环每圈调用
  * 参    数：无
  * 返 回 值：无
  */
void Icm_Task(void)
{
    uint32_t period;

    if ((s_state != ICM_ST_READY) && (s_state != ICM_ST_I2CERR))
    {
        return;
    }

    period = (s_state == ICM_ST_READY) ? (uint32_t)s_sample_ms : (uint32_t)ICM_RETRY_MS;
    if (!Timer_Expired(&s_t_sample, period))
    {
        return;
    }

    if (Icm_SampleNow())
    {
        s_fail_cnt = 0u;
        if (s_state == ICM_ST_I2CERR)
        {
            s_ok_cnt++;
            if (s_ok_cnt >= ICM_OK_MAX)
            {
                s_ok_cnt = 0u;
                s_state = ICM_ST_READY;
                s_info_ok();
            }
            else if (ICM_RETRY_MS > ICM_RECOVER_MS)
            {
                /* 恢复期不等满 500ms，缩短到 50ms 再确认一次 */
                s_t_sample = Board_Millis() - (uint32_t)(ICM_RETRY_MS - ICM_RECOVER_MS);
            }
        }
        return;
    }

    s_ok_cnt = 0u;
    if (s_fail_cnt < ICM_FAIL_MAX)
    {
        s_fail_cnt++;
    }
    if (s_fail_cnt >= ICM_FAIL_MAX)
    {
        s_state = ICM_ST_I2CERR;    /* 下一拍自动降频到 ICM_RETRY_MS */
        return;
    }
    if ((s_state == ICM_ST_READY) && (s_sample_ms > ICM_RETRY_FAST_MS))
    {
        /* 把节拍基准前推，3ms 后补采一次，不阻塞也不占满一个采样周期 */
        s_t_sample = Board_Millis() - (uint32_t)((uint32_t)s_sample_ms - ICM_RETRY_FAST_MS);
    }
}

/* ==================== 查询接口 ==================== */

/**
  * 函    数：器件是否可用
  * 参    数：无
  * 返 回 值：true = ready
  */
bool Icm_Ready(void)
{
    return (s_state == ICM_ST_READY);
}

/**
  * 函    数：状态短字符串
  * 参    数：无
  * 返 回 值：静态字符串
  */
const char *Icm_StateStr(void)
{
    switch (s_state)
    {
        case ICM_ST_READY:  return "ready";
        case ICM_ST_I2CERR: return "i2c_err";
        case ICM_ST_NOCHIP: return "no_chip";
        case ICM_ST_CFGERR: return "cfg_err";
        case ICM_ST_OFF:
        default:            return "off";
    }
}

/**
  * 函    数：最近一次探测/错误的信息
  * 参    数：无
  * 返 回 值：静态字符串
  */
const char *Icm_Info(void)
{
    return s_info;
}

/**
  * 函    数：WHO_AM_I 原始值
  * 参    数：无
  * 返 回 值：0 = 还没读到
  */
uint8_t Icm_WhoAmI(void)
{
    return s_whoami;
}

/**
  * 函    数：取最近一次采样（不触发 I2C 读）
  * 参    数：out 输出结构
  * 返 回 值：true = 有过一次成功采样
  */
bool Icm_Read(ICM20608_Data *out)
{
    if (out == 0)
    {
        return false;
    }
    *out = s_data;
    return s_have_data;
}

/**
  * 函    数：设置采样周期
  * 参    数：ms 周期，毫秒
  * 返 回 值：无
  */
void Icm_SetSampleMs(uint16_t ms)
{
    if (ms < ICM_SAMPLE_MS_MIN)
    {
        ms = ICM_SAMPLE_MS_MIN;
    }
    if (ms > ICM_SAMPLE_MS_MAX)
    {
        ms = ICM_SAMPLE_MS_MAX;
    }
    s_sample_ms = ms;
}

/* ==================== 自检 ==================== */

/**
  * 函    数：自检：器件在线则打印 WHO_AM_I 与换算结果
  * 参    数：无
  * 返 回 值：0 = 通过；负 = 错误码
  */
int Icm_SelfTest(void)
{
    ICM20608_Data d;
    char ax[12];
    char ay[12];
    char az[12];
    char gx[12];
    char gy[12];
    char gz[12];
    char tc[12];
    char line[100];

    if (s_state != ICM_ST_READY)
    {
        Uart_Printf(UART_Debug, "[ICM] self-test: not ready (%s, %s)\r\n",
                    Icm_StateStr(), Icm_Info());
        return (s_state == ICM_ST_NOCHIP) ? ICM_ERR_NOCHIP : ICM_ERR_I2C;
    }

    if (!Icm_SampleNow() || !Icm_Read(&d))
    {
        Uart_Printf(UART_Debug, "[ICM] self-test: sample fail (%s)\r\n", Icm_Info());
        return ICM_ERR_I2C;
    }

    if ((d.ax == 0) && (d.ay == 0) && (d.az == 0) && (d.temp_raw == 0))
    {
        Uart_Printf(UART_Debug, "[ICM] self-test: all data zero, no output\r\n");
        return ICM_ERR_DATA;
    }

    s_fmt2(ax, (uint8_t)sizeof(ax), d.ax_g);
    s_fmt2(ay, (uint8_t)sizeof(ay), d.ay_g);
    s_fmt2(az, (uint8_t)sizeof(az), d.az_g);
    s_fmt2(gx, (uint8_t)sizeof(gx), d.gx_dps);
    s_fmt2(gy, (uint8_t)sizeof(gy), d.gy_dps);
    s_fmt2(gz, (uint8_t)sizeof(gz), d.gz_dps);
    s_fmt2(tc, (uint8_t)sizeof(tc), d.temp_c);

    (void)snprintf(line, sizeof(line), "[ICM] %s id=0x%02X @0x%02X",
                   s_model, (unsigned)s_whoami, (unsigned)s_addr);
    Uart_Printf(UART_Debug, "%s\r\n", line);

    (void)snprintf(line, sizeof(line), "[ICM] raw a=(%d,%d,%d) g=(%d,%d,%d) t=%d",
                   (int)d.ax, (int)d.ay, (int)d.az,
                   (int)d.gx, (int)d.gy, (int)d.gz, (int)d.temp_raw);
    Uart_Printf(UART_Debug, "%s\r\n", line);

    (void)snprintf(line, sizeof(line), "[ICM] a=(%s,%s,%s) dps=(%s,%s,%s) t=%s C",
                   ax, ay, az, gx, gy, gz, tc);
    Uart_Printf(UART_Debug, "%s\r\n", line);

    return ICM_OK;
}
