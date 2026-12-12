/**
  * Modbus RTU 主站实现，只做 0x03 读保持寄存器。
  * 分五段：CRC → 错误码转文字 → 组帧 → 校验解析 → 非阻塞状态机 → 自检。
  *
  * 移植说明（2026-12-08，从 template_c8t6 搬到 ZET6_Project）：
  *   1. 头文件 uart.h → uart_app.h，通道名 UART_3 → UART_Modbus（挂 UART4）；
  *   2. 去掉 board_config.h 与 Board_Rs485_De() 两处依赖 —— 赛板 MAX13487 与
  *      手上的 TTL 转 485 模块都是自动收发切换，没有 DE 脚要控。
  *      除这两处外，CRC / 组帧 / 校验 / 状态机逻辑一个字没动（模板里已实机验证）。
  */
#include "modbus_rtu.h"
#include "board.h"          /* Board_Millis / Timer_Expired：Middle 层不直接碰 HAL */
#include <string.h>
#if (MB_DEBUG_PRINT != 0)
#include <stdio.h>          /* printf → _write → 日志口 USART2 */
#endif

/* 应答最长 3 + 32 + 2 = 37 字节，64 够用 */
#define MB_RESP_MAX     64U

/**
  * 函    数：计算 Modbus 的 CRC16 校验值
  * 参    数：buf 数据首址；len 字节数（不含 CRC 本身）
  * 返 回 值：16 位 CRC，发送时低字节在前
  *
  * 写法：右移 + 反转多项式 0xA001（即 0x8005 的位反转）。
  *       教科书上常写「多项式 0x8005」，那是左移写法的参数；这里循环体是
  *       crc >> 1，所以必须配 0xA001。两者混搭的结果是校验值一个都不对，
  *       而帧长、字段全都正常——现象极具迷惑性，最容易被误判成接线问题。
  */
uint16_t Modbus_CRC16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t  j;

    if (buf == NULL) { return 0U; }

    for (i = 0U; i < len; i++)
    {
        crc ^= (uint16_t)buf[i];
        for (j = 0U; j < 8U; j++)
        {
            if ((crc & 0x0001U) != 0U)
            {
                crc = (uint16_t)((crc >> 1) ^ 0xA001U);
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/**
  * 函    数：把返回码转成能上屏的短字符串
  * 参    数：code 返回码，见 modbus_rtu.h
  * 返 回 值：固定短字符串，直接上屏，不占 RAM
  *
  * 关键是把 NO RESP 和 CRC/FRAME 分开——一个是「压根没收到」，
  * 一个是「收到了但对不上」，排查方向完全不同。
  */
const char *Modbus_ErrStr(int code)
{
    switch (code)
    {
        case MB_OK:              return "OK";
        case MB_ERR_PARAM:       return "PARAM";
        case MB_ERR_TIMEOUT:     return "NO RESP";
        case MB_ERR_CRC:         return "CRC/FRAME";
        case MB_ERR_EXCEPTION:   return "EXCEPTION";
        default:                 return "UNKNOWN";
    }
}

/**
  * 函    数：组一帧 0x03 读保持寄存器的请求
  * 参    数：buf 输出缓冲（至少 8 字节）；reg 起始寄存器地址；num 寄存器个数
  * 返 回 值：帧长，固定 8
  *
  * 0x03 请求的结构固定：地址 1 + 功能码 1 + 起始地址 2 + 个数 2 + CRC 2，
  * 多字节字段全部高字节在前（大端），只有 CRC 是低字节在前。
  */
static uint16_t mb_build_req(uint8_t *buf, uint16_t reg, uint16_t num)
{
    uint16_t crc;

    buf[0] = MB_SLAVE_ADDR;
    buf[1] = 0x03U;
    buf[2] = (uint8_t)(reg >> 8);
    buf[3] = (uint8_t)(reg & 0xFFU);
    buf[4] = (uint8_t)(num >> 8);
    buf[5] = (uint8_t)(num & 0xFFU);
    crc    = Modbus_CRC16(buf, 6U);
    buf[6] = (uint8_t)(crc & 0xFFU);       /* 低字节先发 */
    buf[7] = (uint8_t)(crc >> 8);
    return 8U;
}

/**
  * 函    数：校验并解析从站应答帧
  * 参    数：req 原始请求帧（比对从站地址用）；rsp 收到的应答帧；
  *           n 应答字节数；regs 输出，最多 num 个；num 期望的寄存器个数
  * 返 回 值：MB_OK / MB_ERR_TIMEOUT / MB_ERR_CRC / MB_ERR_EXCEPTION
  *
  * 纯函数，自检和运行时共用。六个检查的顺序不能调：
  *   1  长度 < 5          半帧，当没收到，不算 CRC 错
  *   2  CRC16             干扰、波特率不对、接线问题
  *   3  从站地址          收到的不是问我们的
  *   4  功能码 & 0x80     从站在报错（0x83 + 错误码，整帧只有 5 字节）
  *   5  功能码 == 0x03    帧错位
  *   6  字节数 == num×2   应答长度和请求对不上
  *
  * 第 4 步必须先于第 5 步：异常帧的功能码是 0x83，若先判「== 0x03」，
  * 异常帧会直接掉进 CRC 错分支，现场就会去查线、查波特率，
  * 而真实原因是从站拒绝了这次请求（比如寄存器地址不存在）。
  */
static int mb_parse_resp(const uint8_t *req, const uint8_t *rsp, uint16_t n,
                         uint16_t *regs, uint8_t num)
{
    uint16_t crc;
    uint8_t  i;

    /* 1 */
    if (n < 5U)                     { return MB_ERR_TIMEOUT; }

    /* 2 */
    crc = Modbus_CRC16(rsp, (uint16_t)(n - 2U));
    if (((uint8_t)(crc & 0xFFU) != rsp[n - 2U]) ||
        ((uint8_t)(crc >> 8)     != rsp[n - 1U]))
    {
        return MB_ERR_CRC;
    }

    /* 3 */
    if (rsp[0] != req[0])           { return MB_ERR_CRC; }

    /* 4 */
    if ((rsp[1] & 0x80U) != 0U)     { return MB_ERR_EXCEPTION; }

    /* 5 */
    if (rsp[1] != 0x03U)            { return MB_ERR_CRC; }

    /* 6 */
    if (rsp[2] != (uint8_t)(num * 2U)) { return MB_ERR_CRC; }

    /* 寄存器是大端，两字节拼一个 */
    for (i = 0U; i < num; i++)
    {
        regs[i] = (uint16_t)(((uint16_t)rsp[3U + i * 2U] << 8) | rsp[4U + i * 2U]);
    }
    return MB_OK;
}

/**
  * 函    数：把寄存器原始值换算成温度、湿度、光照
  * 参    数：which 0 = 温湿度，1 = 光照；regs 寄存器数组；out 输出结构体
  * 返 回 值：无
  *
  * 换算系数全部来自任务书那张驱动命令表，抄错任何一个，
  * 数值会差 10 倍，但帧和 CRC 全对，很容易误判成传感器坏了：
  *   温度 252 → 25.2 ℃        uint16 / 10
  *   湿度 541 → 54.1 %RH       uint16 / 10
  *   光照 0x0002B051 → 176209 Lux   两个寄存器拼 uint32，不放大
  */
static void mb_apply(uint8_t which, const uint16_t *regs, mb_data_t *out)
{
    if (which == 0U)
    {
        /* 温度按 int16 符号扩展（例程 sensor.c:233-235 同样处理），
           否则 0℃ 以下会被当成 6000+ 的大数。湿度保持无符号。 */
#if MB_SWAP_TH
        out->humi = (float)regs[0] / 10.0f;
        out->temp = (float)((int16_t)regs[1]) / 10.0f;
#else
        out->temp = (float)((int16_t)regs[0]) / 10.0f;
        out->humi = (float)regs[1] / 10.0f;
#endif
    }
    else
    {
        out->lux = ((uint32_t)regs[0] << 16) | (uint32_t)regs[1];
    }
    out->ok_cnt++;
    out->last_err = MB_OK;

#if (MB_DEBUG_PRINT != 0)
    /* 只打整数，不碰 %.1f —— 浮点格式化会把 newlib 那套软浮点拖进来，
       FLASH 要多几 KB，这点空间不值得为一句日志花。 */
    {
        int32_t t10 = (int32_t)(out->temp * 10.0f + 0.5f);
        int32_t h10 = (int32_t)(out->humi * 10.0f + 0.5f);

        if(which == 0U)
        {
            printf("[MB] ok=%lu raw0=%u raw1=%u -> T%d.%d H%d.%d\r\n",
                   (unsigned long)out->ok_cnt,
                   (unsigned)regs[0], (unsigned)regs[1],
                   (int)(t10 / 10), (int)(t10 % 10),
                   (int)(h10 / 10), (int)(h10 % 10));
        }
        else
        {
            printf("[MB] lux raw0=%u raw1=%u -> %lu\r\n",
                   (unsigned)regs[0], (unsigned)regs[1],
                   (unsigned long)out->lux);
        }
    }
#endif
}

/* 最近一次成功的采集结果。失败时不覆盖，上报能拿到上一个好值 */
static mb_data_t s_data;

/**
  * 函    数：取最近一次成功采集的数据
  * 参    数：无
  * 返 回 值：最近一次成功采集的数据指针
  */
const mb_data_t *Modbus_Data(void)
{
    return &s_data;
}

/* ==================== 非阻塞状态机 ==================== */
#if MB_ENABLE

typedef enum { MB_ST_IDLE = 0, MB_ST_WAIT } mb_state_e;

/* 状态机运行时数据，全局只有一份 */
static struct
{
    mb_state_e state;        /* IDLE = 等下一轮；WAIT = 已发请求，等应答 */
    uint32_t   poll_tick;    /* 本轮发起时刻，Timer_Expired 的基准 */
    uint32_t   last_rx;      /* 最近收到字节的时刻，T3.5 和超时都看它 */
    uint8_t    req[8];       /* 当前请求帧，解析应答时要拿它比对从站地址 */
    uint8_t    rsp[MB_RESP_MAX];
    uint16_t   rsp_len;
    uint8_t    which;        /* 0 = 温湿度，1 = 光照，交替轮询 */
} s_mb;

/**
  * 函    数：Modbus 主站轮询
  * 参    数：无
  * 返 回 值：无
  *
  * 两个状态，每次进函数只做一件事：
  *   IDLE —— 到点就发一帧请求，发完立刻 return，不等应答
  *   WAIT —— 把串口里的字节搬进缓冲，按 T3.5 静默判一帧结束
  * 单个请求最多花几十微秒。写成「发完死等 300ms」也能跑，
  * 但主循环里还挂着 LoRa 上报，死等会让心跳一起抖。
  */
void Modbus_Poll(void)
{
    uint16_t regs[2] = { 0U, 0U };
    uint16_t got;
    int      ret;

    if (s_mb.state == MB_ST_IDLE)
    {
        if (!Timer_Expired(&s_mb.poll_tick, MB_POLL_MS)) { return; }

        /* which 决定这一轮读哪一组寄存器。
           只有温湿度时固定 0，不做交替 —— 否则会去读根本不存在的 0x0002，
           每两轮就有一轮等满 300ms 超时，err_cnt 一直涨。 */
#if MB_HAS_LIGHT
        s_mb.which = (uint8_t)(s_mb.which ^ 1U);     /* 温湿度 / 光照交替 */
#else
        s_mb.which = 0U;                             /* 只有温湿度：每轮都读同一组 */
#endif
        (void)mb_build_req(s_mb.req,
                           (s_mb.which == 0U) ? MB_REG_TEMP_HUM : MB_REG_LIGHT,
                           2U);

        Uart_FlushRx(MB_UART_CH);      /* 丢掉上一帧残渣 */

        /* 移植说明：原来这里前后各有一句 Board_Rs485_De(1/0) 控制方向脚，
           已删除 —— 赛板 MAX13487 与 TTL 转 485 模块都是自动收发切换。
           以后若换成需要手动 DE 的收发器，在这两行之间补一次 GPIO 翻转。 */
        Uart_Write(MB_UART_CH, s_mb.req, 8U);

#if MB_DISCARD_ECHO
        /* 半双工 485 上，接收端只要在发送期间没静音，就会把自己的请求帧听回来。
           不丢掉这段回声，解析时就会把「自己的请求」当成应答前缀，永远报 CRC/FRAME。
           注意这个开关独立于有没有 DE 脚：自动方向的模块同样会有回声。
           时序安全：从站按 T3.5 规范至少要等约 4ms 才回，这里紧接着清不会误伤应答。 */
        Uart_FlushRx(MB_UART_CH);
#endif

        s_mb.rsp_len = 0U;
        s_mb.last_rx = Board_Millis();
        s_mb.state   = MB_ST_WAIT;
        return;                         /* 发完立刻走，不等应答 */
    }

    /* WAIT：能取多少取多少，一次 Uart_Read 把可用字节全搬进来。
       缓冲满了就不再读——让 last_rx 停在填满那一刻，否则从站一直吐字节
       会把超时不断刷新，状态机永远出不来。 */
    if (s_mb.rsp_len < MB_RESP_MAX)
    {
        got = Uart_Read(MB_UART_CH,
                        &s_mb.rsp[s_mb.rsp_len],
                        (uint16_t)(MB_RESP_MAX - s_mb.rsp_len));
        if (got > 0U)
        {
            s_mb.rsp_len = (uint16_t)(s_mb.rsp_len + got);
            s_mb.last_rx = Board_Millis();
        }
    }

    /* T3.5 静默 = 一帧结束 */
    if ((s_mb.rsp_len > 0U) &&
        ((Board_Millis() - s_mb.last_rx) >= MB_T35_MS))
    {
        ret = mb_parse_resp(s_mb.req, s_mb.rsp, s_mb.rsp_len, regs, 2U);
        if (ret == MB_OK)
        {
            mb_apply(s_mb.which, regs, &s_data);
        }
        else
        {
            s_data.err_cnt++;
            s_data.last_err = ret;
        }
        s_mb.state = MB_ST_IDLE;
        return;
    }

    /* 整体超时：丢这一轮，别把状态机卡死 */
    if ((Board_Millis() - s_mb.last_rx) >= MB_TIMEOUT_MS)
    {
        s_data.err_cnt++;
        s_data.last_err = MB_ERR_TIMEOUT;
        s_mb.state = MB_ST_IDLE;
    }
}

#else

/**
  * 函    数：Modbus 主站轮询（空实现）
  * 参    数：无
  * 返 回 值：无
  * 说    明：MB_ENABLE = 0 时的空实现，调用方不用加条件编译。
  */
void Modbus_Poll(void)
{
}

#endif

/**
  * 函    数：用任务书四条帧做上电自检
  * 参    数：无
  * 返 回 值：0 = 全过；非 0 = 第几项失败
  *              1 温湿度请求帧    2 光照请求帧    3 温湿度应答解析
  *              4 寄存器值        5 温度换算      6 湿度换算
  *              7 光照应答解析    8 光照换算
  *
  * 四条帧取自任务书第 9 页，逐字节比对，全程不碰串口，上电就能跑。
  * 它的价值在现场：没接传感器时，自检通过就说明组帧、CRC、解包、换算
  * 四段代码都是对的，那收不到数据只可能是接线或从站配置。
  */
int Modbus_SelfTest(void)
{
    static const uint8_t k_req_th[]   = { 0x01,0x03,0x00,0x00,0x00,0x02,0xC4,0x0B };
    static const uint8_t k_rsp_th[]   = { 0x01,0x03,0x04,0x00,0xFC,0x02,0x1D,0xFB,0x6A };
    static const uint8_t k_req_lt[]   = { 0x01,0x03,0x00,0x02,0x00,0x02,0x65,0xCB };
    static const uint8_t k_rsp_lt[]   = { 0x01,0x03,0x04,0x00,0x02,0xB0,0x51,0xEF,0xCF };

    uint8_t  buf[8];
    uint16_t regs[2];
    mb_data_t t;

    /* 组帧：算出来的请求帧必须和任务书给的一模一样 */
    (void)mb_build_req(buf, MB_REG_TEMP_HUM, 2U);
    if (memcmp(buf, k_req_th, 8U) != 0) { return 1; }

    (void)mb_build_req(buf, MB_REG_LIGHT, 2U);
    if (memcmp(buf, k_req_lt, 8U) != 0) { return 2; }

    /* 解析：拿任务书的应答帧喂进去，看能不能正确解出寄存器 */
    (void)mb_build_req(buf, MB_REG_TEMP_HUM, 2U);
    if (mb_parse_resp(buf, k_rsp_th, sizeof(k_rsp_th), regs, 2U) != MB_OK) { return 3; }
    if ((regs[0] != 252U) || (regs[1] != 541U)) { return 4; }

    /* 换算：252 → 25.2、541 → 54.1
       这两项验的是「除以 10 有没有算对」，不是「哪个字段是温度」。
       字段归属由 MB_SWAP_TH 决定，所以期望值跟着开关走 ——
       否则换一台顺序相反的变送器，自检会误报 FAIL，把配置问题
       伪装成算术问题，反而更难查。 */
    memset(&t, 0, sizeof(t));
    mb_apply(0U, regs, &t);
#if MB_SWAP_TH
    if ((t.humi < 25.19f) || (t.humi > 25.21f)) { return 5; }
    if ((t.temp < 54.09f) || (t.temp > 54.11f)) { return 6; }
#else
    if ((t.temp < 25.19f) || (t.temp > 25.21f)) { return 5; }
    if ((t.humi < 54.09f) || (t.humi > 54.11f)) { return 6; }
#endif

    /* 光照：两个寄存器拼 uint32，且不放大 */
    (void)mb_build_req(buf, MB_REG_LIGHT, 2U);
    if (mb_parse_resp(buf, k_rsp_lt, sizeof(k_rsp_lt), regs, 2U) != MB_OK) { return 7; }
    memset(&t, 0, sizeof(t));
    mb_apply(1U, regs, &t);
    if (t.lux != 176209UL) { return 8; }

    return 0;
}
