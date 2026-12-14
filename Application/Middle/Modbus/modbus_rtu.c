/**
  * Modbus RTU 主站（多从站 / 0x03 读 / 0x10 写 / 非阻塞）
  *
  * 实现要点：
  *   1. 设备表驱动：每个从站一项（地址/寄存器/数量/周期/回调），轮询按周期到点触发；
  *   2. 写请求插队：继电器动作必须及时，0x10 队列优先于读轮询；
  *   3. 任一时刻只有一个事务：IDLE → 取任务 → Acquire 总线 → Send → WAIT → 收完/超时 → Release；
  *   4. 拿不到总线（电机在发 0xFA 帧）就下一轮再来，绝不忙等；
  *   5. 判帧/超时/回显全部交给 rs485_bus.c，这里只做帧级校验与解析。
  *
  * 自检覆盖官方 10 条请求帧（温湿度/光照/CO2/O2/气压/PM/继电器 DI/DO/COM0 开/关），
  * 字节与 CRC 都逐字节比对，用于无硬件环境下证明协议实现与官方一致。
  */
#include "modbus_rtu.h"
#include "board.h"
#include "uart_app.h"

#include <string.h>

#if MB_ENABLE

/* ==================== 内部状态 ==================== */

#define MB_WR_QUEUE     4U      /* 写请求队列深度（继电器连点不会丢） */
#define MB_WR_VALS_MAX  8U      /* 单次最多写 8 个寄存器 */

typedef enum
{
    MB_ST_IDLE = 0,
    MB_ST_WAIT              /* 已发帧，等应答 */
} mb_state_t;

typedef struct
{
    uint8_t       addr;
    uint16_t      reg;
    uint16_t      count;
    uint16_t      vals[MB_WR_VALS_MAX];
    mb_write_cb_t cb;
} mb_wr_t;

static mb_read_dev_t s_dev[MB_DEV_MAX];
static uint8_t       s_dev_n;
static uint32_t      s_dev_next[MB_DEV_MAX];     /* 下次轮询时刻 */
static uint32_t      s_dev_ok[MB_DEV_MAX];
static uint32_t      s_dev_err[MB_DEV_MAX];

static mb_wr_t       s_wrq[MB_WR_QUEUE];
static uint8_t       s_wr_head;
static uint8_t       s_wr_tail;
static uint8_t       s_wr_cnt;

static mb_state_t    s_st;
static uint8_t       s_req[96];
static uint16_t      s_req_len;
static uint8_t       s_cur_dev;                  /* 当前读设备索引 */
static bool          s_cur_is_write;
static mb_wr_t       s_cur_wr;
static uint8_t       s_rsp[MB_RESP_MAX];
static uint32_t      s_timeouts;

/* ==================== CRC / 组帧（纯函数） ==================== */

uint16_t Modbus_CRC16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t  b;

    if (buf == NULL)
    {
        return crc;
    }
    for (i = 0; i < len; i++)
    {
        crc ^= buf[i];
        for (b = 0; b < 8U; b++)
        {
            if (crc & 1U)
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

uint16_t Modbus_BuildReadReq(uint8_t *buf, uint8_t addr, uint16_t reg, uint16_t num)
{
    uint16_t crc;

    if (buf == NULL || num == 0U)
    {
        return 0;
    }
    buf[0] = addr;
    buf[1] = 0x03U;
    buf[2] = (uint8_t)(reg >> 8);
    buf[3] = (uint8_t)(reg & 0xFFU);
    buf[4] = (uint8_t)(num >> 8);
    buf[5] = (uint8_t)(num & 0xFFU);
    crc = Modbus_CRC16(buf, 6);
    buf[6] = (uint8_t)(crc & 0xFFU);       /* CRC 低字节先发 */
    buf[7] = (uint8_t)(crc >> 8);
    return 8;
}

uint16_t Modbus_BuildWriteReq(uint8_t *buf, uint8_t addr, uint16_t reg,
                              const uint16_t *vals, uint16_t count)
{
    uint16_t crc;
    uint16_t i;
    uint16_t n = 0;

    if (buf == NULL || vals == NULL || count == 0U || count > MB_WR_VALS_MAX)
    {
        return 0;
    }
    buf[n++] = addr;
    buf[n++] = 0x10U;
    buf[n++] = (uint8_t)(reg >> 8);
    buf[n++] = (uint8_t)(reg & 0xFFU);
    buf[n++] = (uint8_t)(count >> 8);
    buf[n++] = (uint8_t)(count & 0xFFU);
    buf[n++] = (uint8_t)(count * 2U);
    for (i = 0; i < count; i++)
    {
        buf[n++] = (uint8_t)(vals[i] >> 8);
        buf[n++] = (uint8_t)(vals[i] & 0xFFU);
    }
    crc = Modbus_CRC16(buf, n);
    buf[n++] = (uint8_t)(crc & 0xFFU);
    buf[n++] = (uint8_t)(crc >> 8);
    return n;
}

/* ==================== 应答校验（纯函数） ==================== */

int Modbus_ParseRead(const uint8_t *rsp, uint16_t n, uint8_t addr,
                     uint16_t count, const uint8_t **data, uint16_t *dlen)
{
    uint16_t crc;
    uint16_t need;

    if (rsp == NULL || data == NULL || dlen == NULL || count == 0U)
    {
        return MB_ERR_PARAM;
    }
    if (n < 5U)
    {
        return MB_ERR_TIMEOUT;               /* 太短：不是完整应答 */
    }
    crc = Modbus_CRC16(rsp, (uint16_t)(n - 2U));
    if ((rsp[n - 2U] != (uint8_t)(crc & 0xFFU)) || (rsp[n - 1U] != (uint8_t)(crc >> 8)))
    {
        return MB_ERR_CRC;
    }
    if (rsp[0] != addr)
    {
        return MB_ERR_CRC;                   /* 地址不符：串到别人的应答 */
    }
    if (rsp[1] == (uint8_t)(0x03U | 0x80U))
    {
        return MB_ERR_EXCEPTION;
    }
    if (rsp[1] != 0x03U)
    {
        return MB_ERR_CRC;
    }

    need = (uint16_t)(count * 2U);
    if (rsp[2] != (uint8_t)need)
    {
        return MB_ERR_CRC;                   /* 字节数不符：帧尾粘了别的数据 */
    }
    if (n != (uint16_t)(3U + need + 2U))
    {
        return MB_ERR_CRC;
    }
    *data = &rsp[3];
    *dlen = need;
    return MB_OK;
}

int Modbus_ParseWrite(const uint8_t *rsp, uint16_t n, uint8_t addr,
                      uint16_t reg, uint16_t count)
{
    uint16_t crc;

    if (rsp == NULL || count == 0U)
    {
        return MB_ERR_PARAM;
    }
    /* 异常应答只有 5 字节（addr|0x90|code|crcL|crcH），必须先单独判，
       否则 n<8 会把它报成"无应答"，写入异常永远显示 NO RESP。 */
    if (n == 5U)
    {
        crc = Modbus_CRC16(rsp, 3U);
        if ((rsp[3] != (uint8_t)(crc & 0xFFU)) || (rsp[4] != (uint8_t)(crc >> 8)) ||
            (rsp[0] != addr) || (rsp[1] != (uint8_t)(0x10U | 0x80U)))
        {
            return MB_ERR_CRC;
        }
        return MB_ERR_EXCEPTION;
    }
    /* 正常应答固定 8 字节；其余长度（含 7 字节半帧）一律按超时，交给上层重试 */
    if (n != 8U)
    {
        return MB_ERR_TIMEOUT;
    }
    crc = Modbus_CRC16(rsp, (uint16_t)(n - 2U));
    if ((rsp[n - 2U] != (uint8_t)(crc & 0xFFU)) || (rsp[n - 1U] != (uint8_t)(crc >> 8)))
    {
        return MB_ERR_CRC;
    }
    if (rsp[0] != addr)
    {
        return MB_ERR_CRC;
    }
    if (rsp[1] == (uint8_t)(0x10U | 0x80U))
    {
        return MB_ERR_EXCEPTION;
    }
    if (rsp[1] != 0x10U || n != 8U)
    {
        return MB_ERR_CRC;
    }
    if ((((uint16_t)rsp[2] << 8) | rsp[3]) != reg)
    {
        return MB_ERR_CRC;
    }
    if ((((uint16_t)rsp[4] << 8) | rsp[5]) != count)
    {
        return MB_ERR_CRC;
    }
    return MB_OK;
}

const char *Modbus_ErrStr(int code)
{
    switch (code)
    {
    case MB_OK:            return "OK";
    case MB_ERR_PARAM:     return "PARAM";
    case MB_ERR_TIMEOUT:   return "NO RESP";
    case MB_ERR_CRC:       return "CRC/FRAME";
    case MB_ERR_EXCEPTION: return "EXCEPTION";
    case MB_ERR_BUSY:      return "BUSY";
    default:               return "?";
    }
}

/* ==================== 设备表 ==================== */

int Modbus_Init(void)
{
    memset(s_dev, 0, sizeof(s_dev));
    memset(s_dev_next, 0, sizeof(s_dev_next));
    memset(s_dev_ok, 0, sizeof(s_dev_ok));
    memset(s_dev_err, 0, sizeof(s_dev_err));
    s_dev_n = 0;
    s_wr_head = 0;
    s_wr_tail = 0;
    s_wr_cnt = 0;
    s_st = MB_ST_IDLE;
    s_req_len = 0;
    s_cur_dev = 0;
    s_cur_is_write = false;
    s_timeouts = 0;
    return MB_OK;
}

int Modbus_AddDevice(const mb_read_dev_t *dev)
{
    if (dev == NULL || s_dev_n >= MB_DEV_MAX)
    {
        return MB_ERR_PARAM;
    }
    if (dev->count == 0U || dev->func != 0x03U)
    {
        return MB_ERR_PARAM;
    }
    s_dev[s_dev_n] = *dev;
    /* 上电错开一点，别让所有设备在同一毫秒一起排队 */
    s_dev_next[s_dev_n] = Board_Millis() + (uint32_t)s_dev_n * 10U;
    return (int)s_dev_n++;
}

void Modbus_SetEnabled(uint8_t dev_idx, bool en)
{
    if (dev_idx < s_dev_n)
    {
        s_dev[dev_idx].enabled = en;
    }
}

void Modbus_DevStats(uint8_t dev_idx, uint32_t *ok, uint32_t *err)
{
    if (dev_idx >= s_dev_n)
    {
        if (ok)  { *ok = 0; }
        if (err) { *err = 0; }
        return;
    }
    if (ok)  { *ok = s_dev_ok[dev_idx]; }
    if (err) { *err = s_dev_err[dev_idx]; }
}

bool Modbus_Busy(void)
{
    return (s_st != MB_ST_IDLE);
}

/* ==================== 写队列 ==================== */

bool Modbus_WriteRegs(uint8_t addr, uint16_t reg, const uint16_t *vals,
                      uint16_t count, mb_write_cb_t cb)
{
    uint8_t  slot;
    uint16_t i;

    if (vals == NULL || count == 0U || count > MB_WR_VALS_MAX)
    {
        return false;
    }
    if (s_wr_cnt >= MB_WR_QUEUE)
    {
        return false;
    }

    slot = s_wr_tail;
    s_wrq[slot].addr = addr;
    s_wrq[slot].reg = reg;
    s_wrq[slot].count = count;
    s_wrq[slot].cb = cb;
    for (i = 0; i < count; i++)
    {
        s_wrq[slot].vals[i] = vals[i];
    }
    s_wr_tail = (uint8_t)((s_wr_tail + 1U) % MB_WR_QUEUE);
    s_wr_cnt++;
    return true;
}

static void mb_pop_write(mb_wr_t *out)
{
    *out = s_wrq[s_wr_head];
    s_wr_head = (uint8_t)((s_wr_head + 1U) % MB_WR_QUEUE);
    s_wr_cnt--;
}

/* ==================== 事务 ==================== */

static void mb_finish(int result)
{
    Rs485Bus_Release(RS485_OWNER_MODBUS);
    s_st = MB_ST_IDLE;

    if (s_cur_is_write)
    {
        if (s_cur_wr.cb)
        {
            s_cur_wr.cb(result == MB_OK);
        }
        if (result != MB_OK)
        {
            s_timeouts++;
        }
    }
    else
    {
        if (result == MB_OK)
        {
            s_dev_ok[s_cur_dev]++;
        }
        else
        {
            s_dev_err[s_cur_dev]++;
            s_timeouts++;
        }
        /* 失败也要等到下个周期，避免立刻重试刷屏 */
        if (s_cur_dev < s_dev_n)
        {
            s_dev_next[s_cur_dev] = Board_Millis() + s_dev[s_cur_dev].period_ms;
        }
    }
}

static void mb_start_read(uint8_t idx)
{
    uint32_t now = Board_Millis();

    s_cur_dev = idx;
    s_cur_is_write = false;
    s_req_len = Modbus_BuildReadReq(s_req, s_dev[idx].addr, s_dev[idx].reg, s_dev[idx].count);
    if (s_req_len == 0U)
    {
        s_dev_next[idx] = now + s_dev[idx].period_ms;
        return;
    }
    if (!Rs485Bus_Acquire(RS485_OWNER_MODBUS))
    {
        return;                                  /* 下一轮再试，不占用总线 */
    }
    if (!Rs485Bus_Send(s_req, s_req_len, RS485_TIMEOUT_MS))
    {
        Rs485Bus_Release(RS485_OWNER_MODBUS);
        return;
    }
    s_st = MB_ST_WAIT;
}

static void mb_start_write(void)
{
    mb_pop_write(&s_cur_wr);
    s_cur_is_write = true;
    s_req_len = Modbus_BuildWriteReq(s_req, s_cur_wr.addr, s_cur_wr.reg,
                                     s_cur_wr.vals, s_cur_wr.count);
    if (s_req_len == 0U)
    {
        if (s_cur_wr.cb)
        {
            s_cur_wr.cb(false);
        }
        return;
    }
    if (!Rs485Bus_Acquire(RS485_OWNER_MODBUS))
    {
        /* 拿不到总线：把请求放回队首，下次再试（深度 4，最多等几个周期） */
        s_wr_head = (uint8_t)((s_wr_head + MB_WR_QUEUE - 1U) % MB_WR_QUEUE);
        s_wr_cnt++;
        return;
    }
    if (!Rs485Bus_Send(s_req, s_req_len, RS485_TIMEOUT_MS))
    {
        Rs485Bus_Release(RS485_OWNER_MODBUS);
        return;
    }
    s_st = MB_ST_WAIT;
}

/**
  * 在 WAIT 状态下收一帧并处理。
  */
static void mb_poll_wait(void)
{
    int16_t  n;
    int      result = MB_ERR_TIMEOUT;

    n = Rs485Bus_TakeResponse(s_rsp, sizeof(s_rsp));
    if (n == RS485_RX_WAIT)
    {
        return;                                  /* 还没收完 */
    }
    if (n == RS485_RX_TIMEOUT)
    {
        mb_finish(MB_ERR_TIMEOUT);
        return;
    }
    if (n <= 0)
    {
        mb_finish(MB_ERR_BUSY);
        return;
    }

    if (s_cur_is_write)
    {
        result = Modbus_ParseWrite(s_rsp, (uint16_t)n, s_cur_wr.addr,
                                   s_cur_wr.reg, s_cur_wr.count);
    }
    else if (s_cur_dev < s_dev_n)
    {
        const uint8_t *data = NULL;
        uint16_t       dlen = 0;

        result = Modbus_ParseRead(s_rsp, (uint16_t)n, s_dev[s_cur_dev].addr,
                                  s_dev[s_cur_dev].count, &data, &dlen);
        if (result == MB_OK)
        {
            if (s_dev[s_cur_dev].on_read)
            {
                s_dev[s_cur_dev].on_read(s_cur_dev, data, dlen);
            }
            s_dev_next[s_cur_dev] = Board_Millis() + s_dev[s_cur_dev].period_ms;
        }
    }

    mb_finish(result);
}

void Modbus_Poll(void)
{
    uint32_t now;
    uint8_t  i;

    /* 总线层每轮都要把 UART5 的字节搬进来，否则判帧时刻不更新 */
    Rs485Bus_Poll();

    if (s_st == MB_ST_WAIT)
    {
        mb_poll_wait();
        return;
    }

    /* 1) 写请求优先 */
    if (s_wr_cnt > 0U)
    {
        mb_start_write();
        return;
    }

    /* 2) 读轮询：按设备表顺序找第一个到点的 */
    now = Board_Millis();
    for (i = 0; i < s_dev_n; i++)
    {
        if (!s_dev[i].enabled)
        {
            continue;
        }
        if ((int32_t)(now - s_dev_next[i]) >= 0)
        {
            mb_start_read(i);
            return;
        }
    }
}

/* ==================== 自检 ==================== */

/* 官方 10 条请求帧（方案 §5 抄自官方 sensor.c / DI_DO.c / 任务书）。
   最后两条是继电器 COM0 开/关，也用来验证 0x10 组帧。 */
static const uint8_t s_ref_air[]    = {0x01,0x03,0x00,0x00,0x00,0x02,0xC4,0x0B};
static const uint8_t s_ref_light[]  = {0x02,0x03,0x00,0x02,0x00,0x02,0x65,0xF8};
static const uint8_t s_ref_co2[]    = {0x03,0x03,0x00,0x02,0x00,0x01,0x24,0x28};
static const uint8_t s_ref_o2[]     = {0x04,0x03,0x00,0x02,0x00,0x01,0x25,0x9F};
static const uint8_t s_ref_press[]  = {0x05,0x03,0x00,0x00,0x00,0x01,0x85,0x8E};
static const uint8_t s_ref_pm[]     = {0x06,0x03,0x00,0x02,0x00,0x02,0x64,0x7C};
static const uint8_t s_ref_di[]     = {0x01,0x03,0x01,0x2C,0x00,0x04,0x84,0x3C};
static const uint8_t s_ref_do[]     = {0x01,0x03,0x01,0x4C,0x00,0x04,0x84,0x22};
static const uint8_t s_ref_on[]     = {0x01,0x10,0x01,0x4C,0x00,0x01,0x02,0x00,0x01,0x79,0x5C};
static const uint8_t s_ref_off[]    = {0x01,0x10,0x01,0x4C,0x00,0x01,0x02,0x00,0x00,0xB8,0x9C};

int Modbus_SelfTest(void)
{
    uint8_t  buf[16];
    uint16_t n;
    uint16_t one = 1;
    uint16_t zero = 0;
    const uint8_t *data = NULL;
    uint16_t dlen = 0;

    /* 1~8：0x03 组帧逐字节比对 */
    n = Modbus_BuildReadReq(buf, 0x01, 0x0000, 2);
    if (n != sizeof(s_ref_air) || memcmp(buf, s_ref_air, n) != 0) { return 1; }
    n = Modbus_BuildReadReq(buf, 0x02, 0x0002, 2);
    if (n != sizeof(s_ref_light) || memcmp(buf, s_ref_light, n) != 0) { return 2; }
    n = Modbus_BuildReadReq(buf, 0x03, 0x0002, 1);
    if (n != sizeof(s_ref_co2) || memcmp(buf, s_ref_co2, n) != 0) { return 3; }
    n = Modbus_BuildReadReq(buf, 0x04, 0x0002, 1);
    if (n != sizeof(s_ref_o2) || memcmp(buf, s_ref_o2, n) != 0) { return 4; }
    n = Modbus_BuildReadReq(buf, 0x05, 0x0000, 1);
    if (n != sizeof(s_ref_press) || memcmp(buf, s_ref_press, n) != 0) { return 5; }
    n = Modbus_BuildReadReq(buf, 0x06, 0x0002, 2);
    if (n != sizeof(s_ref_pm) || memcmp(buf, s_ref_pm, n) != 0) { return 6; }
    n = Modbus_BuildReadReq(buf, 0x01, 0x012C, 4);
    if (n != sizeof(s_ref_di) || memcmp(buf, s_ref_di, n) != 0) { return 7; }
    n = Modbus_BuildReadReq(buf, 0x01, 0x014C, 4);
    if (n != sizeof(s_ref_do) || memcmp(buf, s_ref_do, n) != 0) { return 8; }

    /* 9~10：0x10 组帧（继电器 COM0 开/关） */
    n = Modbus_BuildWriteReq(buf, 0x01, 0x014C, &one, 1);
    if (n != sizeof(s_ref_on) || memcmp(buf, s_ref_on, n) != 0) { return 9; }
    n = Modbus_BuildWriteReq(buf, 0x01, 0x014C, &zero, 1);
    if (n != sizeof(s_ref_off) || memcmp(buf, s_ref_off, n) != 0) { return 10; }

    /* 11：正常 0x03 应答解析（温湿度：湿 50.1% / 温 25.2℃） */
    {
        /* 01 03 04 01 F5 00 FC + CRC */
        static const uint8_t rsp[] = {0x01,0x03,0x04,0x01,0xF5,0x00,0xFC,0x00,0x00};
        uint8_t frame[sizeof(rsp)];
        uint16_t crc;
        memcpy(frame, rsp, sizeof(rsp));
        crc = Modbus_CRC16(frame, 7);
        frame[7] = (uint8_t)(crc & 0xFFU);
        frame[8] = (uint8_t)(crc >> 8);
        if (Modbus_ParseRead(frame, sizeof(frame), 0x01, 2, &data, &dlen) != MB_OK) { return 11; }
        if (dlen != 4U || data[0] != 0x01 || data[3] != 0xFC) { return 11; }
    }

    /* 12：CRC 错的应答必须被拒 */
    {
        static const uint8_t bad[] = {0x01,0x03,0x02,0x00,0x64,0x00,0x00};
        if (Modbus_ParseRead(bad, sizeof(bad), 0x01, 1, &data, &dlen) == MB_OK) { return 12; }
    }

    /* 13：从站异常应答 0x83 必须识别为 EXCEPTION */
    {
        uint8_t frame[5] = {0x01,0x83,0x02,0x00,0x00};
        uint16_t crc = Modbus_CRC16(frame, 3);
        frame[3] = (uint8_t)(crc & 0xFFU);
        frame[4] = (uint8_t)(crc >> 8);
        if (Modbus_ParseRead(frame, sizeof(frame), 0x01, 1, &data, &dlen) != MB_ERR_EXCEPTION) { return 13; }
    }

    /* 14：0x10 正常应答解析 */
    {
        uint8_t frame[8] = {0x01,0x10,0x01,0x4C,0x00,0x01,0x00,0x00};
        uint16_t crc = Modbus_CRC16(frame, 6);
        frame[6] = (uint8_t)(crc & 0xFFU);
        frame[7] = (uint8_t)(crc >> 8);
        if (Modbus_ParseWrite(frame, sizeof(frame), 0x01, 0x014C, 1) != MB_OK) { return 14; }
    }

    return 0;
}

#else  /* MB_ENABLE == 0 */

int Modbus_Init(void) { return 0; }
int Modbus_AddDevice(const mb_read_dev_t *dev) { (void)dev; return -1; }
void Modbus_SetEnabled(uint8_t dev_idx, bool en) { (void)dev_idx; (void)en; }
void Modbus_Poll(void) { }
bool Modbus_WriteRegs(uint8_t addr, uint16_t reg, const uint16_t *vals,
                      uint16_t count, mb_write_cb_t cb)
{
    (void)addr; (void)reg; (void)vals; (void)count; (void)cb;
    return false;
}
bool Modbus_Busy(void) { return false; }
void Modbus_DevStats(uint8_t dev_idx, uint32_t *ok, uint32_t *err)
{
    (void)dev_idx;
    if (ok)  { *ok = 0; }
    if (err) { *err = 0; }
}
uint16_t Modbus_CRC16(const uint8_t *buf, uint16_t len) { (void)buf; (void)len; return 0; }
uint16_t Modbus_BuildReadReq(uint8_t *buf, uint8_t addr, uint16_t reg, uint16_t num)
{
    (void)buf; (void)addr; (void)reg; (void)num; return 0;
}
uint16_t Modbus_BuildWriteReq(uint8_t *buf, uint8_t addr, uint16_t reg,
                              const uint16_t *vals, uint16_t count)
{
    (void)buf; (void)addr; (void)reg; (void)vals; (void)count; return 0;
}
int Modbus_ParseRead(const uint8_t *rsp, uint16_t n, uint8_t addr,
                     uint16_t count, const uint8_t **data, uint16_t *dlen)
{
    (void)rsp; (void)n; (void)addr; (void)count; (void)data; (void)dlen;
    return MB_ERR_PARAM;
}
int Modbus_ParseWrite(const uint8_t *rsp, uint16_t n, uint8_t addr,
                      uint16_t reg, uint16_t count)
{
    (void)rsp; (void)n; (void)addr; (void)reg; (void)count; return MB_ERR_PARAM;
}
const char *Modbus_ErrStr(int code) { (void)code; return "OFF"; }
int Modbus_SelfTest(void) { return 0; }

#endif /* MB_ENABLE */
