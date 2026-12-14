/**
  * test_modbus.c —— 直接编译工程真实源码 Application/Middle/Modbus/modbus_rtu.c
  *
  * 覆盖：Modbus_CRC16 已知参考帧、0x03/0x10 组帧逐字节比对、
  *       Modbus_ParseRead/ParseWrite 的地址/功能码/长度/CRC/异常分支、
  *       分帧边界（少一字节、粘下一帧）、以及工程自带 Modbus_SelfTest()。
  * 说明：modbus_rtu.c 依赖 Rs485Bus_* 与 Board_Millis，桩在 stubs/stub_hal.c，
  *       本测试只调用纯函数，不驱动总线状态机。
  */
#include <stdio.h>
#include <string.h>

#include "modbus_rtu.h"
#include "test_util.h"

static uint16_t append_crc(uint8_t *frame, uint16_t len)
{
    uint16_t crc = Modbus_CRC16(frame, len);

    frame[len] = (uint8_t)(crc & 0xFFU);
    frame[len + 1U] = (uint8_t)(crc >> 8);
    return (uint16_t)(len + 2U);
}

static void test_crc(void)
{
    static const uint8_t air[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x02};
    static const uint8_t wr[]  = {0x01, 0x10, 0x01, 0x4C, 0x00, 0x01, 0x02, 0x00, 0x01};
    static const uint8_t di[]  = {0x01, 0x03, 0x01, 0x2C, 0x00, 0x04};

    /* 官方参考帧 CRC（低字节先发：C4 0B / 79 5C / 84 3C） */
    CHECK_INT_EQ(Modbus_CRC16(air, sizeof(air)), 0x0BC4);
    CHECK_INT_EQ(Modbus_CRC16(wr, sizeof(wr)), 0x5C79);
    CHECK_INT_EQ(Modbus_CRC16(di, sizeof(di)), 0x3C84);

    /* 空帧/空指针的约定值 */
    CHECK_INT_EQ(Modbus_CRC16(air, 0U), 0xFFFF);
    CHECK_INT_EQ(Modbus_CRC16(NULL, 3U), 0xFFFF);
}

static void test_build_read(void)
{
    static const uint8_t ref_air[] =
        {0x01, 0x03, 0x00, 0x00, 0x00, 0x02, 0xC4, 0x0B};
    static const uint8_t ref_light[] =
        {0x02, 0x03, 0x00, 0x02, 0x00, 0x02, 0x65, 0xF8};
    static const uint8_t ref_co2[] =
        {0x03, 0x03, 0x00, 0x02, 0x00, 0x01, 0x24, 0x28};
    static const uint8_t ref_o2[] =
        {0x04, 0x03, 0x00, 0x02, 0x00, 0x01, 0x25, 0x9F};
    static const uint8_t ref_press[] =
        {0x05, 0x03, 0x00, 0x00, 0x00, 0x01, 0x85, 0x8E};
    static const uint8_t ref_pm[] =
        {0x06, 0x03, 0x00, 0x02, 0x00, 0x02, 0x64, 0x7C};
    static const uint8_t ref_di[] =
        {0x01, 0x03, 0x01, 0x2C, 0x00, 0x04, 0x84, 0x3C};
    static const uint8_t ref_do[] =
        {0x01, 0x03, 0x01, 0x4C, 0x00, 0x04, 0x84, 0x22};
    uint8_t buf[16];
    uint16_t n;

    n = Modbus_BuildReadReq(buf, 0x01, 0x0000, 2U);
    CHECK_INT_EQ(n, 8);
    CHECK(memcmp(buf, ref_air, sizeof(ref_air)) == 0);

    n = Modbus_BuildReadReq(buf, 0x02, 0x0002, 2U);
    CHECK(memcmp(buf, ref_light, sizeof(ref_light)) == 0);
    n = Modbus_BuildReadReq(buf, 0x03, 0x0002, 1U);
    CHECK(memcmp(buf, ref_co2, sizeof(ref_co2)) == 0);
    n = Modbus_BuildReadReq(buf, 0x04, 0x0002, 1U);
    CHECK(memcmp(buf, ref_o2, sizeof(ref_o2)) == 0);
    n = Modbus_BuildReadReq(buf, 0x05, 0x0000, 1U);
    CHECK(memcmp(buf, ref_press, sizeof(ref_press)) == 0);
    n = Modbus_BuildReadReq(buf, 0x06, 0x0002, 2U);
    CHECK(memcmp(buf, ref_pm, sizeof(ref_pm)) == 0);
    n = Modbus_BuildReadReq(buf, 0x01, 0x012C, 4U);
    CHECK(memcmp(buf, ref_di, sizeof(ref_di)) == 0);
    n = Modbus_BuildReadReq(buf, 0x01, 0x014C, 4U);
    CHECK(memcmp(buf, ref_do, sizeof(ref_do)) == 0);

    /* 参数护栏 */
    CHECK_INT_EQ(Modbus_BuildReadReq(NULL, 1U, 0U, 1U), 0);
    CHECK_INT_EQ(Modbus_BuildReadReq(buf, 1U, 0U, 0U), 0);
}

static void test_build_write(void)
{
    static const uint8_t ref_on[] =
        {0x01, 0x10, 0x01, 0x4C, 0x00, 0x01, 0x02, 0x00, 0x01, 0x79, 0x5C};
    static const uint8_t ref_off[] =
        {0x01, 0x10, 0x01, 0x4C, 0x00, 0x01, 0x02, 0x00, 0x00, 0xB8, 0x9C};
    uint8_t buf[32];
    uint16_t one = 1U;
    uint16_t zero = 0U;
    uint16_t vals[2];
    uint16_t n;

    n = Modbus_BuildWriteReq(buf, 0x01, 0x014C, &one, 1U);
    CHECK_INT_EQ(n, sizeof(ref_on));
    CHECK(memcmp(buf, ref_on, sizeof(ref_on)) == 0);

    n = Modbus_BuildWriteReq(buf, 0x01, 0x014C, &zero, 1U);
    CHECK_INT_EQ(n, sizeof(ref_off));
    CHECK(memcmp(buf, ref_off, sizeof(ref_off)) == 0);

    /* 多寄存器：字节数 = count*2，数据大端 */
    vals[0] = 0x1234U;
    vals[1] = 0xABCDU;
    n = Modbus_BuildWriteReq(buf, 0x02, 0x0100, vals, 2U);
    CHECK_INT_EQ(n, 13);
    CHECK_INT_EQ(buf[0], 0x02);
    CHECK_INT_EQ(buf[1], 0x10);
    CHECK_INT_EQ(buf[6], 4);
    CHECK_INT_EQ(buf[7], 0x12);
    CHECK_INT_EQ(buf[8], 0x34);
    CHECK_INT_EQ(buf[9], 0xAB);
    CHECK_INT_EQ(buf[10], 0xCD);
    CHECK(buf[11] == (uint8_t)(Modbus_CRC16(buf, 11U) & 0xFFU));

    /* 参数护栏 */
    CHECK_INT_EQ(Modbus_BuildWriteReq(NULL, 1U, 0U, vals, 1U), 0);
    CHECK_INT_EQ(Modbus_BuildWriteReq(buf, 1U, 0U, NULL, 1U), 0);
    CHECK_INT_EQ(Modbus_BuildWriteReq(buf, 1U, 0U, vals, 0U), 0);
    CHECK_INT_EQ(Modbus_BuildWriteReq(buf, 1U, 0U, vals, 9U), 0);  /* > MB_WR_VALS_MAX */
}

static void test_parse_read(void)
{
    uint8_t rsp[16];
    uint8_t longer[16];
    const uint8_t *data = NULL;
    uint16_t dlen = 0;
    uint16_t n;

    /* 正常应答：湿 50.1% / 温 25.2℃ */
    memcpy(rsp, "\x01\x03\x04\x01\xF5\x00\xFC", 7);
    n = append_crc(rsp, 7U);
    CHECK_INT_EQ(n, 9);
    CHECK_INT_EQ(Modbus_ParseRead(rsp, n, 0x01, 2U, &data, &dlen), MB_OK);
    CHECK_INT_EQ(dlen, 4);
    CHECK_INT_EQ(data[0], 0x01);
    CHECK_INT_EQ(data[3], 0xFC);

    /* 分帧边界：少一字节（CRC 高字节缺失）必须失败 */
    CHECK(Modbus_ParseRead(rsp, (uint16_t)(n - 1U), 0x01, 2U, &data, &dlen) != MB_OK);
    /* 分帧边界：帧尾粘了下一帧/垃圾，长度不符必须失败 */
    memcpy(longer, rsp, n);
    longer[n] = 0x00U;
    CHECK(Modbus_ParseRead(longer, (uint16_t)(n + 1U), 0x01, 2U, &data, &dlen) != MB_OK);
    /* 太短 */
    CHECK_INT_EQ(Modbus_ParseRead(rsp, 4U, 0x01, 2U, &data, &dlen), MB_ERR_TIMEOUT);
    /* CRC 坏 */
    memcpy(longer, rsp, n);
    longer[3] ^= 0xFFU;
    CHECK_INT_EQ(Modbus_ParseRead(longer, n, 0x01, 2U, &data, &dlen), MB_ERR_CRC);
    /* 地址不符 */
    CHECK_INT_EQ(Modbus_ParseRead(rsp, n, 0x02, 2U, &data, &dlen), MB_ERR_CRC);
    /* 字节数不符（期望 2 个寄存器=4 字节，实际声明 6） */
    memcpy(longer, "\x01\x03\x06\x01\xF5\x00\xFC\x00\x00", 9);
    n = append_crc(longer, 9U);
    CHECK_INT_EQ(Modbus_ParseRead(longer, n, 0x01, 2U, &data, &dlen), MB_ERR_CRC);

    /* 异常应答 0x83：5 字节即可识别 */
    memcpy(longer, "\x01\x83\x02", 3);
    n = append_crc(longer, 3U);
    CHECK_INT_EQ(Modbus_ParseRead(longer, n, 0x01, 1U, &data, &dlen), MB_ERR_EXCEPTION);

    /* 参数护栏 */
    CHECK_INT_EQ(Modbus_ParseRead(NULL, n, 0x01, 1U, &data, &dlen), MB_ERR_PARAM);
    CHECK_INT_EQ(Modbus_ParseRead(rsp, n, 0x01, 1U, NULL, &dlen), MB_ERR_PARAM);
    CHECK_INT_EQ(Modbus_ParseRead(rsp, n, 0x01, 1U, &data, NULL), MB_ERR_PARAM);
    CHECK_INT_EQ(Modbus_ParseRead(rsp, n, 0x01, 0U, &data, &dlen), MB_ERR_PARAM);
}

static void test_parse_write(void)
{
    uint8_t rsp[16];
    uint16_t n;
    memcpy(rsp, "\x01\x10\x01\x4C\x00\x01", 6);
    n = append_crc(rsp, 6U);
    CHECK_INT_EQ(n, 8);
    CHECK_INT_EQ(Modbus_ParseWrite(rsp, n, 0x01, 0x014C, 1U), MB_OK);

    /* 起始寄存器不符 */
    CHECK_INT_EQ(Modbus_ParseWrite(rsp, n, 0x01, 0x014D, 1U), MB_ERR_CRC);
    /* 数量不符 */
    CHECK_INT_EQ(Modbus_ParseWrite(rsp, n, 0x01, 0x014C, 2U), MB_ERR_CRC);
    /* 地址不符 */
    CHECK_INT_EQ(Modbus_ParseWrite(rsp, n, 0x02, 0x014C, 1U), MB_ERR_CRC);
    /* 分帧边界：多一字节 */
    rsp[8] = 0x00U;
    CHECK(Modbus_ParseWrite(rsp, 9U, 0x01, 0x014C, 1U) != MB_OK);
    /* 太短 */
    CHECK_INT_EQ(Modbus_ParseWrite(rsp, 7U, 0x01, 0x014C, 1U), MB_ERR_TIMEOUT);
    /* CRC 坏 */
    memcpy(rsp, "\x01\x10\x01\x4C\x00\x01\x00\x00", 8);
    CHECK_INT_EQ(Modbus_ParseWrite(rsp, 8U, 0x01, 0x014C, 1U), MB_ERR_CRC);

    /* 0x90 异常应答按规范是 5 字节，必须识别成"从站拒绝"而不是"无应答" */
    memcpy(rsp, "\x01\x90\x02", 3);
    n = append_crc(rsp, 3U);
    CHECK_INT_EQ(n, 5);
    CHECK_INT_EQ(Modbus_ParseWrite(rsp, n, 0x01, 0x014C, 1U), MB_ERR_EXCEPTION);
    /* 异常帧 CRC 坏：不能落进异常 */
    rsp[4] ^= 0xFFU;
    CHECK_INT_EQ(Modbus_ParseWrite(rsp, n, 0x01, 0x014C, 1U), MB_ERR_CRC);

    /* 参数护栏 */
    CHECK_INT_EQ(Modbus_ParseWrite(NULL, n, 0x01, 0x014C, 1U), MB_ERR_PARAM);
    CHECK_INT_EQ(Modbus_ParseWrite(rsp, n, 0x01, 0x014C, 0U), MB_ERR_PARAM);
}

static void test_errstr(void)
{
    CHECK_STR_EQ(Modbus_ErrStr(MB_OK), "OK");
    CHECK_STR_EQ(Modbus_ErrStr(MB_ERR_PARAM), "PARAM");
    CHECK_STR_EQ(Modbus_ErrStr(MB_ERR_TIMEOUT), "NO RESP");
    CHECK_STR_EQ(Modbus_ErrStr(MB_ERR_CRC), "CRC/FRAME");
    CHECK_STR_EQ(Modbus_ErrStr(MB_ERR_EXCEPTION), "EXCEPTION");
    CHECK_STR_EQ(Modbus_ErrStr(MB_ERR_BUSY), "BUSY");
    CHECK_STR_EQ(Modbus_ErrStr(12345), "?");
}

int main(void)
{
    test_crc();
    test_build_read();
    test_build_write();
    test_parse_read();
    test_parse_write();
    test_errstr();

    /* 工程自带 14 项自检（含 10 条官方帧逐字节比对） */
    CHECK_INT_EQ(Modbus_SelfTest(), 0);

    TEST_REPORT("test_modbus");
}
