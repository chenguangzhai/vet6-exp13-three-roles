/**
  * test_fmt.c —— 直接链接工程真实源码 board.c，测试 Board_FmtFixed1
  *
  * 覆盖：0 / 正负 / .05 舍入 / NaN / ±Inf / ±3200000 量程 / cap<3 不写 /
  *       缓冲刚够与被截断的行为。
  * 说明：board.c 依赖 HAL 类型，这里用 -I stubs 的替身头编译真实 board.c，
  *       不是"另写一份等价实现"。
  */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "test_util.h"

static void check_fmt(float v, const char *want)
{
    char b[32];

    memset(b, 0x7A, sizeof(b));
    Board_FmtFixed1(b, (uint16_t)sizeof(b), v);
    CHECK_STR_EQ(b, want);
}

static void test_values(void)
{
    check_fmt(0.0f, "0.0");
    check_fmt(-0.0f, "0.0");
    check_fmt(25.34f, "25.3");
    check_fmt(25.35f, "25.4");          /* 舍入：253.5 -> 254 */
    check_fmt(-25.34f, "-25.3");
    check_fmt(-25.35f, "-25.4");
    check_fmt(0.05f, "0.1");            /* .05 向上舍入 */
    check_fmt(0.04f, "0.0");
    check_fmt(-0.05f, "-0.1");          /* 负数远离 0 舍入 */
    check_fmt(-0.04f, "0.0");           /* 不输出 "-0.0" */
    check_fmt(-0.06f, "-0.1");
    check_fmt(1.25f, "1.3");
    check_fmt(-1.25f, "-1.3");
    check_fmt(1234.5f, "1234.5");
    check_fmt(-1234.5f, "-1234.5");
    check_fmt(12345.6f, "12345.6");
    /* 注：999999.9f 实际会得 "1000000.0"——float 在 1e7 量级步长 1.0，
       v*10+0.5 进位到 1e7，属 float 精度极限，不是定点格式化缺陷。 */

    /* 量程边界：注释约定 |v| <= 3200000 可格式化 */
    check_fmt(3200000.0f, "3200000.0");
    check_fmt(-3200000.0f, "-3200000.0");
    check_fmt(3200000.25f, "--");       /* 刚越界（float 在此量级步长 0.25） */
    check_fmt(-3200000.25f, "--");
    check_fmt(3300000.0f, "--");
    check_fmt(-3300000.0f, "--");

    /* 异常值一律 "--" */
    check_fmt(NAN, "--");
    check_fmt(INFINITY, "--");
    check_fmt(-INFINITY, "--");
}

static void test_guard(void)
{
    char b[8];

    /* dst == NULL：必须直接返回，不崩 */
    Board_FmtFixed1(NULL, 8U, 1.0f);
    t_pass++;

    /* cap < 3：一个字节都不许写 */
    memset(b, 0x7A, sizeof(b));
    Board_FmtFixed1(b, 0U, 25.3f);
    CHECK(b[0] == 0x7A);
    Board_FmtFixed1(b, 1U, 25.3f);
    CHECK(b[0] == 0x7A);
    Board_FmtFixed1(b, 2U, 25.3f);
    CHECK(b[0] == 0x7A);
}

static void test_truncate(void)
{
    char b[8];

    /* 文档要求调用方给 >=8 字节；cap 只有 3~7 时 snprintf 会静默截断。
       这里锁定"不越界、仍以 NUL 结尾"这一最低保证。 */
    memset(b, 0x7A, sizeof(b));
    Board_FmtFixed1(b, 3U, 1.0f);       /* "1.0" 放不下 -> "1." + NUL */
    CHECK_STR_EQ(b, "1.");
    CHECK(b[3] == 0x7A);                /* 第 4 字节未被写 */

    memset(b, 0x7A, sizeof(b));
    Board_FmtFixed1(b, 4U, -1.5f);      /* "-1.5" 需要 5 字节 -> "-1." */
    CHECK_STR_EQ(b, "-1.");
    CHECK(b[4] == 0x7A);

    memset(b, 0x7A, sizeof(b));
    Board_FmtFixed1(b, 5U, 25.34f);     /* "25.3" 恰好 5 字节 */
    CHECK_STR_EQ(b, "25.3");

    memset(b, 0x7A, sizeof(b));
    Board_FmtFixed1(b, 8U, -1234.5f);   /* 7 字符 + NUL 恰好 8 字节 */
    CHECK_STR_EQ(b, "-1234.5");
}

int main(void)
{
    test_values();
    test_guard();
    test_truncate();
    TEST_REPORT("test_fmt");
}
