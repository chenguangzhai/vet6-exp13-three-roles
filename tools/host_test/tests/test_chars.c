/**
  * test_chars.c —— 工程内没有 chars/str 这类"字符串工具"纯函数模块
  * （已查 Application/Middle、Application/BSP：没有可单独编译的字符/字符串
  * 业务函数；cli.c 的 cli_print_f3 是 static，且 cli.c 依赖十余个外设模块，
  * 无法在宿主上单独编译）。因此按任务书 d) 的备选方案，本文件改为覆盖
  * board.c 里可真实编译的纯逻辑：Timer_Reset / Timer_Expired / Timer_Timeout
  * 的周期语义、不推进语义与 32 位回绕。选择理由见 tools/audit/out/s5-hosttest.md。
  *
  * 依赖 stubs/stub_hal.c 提供可控的 HAL_GetTick()，board.c 为工程真实源码。
  */
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "host_stub.h"
#include "test_util.h"

static void test_timer_reset(void)
{
    uint32_t last = 0U;

    HostStub_SetTick(1000U);
    Timer_Reset(&last);
    CHECK_INT_EQ(last, 1000U);

    Timer_Reset(NULL);                  /* 不崩 */
    t_pass++;
}

static void test_timer_expired(void)
{
    uint32_t last = 0U;

    /* 周期语义：到点返回 1，并把基准推进到"当前"（不补触发） */
    HostStub_SetTick(1000U);
    Timer_Reset(&last);

    HostStub_SetTick(1099U);
    CHECK_INT_EQ(Timer_Expired(&last, 100U), 0U);
    CHECK_INT_EQ(last, 1000U);          /* 未到点不推进 */

    HostStub_SetTick(1100U);
    CHECK_INT_EQ(Timer_Expired(&last, 100U), 1U);
    CHECK_INT_EQ(last, 1100U);          /* 到点后基准=当前 */

    HostStub_SetTick(1150U);
    CHECK_INT_EQ(Timer_Expired(&last, 100U), 0U);

    /* 主循环卡顿 500ms：只触发一次，基准推到当前，不补 5 次 */
    HostStub_SetTick(1300U);
    CHECK_INT_EQ(Timer_Expired(&last, 100U), 1U);
    CHECK_INT_EQ(last, 1300U);
    CHECK_INT_EQ(Timer_Expired(&last, 100U), 0U);

    /* 周期 0：差值 0 >= 0，恒为到点 */
    CHECK_INT_EQ(Timer_Expired(&last, 0U), 1U);
    CHECK_INT_EQ(last, 1300U);

    CHECK_INT_EQ(Timer_Expired(NULL, 100U), 0U);
}

static void test_timer_timeout(void)
{
    uint32_t last = 0U;

    /* 只判断不推进：等回应用，重复调用结果不变 */
    HostStub_SetTick(2000U);
    Timer_Reset(&last);

    HostStub_SetTick(2099U);
    CHECK_INT_EQ(Timer_Timeout(&last, 100U), 0U);
    CHECK_INT_EQ(last, 2000U);

    HostStub_SetTick(2100U);
    CHECK_INT_EQ(Timer_Timeout(&last, 100U), 1U);
    CHECK_INT_EQ(last, 2000U);          /* 基准未被改写 */

    HostStub_SetTick(2200U);
    CHECK_INT_EQ(Timer_Timeout(&last, 100U), 1U);
    CHECK_INT_EQ(last, 2000U);

    CHECK_INT_EQ(Timer_Timeout(NULL, 100U), 0U);
}

static void test_wrap(void)
{
    uint32_t last = 0U;

    /* Board_Millis 约 49.7 天回绕一次；差值法必须跨回绕仍正确 */
    HostStub_SetTick(0xFFFFFF00U);
    Timer_Reset(&last);
    CHECK_INT_EQ(last, 0xFFFFFF00U);

    HostStub_SetTick(0x00000000U);      /* 已过 256ms */
    CHECK_INT_EQ(Timer_Timeout(&last, 200U), 1U);
    CHECK_INT_EQ(Timer_Timeout(&last, 300U), 0U);
    CHECK_INT_EQ(Timer_Expired(&last, 256U), 1U);
    CHECK_INT_EQ(last, 0x00000000U);

    /* 回绕后刚好差 period */
    HostStub_SetTick(0xFFFFFFF0U);
    Timer_Reset(&last);
    HostStub_SetTick(0x00000010U);      /* 已过 32ms */
    CHECK_INT_EQ(Timer_Expired(&last, 32U), 1U);

    /* 回绕后差 period-1 */
    HostStub_SetTick(0xFFFFFFF0U);
    Timer_Reset(&last);
    HostStub_SetTick(0x0000000FU);      /* 已过 31ms */
    CHECK_INT_EQ(Timer_Timeout(&last, 32U), 0U);
}

static void test_millis(void)
{
    HostStub_SetTick(123456U);
    CHECK_INT_EQ(Board_Millis(), 123456U);
}

int main(void)
{
    test_timer_reset();
    test_timer_expired();
    test_timer_timeout();
    test_wrap();
    test_millis();
    TEST_REPORT("test_chars");
}
