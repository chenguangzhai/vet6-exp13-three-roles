/**
  * test_json.c —— 直接编译工程真实源码 Application/Middle/Json/json_util.c + cJSON
  *
  * 覆盖：Json_ParseDownlink 的数组/对象两种形状、白名单与取值校验、
  *       非法输入/尾随垃圾、JSON_MAX_DEPTH 深嵌套拦截、JSON_IN_MAX 超长拦截、
  *       Json_BuildProperty 的 id/value 展开与 "cmd" 帧过滤，
  *       以及工程自带的 Json_SelfTest()。
  */
#include <stdio.h>
#include <string.h>

#include "json_util.h"
#include "test_util.h"

static char out_buf[JSON_BUF_GATEWAY];

/* 生成 {"led":"1","pad":"aaa…"}，总长度恰为 total（不含结尾 NUL） */
static int build_pad(char *dst, size_t cap, size_t total)
{
    static const char pre[] = "{\"led\":\"1\",\"pad\":\"";
    static const char suf[] = "\"}";
    size_t pn = sizeof(pre) - 1U;
    size_t sn = sizeof(suf) - 1U;
    size_t pad;

    if ((total <= pn + sn) || (total + 1U > cap))
    {
        return -1;
    }
    pad = total - pn - sn;
    memcpy(dst, pre, pn);
    memset(dst + pn, 'a', pad);
    memcpy(dst + pn + pad, suf, sn);
    dst[total] = '\0';
    return (int)total;
}

static void test_object_shape(void)
{
    char led[JSON_VAL_MAX];
    char com0[JSON_VAL_MAX];
    char motor[JSON_VAL_MAX];

    memset(led, 0, sizeof(led));
    memset(com0, 0, sizeof(com0));
    memset(motor, 0, sizeof(motor));
    CHECK(Json_ParseDownlink("{\"led\":\"50\",\"com0\":\"1\",\"motor\":\"-1\"}",
                             led, com0, motor, JSON_VAL_MAX));
    CHECK_STR_EQ(led, "50");
    CHECK_STR_EQ(com0, "1");
    CHECK_STR_EQ(motor, "-1");

    /* 单键、且未请求的出参保持不变 */
    led[0] = '\0';
    motor[0] = '\0';
    CHECK(Json_ParseDownlink("{\"com0\":\"0\"}", led, com0, motor, JSON_VAL_MAX));
    CHECK_STR_EQ(com0, "0");
    CHECK_STR_EQ(led, "");
    CHECK_STR_EQ(motor, "");

    /* 数字值也接受（json_item_text 走数字转字符串） */
    CHECK(Json_ParseDownlink("{\"led\":50}", led, NULL, NULL, JSON_VAL_MAX));
    CHECK_STR_EQ(led, "50");

    /* 白名单：亮度 0~100、继电器 0/1、电机 0/-1/1/2 */
    CHECK(Json_ParseDownlink("{\"led\":\"100\"}", led, NULL, NULL, JSON_VAL_MAX));
    CHECK(!Json_ParseDownlink("{\"led\":\"101\"}", led, NULL, NULL, JSON_VAL_MAX));
    CHECK(!Json_ParseDownlink("{\"led\":\"-1\"}", led, NULL, NULL, JSON_VAL_MAX));
    CHECK(!Json_ParseDownlink("{\"led\":\"50.0\"}", led, NULL, NULL, JSON_VAL_MAX));
    CHECK(!Json_ParseDownlink("{\"com0\":\"2\"}", NULL, com0, NULL, JSON_VAL_MAX));
    CHECK(!Json_ParseDownlink("{\"com0\":true}", NULL, com0, NULL, JSON_VAL_MAX));
    CHECK(Json_ParseDownlink("{\"motor\":\"2\"}", NULL, NULL, motor, JSON_VAL_MAX));
    CHECK(Json_ParseDownlink("{\"motor\":\"-1\"}", NULL, NULL, motor, JSON_VAL_MAX));
    CHECK(!Json_ParseDownlink("{\"motor\":\"3\"}", NULL, NULL, motor, JSON_VAL_MAX));
    CHECK(!Json_ParseDownlink("{\"motor\":\"-2\"}", NULL, NULL, motor, JSON_VAL_MAX));

    /* 一个合法键 + 一个非法键：整体算识别成功，非法键不写 */
    motor[0] = '\0';
    CHECK(Json_ParseDownlink("{\"led\":\"50\",\"motor\":\"bogus\"}",
                             led, NULL, motor, JSON_VAL_MAX));
    CHECK_STR_EQ(led, "50");
    CHECK_STR_EQ(motor, "");

    /* 输出缓冲不足：不返回半截值，整体判失败 */
    led[0] = '\0';
    CHECK(!Json_ParseDownlink("{\"led\":\"50\"}", led, NULL, NULL, 2U));
    CHECK(Json_ParseDownlink("{\"led\":\"50\"}", led, NULL, NULL, 3U));
    CHECK_STR_EQ(led, "50");
}

static void test_array_shape(void)
{
    char led[JSON_VAL_MAX];
    char com0[JSON_VAL_MAX];
    char motor[JSON_VAL_MAX];

    memset(led, 0, sizeof(led));
    memset(com0, 0, sizeof(com0));
    memset(motor, 0, sizeof(motor));

    /* 官方平台形状：[{"id":"led","value":"50"}, …] */
    CHECK(Json_ParseDownlink("[{\"id\":\"led\",\"value\":\"50\"},"
                             "{\"id\":\"com0\",\"value\":\"1\"},"
                             "{\"id\":\"motor\",\"value\":\"-1\"}]",
                             led, com0, motor, JSON_VAL_MAX));
    CHECK_STR_EQ(led, "50");
    CHECK_STR_EQ(com0, "1");
    CHECK_STR_EQ(motor, "-1");

    /* 未请求的出参不写；未知 id / 非法元素被跳过 */
    memset(com0, 0, sizeof(com0));
    CHECK(Json_ParseDownlink("[{\"id\":\"bogus\",\"value\":\"1\"},"
                             "{\"id\":\"led\",\"value\":\"50\"},"
                             "{\"id\":\"com0\",\"value\":101}]",
                             led, com0, NULL, JSON_VAL_MAX));
    CHECK_STR_EQ(led, "50");
    CHECK_STR_EQ(com0, "");

    /* value 为数字 */
    CHECK(Json_ParseDownlink("[{\"id\":\"com0\",\"value\":1}]",
                             NULL, com0, NULL, JSON_VAL_MAX));
    CHECK_STR_EQ(com0, "1");

    /* id 大小写敏感 */
    CHECK(!Json_ParseDownlink("[{\"id\":\"LED\",\"value\":\"1\"}]",
                              led, NULL, NULL, JSON_VAL_MAX));
    /* 缺 value / 空数组 / 元素不是对象 */
    CHECK(!Json_ParseDownlink("[{\"id\":\"led\"}]", led, NULL, NULL, JSON_VAL_MAX));
    CHECK(!Json_ParseDownlink("[]", led, NULL, NULL, JSON_VAL_MAX));
    CHECK(!Json_ParseDownlink("[1,2,3]", led, NULL, NULL, JSON_VAL_MAX));
    /* 越界值 */
    CHECK(!Json_ParseDownlink("[{\"id\":\"led\",\"value\":\"101\"}]",
                              led, NULL, NULL, JSON_VAL_MAX));

    /* 输出缓冲不足时数组分支也判失败 */
    CHECK(!Json_ParseDownlink("[{\"id\":\"led\",\"value\":\"50\"}]",
                              led, NULL, NULL, 2U));
    CHECK(Json_ParseDownlink("[{\"id\":\"led\",\"value\":\"50\"}]",
                             led, NULL, NULL, 3U));
    CHECK_STR_EQ(led, "50");
}

static void test_invalid(void)
{
    char led[JSON_VAL_MAX];

    CHECK(!Json_ParseDownlink(NULL, led, NULL, NULL, JSON_VAL_MAX));
    CHECK(!Json_ParseDownlink("", led, NULL, NULL, JSON_VAL_MAX));
    CHECK(!Json_ParseDownlink("not json", led, NULL, NULL, JSON_VAL_MAX));
    CHECK(!Json_ParseDownlink("{}", led, NULL, NULL, JSON_VAL_MAX));
    CHECK(!Json_ParseDownlink("{\"fan\":\"1\"}", led, NULL, NULL, JSON_VAL_MAX));
    /* 半帧 / 尾随垃圾必须拒绝（require_null_terminated=1） */
    CHECK(!Json_ParseDownlink("{\"led\":\"1\"", led, NULL, NULL, JSON_VAL_MAX));
    CHECK(!Json_ParseDownlink("{\"led\":\"1\"}xx", led, NULL, NULL, JSON_VAL_MAX));
    /* 出参全空没有解析意义 */
    CHECK(!Json_ParseDownlink("{\"led\":\"1\"}", NULL, NULL, NULL, JSON_VAL_MAX));
    /* 允许尾随空白（LoRa 帧常带 \r\n） */
    CHECK(Json_ParseDownlink("{\"led\":\"1\"} \r\n", led, NULL, NULL, JSON_VAL_MAX));
    CHECK_STR_EQ(led, "1");
}

/* 构造 {"led":"1","k0":{"k1":…{"z":1}…}}，extra 为顶层之外的嵌套层数 */
static void make_nested(char *dst, int extra)
{
    char *p = dst;
    int i;

    p += sprintf(p, "{\"led\":\"1\"");
    for (i = 0; i < extra; i++)
    {
        /* 只有 k0 是根对象的兄弟，需要逗号；k1.. 是上一层对象的第一个成员 */
        p += sprintf(p, (i == 0) ? ",\"k%d\":{" : "\"k%d\":{", i);
    }
    p += sprintf(p, "\"z\":1");
    for (i = 0; i < extra; i++)
    {
        p += sprintf(p, "}");
    }
    (void)sprintf(p, "}");
}

static void test_depth_limit(void)
{
    static char depth8[512];
    static char depth9[512];
    char led[JSON_VAL_MAX];

    /* 顶层 + 7 层嵌套 = 深度 8，恰好允许 */
    make_nested(depth8, 7);
    /* 再加一层 = 深度 9，必须被 JSON_MAX_DEPTH 挡下 */
    make_nested(depth9, 8);

    memset(led, 0, sizeof(led));
    CHECK(Json_ParseDownlink(depth8, led, NULL, NULL, JSON_VAL_MAX));
    CHECK_STR_EQ(led, "1");

    memset(led, 0, sizeof(led));
    CHECK(!Json_ParseDownlink(depth9, led, NULL, NULL, JSON_VAL_MAX));
    CHECK_STR_EQ(led, "");              /* 深度闸门先于解析生效 */

    /* 字符串里的括号不算结构深度（否则正常值会被误杀） */
    CHECK(Json_ParseDownlink("{\"led\":\"1\",\"x\":\"[[[[[[[[[[[\"}", led,
                             NULL, NULL, JSON_VAL_MAX));
    CHECK_STR_EQ(led, "1");
}

static void test_length_limit(void)
{
    static char big[1200];
    char led[JSON_VAL_MAX];
    int n;

    /* 长度闸门：len >= JSON_IN_MAX(1024) 直接拒绝 */
    n = build_pad(big, sizeof(big), 1023U);
    CHECK(n == 1023);
    CHECK(Json_ParseDownlink(big, led, NULL, NULL, JSON_VAL_MAX));

    n = build_pad(big, sizeof(big), 1024U);
    CHECK(n == 1024);
    CHECK(!Json_ParseDownlink(big, led, NULL, NULL, JSON_VAL_MAX));

    n = build_pad(big, sizeof(big), 1100U);
    CHECK(n == 1100);
    CHECK(!Json_ParseDownlink(big, led, NULL, NULL, JSON_VAL_MAX));
}

static void test_build_property(void)
{
    static const char *items[4];
    uint16_t n;

    items[0] = "{\"Temp\":\"25.2\",\"Hum\":\"54.1\"}";
    items[1] = "{\"motor\":\"0\"}";
    n = Json_BuildProperty(items, 2U, out_buf, (uint16_t)sizeof(out_buf));
    CHECK_INT_EQ(n, strlen(out_buf));
    CHECK_STR_EQ(out_buf,
                 "[{\"id\":\"Temp\",\"value\":\"25.2\"},"
                 "{\"id\":\"Hum\",\"value\":\"54.1\"},"
                 "{\"id\":\"motor\",\"value\":\"0\"}]");

    /* "cmd" 帧是网关下发的控制命令，必须整体丢弃 */
    items[0] = "{\"cmd\":\"motor\",\"value\":\"-1\"}";
    items[1] = "{\"Temp\":\"25.2\"}";
    n = Json_BuildProperty(items, 2U, out_buf, (uint16_t)sizeof(out_buf));
    CHECK_INT_EQ(n, strlen(out_buf));
    CHECK_STR_EQ(out_buf, "[{\"id\":\"Temp\",\"value\":\"25.2\"}]");

    /* 全是 cmd：输出空数组 */
    items[0] = "{\"cmd\":\"motor\",\"value\":\"1\"}";
    n = Json_BuildProperty(items, 1U, out_buf, (uint16_t)sizeof(out_buf));
    CHECK_INT_EQ(n, 2);
    CHECK_STR_EQ(out_buf, "[]");

    /* 非字符串值（数字/bool）用 cJSON 原文填 value */
    items[0] = "{\"n\":42,\"b\":true}";
    n = Json_BuildProperty(items, 1U, out_buf, (uint16_t)sizeof(out_buf));
    CHECK_STR_EQ(out_buf,
                 "[{\"id\":\"n\",\"value\":\"42\"},"
                 "{\"id\":\"b\",\"value\":\"true\"}]");

    /* 坏帧/NULL 元素跳过，不拖垮整包 */
    items[0] = "not json";
    items[1] = NULL;
    items[2] = "{\"ill\":\"123\"}";
    n = Json_BuildProperty(items, 3U, out_buf, (uint16_t)sizeof(out_buf));
    CHECK_STR_EQ(out_buf, "[{\"id\":\"ill\",\"value\":\"123\"}]");

    /* 空输入 / 缓冲不足 */
    CHECK_INT_EQ(Json_BuildProperty(NULL, 0U, out_buf, (uint16_t)sizeof(out_buf)), 2);
    CHECK_STR_EQ(out_buf, "[]");
    CHECK_INT_EQ(Json_BuildProperty(NULL, 1U, out_buf, (uint16_t)sizeof(out_buf)), 0);
    CHECK_STR_EQ(out_buf, "");

    items[0] = "{\"Temp\":\"25.2\"}";
    out_buf[0] = 'X';
    CHECK_INT_EQ(Json_BuildProperty(items, 1U, out_buf, 8U), 0);
    CHECK_STR_EQ(out_buf, "");          /* 失败不留半截 JSON */
}

int main(void)
{
    test_object_shape();
    test_array_shape();
    test_invalid();
    test_depth_limit();
    test_length_limit();
    test_build_property();

    /* 工程自带自检：这一步同时验证组包/解包/越界/内存回收（分配计数钩子）。
       原先自检把 {"led":"9"} 当越界（9 其实是合法亮度），已改 101；必须全过。 */
    {
        int rc = Json_SelfTest();

        CHECK_INT_EQ(rc, 0);
    }

    TEST_REPORT("test_json");
}
