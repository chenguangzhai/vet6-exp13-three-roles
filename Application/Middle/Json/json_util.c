/**
  * JSON 封装层实现（基于官方同款 ThirdParty/cJSON 1.7.16）
  *
  * 官方依据（实验 13）：
  *   节点组包      node/main.c:302-313   sprintf 拼 {"Temp":"%s","Hum":"%s","ILL":"%s","SMOKE":"%s"}
  *   网关收解析    gw/lora.c:355-395     sscanf 按固定键序取字符串字段
  *   网关上报数组  gw/lora.c:409-450     cJSON_CreateArray + cJSON_PrintUnformatted + cJSON_free
  *   平台下发解析  gw/EC600M.c:374-445   cJSON_Parse → 逐字段 strcmp 白名单
  *
  * 本层只做"字节串 ↔ 业务字段"的收口，不碰业务逻辑：
  *   - 每个入口先查 NULL/长度/嵌套深度，再交给 cJSON，坏帧不往下传；
  *   - cJSON 的每个分配点都成对释放（root 用 cJSON_Delete、Print 出的串用 cJSON_free），
  *     Json_SelfTest 里用分配计数钩子验证"净未释放块数"回到 0；
  *   - 值一律按字符串进出（官方平台下发也是字符串），数值范围校验放在本层，
  *     避免把平台/节点发来的异常字符串直接当数值用。
  */
#include "json_util.h"
#include "uart_app.h"

/* cJSON 官方源码放在 ThirdParty/cJSON，但 EIDE 的 srcDirs 只收 Drivers/Core/Application，
   并没有把它加进 include 路径。这里先用 __has_include 探测标准写法，探不到就按相对路径
   直接引官方头文件——两种情况都不复制、不改动官方源码。 */
#if defined(__has_include)
#  if __has_include("cJSON.h")
#    include "cJSON.h"
#  else
#    include "../../../ThirdParty/cJSON/cJSON.h"
#  endif
#else
#  include "cJSON.h"
#endif

#include <string.h>
#include <stdlib.h>
#include <math.h>

#if JSON_UTIL_ENABLE

/* ==================== 本层私有常量 ==================== */

/* 解析入口的长度上限：契约里最大的缓冲是网关数组 512B，这里留一倍余量。
   超长报文直接判非法，既省 CPU，也避免被损坏的 LoRa 帧拖住。 */
#define JSON_IN_MAX         1024U

/* 允许的最大嵌套层数。cJSON 默认允许 1000 层递归，而 M3 只有 1KB 栈，
   一帧 "[[[[…" 就能把栈打穿；官方报文最多 2 层，8 层足够宽松。 */
#define JSON_MAX_DEPTH      8U

/* ==================== 本层私有工具函数 ==================== */

/**
  * @brief  把 JSON 文本里的字符串转成 double
  * @note   只接受"整串都是数"：strtod 之后必须只剩空白。这样 "25.2abc"、
  *         "1 2" 这类半截数字不会被当成合法值；inf（"1e999"）也一律拒绝。
  */
static bool json_text_to_double(const char *s, double *out)
{
    char *end = NULL;
    double v;

    if ((s == NULL) || (out == NULL) || (s[0] == '\0'))
    {
        return false;
    }

    v = strtod(s, &end);
    if (end == s)                       /* 一个数字字符都没读到 */
    {
        return false;
    }
    while ((*end == ' ') || (*end == '\t') || (*end == '\r') || (*end == '\n'))
    {
        end++;
    }
    if (*end != '\0')                   /* 数字后面还有垃圾，说明不是纯数值 */
    {
        return false;
    }
    if (!isfinite(v))
    {
        return false;
    }

    *out = v;
    return true;
}

/**
  * @brief  数字 → 文本
  * @note   不用 printf 的 %f：newlib-nano 默认不带浮点格式化，%f 会静默输出空串。
  *         这里自己转：整数部分 + 最多 6 位小数再去尾零，够覆盖传感器量程。
  *         |v| >= 1e12 视为不合理（离量程差好几个数量级），直接判失败。
  */
static bool json_number_to_str(double v, char *out, uint16_t cap)
{
    char tmp[40];
    char dig[20];
    char fd[6];
    uint64_t whole;
    uint32_t frac;
    uint16_t n = 0U;
    uint16_t dn = 0U;
    int last;
    bool neg;

    if ((out == NULL) || (cap < 2U) || !isfinite(v))
    {
        return false;
    }

    neg  = (v < 0.0);
    if (neg)
    {
        v = -v;
    }
    if (v >= 1e12)
    {
        return false;
    }

    whole = (uint64_t)v;
    frac  = (uint32_t)((v - (double)whole) * 1000000.0 + 0.5);
    if (frac >= 1000000U)               /* 四舍五入后小数进位到整数 */
    {
        frac = 0U;
        whole++;
    }

    if (neg)
    {
        tmp[n++] = '-';
    }

    /* 整数部分：先反向取余，再倒着填 */
    do
    {
        dig[dn++] = (char)('0' + (int)(whole % 10U));
        whole /= 10U;
    } while (whole != 0U);
    while (dn > 0U)
    {
        tmp[n++] = dig[--dn];
    }

    if (frac != 0U)
    {
        for (last = 5; last >= 0; --last)
        {
            fd[last] = (char)('0' + (int)(frac % 10U));
            frac /= 10U;
        }
        last = 5;
        while ((last > 0) && (fd[last] == '0'))
        {
            last--;                     /* 去尾零，"25.200000" → "25.2" */
        }
        tmp[n++] = '.';
        for (int i = 0; i <= last; ++i)
        {
            tmp[n++] = fd[i];
        }
    }

    if ((uint16_t)(n + 1U) > cap)
    {
        return false;
    }
    memcpy(out, tmp, n);
    out[n] = '\0';
    return true;
}

/**
  * @brief  无符号整数 → 十进制文本（组包 ILL/SMOKE 用，绕开 printf 依赖）
  * @param  out 至少 11 字节（uint32 最多 10 位 + NUL）
  */
static void json_uint_to_str(uint32_t v, char *out)
{
    char dig[10];
    uint16_t n = 0U;
    uint16_t i = 0U;

    do
    {
        dig[n++] = (char)('0' + (int)(v % 10U));
        v /= 10U;
    } while (v != 0U);

    while (n > 0U)
    {
        out[i++] = dig[--n];
    }
    out[i] = '\0';
}

/**
  * @brief  标量值合法性：非空、无控制字符、无引号/反斜杠
  * @note   引号/反斜杠交给 cJSON 转义也能生成"合法 JSON"，但那种值不可能是
  *         正常的温度/状态，与其把坏数据编码发出去，不如让组包直接失败。
  */
static bool json_scalar_ok(const char *s)
{
    const unsigned char *p;

    if ((s == NULL) || (s[0] == '\0'))
    {
        return false;
    }
    for (p = (const unsigned char *)s; *p != 0U; p++)
    {
        if ((*p < 0x20U) || (*p == 0x7FU))
        {
            return false;
        }
        if ((*p == '"') || (*p == '\\'))
        {
            return false;
        }
    }
    return true;
}

/**
  * @brief  数组元素合法性：元素本身就是一段 JSON 原文（含引号是正常的），
  *         所以只挡控制字符，引号/反斜杠由 cJSON_CreateString 负责转义。
  */
static bool json_blob_ok(const char *s)
{
    const unsigned char *p;

    if ((s == NULL) || (s[0] == '\0'))
    {
        return false;
    }
    for (p = (const unsigned char *)s; *p != 0U; p++)
    {
        if ((*p < 0x20U) || (*p == 0x7FU))
        {
            return false;
        }
    }
    return true;
}

/**
  * @brief  粗查嵌套深度（识别字符串，避免把值里的 '[' 当成结构）
  * @note   解析前先挡深嵌套，比事后靠 cJSON 的 1000 层限制安全得多。
  */
static bool json_depth_ok(const char *s, uint8_t max_depth)
{
    uint8_t depth = 0U;
    bool in_str = false;
    bool esc = false;

    for (const char *p = s; *p != '\0'; ++p)
    {
        char c = *p;

        if (in_str)
        {
            if (esc)
            {
                esc = false;
            }
            else if (c == '\\')
            {
                esc = true;
            }
            else if (c == '"')
            {
                in_str = false;
            }
            continue;
        }

        if (c == '"')
        {
            in_str = true;
        }
        else if ((c == '[') || (c == '{'))
        {
            if (depth >= max_depth)
            {
                return false;
            }
            depth++;
        }
        else if ((c == ']') || (c == '}'))
        {
            if (depth > 0U)
            {
                depth--;
            }
        }
        else
        {
            /* 其它字符与深度无关 */
        }
    }

    (void)in_str;
    return true;
}

/**
  * @brief  带长度/深度护栏的 cJSON 解析（所有外部输入必须走这里）
  * @return 非 NULL 时调用方负责 cJSON_Delete；NULL 表示输入不可用
  * @note   cJSON_ParseWithOpts 自身是递归下降，1KB 栈（_Min_Stack_Size）下
  *         深嵌套会直接爆栈；这里先过 JSON_IN_MAX 与 JSON_MAX_DEPTH 两道闸。
  *         require_null_terminated=1：允许尾部空白（LoRa 帧常带 \r\n），
  *         但拒绝尾随垃圾（"{}xx" 这种半帧不能被当成合法报文）。
  */
static cJSON *json_parse_guarded(const char *json)
{
    size_t len;

    if (json == NULL)
    {
        return NULL;
    }
    len = strlen(json);
    if ((len == 0U) || (len >= (size_t)JSON_IN_MAX))
    {
        return NULL;
    }
    if (!json_depth_ok(json, (uint8_t)JSON_MAX_DEPTH))
    {
        return NULL;
    }
    return cJSON_ParseWithOpts(json, NULL, 1);
}

/**
  * @brief  校验并解析出"顶层对象"
  * @return 非 NULL 时调用方负责 cJSON_Delete；NULL 表示输入不可用
  */
static cJSON *json_object_root(const char *json)
{
    cJSON *root = json_parse_guarded(json);

    if (root == NULL)
    {
        return NULL;
    }
    if (!cJSON_IsObject(root))
    {
        cJSON_Delete(root);
        return NULL;
    }
    return root;
}

/**
  * @brief  往对象里挂一个字符串成员，失败时自己回收 item
  * @note   cJSON_AddItemToObject 成功后所有权转移给 obj，不能再单独 Delete。
  */
static bool json_add_string(cJSON *obj, const char *key, const char *val)
{
    cJSON *item;

    item = cJSON_CreateString(val);
    if (item == NULL)
    {
        return false;
    }
    if (!cJSON_AddItemToObject(obj, key, item))
    {
        cJSON_Delete(item);
        return false;
    }
    return true;
}

/**
  * @brief  把 cJSON 树打成无空格文本并拷进调用方缓冲
  * @return 写入长度（不含 NUL）；0 = 失败（此时不往 buf 写任何东西）
  * @note   无论成功失败都 Delete 树；Print 出的串走 cJSON_free，不混用 free。
  */
static uint16_t json_serialize(cJSON *root, char *buf, uint16_t cap)
{
    char *text;
    size_t len;

    if ((root == NULL) || (buf == NULL) || (cap == 0U))
    {
        return 0;
    }

    text = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (text == NULL)
    {
        return 0;
    }

    len = strlen(text);
    if ((len + 1U) > (size_t)cap)      /* 放不下就整个失败，绝不输出半截 JSON */
    {
        cJSON_free(text);
        return 0;
    }
    memcpy(buf, text, len + 1U);
    cJSON_free(text);
    return (uint16_t)len;
}

/**
  * @brief  取出一个 cJSON 值的文本形式
  * @param  truncate true = 放不下就截断并成功（Json_GetString 的契约）；
  *                  false = 放不下算失败，避免半个值被下游误用
  * @note   失败时不改 out，调用方可以放心在失败分支继续用旧值。
  */
static bool json_item_text(cJSON *item, char *out, uint16_t cap, bool truncate)
{
    const char *text = NULL;
    char num[JSON_VAL_MAX];
    size_t len;

    if ((item == NULL) || (out == NULL) || (cap == 0U))
    {
        return false;
    }

    if (cJSON_IsString(item))
    {
        text = item->valuestring;
        if (text == NULL)
        {
            return false;
        }
    }
    else if (cJSON_IsNumber(item))
    {
        if (!json_number_to_str(item->valuedouble, num, (uint16_t)sizeof(num)))
        {
            return false;
        }
        text = num;
    }
    else if (cJSON_IsBool(item))
    {
        text = cJSON_IsTrue(item) ? "true" : "false";
    }
    else
    {
        return false;                   /* 对象/数组/NULL 都不当标量返回 */
    }

    len = strlen(text);
    if (!truncate && ((len + 1U) > (size_t)cap))
    {
        return false;
    }
    if (len >= (size_t)cap)
    {
        len = (size_t)cap - 1U;         /* 截断：保证 NUL 结尾 */
    }
    memcpy(out, text, len);
    out[len] = '\0';
    return true;
}

/**
  * @brief  取对象里某个键的数值（字符串/数字都接受）
  * @note   官方节点上行是字符串（"25.2"），但也兼容别处直接发数字。
  */
static bool json_field_number(cJSON *root, const char *key, double *out)
{
    cJSON *item = cJSON_GetObjectItemCaseSensitive(root, key);

    if (item == NULL)
    {
        return false;
    }
    if (cJSON_IsNumber(item))
    {
        if (!isfinite(item->valuedouble))
        {
            return false;
        }
        *out = item->valuedouble;
        return true;
    }
    if (!cJSON_IsString(item) || (item->valuestring == NULL))
    {
        return false;
    }
    return json_text_to_double(item->valuestring, out);
}

/**
  * @brief  闭区间范围检查
  */
static bool json_in_range(double v, double lo, double hi)
{
    return (v >= lo) && (v <= hi);
}

/* 下行控制键的取值白名单，按官方 EC600M.c 的语义分三类 */
#define JSON_DL_LED       0     /* 可调灯亮度 0~100（0 熄灭、100 最亮） */
#define JSON_DL_COM0      1     /* 继电器 "0"/"1"，官方 1 = 吸合 */
#define JSON_DL_MOTOR     2     /* 电机 "0"/"-1"/"1"/"2" */

/**
  * @brief  按下行键类型校验取值字符串
  */
static bool json_dl_legal(const char *v, int kind)
{
    if (v == NULL || v[0] == '\0')
    {
        return false;
    }
    if (kind == JSON_DL_LED)
    {
        char *end = NULL;
        long br = strtol(v, &end, 10);

        /* 官方平台发的是亮度百分比，不是开关量；这里允许 0~100 */
        return (end != NULL) && (*end == '\0') && (br >= 0L) && (br <= 100L);
    }
    if (kind == JSON_DL_COM0)
    {
        return (strcmp(v, "0") == 0) || (strcmp(v, "1") == 0);
    }
    return (strcmp(v, "0") == 0) || (strcmp(v, "1") == 0) ||
           (strcmp(v, "-1") == 0) || (strcmp(v, "2") == 0);
}

/**
  * @brief  从"扁平对象"里取一个控制键并校验取值
  * @param  out NULL 表示调用方不关心内容，只做识别
  * @return true = 键存在且取值合法
  * @note   cap 放不下时算失败：半截值比没有值更危险。
  */
static bool json_downlink_key(cJSON *root, const char *key, int kind,
                              char *out, uint16_t cap)
{
    char tmp[JSON_VAL_MAX] = { 0 };
    cJSON *item;

    item = cJSON_GetObjectItemCaseSensitive(root, key);
    if (item == NULL)
    {
        return false;
    }
    if (!json_item_text(item, tmp, (uint16_t)sizeof(tmp), false))
    {
        return false;
    }
    if (!json_dl_legal(tmp, kind))
    {
        return false;
    }

    if (out == NULL)
    {
        return true;
    }
    if ((size_t)cap <= strlen(tmp))
    {
        return false;
    }
    memcpy(out, tmp, strlen(tmp) + 1U);
    return true;
}

/* ==================== 公开函数 ==================== */

bool Json_GetString(const char *json, const char *key, char *out, uint16_t cap)
{
    cJSON *root;
    cJSON *item;
    bool ok;

    if ((key == NULL) || (out == NULL) || (cap == 0U))
    {
        return false;
    }

    root = json_object_root(json);
    if (root == NULL)
    {
        return false;
    }

    /* 大小写敏感：官方键名固定 Temp/Hum/ILL/SMOKE，接受 "temp" 只会掩盖上游拼错 */
    item = cJSON_GetObjectItemCaseSensitive(root, key);
    ok = json_item_text(item, out, cap, true);

    cJSON_Delete(root);
    return ok;
}

uint16_t Json_BuildSensor(const char *temp, const char *hum,
                          uint32_t lux, uint16_t smoke,
                          char *buf, uint16_t cap)
{
    cJSON *root;
    char lux_str[11];
    char smoke_str[6];

    if ((buf == NULL) || (cap == 0U))
    {
        return 0;
    }
    buf[0] = '\0';                      /* 失败时留空串，调用方不会误发旧内容 */
    if (!json_scalar_ok(temp) || !json_scalar_ok(hum))
    {
        return 0;
    }

    json_uint_to_str(lux, lux_str);
    json_uint_to_str((uint32_t)smoke, smoke_str);

    root = cJSON_CreateObject();
    if (root == NULL)
    {
        return 0;
    }
    /* 四个值全部用字符串：官方平台按字符串解析，"25.2" 不能退化成 25.2 */
    if (!json_add_string(root, "Temp", temp) ||
        !json_add_string(root, "Hum", hum) ||
        !json_add_string(root, "ILL", lux_str) ||
        !json_add_string(root, "SMOKE", smoke_str))
    {
        cJSON_Delete(root);
        return 0;
    }
    return json_serialize(root, buf, cap);
}

bool Json_ParseSensor(const char *json, float *temp, float *hum,
                      uint32_t *lux, uint16_t *smoke)
{
    cJSON *root;
    double t = 0.0;
    double h = 0.0;
    double l = 0.0;
    double s = 0.0;
    bool ok;

    /* 输出参数全要：少一个就没法把四个字段完整交出去 */
    if ((temp == NULL) || (hum == NULL) || (lux == NULL) || (smoke == NULL))
    {
        return false;
    }

    root = json_object_root(json);
    if (root == NULL)
    {
        return false;
    }

    /* 四个字段必须都在且都是数值，再逐个量程校验（量程取官方传感器范围） */
    ok = json_field_number(root, "Temp", &t) &&
         json_field_number(root, "Hum", &h) &&
         json_field_number(root, "ILL", &l) &&
         json_field_number(root, "SMOKE", &s) &&
         json_in_range(t, -40.0, 125.0) &&      /* 温度 -40~125 ℃ */
         json_in_range(h, 0.0, 100.0) &&        /* 湿度 0~100 %RH */
         json_in_range(l, 0.0, 200000.0) &&     /* 光照 0~200000 lx */
         json_in_range(s, 0.0, 10000.0);        /* 烟雾 0~10000 ppm */

    cJSON_Delete(root);
    if (!ok)
    {
        return false;                   /* 失败不改输出，调用方可以继续用旧值 */
    }

    *temp  = (float)t;
    *hum   = (float)h;
    *lux   = (uint32_t)l;
    *smoke = (uint16_t)s;
    return true;
}

uint16_t Json_BuildMotor(const char *status, char *buf, uint16_t cap)
{
    cJSON *root;

    if ((buf == NULL) || (cap == 0U))
    {
        return 0;
    }
    buf[0] = '\0';
    if (!json_scalar_ok(status))
    {
        return 0;
    }

    root = cJSON_CreateObject();
    if (root == NULL)
    {
        return 0;
    }
    if (!json_add_string(root, "motor", status))
    {
        cJSON_Delete(root);
        return 0;
    }
    return json_serialize(root, buf, cap);
}

bool Json_ParseMotor(const char *json, char *out, uint16_t cap)
{
    cJSON *root;
    cJSON *item;
    char tmp[JSON_VAL_MAX] = { 0 };
    bool ok = false;

    root = json_object_root(json);
    if (root == NULL)
    {
        return false;
    }

    item = cJSON_GetObjectItemCaseSensitive(root, "motor");
    /* 状态值是短标记（0/-1/1/2），超过 JSON_VAL_MAX 必然不是正常状态 */
    if (json_item_text(item, tmp, (uint16_t)sizeof(tmp), false) && (tmp[0] != '\0'))
    {
        if (out == NULL)
        {
            ok = true;                  /* 只关心"有没有状态" */
        }
        else if ((size_t)cap > strlen(tmp))
        {
            memcpy(out, tmp, strlen(tmp) + 1U);
            ok = true;
        }
        else
        {
            ok = false;                 /* 缓冲放不下，不返回半截状态 */
        }
    }

    cJSON_Delete(root);
    return ok;
}

uint16_t Json_BuildMotorCmd(const char *value, char *buf, uint16_t cap)
{
    cJSON *root;

    if ((buf == NULL) || (cap == 0U))
    {
        return 0;
    }
    buf[0] = '\0';
    if (!json_scalar_ok(value))
    {
        return 0;
    }

    root = cJSON_CreateObject();
    if (root == NULL)
    {
        return 0;
    }
    /* 字段名 cmd/value 与官方网关 LoRa_Send_Motor_Command() 逐字一致 */
    if (!json_add_string(root, "cmd", "motor") ||
        !json_add_string(root, "value", value))
    {
        cJSON_Delete(root);
        return 0;
    }
    return json_serialize(root, buf, cap);
}

bool Json_ParseMotorCmd(const char *json, char *value, uint16_t cap)
{
    cJSON *root;
    cJSON *cmd;
    cJSON *val;
    char tmp[JSON_VAL_MAX] = { 0 };
    bool ok = false;

    root = json_object_root(json);
    if (root == NULL)
    {
        return false;
    }

    cmd = cJSON_GetObjectItemCaseSensitive(root, "cmd");
    val = cJSON_GetObjectItemCaseSensitive(root, "value");

    /* cmd 必须恰为 "motor"：大小写敏感，防止 {"cmd":"MOTOR"} 被当成控制命令下发 */
    if ((cmd != NULL) && cJSON_IsString(cmd) && (cmd->valuestring != NULL) &&
        (strcmp(cmd->valuestring, "motor") == 0) &&
        (val != NULL) &&
        json_item_text(val, tmp, (uint16_t)sizeof(tmp), false) && (tmp[0] != '\0'))
    {
        if (value == NULL)
        {
            ok = true;                  /* 只关心"是不是电机命令" */
        }
        else if ((size_t)cap > strlen(tmp))
        {
            memcpy(value, tmp, strlen(tmp) + 1U);
            ok = true;
        }
        else
        {
            ok = false;
        }
    }

    cJSON_Delete(root);
    return ok;
}

uint16_t Json_BuildArray(const char *const *items, uint8_t n, char *buf, uint16_t cap)
{
    cJSON *arr;
    cJSON *str;

    if ((buf == NULL) || (cap == 0U))
    {
        return 0;
    }
    buf[0] = '\0';
    if ((items == NULL) && (n != 0U))
    {
        return 0;
    }

    arr = cJSON_CreateArray();
    if (arr == NULL)
    {
        return 0;
    }

    for (uint8_t i = 0U; i < n; i++)
    {
        /* 元素本身是节点上报的 JSON 原文，整段作为字符串塞进数组：
           cJSON 会把里面的引号转义，平台那边按"字符串数组"收 */
        if (!json_blob_ok(items[i]))
        {
            cJSON_Delete(arr);
            return 0;
        }
        str = cJSON_CreateString(items[i]);
        if (str == NULL)
        {
            cJSON_Delete(arr);
            return 0;
        }
        if (!cJSON_AddItemToArray(arr, str))
        {
            cJSON_Delete(str);
            cJSON_Delete(arr);
            return 0;
        }
    }

    return json_serialize(arr, buf, cap);   /* n = 0 时就是 "[]" */
}

uint16_t Json_BuildProperty(const char *const *items, uint8_t n, char *buf,
                            uint16_t cap)
{
    cJSON *arr;
    uint8_t i;

    if ((buf == NULL) || (cap == 0U))
    {
        return 0;
    }
    buf[0] = '\0';
    if ((items == NULL) && (n != 0U))
    {
        return 0;
    }

    arr = cJSON_CreateArray();
    if (arr == NULL)
    {
        return 0;
    }

    for (i = 0U; i < n; i++)
    {
        cJSON *src;
        cJSON *child;

        if (items[i] == NULL)
        {
            continue;
        }
        /* "cmd" 帧是网关发给节点的控制命令，官方网关收到后丢弃、不上报 */
        if (strstr(items[i], "\"cmd\"") != NULL)
        {
            continue;
        }

        /* 必须走护栏：MQTT/LoRa 下行都可能带深嵌套，裸解析会递归爆 1KB 栈 */
        src = json_object_root(items[i]);
        if (src == NULL)
        {
            continue;                   /* 坏帧跳过，不拖垮整包 */
        }

        /* 逐字段展开成官方格式：{"id":"Temp","value":"25.2"} */
        for (child = src->child; child != NULL; child = child->next)
        {
            cJSON *elem;
            char *num_text = NULL;
            const char *val_text;

            if (child->string == NULL)
            {
                continue;
            }
            if (child->valuestring != NULL)
            {
                val_text = child->valuestring;
            }
            else
            {
                num_text = cJSON_PrintUnformatted(child);
                if (num_text == NULL)
                {
                    continue;
                }
                val_text = num_text;
            }

            elem = cJSON_CreateObject();
            if ((elem == NULL) ||
                (!json_add_string(elem, "id", child->string)) ||
                (!json_add_string(elem, "value", val_text)) ||
                (!cJSON_AddItemToArray(arr, elem)))
            {
                if (elem != NULL)
                {
                    cJSON_Delete(elem);
                }
                if (num_text != NULL)
                {
                    cJSON_free(num_text);
                }
                cJSON_Delete(src);
                cJSON_Delete(arr);
                return 0;
            }
            if (num_text != NULL)
            {
                cJSON_free(num_text);
            }
        }
        cJSON_Delete(src);
    }

    return json_serialize(arr, buf, cap);
}

bool Json_ParseDownlink(const char *json, char *led, char *com0, char *motor,
                        uint16_t cap)
{
    cJSON *root;
    bool got = false;

    /* 三个出参全空 = 调用方什么都不想要，没有解析意义 */
    if ((led == NULL) && (com0 == NULL) && (motor == NULL))
    {
        return false;
    }
    if (json == NULL)
    {
        return false;
    }

    /* 下行的两种合法形状都要认：
       1) 官方平台：[{"id":"led","value":"50"},{"id":"com0","value":"1"}]
       2) 本工程早期约定/手工调试：{"led":"1","com0":"0","motor":"-1"} */
    /* 顶层允许是数组（官方格式）或对象（早期约定），所以走通用护栏而非 object_root */
    root = json_parse_guarded(json);
    if (root == NULL)
    {
        return false;
    }

    if (cJSON_IsArray(root))
    {
        const cJSON *item;

        cJSON_ArrayForEach(item, root)
        {
            const cJSON *id;
            cJSON *val;
            char tmp[JSON_VAL_MAX] = { 0 };
            char *out;
            int kind;

            id = cJSON_GetObjectItemCaseSensitive(item, "id");
            val = cJSON_GetObjectItemCaseSensitive(item, "value");
            if (!cJSON_IsString(id) || (id->valuestring == NULL) || (val == NULL))
            {
                continue;
            }

            out = NULL;
            if (strcmp(id->valuestring, "led") == 0)
            {
                kind = JSON_DL_LED;
                out = led;
            }
            else if (strcmp(id->valuestring, "com0") == 0)
            {
                kind = JSON_DL_COM0;
                out = com0;
            }
            else if (strcmp(id->valuestring, "motor") == 0)
            {
                kind = JSON_DL_MOTOR;
                out = motor;
            }
            else
            {
                continue;               /* com1~com3 等官方网关也不处理 */
            }

            if (!json_item_text(val, tmp, (uint16_t)sizeof(tmp), false))
            {
                continue;
            }
            if (!json_dl_legal(tmp, kind))
            {
                continue;
            }
            if (out != NULL)
            {
                if ((size_t)cap <= strlen(tmp))
                {
                    continue;
                }
                memcpy(out, tmp, strlen(tmp) + 1U);
            }
            got = true;
        }
    }
    else if (cJSON_IsObject(root))
    {
        if (json_downlink_key(root, "led", JSON_DL_LED, led, cap))
        {
            got = true;
        }
        if (json_downlink_key(root, "com0", JSON_DL_COM0, com0, cap))
        {
            got = true;
        }
        if (json_downlink_key(root, "motor", JSON_DL_MOTOR, motor, cap))
        {
            got = true;
        }
    }
    else
    {
        /* 既不是对象也不是数组：当作未知报文 */
    }

    cJSON_Delete(root);
    return got;
}

/* ==================== 自检 ==================== */

/**
  * @brief  自检用的 cJSON 分配计数钩子
  * @note   只数"净未释放块数"：装上钩子跑一遍全部组包/解包路径，回到 0 才没泄漏。
  *         这里特意不改 cJSON 源码，走 cJSON_InitHooks 官方扩展点。
  */
static int32_t s_heap_live;

static void *json_probe_malloc(size_t size)
{
    void *p = malloc(size);

    if (p != NULL)
    {
        s_heap_live++;
    }
    return p;
}

static void json_probe_free(void *p)
{
    if (p != NULL)
    {
        s_heap_live--;
        free(p);
    }
}

/**
  * @brief  在计数钩子下反复调用各条路径，返回净未释放块数（0 = 无泄漏）
  */
static int32_t json_selftest_heap_probe(void)
{
    static const char *const items[2] =
    {
        "{\"Temp\":\"25.2\",\"Hum\":\"54.1\",\"ILL\":\"12345\",\"SMOKE\":\"678\"}",
        "{\"motor\":\"0\"}"
    };
    char buf[JSON_BUF_SMALL];
    char gw[JSON_BUF_GATEWAY];
    char val[JSON_VAL_MAX];
    float t;
    float h;
    uint32_t lux;
    uint16_t smoke;
    cJSON_Hooks hooks;

    hooks.malloc_fn = json_probe_malloc;
    hooks.free_fn   = json_probe_free;

    s_heap_live = 0;
    cJSON_InitHooks(&hooks);

    /* 4 轮足够暴露"每轮漏一点"的问题；每轮都覆盖成功和失败分支 */
    for (uint16_t round = 0U; round < 4U; round++)
    {
        (void)Json_BuildSensor("25.2", "54.1", 12345U, 678U, buf, (uint16_t)sizeof(buf));
        (void)Json_ParseSensor(buf, &t, &h, &lux, &smoke);
        (void)Json_BuildMotor("-1", buf, (uint16_t)sizeof(buf));
        (void)Json_ParseMotor(buf, val, (uint16_t)sizeof(val));
        (void)Json_BuildMotorCmd("-1", buf, (uint16_t)sizeof(buf));
        (void)Json_ParseMotorCmd(buf, val, (uint16_t)sizeof(val));
        (void)Json_BuildArray(items, 2U, gw, (uint16_t)sizeof(gw));
        (void)Json_ParseDownlink("{\"led\":\"1\",\"com0\":\"0\",\"motor\":\"2\"}",
                                 val, NULL, NULL, (uint16_t)sizeof(val));
        (void)Json_GetString("{\"Temp\":\"25.2\"}", "Temp", val, (uint16_t)sizeof(val));

        /* 失败分支同样要回收内存（解析失败/in 太小/组合失败） */
        (void)Json_ParseSensor("not json", &t, &h, &lux, &smoke);
        (void)Json_ParseMotor("{\"x\":1}", val, (uint16_t)sizeof(val));
        (void)Json_ParseMotorCmd("{\"cmd\":\"led\",\"value\":\"1\"}", val, (uint16_t)sizeof(val));
        (void)Json_BuildSensor("25.2", "54.1", 12345U, 678U, buf, 8U);
        (void)Json_BuildArray(items, 2U, gw, 8U);
        (void)Json_ParseDownlink("{\"led\":\"9\"}", val, NULL, NULL, (uint16_t)sizeof(val));
    }

    cJSON_InitHooks(NULL);              /* 恢复默认 malloc/free/realloc，不影响别处 */

    return s_heap_live;
}

int Json_SelfTest(void)
{
    /* 静态缓冲：M3 栈默认只有 1KB，自检的 256B/512B 缓冲不能放栈上。
       Json_SelfTest 本身不是重入函数，用静态局部变量安全。 */
    static char buf[JSON_BUF_SMALL];
    static char gw_buf[JSON_BUF_GATEWAY];
    static const char *items2[2];
    char led[JSON_VAL_MAX] = { 0 };
    char com0[JSON_VAL_MAX] = { 0 };
    char motor[JSON_VAL_MAX] = { 0 };
    char val[JSON_VAL_MAX] = { 0 };
    float t = 0.0f;
    float h = 0.0f;
    uint32_t lux = 0U;
    uint16_t smoke = 0U;
    uint16_t len = 0U;
    uint16_t id = 0U;

#define JSON_ST(cond)                                                          \
    do {                                                                       \
        id++;                                                                  \
        if (!(cond)) {                                                         \
            Uart_Printf(UART_Debug, "[Json_SelfTest] FAIL #%u: %s\r\n",        \
                        (unsigned)id, #cond);                                  \
            return (int)id;                                                    \
        }                                                                      \
    } while (0)

    /* ---- 1. 采集节点组包：必须与官方 sprintf 的输出逐字一致 ---- */
    len = Json_BuildSensor("25.2", "54.1", 12345U, 678U, buf, (uint16_t)sizeof(buf));
    JSON_ST(len == (uint16_t)strlen(buf));
    JSON_ST(strcmp(buf, "{\"Temp\":\"25.2\",\"Hum\":\"54.1\","
                        "\"ILL\":\"12345\",\"SMOKE\":\"678\"}") == 0);

    /* ---- 2. 采集节点解包：官方样例原文（含尾随 \r\n 的 LoRa 帧） ---- */
    JSON_ST(Json_ParseSensor(buf, &t, &h, &lux, &smoke));
    JSON_ST(fabs((double)t - 25.2) < 0.001);
    JSON_ST(fabs((double)h - 54.1) < 0.001);
    JSON_ST(lux == 12345U);
    JSON_ST(smoke == 678U);
    JSON_ST(Json_ParseSensor("{\"Temp\":\"-12.3\",\"Hum\":\"0\",\"ILL\":\"0\","
                             "\"SMOKE\":\"0\"}\r\n", &t, &h, &lux, &smoke));
    JSON_ST(fabs((double)t + 12.3) < 0.001);

    /* ---- 3. 电机状态帧 {"motor":"x"}，-1 是左移，负号不能丢 ---- */
    len = Json_BuildMotor("0", buf, (uint16_t)sizeof(buf));
    JSON_ST(len == (uint16_t)strlen(buf));
    JSON_ST(strcmp(buf, "{\"motor\":\"0\"}") == 0);
    JSON_ST(Json_ParseMotor(buf, val, (uint16_t)sizeof(val)));
    JSON_ST(strcmp(val, "0") == 0);

    len = Json_BuildMotor("-1", buf, (uint16_t)sizeof(buf));
    JSON_ST(strcmp(buf, "{\"motor\":\"-1\"}") == 0);
    JSON_ST(Json_ParseMotor(buf, val, (uint16_t)sizeof(val)));
    JSON_ST(strcmp(val, "-1") == 0);

    /* ---- 4. 网关→电机节点命令帧 {"cmd":"motor","value":"x"} ---- */
    len = Json_BuildMotorCmd("-1", buf, (uint16_t)sizeof(buf));
    JSON_ST(len == (uint16_t)strlen(buf));
    JSON_ST(strcmp(buf, "{\"cmd\":\"motor\",\"value\":\"-1\"}") == 0);
    JSON_ST(Json_ParseMotorCmd(buf, val, (uint16_t)sizeof(val)));
    JSON_ST(strcmp(val, "-1") == 0);
    /* cmd 不是 motor 的帧（比如平台下发的 led）不能当电机命令 */
    JSON_ST(!Json_ParseMotorCmd("{\"cmd\":\"led\",\"value\":\"1\"}",
                                val, (uint16_t)sizeof(val)));

    /* ---- 5. 平台下行 {"led"/"com0"/"motor"}：单键、多键、白名单 ---- */
    val[0] = '\0';
    JSON_ST(Json_ParseDownlink("{\"led\":\"1\"}", val, NULL, NULL,
                               (uint16_t)sizeof(val)));
    JSON_ST(strcmp(val, "1") == 0);
    JSON_ST(Json_ParseDownlink("{\"com0\":\"0\"}", NULL, com0, NULL,
                               (uint16_t)sizeof(com0)));
    JSON_ST(strcmp(com0, "0") == 0);
    JSON_ST(Json_ParseDownlink("{\"motor\":\"-1\"}", NULL, NULL, motor,
                               (uint16_t)sizeof(motor)));
    JSON_ST(strcmp(motor, "-1") == 0);

    led[0] = '\0'; com0[0] = '\0'; motor[0] = '\0';
    JSON_ST(Json_ParseDownlink("{\"led\":\"1\",\"com0\":\"1\",\"motor\":\"2\"}",
                               led, com0, motor, JSON_VAL_MAX));
    JSON_ST(strcmp(led, "1") == 0);
    JSON_ST(strcmp(com0, "1") == 0);
    JSON_ST(strcmp(motor, "2") == 0);

    /* 值越界 / 键不认识：一个都不能算识别成功。
       led 是 0~100 的亮度百分比，"9" 其实合法（旧自检误用例，导致上电必报 JSON FAIL） */
    JSON_ST(!Json_ParseDownlink("{\"led\":\"101\"}", led, NULL, NULL,
                                (uint16_t)sizeof(led)));
    JSON_ST(!Json_ParseDownlink("{\"fan\":\"1\"}", led, NULL, NULL,
                                (uint16_t)sizeof(led)));
    /* 出参全空没有意义 */
    JSON_ST(!Json_ParseDownlink("{\"led\":\"1\"}", NULL, NULL, NULL, JSON_VAL_MAX));

    /* ---- 6. 缺字段：四个字段缺任一都必须失败，且不改输出 ---- */
    t = -99.0f;
    JSON_ST(!Json_ParseSensor("{\"Temp\":\"25.2\",\"Hum\":\"54.1\",\"ILL\":\"12345\"}",
                              &t, &h, &lux, &smoke));
    JSON_ST(t == -99.0f);
    JSON_ST(!Json_ParseSensor("{\"motor\":\"0\"}", &t, &h, &lux, &smoke));
    JSON_ST(!Json_ParseMotor("{\"Temp\":\"25.2\"}", val, (uint16_t)sizeof(val)));
    /* 键名大小写敏感：平台发 "temp" 属于格式错误，不能默默接受 */
    JSON_ST(!Json_GetString("{\"temp\":\"25.2\"}", "Temp", val,
                            (uint16_t)sizeof(val)));

    /* ---- 7. 值超范围：越界拒绝，边界值放行 ---- */
    JSON_ST(!Json_ParseSensor("{\"Temp\":\"126\",\"Hum\":\"54.1\",\"ILL\":\"12345\","
                              "\"SMOKE\":\"678\"}", &t, &h, &lux, &smoke));
    JSON_ST(!Json_ParseSensor("{\"Temp\":\"25.2\",\"Hum\":\"100.1\",\"ILL\":\"12345\","
                              "\"SMOKE\":\"678\"}", &t, &h, &lux, &smoke));
    JSON_ST(!Json_ParseSensor("{\"Temp\":\"25.2\",\"Hum\":\"54.1\",\"ILL\":\"200001\","
                              "\"SMOKE\":\"678\"}", &t, &h, &lux, &smoke));
    JSON_ST(!Json_ParseSensor("{\"Temp\":\"25.2\",\"Hum\":\"54.1\",\"ILL\":\"12345\","
                              "\"SMOKE\":\"10001\"}", &t, &h, &lux, &smoke));
    JSON_ST(Json_ParseSensor("{\"Temp\":\"-40\",\"Hum\":\"0\",\"ILL\":\"0\","
                             "\"SMOKE\":\"0\"}", &t, &h, &lux, &smoke));
    JSON_ST(Json_ParseSensor("{\"Temp\":\"125\",\"Hum\":\"100\",\"ILL\":\"200000\","
                             "\"SMOKE\":\"10000\"}", &t, &h, &lux, &smoke));
    JSON_ST(lux == 200000U);
    JSON_ST(smoke == 10000U);
    /* 值直接给数字（非字符串）也应能转成数值 */
    JSON_ST(Json_ParseSensor("{\"Temp\":25.2,\"Hum\":54.1,\"ILL\":12345,"
                             "\"SMOKE\":678}", &t, &h, &lux, &smoke));

    /* ---- 8. 非 JSON / NULL / 半帧 / 尾随垃圾 ---- */
    JSON_ST(!Json_ParseSensor(NULL, &t, &h, &lux, &smoke));
    JSON_ST(!Json_ParseSensor("", &t, &h, &lux, &smoke));
    JSON_ST(!Json_ParseSensor("hello", &t, &h, &lux, &smoke));
    JSON_ST(!Json_ParseSensor("[1,2,3]", &t, &h, &lux, &smoke));
    JSON_ST(!Json_ParseSensor("{\"Temp\":\"25.2\"", &t, &h, &lux, &smoke));
    JSON_ST(!Json_ParseSensor("{\"Temp\":\"25.2\",\"Hum\":\"54.1\",\"ILL\":\"1\","
                              "\"SMOKE\":\"1\"}xx", &t, &h, &lux, &smoke));
    JSON_ST(!Json_GetString(NULL, "Temp", val, (uint16_t)sizeof(val)));
    JSON_ST(!Json_GetString("{\"Temp\":\"25.2\"}", NULL, val,
                            (uint16_t)sizeof(val)));
    JSON_ST(Json_GetString("{\"Temp\":\"25.2\"}", "Temp", val,
                           (uint16_t)sizeof(val)));
    JSON_ST(strcmp(val, "25.2") == 0);
    /* number / bool 也按字符串返回 */
    JSON_ST(Json_GetString("{\"n\":42,\"b\":true}", "n", val,
                           (uint16_t)sizeof(val)));
    JSON_ST(strcmp(val, "42") == 0);
    JSON_ST(Json_GetString("{\"n\":42,\"b\":true}", "b", val,
                           (uint16_t)sizeof(val)));
    JSON_ST(strcmp(val, "true") == 0);
    /* 超长值截断但仍返回 true（契约要求） */
    JSON_ST(Json_GetString("{\"Temp\":\"25.25\"}", "Temp", val, 4U));
    JSON_ST(strcmp(val, "25.") == 0);
    /* 嵌套深度保护：10 层嵌套超过 JSON_MAX_DEPTH，解析前就该被挡下 */
    JSON_ST(!json_depth_ok("{\"a\":{\"b\":{\"c\":{\"d\":{\"e\":{\"f\":"
                           "{\"g\":{\"h\":{\"i\":{\"j\":1}}}}}}}}}}",
                           (uint8_t)JSON_MAX_DEPTH));
    /* 字符串里的括号不算嵌套深度（否则正常值会被误杀） */
    JSON_ST(json_depth_ok("{\"Temp\":\"[[[[[[[[[[[[\"}", (uint8_t)JSON_MAX_DEPTH));

    /* ---- 9. 网关数组：0 个元素 → []；2 个元素 → 元素是字符串原文 ---- */
    len = Json_BuildArray(NULL, 0U, gw_buf, (uint16_t)sizeof(gw_buf));
    JSON_ST(len == 2U);
    JSON_ST(strcmp(gw_buf, "[]") == 0);

    items2[0] = "{\"Temp\":\"25.2\",\"Hum\":\"54.1\",\"ILL\":\"12345\",\"SMOKE\":\"678\"}";
    items2[1] = "{\"motor\":\"0\"}";
    len = Json_BuildArray(items2, 2U, gw_buf, (uint16_t)sizeof(gw_buf));
    JSON_ST(len == (uint16_t)strlen(gw_buf));
    /* 组出来的必须是合法数组，且解析回来能还原两段 JSON 原文（引号被转义是正常的） */
    {
        cJSON *arr = cJSON_Parse(gw_buf);
        bool ok_arr = (arr != NULL) && cJSON_IsArray(arr) &&
                      (cJSON_GetArraySize(arr) == 2);
        bool ok_e0 = false;
        bool ok_e1 = false;

        if (ok_arr)
        {
            cJSON *e0 = cJSON_GetArrayItem(arr, 0);
            cJSON *e1 = cJSON_GetArrayItem(arr, 1);

            ok_e0 = (e0 != NULL) && (e0->valuestring != NULL) &&
                    (strcmp(e0->valuestring, items2[0]) == 0);
            ok_e1 = (e1 != NULL) && (e1->valuestring != NULL) &&
                    (strcmp(e1->valuestring, items2[1]) == 0);
        }
        cJSON_Delete(arr);
        JSON_ST(ok_arr);
        JSON_ST(ok_e0);
        JSON_ST(ok_e1);
    }

    /* ---- 10. 超长输入 / 缓冲不足 ---- */
    /* 缓冲不够时返回 0 且 buf 保持空串，绝不输出半截 JSON */
    buf[0] = 'X';
    JSON_ST(Json_BuildSensor("25.2", "54.1", 12345U, 678U, buf, 10U) == 0);
    JSON_ST(buf[0] == '\0');
    JSON_ST(Json_BuildMotorCmd("-1", buf, 8U) == 0);
    JSON_ST(buf[0] == '\0');
    JSON_ST(Json_BuildArray(items2, 2U, gw_buf, 8U) == 0);
    JSON_ST(gw_buf[0] == '\0');
    /* 非法取值不让组包（引号/控制字符会破坏报文语义） */
    JSON_ST(Json_BuildMotor("a\"b", buf, (uint16_t)sizeof(buf)) == 0);
    JSON_ST(Json_BuildSensor("", "54.1", 1U, 1U, buf, (uint16_t)sizeof(buf)) == 0);
    /* 超过 JSON_IN_MAX 的输入按非法处理：不再浪费 CPU 解析 */
    {
        static char big[1090];
        memset(big, 'a', sizeof(big) - 1U);
        big[sizeof(big) - 1U] = '\0';
        JSON_ST(!Json_ParseSensor(big, &t, &h, &lux, &smoke));
    }

    /* ---- 11. 内存：反复调用后净未释放块数必须为 0 ---- */
    JSON_ST(json_selftest_heap_probe() == 0);

    Uart_Printf(UART_Debug, "[Json_SelfTest] PASS, %u checks\r\n", (unsigned)id);
    return 0;

#undef JSON_ST
}

#else   /* JSON_UTIL_ENABLE == 0：整段编成空函数，调用方不用加条件编译 */

bool Json_GetString(const char *json, const char *key, char *out, uint16_t cap)
{
    (void)json;
    (void)key;
    (void)out;
    (void)cap;
    return false;
}

uint16_t Json_BuildSensor(const char *temp, const char *hum,
                          uint32_t lux, uint16_t smoke,
                          char *buf, uint16_t cap)
{
    (void)temp;
    (void)hum;
    (void)lux;
    (void)smoke;
    (void)buf;
    (void)cap;
    return 0;
}

bool Json_ParseSensor(const char *json, float *temp, float *hum,
                      uint32_t *lux, uint16_t *smoke)
{
    (void)json;
    (void)temp;
    (void)hum;
    (void)lux;
    (void)smoke;
    return false;
}

uint16_t Json_BuildMotor(const char *status, char *buf, uint16_t cap)
{
    (void)status;
    (void)buf;
    (void)cap;
    return 0;
}

bool Json_ParseMotor(const char *json, char *out, uint16_t cap)
{
    (void)json;
    (void)out;
    (void)cap;
    return false;
}

uint16_t Json_BuildMotorCmd(const char *value, char *buf, uint16_t cap)
{
    (void)value;
    (void)buf;
    (void)cap;
    return 0;
}

bool Json_ParseMotorCmd(const char *json, char *value, uint16_t cap)
{
    (void)json;
    (void)value;
    (void)cap;
    return false;
}

uint16_t Json_BuildArray(const char *const *items, uint8_t n, char *buf, uint16_t cap)
{
    (void)items;
    (void)n;
    (void)buf;
    (void)cap;
    return 0;
}

bool Json_ParseDownlink(const char *json, char *led, char *com0, char *motor,
                        uint16_t cap)
{
    (void)json;
    (void)led;
    (void)com0;
    (void)motor;
    (void)cap;
    return false;
}

int Json_SelfTest(void)
{
    return 0;
}

#endif  /* JSON_UTIL_ENABLE */

/**
  * ==================== 与官方实现对照 ====================
  *
  * 一、报文格式逐字对齐（实验 13）
  *   采集节点上行  {"Temp":"25.2","Hum":"54.1","ILL":"12345","SMOKE":"678"}
  *                 ← 官方 node/main.c:302-313 sprintf("\"Temp\":\"%s\",...")；
  *                   四个值都是字符串，键序固定，本层 Json_BuildSensor 用
  *                   cJSON_CreateString 保证输出引号（number 会丢引号，平台收不了）。
  *   电机节点上行  {"motor":"0"}       ← 官方 node/main.c 状态帧，0/-1/1/2
  *   网关→电机节点 {"cmd":"motor","value":"-1"}
  *                 ← 官方 gw/lora.c:456-470 LoRa_Send_Motor_Command() 的 sprintf 原文，
  *                   键序 cmd→value，value 是字符串（负数 -1 直接透传）。
  *   平台→网关下行 {"led":"1"} / {"com0":"1"} / {"motor":"-1"}
  *                 ← 官方 gw/EC600M.c:374-445 cJSON_Parse 后逐字段比较；
  *                   差别是官方平台下发是 [{"id":"led","value":"1"}] 的数组元素，
  *                   本工程契约取"扁平对象"，所以 Json_ParseDownlink 直接查顶层键。
  *
  * 二、有意与官方不同（本工程契约要求）
  *   1. 官方 gw/lora.c:409-450 上报数组的元素是 {"id":"Temp","value":"25.2"} 对象，
  *      本层 Json_BuildArray 按契约把节点 JSON 原文作为字符串元素塞进数组
  *      （["{...}","{...}"]，引号由 cJSON 转义）。若平台侧要求官方 id/value 结构，
  *      改 Json_BuildArray 一处即可，其余接口不受影响。
  *   2. 官方用 sscanf 按固定键序"硬解"，字段顺序一变就解错；本层走 cJSON 按键名取，
  *      顺序无关，缺字段/多字段都能正确报错（Json_ParseSensor 失败返回 false）。
  *   3. 官方对平台下发的值基本不校验（atoi 后直接用），本层把白名单和量程收在这里，
  *      坏值在下发前就被拦掉。
  *
  * 三、内存
  *   每个 cJSON 树用 cJSON_Delete，每次 cJSON_PrintUnformatted 用 cJSON_free；
  *   Json_SelfTest 的 json_selftest_heap_probe() 用 cJSON_InitHooks 统计净未释放块数，
  *   跑 4 轮（含失败分支）后必须为 0，之后恢复默认钩子。
  */
