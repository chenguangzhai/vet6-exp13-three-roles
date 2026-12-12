/**
  * JSON 封装层（基于官方同款 ThirdParty/cJSON）
  *
  * 官方四种报文（实验 13）：
  *   采集节点上行  {"Temp":"25.2","Hum":"54.1","ILL":"12345","SMOKE":"678"}   ← 值都是字符串
  *   电机节点上行  {"motor":"0"}      （0=HOME -1=左 1=右 2=FAULT）
  *   网关→电机节点 {"cmd":"motor","value":"-1"}
  *   平台→网关     {"led":"1"} / {"com0":"1"} / {"motor":"-1"}
  *
  * 约定：
  *   - 对外值一律按字符串取（官方平台下发也是字符串），内部再校验范围；
  *   - 解析前检查长度/NUL，解析失败返回 false，绝不把平台字符串直接当数值用；
  *   - 缓冲由调用方提供：单帧 256B 足够，网关打包数组用 512B；
  *   - 不动态嵌套分配大对象，STM32F103 RAM 有限。
  */
#ifndef __JSON_UTIL_H
#define __JSON_UTIL_H

#include <stdint.h>
#include <stdbool.h>

/* 1 = 启用；0 = 编成空函数 */
#define JSON_UTIL_ENABLE    1

#define JSON_BUF_SMALL      256U
#define JSON_BUF_GATEWAY    512U
#define JSON_VAL_MAX        24U

/**
  * 函    数：取顶层字符串值（数字/bool 也按字符串返回）
  * 参    数：json 原文；key 键名；out/cap 输出；cap 建议 JSON_VAL_MAX
  * 返 回 值：true = 找到了
  */
bool Json_GetString(const char *json, const char *key, char *out, uint16_t cap);

/**
  * 函    数：组采集节点上行 JSON
  * 参    数：temp/hum 已格式化的字符串（如 "25.2"）；lux/smoke 数值
  * 返 回 值：写入长度（不含 NUL）；0 = 失败
  */
uint16_t Json_BuildSensor(const char *temp, const char *hum,
                          uint32_t lux, uint16_t smoke,
                          char *buf, uint16_t cap);

/**
  * 函    数：解采集节点上行 JSON
  * 返 回 值：true = 四个字段都在且格式合理
  */
bool Json_ParseSensor(const char *json, float *temp, float *hum,
                      uint32_t *lux, uint16_t *smoke);

/**
  * 函    数：组 {"motor":"<status>"}
  */
uint16_t Json_BuildMotor(const char *status, char *buf, uint16_t cap);

/**
  * 函    数：解 {"motor":"<status>"}，out 收到状态字符串
  */
bool Json_ParseMotor(const char *json, char *out, uint16_t cap);

/**
  * 函    数：组 {"cmd":"motor","value":"<value>"}
  */
uint16_t Json_BuildMotorCmd(const char *value, char *buf, uint16_t cap);

/**
  * 函    数：解 {"cmd":"motor","value":"<value>"}
  * 返 回 值：true = cmd 恰为 motor 且 value 非空
  */
bool Json_ParseMotorCmd(const char *json, char *value, uint16_t cap);

/**
  * 函    数：网关把节点数据打包成 JSON 数组
  * 参    数：items 字符串数组；n 个数；buf/cap 输出（建议 JSON_BUF_GATEWAY）
  * 返 回 值：写入长度；0 = 失败
  */
uint16_t Json_BuildArray(const char *const *items, uint8_t n, char *buf, uint16_t cap);

/**
  * 函    数：把若干"节点 JSON 原文"展开成官方 MQTT 属性数组
  * 参    数：items 节点 JSON 数组（如 {"Temp":"25.2",...,"SMOKE":"678"}）；n 个数
  * 返 回 值：形如 [{"id":"Temp","value":"25.2"},...]；含 "cmd" 的帧会被丢弃
  * 说    明：官方网关 gw/lora.c 就是按 id/value 对象数组上报的，平台按 id 解析；
  *           把节点原文当字符串塞数组（Json_BuildArray）平台端收不到属性。
  */
uint16_t Json_BuildProperty(const char *const *items, uint8_t n, char *buf,
                            uint16_t cap);

/**
  * 函    数：解析网关下行（led/com0/motor 任选其一或多个）
  * 参    数：led/com0 可为 NULL；motor 输出命令字符串
  * 返 回 值：true = 至少识别出一个字段
  */
bool Json_ParseDownlink(const char *json, char *led, char *com0, char *motor,
                        uint16_t cap);

/**
  * 函    数：自检：官方四类 JSON 样例的组包/解包/异常输入
  * 返 回 值：0 = 全过；非 0 = 第几项失败
  */
int Json_SelfTest(void);

#endif /* __JSON_UTIL_H */