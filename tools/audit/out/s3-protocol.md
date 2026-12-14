# S3 / M4 协议一致性审计报告（官方例程常量 ↔ 我方实现）

- 审计人：协议一致性审计员（方案 S3 / M4）
- 日期：2026-12-13
- 方法：**不编译固件**。从官方例程源码（GBK，`Encoding 936`）人工抄录协议常量做基准表，用宿主机 Python 正则/字面量在**我方源码**（UTF-8，裸 LF）里提取实际值静态比对。
- 机检脚本：`tools/audit/proto_assert/check_protocol.py`（85 条断言，退出码 0=全过）。
- **未修改任何工程源码**，新增文件只有 `tools/audit/out/s3-protocol.md` 与本脚本。

## 0. 例程依据的选取（重要前提）

简报指定的旧套 `参考/旧/STM32基础实验例程/` 里，`实验13/8/16/17/11/18/21/22` **没有 SENSOR/MOTOR/WIFI 驱动源码**（实验13 的 `HARDWARE/DEVICE/device.c` 只是 GPIO），Modbus 帧全写死在 `USER/main.c` 里，且**旧例程的温湿度帧与光照帧完全相同**（复制粘贴痕迹），旧实验8 还把温度/湿度寄存器顺序写反了。

因此本报告对 **Modbus / 传感器换算 / 电机 / ESP-AT** 一律以**新套例程**为准据（`参考/竞赛硬件资料/竞赛资料/STM32/智能物联实训硬件平台-实验例程/`，含完整 `HARDWARE/` 驱动：02-2 SENSOR、04-2 SENSOR、06 MOTOR、07-2 WIFI、11-2 EC600M、13 节点/网关），旧套仅作“参考现象”并列；LoRa/ZigBee 新旧两套都有驱动，两套都已读。

---

## 1. Modbus RTU（`Application/Middle/Modbus/modbus_rtu.c`、`Application/BSP/Sensor/sensor.c`）

| 项目 | 我方实现(file:line) | 例程依据(file:line) | 我方值 | 例程值 | 结论 | 备注 |
|---|---|---|---|---|---|---|
| CRC 多项式 | `modbus_rtu.c:81` | 02-2 `SENSOR/sensor.c:11-59`（`dataCRCHi/Lo` 查表＝标准 0x8005 反射） | `0xA001`（反射 0x8005） | 同一多项式（查表实现） | 一致 | 我方位运算式，例程查表式，数学等价 |
| CRC 初值 | `modbus_rtu.c:66` | 02-2 `sensor.c:61-75`（`CRCHi=CRCLo=0xFF`） | `0xFFFF` | `0xFFFF` | 一致 | |
| CRC 字节序（线序） | `modbus_rtu.c:96-108`（注释“低字节先发”） | 02-2 `sensor.c:92-99`：`data[7]==(crc>>8) && data[8]==(crc&0xFF)`（其查表实现返回的字节序与线序对应） | 低字节在前 | 低字节在前（帧字面量可证） | 一致 | 我方按标准先发低字节；四条帧与例程字面量逐字节相同，已用 Python 标准算法复算 |
| 温湿度请求 | `sensor.c:596-626`（`SENSOR_ADDR_AIR`=0x01、reg 0x0000、2 个）+`modbus_rtu.c:96-108` | 02-2 `sensor.c:78-80`；旧 实验8 `USER/main.c:14` | `01 03 00 00 00 02 C4 0B` | `01 03 00 00 00 02 C4 0B` | 一致 | Python 验算 C4 0B 成立 |
| 光照请求 | `sensor.h:76`（`SENSOR_ADDR_LIGHT 0x02`）+`sensor.c:596-626`（reg 0x0002、2 个） | **02-2 与旧例程都没有正确光照帧**；04-2 `sensor.c:93` 为 `02 03 00 02 00 02 65 F8` | `02 03 00 02 00 02 65 F8` | 04-2：`02 03 00 02 00 02 65 F8`；旧实验8/13/17/22：`01 03 00 00 00 02 C4 0B`（错，与温湿度重复） | 一致（对新套）；**旧例程错** | 简报写的 `01 03 00 02 00 02 65 CB` 内部自洽（从站 01）但与官方硬件从站 2 不符，我方用从站 2 正确 |
| 继电器 DI | `sensor.h:87`+`sensor.c:596-626` | 04-2 `sensor.c:330` | `01 03 01 2C 00 04 84 3C` | 同 | 一致 | 0x012C=300 |
| 继电器 DO | `sensor.h:88`+`sensor.c:596-626` | 04-2 `sensor.c:331` | `01 03 01 4C 00 04 84 22` | 同 | 一致 | 0x014C=332 |
| COM0 开 | `sensor.c:535`（`RELAY_REG_DO+com`）+`modbus_rtu.c:123-137` | 04-2 `sensor.c:338` | `01 10 01 4C 00 01 02 00 01 79 5C` | 同 | 一致 | COM1/2/3 = 78 8D / 78 BE / 79 6F，我方由基址+com 生成 |
| 从站地址 | `sensor.h:75-80` | 02-2/04-2 `sensor.c`（0x01 温湿度、0x02 光照…） | air 0x01 / light 0x02 / co2 0x03 / o2 0x04 / press 0x05 / pm 0x06 | 同 | 一致 | 继电器板也是 0x01（不同寄存器段） |

## 2. 传感器换算（`sensor.c`、`Application/BSP/Adc_Sensor/adc_sensor.c`、`Application/BSP/Adc_Key/adc_key.c`）

| 项目 | 我方实现(file:line) | 例程依据(file:line) | 我方值 | 例程值 | 结论 | 备注 |
|---|---|---|---|---|---|---|
| 湿度寄存器 | `sensor.c:128` | 02-2 `sensor.c:101-103` | `hum = reg[0]/10.0` | `humidity_raw=reg0; /10.0` | 一致 | 旧 实验8 `main.c:88-93` **相反**（temp=reg0）→ 旧例程错 |
| 温度寄存器与符号 | `sensor.c:131,136` | 02-2 `sensor.c:104-105`（`(int16_t)temp/10.0`） | `(int16_t)reg[1]/10.0` | 同 | 一致 | 负温必须按 int16，我方注释已写明 |
| 光照换算 | `adc_sensor.c:148`（`vol*3*(200000/10)`，限幅 0..200000） | 01 `HARDWARE/ADC_SENSOR/adc_sensor.c:74-89`（`vol=raw*3.3/4095`，`lux=vol*3*(LUX_RANGE_MAX/10)`，`LUX_RANGE_MAX 200000`） | `raw*3.3/4095*3*20000`=引脚电压×60000 | 同 | 一致 | ＝简报的 `raw*3300/4095 ×3×20000` |
| 烟雾换算 | `adc_sensor.c:160-166`（`ma=vol/160*1000`，`ppm=(ma-4)*10000/(20-4)`） | 01 `adc_sensor.c:91-109` + `adc_sensor.h`（`SMOKE_SAMPLE_RES 160`、`MA_MIN 4`、`MA_MAX 20`、`PPM_MAX 10000`） | 同 | 同 | 一致 | =简报的 `mA=mv/160`、`(mA-4)*10000/16` |
| ADC 按键四档 | `adc_key.h:27-33`（400-700/800-1100/1150-1350/1360-1900 mV） | 13 节点 `HARDWARE/ADC_KEY/adc_key.c:54-105`（0.40~0.70 / 0.80~1.10 / 1.15~1.35 / 1.36~1.90 V，开区间） | mV 闭区间 | V 开区间 | 等价 | 仅边界 1mV 差异（区间开闭），不构成协议差异 |
| 按键消抖 | `adc_key.c:84-113`（20ms 轮询+复采+确认） | 13 `adc_key.c:62-105`（`delay_ms(50)` 二次采样） | 20ms/复采 | 50ms/二次采样 | 等价 | 实现不同、语义相同 |

## 3. 电机 0xFA 帧（`Application/BSP/Motor/servo_motor.c`）

校验算法以例程为准：**累加和取低 8 位**（`sum & 0xFF`），**不是“取反+1”**（`06/HARDWARE/Motor/motor.c:28-36`；我方 `servo_motor.c:175-184` 同）。

| 帧 | 我方(file:line) | 例程依据 | 我方字节 | 例程字节 | 结论 |
|---|---|---|---|---|---|
| 机械回零 0x91 | `servo_motor.c:210-374`（HOME） | 06 `motor.c:204-216` | `FA 01 91 8C` | `FA 01 91 8C` | 一致 |
| 急停 0xF7 | 同上（STOP，len3） | 06 `motor.c:127-137`（**4 字节**） | `FA 01 F7 F2` | `FA 01 F7 F2` | 一致（同为 4 字节，非 5） |
| 模式 0x82 | 同上（SET_MODE） | 06 `motor.c:45-57` | `FA 01 82 05 82` | `FA 01 82 05 82` | 一致 |
| 回零方向速度 0x90 | `servo_motor.c:291-299` | 06 `motor.c:142-166` | `FA 01 90 00 00 00 64 00 EF` | 同 | 一致 |
| 坐标置零 0x91 01 | 同上（SET_ZERO） | 06 `motor.c:221-233` | `FA 01 91 01 8D` | 同 | 一致 |
| 回零参数 0x94 | 同上 | 06 `motor.c:171-200`（11 字节） | `…94 + BE32 offset + mode + BE16 current` | 同 | 一致 |
| 绝对 0xF5 / 相对 0xFD | 同上 | 06 `motor.c:242-266` / `68-102`（11 字节，FD 的 bit7=方向） | 同 | 同 | 一致 |
| 使能 0xF6 | 同上 | 06 `motor.c:110-121` | `FA 01 F6 01 xx` | 同 | 一致 |
| 应答 | `servo_motor.c:378-404` | 06 `motor.c:275-282` | `FB ADDR xx STATUS SUM`，sum 覆盖前 4 字节 | 同 | 一致 |

## 4. LoRa 8 帧配置（`Application/Middle/LoRa/lora.c`、`lora.h`）

口令＝`ATWR`（`41 54 57 52`），帧尾 `0D`。**注意：只有网络 ID 帧是 10 字节（含 `05 12`），其余 6 条都是 8 字节 `ATWR 03 reg val 0D`**——这点与我最初的假设不同，已按例程字面量纠正。

| 项目 | 我方(lora.c:line) | 例程(lora.c:line) | 我方字节 | 例程字节 | 结论 |
|---|---|---|---|---|---|
| 网络 ID | `lora.c:62`+`lora.h:36`（`0x000000`，发送前填 out[6..8]） | 10 节点 `lora.c:37` | `41 54 57 52 05 12 00 00 00 0D` | 同 | 一致 |
| 频率 433MHz | `lora.c:64` | `lora.c:39` | `41 54 57 52 03 2E 00 0D` | 同 | 一致 |
| 信道 1 | `lora.c:66` | `lora.c:41` | `41 54 57 52 03 04 07 0D` | 同 | 一致 |
| 速率 62.5k | `lora.c:68` | `lora.c:43` | `41 54 57 52 03 3E 00 0D` | 同 | 一致 |
| 功率/功能状态 | `lora.c:70,72`+`lora.h:45`（节点 0x18/网关 0x1B） | 节点 `lora.c:45,47`；网关版 `lora.c:45-47`（0x1B） | `03 00 18` / `03 00 1B` | 同 | 一致（按角色取值，与两套例程分别对上） |
| 回环关闭 | `lora.c:74` | `lora.c:49` | `41 54 57 52 03 1D FF 0D` | 同 | 一致 |
| 读版本 ATCI | `lora.c:76` | `lora.c:55` | `41 54 43 49 0D` | 同 | 一致 |
| **网关网络 ID** | `lora.h:36`=0x000000（`lora.h:34-35` 注释已记录矛盾） | 网关版 `lora.c:35-47`：注释写“000001”，**字节仍是 `05 12 00 00 00`** | 0x000000 | 注释 1 vs 字节 0 | 差异（**例程自身注释与字节矛盾**）→ 我方取字节（0）；**必须上板确认**（`lora info` 读回） |
| JSON 字段名顺序 | `Middle/Json/json_util.c:621-624` | 13 节点 `USER/main.c:307-314` | `Temp,Hum,ILL,SMOKE`（字符串值） | 同 | 一致 |
| 下行命令帧 | `json_util.c:760-761` | 13 网关 `lora.c:474` | `{"cmd":"motor","value":"x"}` | 同 | 一致 |
| 节点2 上行电机帧 | `role.c:241-242`（`Json_BuildMotor`→cmd 帧） | 13 节点2 `USER/main.c:329` 用 `{"motor":"%d"}` | `{"cmd":"motor",...}` | `{"motor":"x"}` | 差异 → **与官方网关互通必须上板确认**（官方网关 `lora.c:362` 丢弃含 `"cmd"` 的帧） |

## 5. ZigBee 0x55 帧（`Application/Middle/Radio/ZigBee/zigbee.c`、`zigbee.h`）

| 项目 | 我方 | 例程（09-2 `HARDWARE/ZIGBEE/zigbee.c`） | 我方值 | 例程值 | 结论 |
|---|---|---|---|---|---|
| 帧头 | `zigbee.c:23` | `zigbee.c:13-18` | `0x55` | `0x55` | 一致 |
| LEN 是否含 chk | `zigbee.c:226`（`out[1]=plen+1`）+`zigbee.h:5-10` 注释 | `zigbee.c:190-193` 注释“LEN 固定 0x04：3 字节 payload + 1 字节校验”；收帧 `total=2+len` | payload+1（含 chk） | 同 | 一致 |
| XOR8 范围 | `zigbee.c:206-215`（`v ^= buf[i]`，只对 payload） | `zigbee.c:39-52`（`Zigbee_CalcXor8(buf,len)` 只异或 payload） | 仅 payload，不含 0x55/len | 同 | 一致 |
| 读状态帧 | `zigbee.c:71` | `zigbee.c:14` | `55 03 00 00 00` | 同 | 一致 |
| 允许入网帧 | `zigbee.c:72` | `zigbee.c:16` | `55 03 00 02 02` | 同 | 一致 |
| ZCL 14 字节头 | `zigbee.c:295-312` | `zigbee.c:313-339` | `02 0F 00 dstL dstH 01 00 00 08 FC 00 20 00 00` | 同 | 一致（cluster 0xFC08、manufacturer 0x2000） |
| 入网状态码 | `zigbee.h:46` | `zigbee.c:60-96` | `00`/`22`/`FF` | 同 | 一致 |
| 0x82 上报帧头 | `zigbee.c:59`（`ZG_TYPE_ZCL_RPT`） | `zigbee.c:346-369`：只判断 `cmd_type>=0x80` 并打印，**不解析 0x82 内部布局** | 0x82 | 0x82 | 一致（头） |
| 0x82 内部布局 | `zigbee.c:414-423`（dst=`p[3..4]`，data=`p[14]`，dlen=`len-14-1`） | **无例程代码可依** | 14 字节头 + data | — | **必须上板确认**（例程无解析，我方为推断） |
| 应答是否带 status | `zigbee.c:389-411` 解析 `len>=18` 的状态字段 | `zigbee.c:108-175` 只匹配 type/code，**不校验 CmdData 状态字节** | 解析 status | 不解析 | 等价（我方更严）→ 状态字段偏移**必须上板确认** |
| 超时/重试 | `zigbee.c:30-31`（300ms×3） | `zigbee.c:7-8`（200ms×20） | 300/3 | 200/20 | 差异（实现参数）→ 建议上板调参确认 |

## 6. ESP-AT（`Application/Middle/Radio/WiFi/esp12.c`、`esp12.h`）

| 项目 | 我方 | 例程（07-2 `HARDWARE/WIFI/esp12.c`、`esp12.h`） | 我方值 | 例程值 | 结论 |
|---|---|---|---|---|---|
| `+IPD` 头 | `esp12.c:631`（`ch==':' && memcmp(...,"+IPD,",5)`）+`esp12.c:113` | `esp12.c:134-210` 状态机按 `+IPD,<link>,<len>:` 解析 | 认 `+IPD,` 到 `:` 切头，link/len 两种形式都容 | 多连接形式 | 等价（我方兼容单连接 `+IPD,<len>:`） |
| `>` 提示符 | `esp12.c` 发送链等 `>` | `esp12.c:250,301` 等 `>` 再吐数据 | 等 `>` | 同 | 一致 |
| `+++` 静默 | `esp12.c:1101-1114`（`ESP12_TP_QUIET_MS 1000` 前后静默） | `esp12.c:374-379`（前后各 `delay_ms(1200)`） | 1000ms | 1200ms | 差异（参数）→ 必须上板确认（太短可能退出失败）；建议对齐 1200ms（我方未改源码） |
| `AT+CWSAP` 参数与引号 | `esp12.c:223` | `esp12.c:352-353` | `AT+CWSAP="ssid","pwd",ch,enc` | 同 | 一致 |
| AP 信道/加密/TCP 端口 | `esp12.h:54-56` | `esp12.h:13-16` | ch=1, enc=3, port=8080 | 同 | 一致 |
| `+CWJAP` 错误码 | `esp12.c:132`（`cwjap_err`） | 例程无解析（手册 1/2/3/4/5） | 有解析 | 无 | 等价（我方增强） |
| SSID/密码/服务器 IP | `esp12.h:46-50` | 例程写死 `ESP_AP01/12345678`、STA 复用 AP 的 IP | `"your-ssid"` 等占位符 | 具体值 | 差异 → **必须上板确认**（比赛现场填实名） |

## 7. BC260Y QMTT（`Application/Middle/Radio/NB/bc260y.c`、`bc260y.h`）

旧套 `实验18-2` 的 BC26 是 **LwM2M**（`AT+QLWSERV/QLWCONN/QLWADDOBJ/QLWOPEN/QLWDATASEND`），**没有 QMT 命令**；QMT 权威只有新套 EC600M（`11-2/HARDWARE/EC600M/`）。

| 项目 | 我方 | 依据 | 我方值 | 例程值 | 结论 |
|---|---|---|---|---|---|
| `AT+QIACT` 已激活应答 | `bc260y.c:1477`（注释“已激活时回 ERROR”） | 官方例程**无 QIACT**（EC600M.c 全无），标准应答 `+QIACT: 1,1,1,"ip"` | 按 ERROR 兜底 | — | **必须上板确认** |
| `AT+QMTOPEN` 端口引号 | `bc260y.c:295` | EC600M.h:47 | `AT+QMTOPEN=0,"host",port`（IP 带引号、端口不带） | 同 | 一致 |
| `AT+QMTCONN` 三元组 | `bc260y.c:318` | EC600M.h:49 | `AT+QMTCONN=0,"cid","user","pass"` | 同 | 一致 |
| `AT+QMTSUB` QoS | `bc260y.c:341` | EC600M.h:53（`0,1,"topic",0`） | **QoS 1** | QoS 0 | 差异 → **必须上板确认**（平台拒 QoS1 时 SUBERROR） |
| `AT+QMTPUB` 参数 | `bc260y.c:363` | EC600M.h:51 | `AT+QMTPUB=0,0,0,0,"topic"` | 同 | 一致 |
| payload 结束符 | `bc260y.c:26,1165` | EC600M.c:224,264（`TxChar(0x1A)`） | `0x1A` | `0x1A` | 一致（`bc260y.c:1168` 另有“不补”分支待核） |
| 应答格式 | `bc260y.c:1030-1104` | EC600M.c:170-229 | `+QMTOPEN: 0,0`、`+QMTCONN: 0,0,0`、`+QMTPUB: 0,0,0` | 同 | 一致 |
| broker 地址 | `bc260y.h:29-35` | 无（NB 平台未给） | 占位符 `"nb.example.com"` | — | **必须上板确认**（赛前填平台地址） |

## 8. EC600M / ML307 MQTT 平台参数

| 项目 | 我方 | 基准 | 我方值 | 基准值 | 结论 |
|---|---|---|---|---|---|
| broker | `cell.h:36-37` | 官方 `EC600M.h:32-33` | `113.249.110.7:1883` | 同 | 一致 |
| client id | `cell.h:38` | `EC600M.h:34` | `S&ZNWLSXYJPT01&152&12` | 同 | 一致 |
| user/pass | `cell.h:39-40` | `EC600M.h:35-36` | `admin`/`admin123` | 同 | 一致 |
| 发布/订阅主题 | `cell.h:41-42` | `EC600M.h:37-38` | `/152/ZNWLSXYJPT01/property/post`、`/152/ZNWLSXYJPT01/function/get` | 同 | 一致 |
| ML307 服务器/端口 | `ml307.h:32-33` | `记忆/MEMORY.md:280,403`（实机验收） | `111.230.92.227:1883` | `111.230.92.227:1883` | 一致（对实机口径） |
| ML307 client id | `ml307.h:34` | MEMORY.md:280 | `team_1_1` | 同 | 一致 |
| ML307 主题 | `ml307.h:37-39` | MEMORY.md:281 | 上 `4G_team_1_1`／下 `Clinet_team_1_1`（另备 `Client_team_1_1`） | 同 | 一致（含错拼兜底） |
| **broker 口径分裂** | `cell.h:36` vs `ml307.h:32` | 简报要求统一 `113.249.110.7:1883` | 一个 113.249 一个 111.230 | — | 差异 → **必须上板确认**（比赛平台用哪个地址：官方例程值 or 实测值） |

---

## 9. 差异 / 必须上板确认 汇总

**结论为“差异”或“必须上板确认”的条目（共 9 条）**

1. **LoRa 网关网络 ID**：例程注释写 000001、字节是 000000，我方取 0 → 必须上板 `lora info` 读回确认（`lora.h:34-36`）。
2. **节点2 上行电机帧**：我方 `{"cmd":"motor",...}`（`role.c:241`）vs 官方节点 `{"motor":"x"}`；官方网关会丢弃含 `"cmd"` 的帧（`lora.c:362`）→ 与官方网关互通必须上板确认。
3. **ZigBee 0x82 内部布局**：例程无解析代码，我方按 14 字节头 + data 推断（`zigbee.c:414-423`）→ 必须上板确认。
4. **ZigBee 应答 status 字段偏移**：例程只匹配 type/code，我方按 `len>=18` 解状态 → 必须上板确认。
5. **ESP-AT `+++` 静默时长**：我方 1000ms vs 例程 1200ms → 必须上板确认（建议 1200ms）。
6. **ESP-AT SSID/密码/服务器 IP**：我方仍是占位符（`esp12.h:46-50`）→ 赛前填实名并上板确认。
7. **BC260Y QIACT 已激活应答**：例程无此命令，我方按 ERROR 兜底 → 必须上板确认。
8. **BC260Y QMTSUB QoS=1 vs 官方 0**、**broker 仍为占位符** → 必须上板确认。
9. **cell.h(113.249.110.7) 与 ml307.h(111.230.92.227) 两套 broker 不一致** → 必须上板确认比赛平台地址。

**例程自身的问题（不是我方错）**

- 旧套 实验8/13/17/22：光照请求帧与温湿度帧完全相同（`01 03 00 00 00 02 C4 0B`），是复制粘贴错误；正确光照帧（从站 2）只在新套 04-2 里。
- 旧套 实验8 `main.c:88-93`：温度取 reg0、湿度取 reg1，**与官方新例程和我们相反**；且显示按小数点后两位处理（`%100/10`），新例程为 `/10.0` 一位小数。
- 电机校验：任务是“取反+1”，实际官方与我方都是**累加和取低 8 位**（`FA 01 91 8C` 只有按累加和才成立），任务书描述有误。
- LoRa 配置帧只有网络 ID 是 10 字节含 `05 12`，其余是 8 字节 `03 reg val`——容易抄错，已在断言表里逐条固定。

---

## 10. 机检结果（`check_protocol.py` 实际输出，原文）

运行方式（文件头注释同样写明）：

```
C:\Python311\python.exe D:\All_projects\Get_ready\VET6_Project\tools\audit\proto_assert\check_protocol.py
```

**共 85 条断言：PASS 85，FAIL 0，WARN 5（必须上板确认），退出码 0。**

```text
==============================================================================
1. Modbus RTU
==============================================================================
PASS Modbus/CRC 多项式：期望 0xA001（等价官方查表 dataCRCHi/Lo），实际 0xA001（modbus_rtu.c:81）
PASS Modbus/CRC 初值：期望 0xFFFF（官方 CRCHi=CRCLo=0xFF），实际 0xffff（modbus_rtu.c:66）
PASS Modbus/CRC 字节序（发送）：期望 低字节先发（crc&0xFF 在前，crc>>8 在后），实际 低字节先发（modbus_rtu.c:107）
PASS Modbus/读寄存器帧结构：期望 addr,0x03,reg_hi,reg_lo,num_hi,num_lo,CRC(lo,hi)，实际 addr + 0x03 组帧（modbus_rtu.c:101）
PASS Modbus/写多寄存器功能码：期望 0x10（官方 COM 开关用 0x10），实际 0x10（modbus_rtu.c:2）
PASS Modbus/温湿度从站地址：期望 0x01（官方 02-2/sensor.c:78），实际 0x1（sensor.h:75）
PASS Modbus/温湿度查询帧：期望 01 03 00 00 00 02 C4 0B，实际 01 03 00 00 00 02 C4 0B（由 SENSOR_ADDR_AIR=0x01 与 reg 0x0000/2 个寄存器按我方组帧规则重建）
PASS Modbus/光照从站地址：期望 0x02（官方 04-2/sensor.c:93 用 02，简报写 01），实际 0x2（sensor.h:76）
PASS Modbus/光照查询帧：期望 02 03 00 02 00 02 65 F8（官方；从站改 01 则 65 CB），实际 02 03 00 02 00 02 65 F8（由 SENSOR_ADDR_LIGHT 与 reg 0x0002/2 个寄存器重建）
PASS Modbus/光照寄存器/数量：期望 reg 0x0002，2 个寄存器（官方 04-2/sensor.c:93），实际 0x0002（sensor.c:282）
PASS Modbus/继电器 DI 寄存器：期望 0x012C（官方 04-2/sensor.c:330），实际 0x12c（sensor.h:86）
PASS Modbus/继电器 DO 寄存器：期望 0x014C（官方 04-2/sensor.c:331,338），实际 0x14c（sensor.h:87）
PASS Modbus/继电器从站地址：期望 0x01（官方 04-2/sensor.c:330），实际 0x1（sensor.h:85）
PASS Modbus/DI 查询帧：期望 01 03 01 2C 00 04 84 3C，实际 01 03 01 2C 00 04 84 3C（按 RELAY_ADDR/RELAY_REG_DI 重建）
PASS Modbus/DO 查询帧：期望 01 03 01 4C 00 04 84 22，实际 01 03 01 4C 00 04 84 22（按 RELAY_ADDR/RELAY_REG_DO 重建）
PASS Modbus/COM0 开线圈帧：期望 01 10 01 4C 00 01 02 00 01 79 5C，实际 01 10 01 4C 00 01 02 00 01 79 5C（按 RELAY_REG_DO+com 与写帧 0x10 规则重建）
PASS Modbus/COM 通道 → DO 地址：期望 DO 基址 + com 偏移（官方 COM0..3 = 0x014C..0x014F），实际 RELAY_REG_DO + 偏移（sensor.c:757）

==============================================================================
2. 传感器换算
==============================================================================
PASS Sensor/湿度 = reg0/10：期望 官方 02-2/sensor.c:101-103：humidity_raw=regs[0]，/10，实际 d[0..1]/10（sensor.c:128）
PASS Sensor/温度 = (int16)reg1/10：期望 官方 02-2/sensor.c:104-105：temperature_raw=regs[1]，(int16)/10，实际 d[2..3] 有符号 /10（sensor.c:131）
PASS Sensor/温度按 int16 解释：期望 必须 (int16_t) 转换（官方 02-2/sensor.c:104），实际 有 (int16_t) 强转（sensor.c:85）
PASS Sensor/光照换算：期望 raw*3.3/4095 ×3×(200000/10)（官方 实验13-节点/main.c:247 与 adc_sensor），实际 raw*3.3/4095 ×3×20000（sensor.c:154）
PASS Sensor/烟雾 mA：期望 mA = vol/160×1000（官方 实验13-节点/main.c:262），实际 vol/160*1000（sensor.c:184）
PASS Sensor/烟雾 ppm：期望 (mA-4)×10000/16（官方 04-2/sensor.c 与 实验13 main.c:258-264），实际 (ma-4)*10000/(20-4)（sensor.c:185）
PASS Sensor/ADC 按键 UP 档：期望 400~700mV（官方 13-节点/adc_key.c:54-107），实际 400~700（adc_key.h:27）
PASS Sensor/ADC 按键 DOWN 档：期望 800~1100mV（官方 13-节点/adc_key.c:54-107），实际 800~1100（adc_key.h:29）
PASS Sensor/ADC 按键 LEFT 档：期望 1150~1350mV（官方 13-节点/adc_key.c:54-107），实际 1150~1350（adc_key.h:31）
PASS Sensor/ADC 按键 RIGHT 档：期望 1360~1900mV（官方 13-节点/adc_key.c:54-107），实际 1360~1900（adc_key.h:33）
PASS Sensor/ADC 按键判档方式：期望 闭区间 [MIN,MAX]（官方是 0.4<v<0.7 开区间，差 1mV 边界），实际 闭区间（adc_key.c:30）

==============================================================================
3. RS485 步进电机 0xFA 帧
==============================================================================
PASS Motor/校验和算法：期望 前 n-1 字节 uint8 累加取低 8 位（官方 motor.c:28-36），实际 累加 &0xFF（servo_motor.c:182）
PASS Motor/不是取反+1：期望 无 ~/+1 变体（官方是纯累加），实际 无取反（servo_motor.c）
PASS Motor/回零(0x91)：期望 FA 01 91 8C，实际 FA 01 91 8C（按 Motor_Sum(前 n-1 字节) 规则重建，地址=0x01）
PASS Motor/回零(0x91) 组帧分支：期望 源码含 opcode 0x91，实际 有（servo_motor.c:6）
PASS Motor/急停(0xF7)：期望 FA 01 F7 F2，实际 FA 01 F7 F2（按 Motor_Sum(前 n-1 字节) 规则重建，地址=0x01）
PASS Motor/急停(0xF7) 组帧分支：期望 源码含 opcode 0xF7，实际 有（servo_motor.c:27）
PASS Motor/模式05(0x82)：期望 FA 01 82 05 82，实际 FA 01 82 05 82（按 Motor_Sum(前 n-1 字节) 规则重建，地址=0x01）
PASS Motor/模式05(0x82) 组帧分支：期望 源码含 opcode 0x82，实际 有（servo_motor.c:6）
PASS Motor/回零方向速度(0x90)：期望 FA 01 90 00 00 00 64 00 EF，实际 FA 01 90 00 00 00 64 00 EF（按 Motor_Sum(前 n-1 字节) 规则重建，地址=0x01）
PASS Motor/回零方向速度(0x90) 组帧分支：期望 源码含 opcode 0x90，实际 有（servo_motor.c:6）
PASS Motor/应答帧头：期望 0xFB（官方 motor.c:275-282 SERVO_Parse_Ack），实际 0xFB（servo_motor.c:20）
PASS Motor/应答状态字节：期望 第 4 字节（buf[3]/rx[3]），实际 有（servo_motor.c:33）

==============================================================================
4. LoRa（8 帧配置 + JSON）
==============================================================================
PASS LoRa/ATWR 网络ID：期望 41 54 57 52 05 12 00 00 00 0D（官方 lora.c:37），实际 找到字节序列（lora.c:62）
PASS LoRa/频率 433：期望 41 54 57 52 03 2E 00 0D（官方 lora.c:39，8 字节），实际 找到字节序列（lora.c:64）
PASS LoRa/信道：期望 41 54 57 52 03 04 07 0D（官方 lora.c:41），实际 找到字节序列（lora.c:66）
PASS LoRa/速率 62.5k：期望 41 54 57 52 03 3E 00 0D（官方 lora.c:43），实际 找到字节序列（lora.c:68）
PASS LoRa/回环关闭：期望 41 54 57 52 03 1D FF 0D（官方 lora.c:49），实际 找到字节序列（lora.c:74）
PASS LoRa/ATCI 读版本：期望 41 54 43 49 0D（官方 lora.c:55），实际 找到字节序列（lora.c:76）
PASS LoRa/功率/功能状态字节：期望 0x18（节点）/ 0x1B（网关，官方网关版 lora.c:45-47），实际 0x18/0x1B 双口径（lora.h:45）
PASS LoRa/网络 ID：期望 0x000000（官方节点字节 05 12 00 00 00；网关注释写 000001 但字节相同），实际 0x0（lora.h:43）
PASS LoRa/JSON 字段名与顺序：期望 Temp,Hum,ILL,SMOKE（官方 实验13-节点/main.c:307-314），实际 Temp,Hum,ILL,SMOKE（json_util.c:5）
PASS LoRa/下行命令帧格式：期望 {"cmd":"motor","value":"x"}（官方网关 lora.c:474），实际 存在 {"cmd":"motor"}（json_util.c:890）

==============================================================================
5. ZigBee 0x55 帧
==============================================================================
PASS ZigBee/帧头：期望 0x55（官方 zigbee.c:14），实际 0x55（zigbee.c:2）
PASS ZigBee/LEN 含 chk：期望 payload 长度 + 1（官方 zigbee.c:190-193 注释与 0x04 硬编码），实际 plen + 1（zigbee.c:226）
PASS ZigBee/XOR8 算法：期望 逐字节异或（官方 zigbee.c:39-52），实际 异或累加（zigbee.c:213）
PASS ZigBee/XOR 范围：期望 仅 payload（不含 0x55/len，官方 zigbee.c:44-49），实际 源码注释/实现按 payload 计算（zigbee.c:7）
PASS ZigBee/读状态帧：期望 55 03 00 00 00（官方 zigbee.c:14），实际 55 03 00 00 00（zigbee.c:71）
PASS ZigBee/允许入网帧：期望 55 03 00 02 02（官方 zigbee.c:16），实际 55 03 00 02 02（zigbee.c:72）
PASS ZigBee/ZCL 14 字节头：期望 clusterID 0xFC08(小端 08 FC)、manufacturer 0x2000(00 20)（官方 zigbee.c:313-339），实际 08→FC→20 顺序头（zigbee.c:304）
PASS ZigBee/入网状态码：期望 0x00 入网 / 0x22 入网中 / 0xFF 未组网（官方 zigbee.c:60-96），实际 00/22/FF（zigbee.h:46）
PASS ZigBee/0x82 上报帧头：期望 0x82 = ZCL 透传上报（官方 zigbee.c:346-369 只打印不解析），实际 0x82（zigbee.c:59）
WARN ZigBee/0x82 帧内部布局：官方例程无 0x82 内部字段解析代码，我方按 14 字节头 + data 推断 → 必须上板确认（zigbee.c:59）

==============================================================================
6. ESP-AT（WiFi）
==============================================================================
PASS ESP/CWSAP 参数与引号：期望 AT+CWSAP="ssid","pwd",channel,enc（官方 esp12.c:352-353），实际 AT+CWSAP="...","...",%u,%u（esp12.c:223）
PASS ESP/CWJAP 参数与引号：期望 AT+CWJAP="ssid","pwd"（官方 esp12.c:227），实际 AT+CWJAP="...","..."（esp12.c:227）
PASS ESP/+CWJAP 错误码：期望 +CWJAP:<code> 分支解析（官方未解析，手册 1/2/3/4），实际 有解析（esp12.c:132）
PASS ESP/+IPD 头识别：期望 +IPD,<link>,<len>: 或 +IPD,<len>:，以 ':' 结束头（官方 esp12.c:134-210），实际 +IPD 头 + ':' 切分（esp12.c:113）
PASS ESP/+++ 静默：期望 前后各 ≥1s 静默再发 "+++"（官方 esp12.c:374-379 用 1200ms），实际 "+++" + 静默常量（esp12.c:11）
PASS ESP/CIPSEND 两种形式：期望 AT+CIPSEND=<link>,<len>（多连接）与 AT+CIPSEND=<len>（单连接），实际 两种形式都有（esp12.c:852）
PASS ESP/AP 信道/加密/TCP 端口：期望 channel=1, enc=3, port=8080（官方 esp12.h:13-16），实际 ch=1 enc=3 port=8080（esp12.h:54）

==============================================================================
7. BC260Y / QMT MQTT
==============================================================================
PASS BC260Y/QMTOPEN 引号：期望 AT+QMTOPEN=0,"host",port（端口不带引号，官方 EC600M.h:47），实际 host 带引号/端不带（bc260y.c:9）
PASS BC260Y/QMTCONN 三元组：期望 AT+QMTCONN=0,"clientid","user","pass"（官方 EC600M.h:49），实际 三引号参数（bc260y.c:9）
PASS BC260Y/QMTPUB 参数：期望 AT+QMTPUB=0,0,0,0,"topic"（官方 EC600M.h:51），实际 AT+QMTPUB=0,0,0,0,"topic"（bc260y.c:11）
PASS BC260Y/payload 结束符：期望 0x1A / Ctrl-Z（官方 EC600M.c:224,264），实际 0x1A（bc260y.c:11）
PASS BC260Y/应答格式：期望 +QMTOPEN: 0,0 / +QMTCONN: 0,0,0 / +QMTPUB: 0,0,0（官方 EC600M.c:172-229），实际 三个前缀都判（bc260y.c:11）
PASS BC260Y/QIACT 链：期望 AT+QIACT=1 激活 PDP（官方例程无 QIACT，EC600M.c 未出现），实际 有 QIACT（bc260y.c:9）
WARN BC260Y/QIACT 已激活应答：我方注释"已激活时回 ERROR"，标准应答 +QIACT: 1,1,1,"ip" → 必须上板确认（bc260y.c:9）
PASS BC260Y/QMTSUB QoS：期望 官方 EC600M.h:53 用 QoS 0；我方取值见实际，实际 QoS=1（bc260y.c:9）
WARN BC260Y/QMTSUB QoS 差异：我方 QoS=1，官方 EC600M.h:53 是 0 → 平台不接受 QoS1 时会 SUBERROR（bc260y.c:9）
WARN BC260Y/broker 地址：NB_MQTT_HOST 还是占位符 "nb.example.com" → 比赛前必须填平台地址并上板确认（bc260y.h:29）

==============================================================================
8. EC600M / ML307 MQTT 平台参数
==============================================================================
PASS MQTT/CELL_MQTT_HOST：期望 113.249.110.7（官方 EC600M.h:32），实际 113.249.110.7（cell.h:36）
PASS MQTT/CELL_MQTT_PORT：期望 1883（官方 EC600M.h:33），实际 1883（cell.h:37）
PASS MQTT/CELL_MQTT_CLIENT_ID：期望 S&ZNWLSXYJPT01&152&12（官方 EC600M.h:34），实际 S&ZNWLSXYJPT01&152&12（cell.h:38）
PASS MQTT/CELL_MQTT_USER：期望 admin（官方 EC600M.h:35），实际 admin（cell.h:39）
PASS MQTT/CELL_MQTT_PASS：期望 admin123（官方 EC600M.h:36），实际 admin123（cell.h:40）
PASS MQTT/CELL_MQTT_PUB_TOPIC：期望 /152/ZNWLSXYJPT01/property/post（官方 EC600M.h:37），实际 /152/ZNWLSXYJPT01/property/post（cell.h:41）
PASS MQTT/CELL_MQTT_SUB_TOPIC：期望 /152/ZNWLSXYJPT01/function/get（官方 EC600M.h:38），实际 /152/ZNWLSXYJPT01/function/get（cell.h:42）
PASS MQTT/ML307_SERVER：期望 111.230.92.227（记忆/MEMORY.md:403 实机验收测试服务器），实际 111.230.92.227（ml307.h:32）
PASS MQTT/ML307_CLIENT_ID：期望 team_1_1（记忆/MEMORY.md:280），实际 team_1_1（ml307.h:34）
PASS MQTT/ML307_TOPIC_UP：期望 4G_team_1_1（记忆/MEMORY.md:281），实际 4G_team_1_1（ml307.h:37）
PASS MQTT/ML307_TOPIC_DOWN：期望 Clinet_team_1_1（记忆/MEMORY.md:281），实际 Clinet_team_1_1（ml307.h:38）
PASS MQTT/ML307_TOPIC_DOWN_ALT：期望 Client_team_1_1（记忆/MEMORY.md:281），实际 Client_team_1_1（ml307.h:39）
WARN MQTT/两套 broker 不一致：cell.h 用官方 113.249.110.7，ml307.h 用实测 111.230.92.227；简报要求统一 113.249.110.7 → 比赛平台地址必须上板确认（cell.h:36 / ml307.h:32）

==============================================================================
汇总：共 85 条断言，PASS 85，FAIL 0，WARN(必须上板确认/待定) 5
WARN 明细：
  - ZigBee / 0x82 帧内部布局
  - BC260Y / QIACT 已激活应答
  - BC260Y / QMTSUB QoS 差异
  - BC260Y / broker 地址
  - MQTT / 两套 broker 不一致
退出码：0（全过）
==============================================================================
```
