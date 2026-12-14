# L2a 执行器/传感/ADC/PWM 审计结论

- 审计对象：`Application/BSP/Motor/servo_motor.c/.h`、`Sensor/sensor.c/.h`、`Adc_Sensor/adc_sensor.c/.h`、`Adc_Key/adc_key.c/.h`、`Adc_Knob/Adc_Knob.c/.h`、`Pwm/pwm_light.c/.h`、`Buzzer/buzzer.c/.h`，以及关联的 `Core/Src/{main,tim,adc,usart,gpio}.c`、`rs485_bus.c/h`、`modbus_rtu.c/h`、`uart_app.c/h`、`role.c` 调用点。
- 快照：git HEAD `6afe4fb` + 未提交工作树，读取时间 2026-12-13 16:31~16:45。**审计期间工作树被其它 agent 并发修改过**（如 `servo_motor.c` 16:34 仍有 `Motor_FailTerminal/Motor_QueueFree`，16:43 再读已删除），本文结论以 16:45 的文件内容为准，所有行号均已按当前内容复核。
- 判定口径：P0 上板必现；P1 特定条件必错；P2 一致性/风格；P3 提示。凡"与例程一致/等价"均给例程文件与行号。

## 一、问题清单（按级别排序）

### P0：0 条

本层**未发现上板必现缺陷**。为免主控误报，特别声明两条已被证伪的疑点：

- ❌ 曾疑"TIM2 CH1 是 PWM1 导致调光反相"：`pwm_light.c:PwmLight_Init:25-44` 在 Init 内显式 `oc.OCMode = TIM_OCMODE_PWM2` 并 `HAL_TIM_PWM_ConfigChannel`/`HAL_TIM_PWM_Start`（第 33/40/43 行），`main.c:198 MX_TIM2_Init()` → `main.c:215 PwmLight_Init()` 顺序正确，`tim.c:69` 的 PWM1 已被覆盖。**不是缺陷**（脆弱性见 A-11）。
- ❌ 曾疑"按键节点把 ADC raw 当 mV 用导致按键全失效"：`adc_sensor.c:196-203 Adc_Sensor_Mv()` 内部调 `adc_raw_to_mv()`，`AdcKey_Task` 传入的是 mV。**不是缺陷**。

### P1：5 条

| 编号 | 级别 | 位置(file:func:line) | 现象 | 后果 | 证据/复现 | 建议修法 |
|---|---|---|---|---|---|---|
| A-01 | P1 | `Application/BSP/Motor/servo_motor.c:ServoMotor_Task:781-791` | 0xFB 应答 200ms 超时后按"已下发"收尾：`Motor_ApplyActive` + 状态推进 + `Motor_DropActive` + 回 IDLE，**不置 FAULT**，注释明写"不重发、不置 FAULT" | 电机未接/地址拨错/断线时所有命令都"成功"：`s_stat` 直接变成命令目标值、`s_position` 按命令漂移，平台显示与实机相反且永不报错；与 `servo_motor.h:23`"未收到 0xFB 不允许把状态当已到位"、`h:25`"断线进 FAULT"直接矛盾 | c:781-791 原文 `s_err_count++` + `Motor_ApplyActive()` + `s_tx_state = IDLE`，全程无 `s_stat = FAULT`；c:781-783 注释自述这是**刻意取舍**（官方从不等应答），但取舍结果使状态与实机脱钩且与 h:23/h:25 契约相反 | 需 L0 裁决：保留"不重发"但超时置 FAULT（连续 N 次无应答），或改为"超时仅日志、状态保持 UNKNOWN"；不能只改注释 |
| A-02 | P1 | `servo_motor.c:ServoMotor_Task:767-772`（配合 `Motor_ScheduleRetry:568-588`） | ACK 等待期只要 `TakeResponse` 返回 `n>0` 就 `Motor_ParseAck`，帧头≠0xFB 一律落到 `Motor_ScheduleRetry` → 把**原命令帧**再发一次（最多 2 次） | 电机固件在运动结束补发 0x01/0x02 状态帧（`Application/Middle/Modbus/rs485_bus.c:103-105` 注释已确认此现象），迟到状态帧落进下一条命令窗口时，同一条运动/回零命令被执行 2~3 次 → 重复位移、越界、撞限位 | c:767-772 `else { s_err++; Motor_ScheduleRetry(); }`；`Motor_ParseAck:386-417` 对非 0xFB 返回 ERR_HEAD | ACK 窗口只接受 `head==0xFB && len==5` 的帧，其它帧**丢弃并继续等**，不计入重试 |
| A-03 | P1 | `servo_motor.c:ServoMotor_Task:644-685` | 急停分支只要 `Motor_Acquire` 失败就 `return`，而 Modbus 事务可持有总线至 `RS485_TIMEOUT_MS=300`（`rs485_bus.h:37`） | `servo_motor.h:22` 承诺的"总线占用中也要在 100ms 内发出急停"不成立；典型最坏 ~300ms+（1s 一次的 Modbus 轮询持续碰撞）。急停是安全功能，属功能违约 | c:650-657 距上次 <100ms 或 `Motor_Acquire` 失败即 `return`；F7 在 c:668 才发出；`modbus_rtu.c` 单事务 300ms 超时 | 给急停加抢占权（总线层允许 MOTOR_ESTOP 打断 owner），或把 Modbus 单事务超时压到 ≤100ms，或把文档承诺改成实测值 |
| A-04 | P1 | `Application/BSP/Sensor/sensor.c:s_cb_relay_write:449-467`（+ `s_submit_relay_write:512-544`、`Sensor_RelayWriteMask:783-795`） | 继电器 0x10 写失败只 `s_wr_busy=false`：不清缓存、不重试、不通知；`Sensor_RelayWriteMask` **无条件返回 true**；`s_kick_mask:567-572` 在提交后立即 `s_mask_com++`，失败位被跳过继续下一位 | 从站异常/总线噪声时"开继电器"被静默丢弃：`Sensor_RelayDO()` 仍是旧值、`VALID_RELAY` 仍置位、`RelayWriteMask` 报成功 → 上层（平台/告警联动）以为已动作，实际未动作且无任何错误路径。**若该模块对 0x10 不回应答（官方例程写后只 `delay_ms(80)`、从不读应答，见 §二），则每次写都 300ms 超时→回调 false→全部丢弃，此条升级为 P0** | c:449-467 成功分支才更新 `s_relay_do`，末尾只 `s_wr_busy=false`；c:783-795 `s_kick_mask(); return true;`；官方 `04_实验4.../sensor.c:358-366` `COMx_ON/OFF` 后 `delay_ms(80)` 无应答解析 | 失败保留 pending 并重试（≤3 次，指数退避）；mask 中失败位不前进；`RelayWriteMask` 返回"已受理"语义并把失败计数暴露给 `Sensor_SelfTest`/CLI；上板先确认 0x10 是否有回显 |
| A-05 | P1 | `modbus_rtu.c:mb_start_write:425-430`、`servo_motor.c:668/720/812`、`uart_app.c:Uart_Write:351-370` | 所有 RS485 发送走 `HAL_UART_Transmit(...,1000)` 阻塞；9600 8N1 下 8B=8.33ms、11B=11.46ms，超 `AUDIT_BRIEF` §2.2"Task 单次 < 2ms" | 不触发 TPL5010（1s 看门狗），但 2ms 预算被打破：ADC 按键 20ms 节拍抖动、继电器/电机命令排队延迟；一旦有人按"2ms"预算继续往 `Xxx_Task` 里加东西就会真超时 | `uart_app.h:11` 9600、`usart.c:77` `huart5 9600`；`Uart_Write` 直接调 HAL 阻塞 API；11B×10bit/9600=11.46ms | 改 DMA/中断发送 + 完成回调；或明确把约束改为"单帧发送期间 ≤12ms"并写进简报 |

### P2：7 条

| 编号 | 级别 | 位置(file:func:line) | 现象 | 后果 | 证据/复现 | 建议修法 |
|---|---|---|---|---|---|---|
| A-06 | P2 | `Application/Middle/Modbus/modbus_rtu.c:mb_start_write:425-429` | `Rs485Bus_Send` 失败时已 `mb_pop_write`，却**不调 `s_cur_wr.cb`** 就 return | 写请求凭空消失；`sensor.c` 侧 `s_wr_busy` 只能等 `Sensor_Task:691-695` 的 5s 兜底清，5s 内所有继电器写被 `s_submit_relay_write:520-523` 拒绝 | 425-429 无 `cb(false)`，对比 410-416 构建失败分支有回调 | 失败分支补 `if (s_cur_wr.cb) s_cur_wr.cb(false);` |
| A-07 | P2 | `sensor.c:Sensor_Task:665,671` | 对 `valid_mask` **无条件**按位或 `SENSOR_VALID_SMOKE/LIGHT`，只要 `Adc_Sensor_Task` 跑过就算有效 | ADC 通道断线/VDDA 异常/未校准时上报 0ppm/0lx 却带 VALID 位，平台无法区分"真的没烟"和"传感器坏了" | c:665、c:671 两行无 `s_hw_ok`/量程判断，紧跟在 `Adc_Sensor_Task()` 之后执行 | 用 `s_hw_ok` 或"raw 落在 (0,4095) 开区间 + 变化率"判定有效位 |
| A-08 | P2 | `Application/BSP/Adc_Knob/Adc_Knob.c`（整模块） | `EN_KEY_ADC 0`（`main.c:76`），`main.c:305` 的 `Adc_Knob_Init()` 被 `#if` 屏蔽，`Adc_Knob_Task/KeyScan/MvFromRaw` 全工程无调用者 | 死代码长期滞留；若有人把开关打开，`Adc_Knob_Task` 会 `HAL_ADC_ConfigChannel`+Start/Poll 抢 ADC1，与 `adc.c` 的 DMA 三通道连续扫描互相破坏，直接 P0 | `Adc_Knob.c:95` 自述"本模块 EN_KEY_ADC 默认 0，保留代码仅作参考"；`adc.c` 单 ADC1 | 删除或移到 `docs/`；保留则加 `#error` 防止误开 |
| A-09 | P2 | `servo_motor.c:915-917` | 注释写"本实现按任务书要求先发 0x82 0x00"，实际 `role.c:316` 是 `ServoMotor_SetMode(0x05U)`（正确） | 注释与代码相反，后续维护者按注释改成 0x00 会真正改错（0x00 是位置模式） | c:915-917 原文 vs `role.c:316` | 改注释为 `0x05 速度模式` |
| A-10 | P2 | `Application/BSP/Buzzer/buzzer.c:9` | 文件头仍写"PB9 低有效"，实际 VET6 是 `main.h:139 BEEP=PC9` + `board.c:31` 高有效 | 注释误导；若有人按注释把 `Board` 极性表改低，蜂鸣器常响 | `buzzer.c:9` vs `board.c:27-33` `{BEEP_GPIO_Port,BEEP_Pin,1}`、`gpio.c:85` 上电 RESET | 改成"PC9 高有效（VET6 板；例程板为 PB9 低有效）" |
| A-11 | P2 | `Application/BSP/Pwm/pwm_light.c:9-11,33` | 调光极性依赖 `PwmLight_Init` 运行时覆盖 `tim.c` 的 PWM1；`tim.c:69` 生成为 PWM1，两处不一致 | 行为当前正确，但脆弱：任何"只改 tim.c / 跳过 PwmLight_Init / 先 Start 后 Config"的改动都会静默反相（0%→满亮） | `tim.c:69 TIM_OCMODE_PWM1` vs `pwm_light.c:33 TIM_OCMODE_PWM2` | `tim.c` 直接改 PWM2（CubeMX 的 `.ioc` 也要同步），把该覆盖降级为断言 |
| A-12 | P2 | `servo_motor.c:500-563,781-791` | `s_position` 是**开环推算**（发送/超时时按命令字更新），不是读回值；官方也无位置查询命令（`SERVO_Parse_Ack` 零调用） | `ServoMotor_Position()` 被当成实际位置用于平台显示/限位判断时，丢步/堵转不会被发现 | c:500-563 无任何读回；`motor.c` 官方只有 0xFB 状态应答 | 头文件注明"开环推算，非实测"；需要精度时加编码器/限位开关 |

### P3：6 条

| 编号 | 级别 | 位置(file:func:line) | 现象 | 后果 | 证据/复现 | 建议修法 |
|---|---|---|---|---|---|---|
| A-13 | P3 | `adc_sensor.c:51-61,64-80` | 换算用整数截断，官方用 `(unsigned)(lux+0.5f)` 四舍五入 | 误差 ≤1 lx、≤1 ppm | 官方 `03_实验3.../HARDWARE/ADC_SENSOR/adc_sensor.c` Illuminance_From_Raw/Smoke_From_Raw | 可接受；如需对齐改 `(x+5)/10` 型四舍五入 |
| A-14 | P3 | `adc_key.c:AdcKey_FromMv:28-47` | 区间用 `>=`/`<=` 含端点，官方用 `>`/`<` 不含（700/1100/1350/1900mV 边界差一档） | 实际分压不会精确停在这些点，无影响 | 官方 `05_实验5.../HARDWARE/ADC_KEY/adc_key.c:64-115` | 可保持；注释注明含端点 |
| A-15 | P3 | `sensor.c:s_kick_mask:551-574` | `while (s_mask_active && !s_wr_busy)` 形态像忙等；实际提交成功即把 `s_wr_busy` 置 true，循环每次最多 1 次迭代，忙等不成立 | 当前无问题；若将来 `s_submit_relay_write` 改成异步/延迟置 busy，会退化成忙等 | c:551-574 与 c:535-539 的 `s_wr_busy=true` | 改 `if` 并加注释说明"一次只放一个事务" |
| A-16 | P3 | `Application/BSP/UART/uart_app.c:Uart_Write:351-370` | 发送超时硬编码 1000ms（`uart_app.h:28 UART_TX_TIMEOUT`），TXE 卡死时单次阻塞满 1s | 恰好等于 TPL5010 周期，理论边界可能触发复位；实测未复现 | h:28、c:370 | 限到 50~100ms 并按"帧级重试"处理 |
| A-17 | P3 | `servo_motor.c`（历史告警） | 旧 `build/Debug/compiler.log`（16:20:52）第 16/19 行有 `Motor_FailTerminal/Motor_QueueFree defined but not used [-Wunused-function]`，当前源码已删除这两个函数（grep 0 命中） | 主控若引用旧日志会误判"仍有 -Wall 告警"；`Motor_QueueFree` 的职责现由 `Motor_QueueClear:453` 与 `ServoMotor_Stop:864-873` 承担，删除是正确修法 | `compiler.log:16,19` vs 当前 grep 空 | 交接说明：以当前树为准，重新构建以刷新日志 |
| A-18 | P3 | `servo_motor.c:ServoMotor_Task:650-653` | 注释写"两帧之间留 50ms"，实际宏 `MOTOR_CMD_GAP_MS` 为 100（`servo_motor.h:45`）；上电 4 条命令因此多花 0.4s | 仅注释误导与时间预算偏差，无功能错误 | c:652 注释"留 50ms" vs `servo_motor.h:45 #define MOTOR_CMD_GAP_MS 100U` | 注释改成"留 MOTOR_CMD_GAP_MS(100ms)"，避免硬编码数字 |

## 二、一致性对照（与官方例程）

> 例程根：`D:\All_projects\Get_ready\参考\竞赛硬件资料\竞赛资料\STM32\智能物联实训硬件平台-实验例程\`（GBK 编码，已转码阅读）。注意 `参考\旧\STM32基础实验例程` 中**没有**电机例程。

| 模块 | 档 | 例程依据(file:line) | 说明 |
|---|---|---|---|
| 光照换算 | 等价 | `03_实验3-模拟量传感器采集光照与烟雾\HARDWARE\ADC_SENSOR\adc_sensor.c` Illuminance_From_Raw | 同为 `vol=raw*3.3/4095`、`lux=vol*3*20000`、限幅 0~200000（raw=4095→198000）；本工程整数式 `mv*3*200000/10000` 在 uint32 内不溢出（3300×600000=1.98e9<2³²），差异仅截断 vs 四舍五入 |
| 烟雾换算 | 等价 | 同上 Smoke_From_Raw | 同为 `ma=mv/160`、`ppm=(ma-4)*10000/16`、限幅 0~10000；本工程 `ma_x1000=mv*1000/160`、`ppm=(ma_x1000-4000)*625/1000`，mv=3300→20.625mA→10390 被限幅 10000，与官方一致 |
| 温湿度解码 | 一致 | `03_实验3.../HARDWARE/SENSOR/sensor.c:232-237` | `hum=regs[0]/10`、温度按 int16 再 /10；本工程 `sensor.c:117-139` 用"取 16 位、最高位置位减 0x10000"避免 implementation-defined，结果相同 |
| ADC 按键分档 | 等价 | `05_实验5-PWM可调灯与ADC按键控制\...\HARDWARE\ADC_KEY\adc_key.c:64-115` | 官方代码 `>0.4&&<0.7` / `>0.8&&<1.1` / `>1.15&&<1.35` / `>1.36&&<1.9`；本工程 `400-700/800-1100/1150-1350/1360-1900mV` 完全覆盖，仅端点含/不含（A-14）。官方注释 58-61 行写 1.2~1.5/1.6~1.9 与自身代码不符，本工程跟的是**代码** |
| ADC 键消抖 | 等价 | 同上 64-115（命中后 `delay_ms(50)` 复采） | 官方阻塞 50ms；本工程 20ms 节拍 + 50ms 后复采、非阻塞，判定窗口同为 50ms，差异是采样粒度 20ms |
| ADC 采样时间 | 一致 | 同上第 45 行 `ADC_SampleTime_239Cycles5` | 本工程 `adc.c:65` `ADC_SAMPLETIME_239CYCLES_5`（CH11/12 复用同一 sConfig，见 75/85 行） |
| ADC 通道映射 | 一致 | `adc_key.c:17` 注释"PC2 配置为模拟输入" | `adc.c` Rank1=CH10(PC0)/Rank2=CH11(PC1)/Rank3=CH12(PC2)，`adc_sensor.h:30-40 ADC_IDX_LUX/SMOKE/KEY=0/1/2` 与 DMA 顺序一致 |
| PWM 调光 | 等价（源码层差异 A-11） | `05_实验5.../SYSTEM\timer\timer.c:99` `TIM_OCMode_PWM2`；`USER\main.c:38-39` `TIM_SetCompare1(TIM2,1000)` = 0% | 本工程靠 `pwm_light.c:33` 运行时改 PWM2 达到同一语义；`CCR=1000-b*10`、亮度 0→CCR 1000(>ARR) 恒低=灭、100→CCR 0 恒高=满亮，与官方逐点相同 |
| 电机 0xFA 帧 | 一致 | `06_实验6-RS485步进电机控制ADC按键与回零急停\HARDWARE\Motor\motor.c` SERVO_* | 逐字节核对：0x82 5B(+120ms)、0xF6 5B(+80ms)、0xF7 4B(不等应答)、0x91 4B、0x91 01 5B、0x90 9B（dir,speed 大端）、0x94 11B、0xF5 11B、0xFD 11B（第 3 字节：bit7=方向、低 4 位=speed 高 4 位，第 4 字节=speed 低 8 位）；SUM=逐字节累加取低 8 位，样例 `FA 01 91 8C`/`FA 01 F7 F2`/`FA 01 82 05 82`/`FA 01 90 00 00 00 64 00 EF` 全部对得上；`Motor_BuildFrame:210-374` 与官方 `SERVO_*` 一致 |
| 电机应答解析 | 差异 | `motor.c` `SERVO_Parse_Ack` 存在但**官方 main 从不调用** | 官方是"发完就 delay"的开环写法；本工程启用应答并定义了 FAULT/重试，但超时按已下发（A-01）+ 杂散帧重发（A-02），这两点官方无对应行为可参照 |
| 蜂鸣器 | 差异（仅板级极性） | `06_实验6.../HARDWARE/BEEP/beep.h:6-11`：例程板 PB9、`BEEP_ON=GPIO_ResetBits`（低有效）；`beep.c` 只有 GPIO 配置，**例程 main 未调用，无可比节拍** | 本工程 VET6 为 PC9、`board.c:31` 高有效，`Buzzer_Task:101-131` 用 `Timer_Timeout` 非阻塞定时；上电 `gpio.c:85` RESET（高有效下=不响）。极性差异是板级事实（`buzzer.c:9` 注释陈旧见 A-10），时序无可对照例程 |
| 继电器 | 一致（协议层） | `04_实验4-RS485继电器控制风扇\实验4-2...\HARDWARE\SENSOR\sensor.c:330-341,358-366`：`CMD_READ_DI={01,03,01,2C,00,04,...}` 读 4 寄存器、`CMD_READ_DO` 同理从 0x014C；`CMD_COMx_ON/OFF` 用 0x10、qty=1、bytecount=2、值 1/0，地址 0x014C+com | 本工程 `sensor.c:600-607` 注册 4 寄存器、`s_submit_relay_write:525/535` 写 `s_relay_do_reg(com)=0x014C+com`、qty=1；`s_relay_mask_from_regs` 解析 8 字节 → 逐位一致。差异：官方写后 `delay_ms(80)` 不读应答，本工程等 0x10 应答（因此对 A-04 敏感） |

## 三、时间预算（M2）

| 函数 | 最坏路径 | 估算耗时 | 是否超 2ms/1s |
|---|---|---|---|
| `Adc_Sensor_Task` | 20ms 到点，8ch×8 次软件触发 + 2 路换算 | ≈40µs（72MHz，无阻塞） | 否 |
| `AdcKey_Task` | 20ms 到点，读 DMA 3 值 + 换算 + 分档 | ≈2µs | 否 |
| `Sensor_Task` | 1 次 mask 提交（`SENSOR_LOG 0`，printf 已编译掉，见 c:44） | ≈20µs | 否 |
| `Modbus_Poll`（起始一帧） | `Uart_Write` 8B @9600 = 8.33ms（写单寄存器）；读请求同为 8B | 8.33ms | **是（>2ms）**，见 A-05 |
| `ServoMotor_Task` | 组帧 + `Uart_Write` 4~11B；重发再加一帧 | 4.17~11.46ms（重发路径 22.9ms） | **是（>2ms）** |
| `Buzzer_Task` | 2 次 `Timer_Timeout` + GPIO | ≈2µs | 否 |
| `PwmLight_Set` | 1 次 `__HAL_TIM_SET_COMPARE` | <1µs | 否 |
| NODE1 主循环单圈最坏 | Modbus 起始帧 8.33ms + `Sensor_Task` 20µs + `Adc_Sensor_Task` 40µs + 上报 printf ≤8.6ms（99B@115200） | ≈17ms | 否（远小于 1s，TPL5010 安全） |
| NODE2 主循环单圈最坏 | `ServoMotor_Task` 11.5ms + 按键 printf 8.6ms + `LoRa_Task`（L2b 范围） | ≈20ms+ | 否 |
| 上电初始化 NODE2 | 4 条电机命令，每条 `MOTOR_CMD_GAP_MS 100` + ACK 等待（有应答则 ~几 ms，无应答 240ms） | 0.4s（正常）/ ≤0.96s（全无应答） | 否（但无应答时队列要 1s 才清空，需注意 A-01） |

结论：**没有超过 1s 看门狗的路径**；被打破的是"单 Task < 2ms"这条设计约束，根因是 `Uart_Write` 同步阻塞，属全局（Modbus/电机/LoRa 共用），建议在 L0/主线统一裁决，而不是逐模块改。

## 四、状态机穷举（M3）

### 4.1 电机 `s_tx_state`（`servo_motor.c:635-834`）

前置：单线程主循环调用；`s_deadline = now + MOTOR_ACK_DEADLINE_MS = now + 240ms`（`MOTOR_ACK_TIMEOUT_MS 200 + RS485_T35_MS 20 + 20`，c:92；c:734/826 赋值）。

| 状态 × 事件 | 行为 | 是否会停死/死循环 |
|---|---|---|
| IDLE + 队列空 | 无动作 | 否 |
| IDLE + 队列非空 + 距上次总线 <100ms | return，下圈重试 | 否（时间推进） |
| IDLE + 队列非空 + `Acquire` 失败（Modbus 持总线） | return，下圈重试；Modbus 最长 300ms 释放 | 否（有上界） |
| IDLE + 队列非空 + 可发 | `Motor_BuildFrame` → 失败则 `active_valid=false`+Drop+FAULT；成功则 Send → 失败 `Motor_FailActive`(FAULT)；成功 → ACK_WAIT | 否 |
| ACK_WAIT + 合法 0xFB | `Motor_ApplyActive`+ack+++Drop+Release+IDLE | 否 |
| ACK_WAIT + 0xFB 但 status 非法 | err++，仍 `Apply`+Drop+IDLE（设计如此） | 否 |
| ACK_WAIT + 非 0xFB 帧（含 0x01/0x02 状态帧） | `Motor_ScheduleRetry`：retry<2 → RETRY_WAIT，**原帧重发**；否则 FAULT | 否，但会重复执行（A-02） |
| ACK_WAIT + 240ms 超时 | err++ + `Apply`+Drop+IDLE，**不置 FAULT** | 否，但状态失真（A-01） |
| ACK_WAIT + `RS485_RX_TIMEOUT/BUSY` | 同上按已下发处理 | 否（A-01 同源） |
| RETRY_WAIT + gap 到 + Acquire 成功 | 重发 → ACK_WAIT（`s_retry` 不清零） | 否（最多 2 次） |
| RETRY_WAIT + Send 失败 | `Motor_FailActive` → FAULT | 否 |
| 任意 + `ServoMotor_Stop()` | QueueClear、`s_estop=true`、`s_stat=FAULT`，返回 true | 否 |
| 任意 + `s_estop` 且非 IDLE | `Motor_AbortActive` → IDLE（不等应答） | 否 |
| 任意 + `s_estop` 且 IDLE | 距上次 <100ms → return；`Acquire` 失败 → **return（无上界，直到 Modbus 让出）**；成功 → 发 F7 → Release → IDLE | **不停死，但急停可能延迟 >100ms（A-03）** |
| 队列满（深度 4）+ Push | 返回 false，调用者自行处理（`role.c` 只打印） | 否 |

唯一"长时间不推进"的路径是急停等待总线（A-03）；唯一"状态与实机不符"的路径是 ACK 超时（A-01）。

### 4.2 继电器写队列（`sensor.c`）

| 状态 × 事件 | 行为 | 是否会停死/死循环 |
|---|---|---|
| `s_wr_busy=false` + mask 有未提交位 | 提交一位 → `s_wr_busy=true` | 否 |
| `s_wr_busy=false` + mask 全部提交完 | `s_mask_active=false` | 否 |
| `s_wr_busy=true` + 回调 ok | 更新 `s_relay_do/valid/时间戳`，busy=false → 下圈继续下一位 | 否 |
| `s_wr_busy=true` + 回调 fail | 只 busy=false，**缓存不变、该位被跳过** | 否，但指令丢失（A-04） |
| `s_wr_busy=true` + 5s 无回调 | `Sensor_Task:691-695` 只清 busy | 否（唯一兜底） |
| `s_wr_busy=true` + 新写请求 | `s_submit_relay_write:520-523` 返回 false；mask 路径保留待重试 | 否（丢弃本次单写） |
| Modbus 写队满(4) | `Modbus_WriteRegs:307-334` 返回 false → `s_submit` 回滚 busy → 下圈重试 | 否 |
| `Rs485Bus_Send` 失败 | `mb_start_write:425-429` 丢请求且不回调 → `s_wr_busy` 卡 5s | 否，但 5s 拒绝新写（A-06） |

## 五、必须上板确认

0. **最高优先**：继电器模块对 0x10 写是否回 8 字节回显。官方例程写后只 `delay_ms(80)`、不解析应答（`04_实验4.../sensor.c:358-366`），若本模块也不回，则 `Modbus_Poll` 每次写都 300ms 超时、回调 false，A-04 从 P1 升级为 P0（继电器彻底不可控）。用 CLI `relay on/off` + 逻辑分析仪抓 0x014C 写入后的回帧即可确认。
1. 电机固件是否真的在运动结束补发 0x01/0x02 状态帧、帧长/帧头为何（`Application/Middle/Modbus/rs485_bus.c:103-105` 是注释推断，未实测）→ 决定 A-02 的触发概率。
2. 电机对 0x82/0xF6/0x90/0x94 是否回 0xFB：不回则每条命令白等 240ms（上电 0.96s），且 A-01 会让"没接电机"也显示 HOME。
3. 急停实测：按键到 F7 真正发出/电机停止的时间（A-03 的 100ms 承诺）。
4. `0x82 0x05` 之后是否需要 ≥150ms 再发下一条（当前只保证 100ms gap + 等 ACK）。
5. 继电器模块拨码地址确为 0x01（`sensor.h:82-84` 要求 CLI 确认）。
6. 光照/烟雾 0 点与满量程实测，并万用表量 VDDA（`ADC_SENSOR_VREF_MV 3300` 假设）。
7. 四档按键实际分压是否落在 400-700/800-1100/1150-1350/1360-1900mV（电阻容差）。
8. `tim.c` 改 PWM2 后用示波器看 PA0 在 0%/50%/100% 的占空比（验证 A-11 的修法不引入新反相）。

## 六、已核对无问题

1. **0xFA 帧**：长度/字节序/SUM 逐条对上官方（含 4 个样例帧的校验和手算），0xFD 的 `mag=(uint32_t)(-(value+1))+1` 无 `INT32_MIN` UB（c:352），0x94/0xF5/0xFD 的 4 字节坐标为大端。
2. `Motor_ParseAck:386-417` 的检查顺序（长度→头→地址→SUM→状态）与官方一致，且先 `len<5` 再读 `rx[1]`，无越界。
3. `Motor_QueuePush` 满返回 false、`Motor_QueueDrop` 空队安全、`Motor_QueueClear` 正确复位 head/tail/cnt。
4. 所有时间比较用 `(int32_t)(now - t0) >= 0`，回绕安全；`Timer_Timeout` 只判不推进、`Timer_Expired` 到点推进，`Buzzer_Task` 手动重置 t0 的用法正确。
5. `s_mask_active/s_wr_busy/s_wr_com` 无中断并发访问（UART 回调只写接收缓冲区），不存在竞态。
6. `Modbus_WriteRegs` 逐项拷贝 vals 到 `s_wrq[].vals[]`，`sensor.c:98` 的静态 `s_wr_val` 注释已过时但无害；出队回滚 `(head+3)%4` 正确。
7. 读失败有 `s_dev_next = now + period_ms` 退避（`mb_finish`），不会失败即重试刷屏。
8. ADC 换算无溢出：`mv*3*200000/10000` 最大 1.98e9 < 2³²；`(uint32_t)raw*3300`、`mv*1000` 均安全；`lux` 上限 198000 与官方 200000 限幅语义一致（本工程限 200000 在浮点路径，整数路径 198000 不会触发）。
9. `AdcKey_Task:71-114`：20ms 非阻塞节拍、候选 + 50ms 复采、按住只报一次、松开清 `s_last_confirmed`；`#if 0` 内无 `Uart_Printf`。
10. `Buzzer_Init` 上电 `Buzzer_Off`（高有效下置低）、`Buzzer_Task` 的 `left>1` 判断避免无符号下溢、`Buzzer_Beep` 覆盖旧序列符合注释。
11. `PwmLight_Set` 对 >100 的入参钳位、`PwmLight_Get` 返回实际值；`PwmLight_Init` 先配通道再 `Start`，无"先跑后配"窗口。
12. ADC rank/DMA 顺序与 `ADC_IDX_*` 一致；`Adc_Sensor_Mv` 对 `s_avg_fill==0` 回落到原始 DMA 值，按键节点不依赖 `Adc_Sensor_Task`。
13. `Sensor_Task` 的 do 设备 disarm 逻辑（`s_do_need_disarm`）只自洽地开关自己注册的表项，不触碰 Modbus 全局状态机；5s 兜底只清 busy。
14. `ServoMotor_HandleValue` 的 "0/-1/1/2" 与 `servo_motor.h:129` 注释一致（此前怀疑的"语义相反"不成立）。
15. `buzzer.c` 的 on/off 半周期在 `Buzzer_Beep` 内做 5ms 下限保护，不会出现 0ms 忙转。
