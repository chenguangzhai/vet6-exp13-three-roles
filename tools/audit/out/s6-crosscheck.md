# S6 交叉复核报告

- 复核对象：`tools/audit/out/` 下 8 份层报告（s2-l1 / s2-l2a / s2-l2b / s2-l3a / s2-l3b / s2-l3c / s2-l4 / s3-protocol）+ `tools/audit/AUDIT_BRIEF.md`
- 代码基线：HEAD `6afe4fb` + 未提交工作树（`git -C VET6_Project diff`，18 文件，+300/−91）
- 复核时间：2026-12-13 16:50–16:57
- 复核手段（不改源码、不整机构建）：
  1. 逐条回源核对 file:line（read / grep）；
  2. `python tools/build_headless.py --syntax-only` 三种角色各跑一次：**63/63 源文件，warnings 0，SYNTAX OK**（NODE1 默认 / `APP_ROLE_GATEWAY=1` / `APP_ROLE_NODE2=1`）；
  3. `python tools/audit/proto_assert/check_protocol.py` 重跑：**85 断言 PASS 85 / FAIL 0 / WARN 5，退出码 0**（与 s3 报告一致）。
- **方法学前提（重要）**：8 份报告的读取时刻分布在 16:31–16:45，而工作树在此期间被主控持续修改（L2a 报告自己就承认 `servo_motor.c` 16:34 仍有、16:43 已删）。因此本报告把"报告说 X / 代码是 Y"分三类：**真偏差**（报告读错）、**已修复**（报告写时是 HEAD 状态，工作树随后修了）、**快照错位**（同一文件两个时刻）。下表逐条标注。

---

## §1 抽查结果表（每份报告 3 条，共 24 条）

| # | 报告条目 | 判定 | 依据 file:line 与复核结论 |
|---|---|---|---|
| 1 | L1-01（P0）tim.c 是 PWM1 → 上电必现调光反相 | **成立，表述需修正** | `Core/Src/tim.c:69` 确为 `TIM_OCMODE_PWM1`、`:70 Pulse=0`、`:73` ConfigChannel(CH1)。但 `Application/BSP/Pwm/pwm_light.c:33-40` 在 `PwmLight_Init` 里用 `OCMode=TIM_OCMODE_PWM2` 重配 CH1，`Core/Src/main.c:198 MX_TIM2_Init` → `main.c:215 PwmLight_Init` 顺序正确，故**当前树功能不反相**。L1 的"上电必现"只在 HEAD（无该覆盖）成立；应改为"tim.c 与业务极性相反，靠 pwm_light 运行期覆盖纠正（脆弱）" |
| 2 | L1-03（P1）Cli_Task 一圈执行所有行，两行 flash erase ≈0.9s 顶穿 1s | **成立，已修复** | HEAD 版 `cli.c` 内 `Cli_Exec` 后不 return；现 `Application/App/Cli/cli.c:1445-1455` 执行完即 `return`，余字节存 `s_pend`（`:1399-1405`） |
| 3 | L1-11（P2）`_write` 用 `0xffff` 超时与 `UART_TX_TIMEOUT` 不一致 | **成立，仍未修** | `Application/BSP/UART/uart_app.c:51-53` `HAL_UART_Transmit(UART_DEBUG, ptr, len, 0xffff)` 原样保留；65535ms 上限远超 TPL5010 1s，printf 路径异常时仍可长时间阻塞。L1 只报了不一致，实际风险比"不一致"更重 |
| 4 | L2a A-01（P1）0xFB 应答超时后按"已下发"收尾，与头文件契约矛盾 | **成立** | `Application/BSP/Motor/servo_motor.c:781-791`（超时分支）与 `:755-766`（状态码异常分支）都是 `Motor_ApplyActive()`+IDLE、**不置 FAULT**；而 `servo_motor.h:23`"未收到 0xFB 应答不允许把状态当「已到位」"、`servo_motor.h:25`"断线进 FAULT，不无限等"。三处口径互斥，属语义决策（见 §4-1） |
| 5 | L2a A-02（P1）ACK 窗口收到非 0xFB 帧即重发原命令 | **成立** | `servo_motor.c:767-772`（`ack` 非 OK/ERR_STATUS → `Motor_ScheduleRetry`），`:803-814` 重发同一 `s_frame`。迟到状态帧/回声帧会触发重复执行，缺陷真实 |
| 6 | L2a A-11（P2）调光极性依赖运行时覆盖 tim.c | **成立** | 与 #1 同源：`pwm_light.c:40` 覆盖 + `tim.c:69` 未改。定 P2 恰当（功能正确、可维护性差）；L2a 对 A-11 的定级优于 L1 的 P0 |
| 7 | L2b-01（P0）`wait_busy` 裸 `while(BUSY)` 无超时 | **HEAD 成立，当前树已修** | HEAD `w25q16.c:65-73` 无超时；现 `Application/BSP/Flash_W25Q16/w25q16.c:72-88` 改为 `wait_busy(uint32_t timeout_ms)` + `Board_Millis()` 计时，超时 `W25_CS_HIGH(); return -1`，调用点 `:170`（2s）`:181`（2s）`:193`（30s），`cli.c:904/927` 已按 `!=0` 处理失败。**铁证是 git diff 里这段还是未提交改动**，故 L2b（16:39 读 HEAD）与 L1（16:43 读修后树，L1 附表写"不成立"）不是同一份代码 |
| 8 | L2b-02（P0）w5500.h BSB 宏编码错 | **成立，定级需下调** | `Application/BSP/Ethernet_W5500/w5500.h:34-37` 现为 `1+3n / 2+3n / 3+3n`；BSB 是 5bit 字段、手册块编号共 25 个（common + 8×3），`0x08+4n` 在 n≥6 时溢出 5bit，旧写法必错。**但全工程只有 `W5500_BSB_COMMON` 被用到**（`w5500.c:87` VERSIONR；`cli.c:959,967`），socket/TX/RX 宏零调用者、也无 socket 代码（`w5500.c` 共 148 行，只有寄存器读写原语）。因此**当前树枝上不产生任何故障**，P0 应降为"潜在 P1：一旦写 socket 逻辑才致命" |
| 9 | L2b-05（P1）`CAN_PollStd` 算出 n 却无条件写 8 字节 | **代码成立，表述需修正** | `Application/BSP/CAN/can_tja1050.c:127-142` 确认 `n` 算完 `(void)n`，`data[0..7]` 全写。但唯一调用者 `cli.c:1094 uint8_t buf[8]`、`:1131` 传入，8 字节缓冲恰好不越界。属**接口越界隐患（未来 2 字节缓冲即越界）**，不是现网越界，P1 可保留但结论要写清 |
| 10 | L3A-01（P0）Json_BuildProperty/ParseDownlink 裸解析绕过护栏 | **成立，已修复** | `Application/Middle/Json/json_util.c:313-331` 新增 `json_parse_guarded`（`JSON_IN_MAX` 长度 + `JSON_MAX_DEPTH` 深度）；全部解析点已收口：`:580 :648 :711 :777 :896 :976`，其中 `:896`（BuildProperty）改走 `json_object_root`、`:976`（ParseDownlink）改走 guarded（保留顶层数组支持）。grep 全文件再无裸 `cJSON_ParseWithOpts` 调用点（仅 `:330` 定义处） |
| 11 | L3A-03（P1）`Uart_Write` 固定 1000ms ≈ 看门狗周期 | **成立（HEAD），已修（有残留）** | HEAD 为 `HAL_UART_Transmit(..., UART_TX_TIMEOUT=1000)`；现 `uart_app.c:374-379` 改 `tx_ms = 20+len`、上限 500。残留见 §3-6：len>480 时超时上限仍小于实际传输时间 |
| 12 | L3A-04（P1）`RS485_DISCARD_ECHO=0` 与头注释矛盾 | **成立，仍未修** | `Application/Middle/Modbus/rs485_bus.h:19` 注释"发完立刻清一次接收缓冲"，`:40 #define RS485_DISCARD_ECHO 0`，实现 `rs485_bus.c:194 #if RS485_DISCARD_ECHO`。无 DE 脚（`usart.c:243-252` 仅 PC12），若收发器自回送则所有 Modbus 事务把回声当应答，属**上板才可定**的高危项 |
| 13 | L3b P1-1 透传 URC 拿批首字节比字面量，断链永不识别 | **成立，已修复** | `Application/Middle/Radio/WiFi/esp12.c:709-713` 新增 `while (buf[0] 是 \r/\n/空格) { buf++; n--; }`，之后才与 `k_urc` 比较（`:715-730`） |
| 14 | L3b P1-2 WAIT_PEER 只看 ev_conn，而 enter 清 ev_conn → 永久停 | **成立，已修复** | `esp12.c:1263` 改 `if (s_w.ev_conn || s_w.peer)`，随后 `:1265-1266` 清两者。`s_w.peer` 在 `:566-567`（CONNECT）置真、`:558/:583/:726` 置假，语义闭合 |
| 15 | L3b P1-9 全工程无 `RadioLink_SetRxHandler` 调用者，RxHandler 数据全丢 | **成立，仍未修** | grep 全 `Application`：只有 `radiolink.c:411` 定义与 `radiolink.h:132` 声明，零调用者。三条无线链路的 `s_cb` 恒 NULL，收数据只进缓冲不出业务 |
| 16 | L3c N1 轮询重发经 `nb_step_send` 刷新 t_step，20s 超时永不成立 | **成立，部分修复** | HEAD `:1564-1570` 清 sent 让通用路径重发；现 `bc260y.c:1571-1581` 先存 `t_budget`、重发后 `s_nb.t_step = t_budget`。但 `:1579` 的 `(void)nb_step_send` 失败（`nb_send` 在 `:193` 因 `!nb_tx_idle()` 返回 false）时 `sent` 仍为 false，下一圈落回 `:1584-1594` 通用路径重发并再次刷新 `t_step`（`nb_step_send:1511-1513`）——**失败路径老 bug 仍在**，只是窗口从每 1s 缩到"仅发送失败时" |
| 17 | L3c N2 自检断言 `",1\r\n"`，实际组包 QoS=0 → SelfTest 恒 FAIL | **成立，已修复** | `Application/Middle/Cell/ec600m.c:374` 组包 `AT+QMTSUB=0,1,"%s",0\r\n`；现 `:1312-1313` 断言改为 `strstr(cmd, "\",0\r\n")`，与产物一致 |
| 18 | L3c N6 `+QMTCONN` 要求 n≥3 且 v[2]==0，可选段固件永连不上 | **成立，已修复** | `bc260y.c:1057-1070` 现为 `if (n >= 2) ... (v[1] == 0) && ((n < 3) \|\| (v[2] == 0))`，日志对 n<3 用 -1 占位 |
| 19 | L4-01（P1）com0 丢 `Sensor_RelayWrite` 返回值却无条件上报 | **成立；但当前修复引入新 bug（高危）** | HEAD `role.c:586-589` 确认；现 `role.c:586-603` 用 `accepted` 分支，但失败分支 `:592` 写 `bool actual = Sensor_RelayReadDO();` —— `sensor.c:738-750` 该函数只是**提交一次读 DO 事务并返回"已受理"**（`Modbus_SetEnabled(...); return true`），**不是 DO 电平**。结果：写忙时 `actual` 恒 true → 日志恒 "DO still ON"、`gw_report_state("com0", 1)` 恒报 ON。正确取值应为 `Sensor_RelayDO()`（`sensor.c:812-816`，返回 `s_relay_do`） |
| 20 | L4-02（P1）网关缓冲 512B vs 4G 后端只收 ≤255B | **成立** | `role.c:459 char arr[JSON_BUF_GATEWAY]`、`json_util.h:26 JSON_BUF_GATEWAY 512U` vs `Middle/Cell/cell.h:45 CELL_RX_JSON_MAX 256U`、`ec600m.c:447` 判 `len < 256`、`:1209` 打印超限。多节点数组超 255B 时被拒且被误报 publish 忙，成立 |
| 21 | L4-04（P1）`CLI_ARG_MAX=6` 使 `lcd rect` 第 7 个颜色参数永不可达 | **成立，已修复** | HEAD `cli.c:50 CLI_ARG_MAX 6` + `:1077 argv[6]` 越界读；现 `cli.c:52` 为 8、`argv[CLI_ARG_MAX]`（`:1335`）、解析处 `:1350` 上限判断，7 段命令可进 `:1063 Cmd_Lcd` 取色分支 |
| 22 | s3：85 条机检断言全过 | **复核一致** | 重跑 `check_protocol.py`：PASS 85 / FAIL 0 / WARN 5 / 退出码 0，与报告数字相同 |
| 23 | s3：`cell.h` 113.249.110.7 与 `ml307.h` 111.230.92.227 两套 broker（WARN） | **复核一致** | `Application/Middle/Cell/cell.h:36-42` 与 `ml307.h:32-39`；脚本 WARN 原文"两套 broker 不一致…必须上板确认" |
| 24 | s3：9 条"必须上板确认/待定"清单 | **归类一致，但缺 1 条** | 脚本只吐 5 条 WARN（ZigBee 0x82 布局 / QIACT 已激活 / QMTSUB QoS / BC260Y broker / 两套 broker）；报告的 9 条里"LoRa 网关网络 ID 000001 vs 字节 000000""官方网关丢弃含 cmd 帧""ESP SSID/IP 占位符"属**脚本未覆盖**的人工判断，不是漏报，但报告应标注哪 5 条有机检、哪 4 条纯人工 |

**抽查汇总**：24 条中 **成立 20 条，表述/定级需修正 4 条（#1 #8 #9 #16），不成立 0 条**；其中 **9 条已在工作树修复**（#2 #7 #10 #11 #13 #14 #17 #18 #21），**4 条仍未修**（#3 #12 #15 #20），#19 的修复反而引入了新缺陷。

---

## §2 交叉矛盾裁决表

| # | 矛盾双方 | 裁决 | 依据 |
|---|---|---|---|
| C1 | L1-01：tim.c PWM1 ⇒ **P0 上电必现反相** ⟷ L2a：`pwm_light.c` 运行时会覆盖成 PWM2，**不是缺陷** | **L2a 胜（就"功能"而言），L1 需加限定条件**。两条并不互斥：缺陷的**源头**在 `tim.c:69`，**纠正点**在 `pwm_light.c:33-40`。真实问题是"一个极性由两处决定、覆盖面靠调用顺序"，故定级应为 P2 脆弱性（L2a A-11），不是 P0。若 L1 写报告时工作树尚无 `:33-40`，则属快照错位 | `tim.c:69` / `pwm_light.c:33-40` / `main.c:198,215` / `pwm_light.c:9-11` 注释已明说这一点 |
| C2 | L3a-03：`Uart_Write` 超时 1000ms ⟷ L1 §三："Uart_Write 阻塞但单次最大 13.9ms" | **两者都真，概念不同 → L1 需改写**。13.9ms 是最大帧（LoRa 160B@115200）的**名义传输时间**；1000ms 是 `HAL_UART_Transmit` 的**超时上限**，即异常路径的真实阻塞上界（等于 TPL5010 周期）。正确表述："正常路径 ≤14ms，异常路径 1s，正好撞看门狗"。现 `uart_app.c:374-379` 已把上限压到 `20+len`（≤500ms） | `uart_app.c:53`（printf 路径仍 0xffff）/ `:374-379` / `L1` 附表 |
| C3 | L2b-01：w25q16 `wait_busy` 无超时（P0） ⟷ L1 附表：w25q16 "不成立，:72-88 有超时" | **不是矛盾，是时间快照差**：L2b 读 HEAD（16:39），L1 读已修树（16:43）。以 git 为准：HEAD 无超时（L2b 正确），工作树已修（L1 对当前树正确）。**报告应写"以 HEAD/工作树哪个为准"，否则交付物会被读成两份相反结论** | `git diff -- w25q16.c`（未提交改动即证据）；`w25q16.c:72-88` |
| C4 | L1：CAN 两处 INAK 等待都有超时，"不死等" ⟷ L2b：`CAN_SendStd` 超时不 ABRQ、MCR 无 ABOM，"永久哑掉" | **两者都对，互为补充，不是矛盾**：`can_tja1050.c:37-40`、`:57-60` 是**初始化**等待，有 `++timeout > 100000` 上限（L1 正确）；`can_tja1050.c:101-109` 是**发送邮箱**等待，超时只 `return -1` 不发 `ABRQ`、`:35 MCR` 只置 INRQ（无 ABOM/NART），无 ACK 时 3 个邮箱占满 → 之后恒 -1（L2b 正确）。完整结论应为"初始化不死等，但总线故障后无法自恢复" | `can_tja1050.c:35,37-40,57-60,101-109,74-84` |
| C5 | L2a A-04：继电器 0x10 写失败仍返回 true ⟷ s3："继电器协议与官方一致" | **不矛盾**：s3 校验的是**帧格式/CRC/地址**（一致），A-04 说的是**应答语义与错误传播**（不一致）。`sensor.c:783-795 Sensor_RelayWriteMask` 恒 true、`:410-433` 只在收到读回时更新 `s_relay_do`。官方例程写后只 `delay_ms(80)` 不读应答 ⇒ "模块到底回不回应答"只能上板定（§4-2） | `sensor.c:410-461,783-795`；s3 报告 §二 |
| C6 | L4-09：`main.c:341` 与 `role.c:142` 重复 `LoRa_Init` ⟷ L1-04：`EN_4G_LORA_485=0`，双初始化只在宏置 1 时发生 | **L1 胜**：`main.c:80` 已 `#define EN_4G_LORA_485 0`，重复初始化**当前不存在**；L4-09 应写成"潜在雷（宏置 1 才发生）"。工作树把两段改成 `#if 0`（`main.c:345-348`、`:424-427`）后，雷已拆除 | `main.c:80,341-348,412-427` / `role.c:625-640` |
| C7 | 工作树新注释："`EN_4G_LORA_485` 宏本身从未在头文件里定义（#if 未定义=0）" ⟷ 事实 | **注释错（不影响功能）**：`main.c:80` 明确 `#define EN_4G_LORA_485 0`，宏是**定义为 0**而不是未定义。`#if 0` 与原 `#if EN_4G_LORA_485` 行为完全等价，属纯文档瑕疵 | `main.c:80` vs `main.c:345-347` |
| C8 | L2b-02（BSB 编码错，P0）⟷ 无人报告"W5500 socket 完全不工作" | **不矛盾，但定级该改**：因为 `w5500.c` 只有寄存器原语、无 socket 代码（`W5500_ReadBuf/WriteBuf` 无调用者），错编码当前不可能被触发。P0 应改为"潜在 P1（写 socket 时立即致命）" | `w5500.c:87,130-148`；`cli.c:959,967` 只用 COMMON |

---

## §3 当前工作树改动审查（18 文件）

| 改动 | 评价 | 风险 |
|---|---|---|
| 1. `Board_FmtFixed1` 定点格式化（`board.c:287-311`、`board.h:70-82`、18 处调用：`role.c:79,80,186,187` / `cli.c:216,217,271-274,483,484` / `sensor.c:274,275`） | **真修**。nano 库 `%f` 输出空串是事实（`build_headless.py:37-39` 只有 `--specs=nano.specs`、无 `-u _printf_float`）；实现走 `%ld.%ld` 拆位、NaN/超量程打 `--`，不引 libm。三角色 0 警告 | 低。`cap<3` 时直接 return 不写串（`board.c:292-295`），当前调用方都传 `sizeof` 且随后立即使用，安全；若将来传未初始化缓冲会读到垃圾。±0.05 四舍五入用 `+0.5f`，负值走 `-0.5f`，正确 |
| 2. w25q16 全部等待加超时（`w25q16.c:72-88,170,181,193`） | **真修**，把"永久死循环+反复复位"降级为"返回 -1 可报错" | **中**。`EraseSector` 上限 2000ms、`EraseChip` 30000ms 都 > TPL5010 的 1s；CLI 现在一圈一条，但单条 `flash erase` 在坏片/缺片时仍会阻塞 2s → 看门狗复位。建议 `wait_busy` 循环内补喂狗，或把 CLI 擦除超时压到 <800ms |
| 3. `build_headless.py` 收集告警 + 本次 0 警告 | **真修**（工具侧）。已实测 3 角色 0 警告 | 无 |
| 4. `RadioLink_Select` 取消本槽补切（`radiolink.c:277`）+ phase2 `d==NULL` 防卡（`:331-338`） | **真修**，两处都合理：前者防"手动切走后被开机补切抢回"，后者防状态机永久停在 2 | 低 |
| 5. json 解析收口护栏（`json_util.c:313-331,896,976`） | **真修**，且覆盖完整（6 个解析点全部走 guard）；`json_object_root` 先 guard 再判对象，与原 `IsObject` 语义等价；ParseDownlink 用 guarded 保留顶层数组 | 低。`JSON_IN_MAX` 若小于真实 MQTT 下行（512B）会静默丢弃，建议核对 `JSON_IN_MAX/JSON_BUF_GATEWAY` 关系 |
| 6. `Uart_Write` 超时按字节折算（`uart_app.c:374-379`） | **真修正常路径** | **中**：a) `len > 480` 时 `20+len > 500` 被截到 500ms，9600bps 下 512B 实需 ≈533ms → 传输中途 `HAL_TIMEOUT`，且函数返回 void，上层无法感知半帧；b) printf 的 `_write`（`:53`）仍是 `0xffff`，异常路径 65s，L1-11 未修 |
| 7. pwm_light 显式 PWM2（`pwm_light.c:33-43`） | **功能真修**，与例程"PWM2 + CCR=1000-亮度*10"一致 | **中**：a) `(void)HAL_TIM_PWM_ConfigChannel` 丢返回值——若 `htim2.State != READY` 会 `HAL_BUSY` 静默失败，通道仍是 tim.c 的 PWM1 → 反相回归且无任何提示；b) `TIM_OC1_SetConfig` 先置 `OC1PE` 再写 CCR1，**活动寄存器仍是 tim.c 写的 0**；PWM2 下 CCR=0 即满占空，直到 Start 后第一个 UE（≈1ms）才载入 1000 → PA0 上电/重配时有 ≈1ms 满亮度毛刺（`pwm_light.c:42` 的 SET_COMPARE 同样只写预装载）。需上板示波器确认 0-10V 模块能否接受；建议 `HAL_TIM_GenerateEvent(&htim2, TIM_EVENTSOURCE_UPDATE)` 或先 Start 再设 CCR |
| 8. main.c 冷启动补喂狗（`main.c:211,272,364`） | **真修**：喂点分别在 `Uart_Init` 后、`LCD_Init`(440ms) 后、`Role_Init` 后，覆盖 0.7s 冷启动缺口 | 低—中。补喂只解决"初始化段"，**主循环内单条命令/单次擦除 >1s 仍会复位**（见 #2）；若 `Role_Init` 内模块握手 >1s，喂点之间仍会丢狗 |
| 9. CLI 一圈一条 + `s_pend` 缓冲（`cli.c:130-136,1399-1455`） | **真修**，思路正确：存余字节、下一圈按原序续解析，命令不丢 | **低**：`s_pend[32]` 与 `buf[CLI_READ_CHUNK]` 同尺寸，`rest = n-(i+1)` ≤31，`memcpy` 不越界；若主机一次粘贴 >32B 且 `Cli_Exec` 期间 UART 环满，会丢字节（可由 `Uart_GetOverflow` 观测）。`s_pend_len` 在 `Cli_Init` 复位（`:1387`），无脏值 |
| 10. esp12 透传 URC 跳过前导空白（`esp12.c:709-713`）+ WAIT_PEER 认 `s_w.peer`（`:1263-1267`） | **真修**，两处都对准了 ESP-AT 真实报文（`\r\nCLOSED\r\n`、`0,CONNECT` 与 OK 同批） | 低。跳过空白后 `buf/n` 已前移，后续比较/长度都用新值，无二次使用旧指针；唯一残留：用户数据以 `\r\nCLOSED` 开头会被误判（注释已声明概率极低，且仅在空闲 ≥`ESP12_TP_URC_MS` 时调用） |
| 11. bc260y 轮询保预算（`bc260y.c:1571-1581`）+ QMTCONN 段数（`:1057-1070`） | **部分真修**。段数修复正确；轮询修复只覆盖"发送成功" | **中**：`:1579` 的 `nb_step_send` 失败时 `sent=false`，下一圈 `:1584-1594` 通用路径重发并 `t_step=now`（`:1511-1513`），20s 预算再次被刷新——极端 UART 忙场景仍能永久停步。建议失败时也 `s_nb.t_step = t_budget` |
| 12. ec600m 自检 QoS 断言（`ec600m.c:1312-1313`） | **真修**，与 `:374` 实际组包一致 | 无（仅自检代码） |
| 13. role com0 失败时"回读"（`role.c:586-603`） | **假修，且新引入高危 bug** | **高**：把 `Sensor_RelayReadDO()`（`sensor.c:738-750`，语义＝"提交一次读事务并返回已受理"）当成 DO 电平，`bool actual` 恒 true（只要继电器设备号有效）→ 写忙时日志恒 "DO still ON"、`gw_report_state("com0", 1)` 恒报 ON，**比修复前更糟**（修复前至少报的是请求值）。应改用 `Sensor_RelayDO()`（`sensor.c:812-816`）；另外该函数返回 false（设备不可用）时也会被当作 OFF 上报，语义同样错。修法：`bool actual = (bool)((Sensor_RelayDO() & 0x01U) != 0U);` 且只在 `s_relay_do_ok` 时上报 |
| 14. main.c 两段 `#if 0` 废弃块（`main.c:345-348,424-427`） | **行为等价、消除雷**：`main.c:80` 本来就是 0，`#if 0` 只是把"将来被置 1"这条路封死 | 低。唯一问题：新增注释称"宏从未定义"，与 `main.c:80` 事实不符（C7）；且删掉 `LoRa_Init/Ml307_Init` 后若真有维护者想走旧通道已无开关，建议直接删宏并在 README 同步 |
| 15. `CLI_ARG_MAX 6→8`（`cli.c:50-52`） | **真修**，与 `lcd rect` 的 7 段参数、`argv[CLI_ARG_MAX]`（`:1335`）自洽 | 低。`Cli_Exec` 解析到第 9 段才截断（`:1350`），argv 不越界；无命令依赖"参数上限=6" |
| 16. servo_motor 删死函数（`Motor_QueueFree`/`Motor_FailTerminal`） | **正确**：两函数在 HEAD 已零引用（grep 全仓 0 命中，仅报告与旧日志提及），删除后 3 角色 0 警告 | 低。注意 `Motor_FailTerminal` 的"状态码异常 → FAULT"语义被 `:755-766` 的"按已下发"取代，属 §4-1 语义决策的一部分，删函数本身与该决策一致 |
| 17. icm20608 `line[100]→[128]`（`icm20608.c:542`） | **真修**，消 `-Wformat-truncation` | 无 |
| 18. 未改动但必须点名的隐患：`w5500.h` BSB 新宏 | 宏本身与手册（5bit/25 块）一致，**修对了** | 当前零调用者 → 无运行时影响、**也无从验证**（§4-4） |

**改动审查汇总**：18 项中 **真修 14 项、部分修 1 项（bc260y）、假修 1 项（com0 回读，高危）、无运行时影响 1 项（BSB）、工具/清理 1 项**。发现风险 **6 项**：com0 回读语义错（高）、pwm 配置返回值丢弃 + 1ms 满占空毛刺（中）、w25q16 擦除仍 >1s（中）、`Uart_Write` len>480 截断（中）、bc260y 失败路径仍刷预算（中）、`#if 0` 注释与 `main.c:80` 不符（低）。

---

## §4 需要人裁决的问题清单

1. **电机 ACK 语义（最高优先）**：`servo_motor.h:23,25` 要求"无 0xFB 应答即 FAULT"，代码 `servo_motor.c:781-791` 与 `:755-766` 按"已下发"收尾（理由：官方例程零调用应答、重发会重复触发运动）。要么改头文件契约，要么改代码；同时决定 A-02（非 0xFB 帧重发）是否保留。
2. **继电器模块是否回 0x10 应答**：不回则 `sensor.c:783-795` 的"恒 true"就是可用语义（但 A-04 的错误上报仍是问题）；回则必须解析应答并传播失败。只能上板。
3. **`RS485_DISCARD_ECHO` 取 0 还是 1**（`rs485_bus.h:40`）：板载自动方向收发器是否把本机发送回送？取错则温湿度/继电器/电机全部通信失败。上板示波器 + 读回即可判定。
4. **W5500 BSB 编码**（`w5500.h:34-37`）：需对照 W5500 数据手册 Table 15 确认 `1+3n/2+3n/3+3n`；当前无 socket 代码，纸上正确≠实测通过，建议先用 `W5500_Read8(0x0000, BSB_SOCKET(1))` 读 Sn_MR 验证。
5. **ML307 后端缺口**：`cell.c:70-76` 忽略入参发固定 demo、`cell.c:79-91` 下行回调不生效、`radiolink.c:82-88` `cell_init_adp` 空实现。要么补齐，要么在 README/验收单里明确"ML307 仅演示，量产走 EC600M"。
6. **两套 broker + BC260Y QoS**：`cell.h:36` 113.249.110.7 vs `ml307.h:32` 111.230.92.227；`bc260y.c:341` QMTSUB QoS=1 vs `ec600m.c:374` / 官方 0。比赛平台地址与 QoS 必须上板锁定。
7. **CLI 长阻塞 vs 1s 看门狗**：`flash erase` 单条在坏片时 2s（`w25q16.c:181`）、`flash chip` 30s（`:193`）。是否允许"CLI 维护命令必然复位"？建议 `wait_busy` 内喂狗并给 CLI 单独标"会复位"。
8. **LoRa 8 帧配置不校验回显**（`lora.c:216-258`，L3A-02 未修）：官方是逐帧 memcmp + 100 次重试；本工程 3000ms 到点强置 READY。需上板确认模块丢帧率后决定是否补重试。

---

## 结论

- 抽查 24 条：成立 20、表述/定级需修正 4、不成立 0；其中 9 条已被工作树修复，4 条仍未修。
- 矛盾 8 条全部有裁决；其中 3 条（w25q16、CAN、PWM）本质是**报告快照时刻不同**，交付时若不标时间会产生"两份相反结论"。
- 工作树 18 项改动：真修 14、部分修 1、**假修 1（role.c:592 com0 回读，高危）**、无运行时影响 1；新增风险 6 项。
- 三角色 `-fsyntax-only` 均 0 警告，协议断言 85 PASS 可复现——即"编译与纸面协议"两条底线成立，剩余风险集中在**语义层（ACK/回声/QoS/回读）**，必须上板。
