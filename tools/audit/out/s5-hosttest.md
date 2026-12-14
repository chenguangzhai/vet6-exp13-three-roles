# S5 宿主桩回归测试报告（VET6_Project）

> 方案 §S5：用桌面 `gcc` 编译工程里可编译性好的纯逻辑模块，链接时以桩替代 HAL/硬件，
> 在 Windows 上回归 `Board_FmtFixed1`、JSON 下行解析、Modbus 组帧/解析、Timer 语义。
> **未修改任何工程源码**：只新增 `tools/host_test/` 下的文件，本报告写在 `tools/audit/out/`。

## 0. 结论

| 项 | 结果 |
|---|---|
| 测试套件 | 4 个（`test_fmt` / `test_json` / `test_modbus` / `test_chars`） |
| 断言通过 | **211 / 211**（35 + 80 + 68 + 28） |
| 脚本退出码 | 0（`PASS`） |
| 编译警告 | 0（`-Wall`，工程源码与测试代码均无告警） |
| 编译的工程真实源码 | `Application/BSP/Board/board.c`、`Application/Middle/Json/json_util.c`、`Application/Middle/Modbus/modbus_rtu.c`、`ThirdParty/cJSON/cJSON.c` |
| 发现真实缺陷 | **2 条**（1×P1、1×P2，见 §5；按要求只记录、未改源码） |

## 1. 运行环境与命令

- 编译器：`D:\mingw64\bin\gcc.exe`，gcc 16.2.0（MinGW-W64 x86_64-ucrt-posix-seh, r3）
- 编译选项：`-std=c11 -O1 -g -Wall`
- 宿主编译，不跑 `arm-none-eabi`、不动 `build/`；目标文件在 `tools/host_test/build/obj/`，可执行在 `tools/host_test/build/bin/`

```powershell
pwsh -File tools\host_test\build_and_run.ps1
```

桩策略（`tools/host_test/stubs/`，`-I stubs` 排在真实目录之前）：

| 桩 | 作用 |
|---|---|
| `stm32f1xx_hal.h` | 声明 `HAL_GetTick`/`HAL_GPIO_*`，定义 `GPIO_TypeDef`/`GPIO_PinState`、`SystemCoreClock`、DWT/CoreDebug 寄存器宏；`board.c` 原样编译 |
| `main.h` | 提供 CubeMX 生成的 `LED1_Pin/LED1_Port` 等宏（数值任意，测试只查“有没有写/写电平”） |
| `stub_hal.c` | `HAL_GetTick` 返回可控 tick；GPIO 写记录次数/最后引脚/电平；`Uart_Printf` → `vprintf`；`Rs485Bus_*` 全部桩 |
| `host_stub.h` | 测试侧控制 tick、读取 GPIO 记录的接口 |

## 2. 覆盖函数清单（均为工程真实实现，非重写）

| 函数 | 工程位置 | 套件 | 覆盖要点 |
|---|---|---|---|
| `Board_FmtFixed1` | `board.c:287` | test_fmt | 0 / -0、正负舍入（25.34↔25.35、±0.05、±0.04、±0.06、1.25）、1234.5、12345.6、±3200000 边界、刚越界 ±3200000.25、±3300000、NaN/±Inf、`dst=NULL`、cap 0/1/2 一个字节都不写、cap 3/4/5/8 截断且不越界 |
| `Board_Millis` | `board.c:146` | test_chars | 直接返回受控 tick |
| `Timer_Reset` | `board.c:200` | test_chars | 基准置为当前；NULL 不崩 |
| `Timer_Expired` | `board.c:219` | test_chars | 周期语义（到点返回 1 并推进基准、不补触发）、卡顿 500ms 只触发一次、period 0、NULL |
| `Timer_Timeout` | `board.c:247` | test_chars | 只判断不推进；跨 32 位回绕（`0xFFFFFF00`→`0x0`）差 period / period-1 |
| `Json_ParseDownlink` | `json_util.c:956` | test_json | 对象形（单键/三键）、数组形 `[{"id","value"}]`、led 0/100 合法与 -1/101 非法、com0/motor 白名单、未知名、缺键、cap 2/3 放不下、NULL 参数、`JSON_IN_MAX` 边界（1023 收 / 1024 拒）、`JSON_MAX_DEPTH` 边界（第 8 层收 / 第 9 层拒） |
| `Json_BuildProperty` | `json_util.c:858` | test_json | 精确输出与 id/value 展开、含 `"cmd"` 子串的帧整体跳过、数字/布尔值展开、cap 不足、NULL、n=0 |
| `Json_SelfTest` | `json_util.c:1147` | test_json | 工程自检现状：返回 32（缺陷 S5-01），其余 31 项通过 |
| `Modbus_CRC16` | `modbus_rtu.c:64` | test_modbus | 3 组参考帧 `0x0BC4`/`0x5C79`/`0x3C84`；空帧/NULL 返回 `0xFFFF` |
| `Modbus_BuildReadReq` | `modbus_rtu.c:92` | test_modbus | 8 条官方读帧逐字节比对（含 `01 03 00 00 00 02 C4 0B`）；NULL/num=0 返回 0 |
| `Modbus_BuildWriteReq` | `modbus_rtu.c:112` | test_modbus | 继电器 on/off、多寄存器大端与字节数字段、参数护栏（NULL/0/超 `MB_WR_VALS_MAX`） |
| `Modbus_ParseRead` | `modbus_rtu.c:143` | test_modbus | 正常应答、少 1 字节、粘下一帧、n<5、CRC 坏、地址不符、字节数与寄存器数不符、0x83 异常、参数护栏 |
| `Modbus_ParseWrite` | `modbus_rtu.c:189` | test_modbus | 正常 8 字节、起始寄存器/数量/地址不符、9 字节粘帧、7 字节、CRC 坏、0x90 异常（缺陷 S5-02 NOTE）、参数护栏 |
| `Modbus_ErrStr` | `modbus_rtu.c:230` | test_modbus | 6 个已知码 + 未知码 `"?"` |
| `Modbus_SelfTest` | `modbus_rtu.c:534` | test_modbus | 工程自带 14 项自检必须为 0 |
| cJSON（第三方） | `ThirdParty/cJSON/cJSON.c` | test_json | 经 `Json_ParseDownlink` 间接覆盖解析/嵌套/释放 |

测试文件与断言数：`tests/test_fmt.c`（35）、`tests/test_json.c`（80）、`tests/test_modbus.c`（68）、`tests/test_chars.c`（28）。
公共断言宏在 `tests/test_util.h`（打印 `文件:行`、期望、实际，并输出 `RESULT <suite> PASS|FAIL p/total`）。

## 3. 因硬件依赖测不了（及为什么）

| 模块 | 位置 | 原因 |
|---|---|---|
| `Board_GPIO_WritePin` / `Board_GPIO_Toggle` | `board.c:58/75` | 直接读写 GPIO 寄存器；桩化后只能验证桩，不能验证真实输出电平 |
| `Board_Watchdog_Feed` | `board.c:264` | 10µs 脉冲喂 TPL5010，依赖 `Delay_Us` 与真实 PA8 波形；宿主无法测时序 |
| `Delay_Us` / `Delay_Ms` / `Delay_Cycles` / `DWT_EnsureReady` | `board.c:159/183/109/125` | 依赖 DWT CYCCNT 与 `SystemCoreClock`，宿主无该内核计数器 |
| `Modbus_Init` / `AddDevice` / `SetEnabled` / `Poll` / `WriteRegs` / `Busy` / `DevStats` | `modbus_rtu.c:246` 起 | 状态机跑在 `Rs485Bus_*`（真实 USART + 超时）之上；桩只能给固定超时，要测就得模拟从站收发时序，已超出“解析层回归”，且会退化成测桩 |
| `Uart_Printf` 的真实输出路径 | `uart_app.c` | 依赖 HAL UART 与 DMA/中断，宿主用 `vprintf` 替身，只验证调用不发生崩溃 |
| `cli_print_f3` | `Application/App/Cli/cli.c`（static） | 工程**没有** chars/str 纯函数模块（`Application/Middle`、`BSP` 均已查）；`cli.c` 依赖十余个外设模块，无法单独编译，故 test_chars 改测 `Timer_*`（任务书允许的备选） |

本轮未覆盖但可宿主编译的 JSON API：`Json_GetString`、`Json_BuildSensor`、`Json_ParseSensor`、`Json_BuildMotor`、`Json_ParseMotor`、`Json_BuildMotorCmd`、`Json_ParseMotorCmd`、`Json_BuildArray`——建议下一轮补进 `test_json.c`（同一套桩即可）。

## 4. 真实运行输出（2026-12-13，本机）

```text
==== COMPILE (real project sources + host stubs) ====
CC  D:\All_projects\Get_ready\VET6_Project\tools\host_test\stubs\stub_hal.c
CC  D:\All_projects\Get_ready\VET6_Project\Application\BSP\Board\board.c
CC  D:\All_projects\Get_ready\VET6_Project\Application\Middle\Json\json_util.c
CC  D:\All_projects\Get_ready\VET6_Project\ThirdParty\cJSON\cJSON.c
CC  D:\All_projects\Get_ready\VET6_Project\Application\Middle\Modbus\modbus_rtu.c
CC  D:\All_projects\Get_ready\VET6_Project\tools\host_test\tests\test_fmt.c
CC  D:\All_projects\Get_ready\VET6_Project\tools\host_test\tests\test_json.c
CC  D:\All_projects\Get_ready\VET6_Project\tools\host_test\tests\test_modbus.c
CC  D:\All_projects\Get_ready\VET6_Project\tools\host_test\tests\test_chars.c

==== RUN ====
LD  test_fmt.exe

---- test_fmt ----
RESULT test_fmt PASS 35 35
test_fmt: PASS 35/35
LD  test_json.exe

---- test_json ----
[Json_SelfTest] FAIL #32: !Json_ParseDownlink("{\"led\":\"9\"}", led, NULL, NULL, (uint16_t)sizeof(led))

NOTE json_util.c:1233-1234: Json_SelfTest returns 32 (stale assertion: led="9" is legal under 0~100)
RESULT test_json PASS 80 80
test_json: PASS 80/80
LD  test_modbus.exe

---- test_modbus ----
NOTE modbus_rtu.c:198-201: 5-byte 0x90 exception returns "NO RESP", not EXCEPTION (dead branch at line 211)
RESULT test_modbus PASS 68 68
test_modbus: PASS 68/68
LD  test_chars.exe

---- test_chars ----
RESULT test_chars PASS 28 28
test_chars: PASS 28/28

==== SUMMARY ====
test_fmt     PASS 35/35
test_json    PASS 80/80
test_modbus  PASS 68/68
test_chars   PASS 28/28
TOTAL        PASS 211/211
PASS
```

> 说明：两行 `NOTE` 与 `[Json_SelfTest] FAIL #32` 是**探针输出**，不是测试失败；
> 对应缺陷见 §5，测试按“锁定现状”处理（`tools/host_test/tests/test_json.c:289-301` 注释了修好后应改回 0）。

## 5. 发现的问题（只记录，未改源码）

### S5-01（P1）`Json_SelfTest` 自带断言与实现矛盾，上电自检固定报 FAIL

- 位置：`Application/Middle/Json/json_util.c:1233-1234`（自检断言），对照 `json_util.c:507-519`（`json_dl_legal`）
- 现象：自检要求 `{"led":"9"}` 被拒绝，但实现按“平台下发亮度百分比 0~100”判合法（`json_util.c:518-519`：`br >= 0 && br <= 100`），于是 `Json_SelfTest()` 返回 32。
- 后果：`Role_SelfTest()`（`Application/App/Role/role.c:202-204`）据此把 JSON 标 FAIL，每次上电/自检都误报；真缺陷会被这条噪声掩盖。
- 证据（真实输出）：`[Json_SelfTest] FAIL #32: !Json_ParseDownlink("{\"led\":\"9\"}", ...)`
- 建议修法（未执行）：把该断言改成 `{"led":"101"}`（真正越界）或删除；改后 `test_json.c` 的期望值由 32 改回 0。

### S5-02（P2）`Modbus_ParseWrite` 的 0x90 异常分支不可达，异常被报成“无响应”

- 位置：`Application/Middle/Modbus/modbus_rtu.c:198-201`（先判 `n < 8`）对照 `:211`（0x90 异常分支）
- 现象：Modbus 异常应答是 5 字节（`01 90 02 CRC CRC`），`n<8` 先返回 `MB_ERR_TIMEOUT`，`:211` 永远走不到。
- 后果：写寄存器收到从站异常时，上层/日志显示 `NO RESP`（超时）而不是 `EXCEPTION`；`Modbus_ErrStr` 因此给出误导性诊断。失败判定本身仍正确（非 `MB_OK`）。
- 证据（真实输出）：`NOTE modbus_rtu.c:198-201: 5-byte 0x90 exception returns "NO RESP", not EXCEPTION (dead branch at line 211)`
- 建议修法（未执行）：先判 `rsp[1]==0x90` 且 `n>=5` 返回 `MB_ERR_EXCEPTION`，再判正常写应答 `n==8`。

### 其他观察（非缺陷）

- `Board_FmtFixed1(999999.9f)` 实际输出 `"1000000.0"`：`999999.9f` 在 float 中为 999999.875，`v*10+0.5` 在 1e7 量级进位到 1e7（该量级 float 步长 1.0），属精度极限而非格式化 bug；测试改用 `12345.6f` 并加注释说明。
- 工程源码在 `-Wall` 下无新增告警；`modbus_rtu.c`、`json_util.c` 的真实实现分支均被编入（`JSON_UTIL_ENABLE`/`MB_ENABLE` 默认为 1，见 `json_util.h:23`、`modbus_rtu.h:34`）。

## 6. 交付文件

```text
tools/host_test/
├─ build_and_run.ps1        # 一键编译+运行，PASS/FAIL 汇总，退出码 0/1
├─ stubs/
│  ├─ stm32f1xx_hal.h       # HAL/DWT 最小替身
│  ├─ main.h                # CubeMX 引脚宏替身
│  ├─ host_stub.h
│  └─ stub_hal.c            # HAL_GetTick/GPIO/Uart_Printf/Rs485Bus 桩
└─ tests/
   ├─ test_util.h           # 断言宏与 RESULT 输出
   ├─ test_fmt.c
   ├─ test_json.c
   ├─ test_modbus.c
   └─ test_chars.c
tools/audit/out/s5-hosttest.md   # 本报告
```
