# VET6 实验 13 三角色固件（采集节点 / 电机节点 / 网关）

> 一块 STM32F103VET6 竞训板、**一份代码、三种角色**，对应官方实验 13 的采集节点 / 电机节点 / 网关；
> 协议层逐字节对齐官方 SPL 例程，架构层改写为 HAL + 非阻塞状态机（板载 TPL5010 看门狗不允许长阻塞）。
> 本文是使用手册，细到**每个文件负责什么**；协议差异与上板清单见 [`docs/对照与遗留.md`](docs/对照与遗留.md)。
> 2026-12-12 按官方实验 13（`实验13-物联网云平台设备创建与管理实验-节点/网关`）落地，
> 并在同日做了**第二轮逐字节核对**，核对出的 14 处偏差已全部修进代码（见 §11.3）。

---

## 0. 一分钟跑起来

```bash
git clone https://github.com/<your-name>/vet6-exp13-three-roles.git
cd vet6-exp13-three-roles

# 1) 编译（默认角色 = 采集节点 NODE1）
python tools/build_headless.py --clean

# 2) 烧录
#    build/Debug/VET6_Project.hex  —— 用 ST-Link Utility / pyocd / Keil 任意工具
#    SWD: PA13(SWDIO) / PA14(SWCLK)；目标 STM32F103VET6，512K Flash / 64K RAM

# 3) 看串口
#    USART1  PA9=TX / PA10=RX，115200 8N1，USB-TTL 接 PC
```

上电后 USART1 应先出现（NODE1 默认）：

```
Hello, VET6!
[UART] debug(USART1)=115200 4g(UART4)=115200 rs485(UART5)=9600 lora(USART3)=115200 wifi(USART2)=115200
[ROLE] NODE1
[ROLE] init NODE1 (采集节点)
[ROLE] NODE1 report=5000ms
[CLI] ready, 23 cmds, type 'help'
```

看到这七行、LED1 500 ms 翻转、`help` 有回显，说明**代码跑起来了**（此时还没接传感器，属于正常）。
接上传感器后每 5 s 会多一行 `[ROLE] NODE1 tx {"Temp":"25.2",...}`。

---

## 1. 这个工程是什么

### 1.1 一句话

一块 STM32F103VET6（LQFP100，竞训板）上跑**同一份代码、三种角色**，
对应官方实验 13 的「采集节点 / 电机节点 / 网关」三个工程：

| 角色 | 开关 | 干什么 | 外设 |
|---|---|---|---|
| **NODE1 采集节点** | 默认 | RS485 读温湿度 + ADC 读光照/烟雾，LoRa 每 5 s 上报 JSON | USART1 调试、UART5 485、USART3 LoRa、ADC PC0/PC1 |
| **NODE2 电机节点** | `--define` | ADC 按键控制步进（回零/左右/急停），收 LoRa 命令，回报状态 | USART1、UART5 485（0xFA 协议）、USART3 LoRa、ADC PC2 |
| **GATEWAY 网关** | `--define` | LoRa 收节点数据 → 4G MQTT 上报平台；平台下行 → 控制灯/继电器/转发电机 | USART1、UART4 4G、USART3 LoRa、UART5 485、PA0 灯 |

### 1.2 和官方例程的关系

- **协议层逐字节对齐官方**：Modbus 帧、0xFA 电机帧、LoRa255 配置帧、EC600M 的 AT/QMT 序列、MQTT 主题、节点/电机 JSON。
- **架构层是 HAL + 非阻塞状态机**（官方是标准库 + `delay` + `while` 阻塞）：
  同一块板子还要喂 TPL5010 看门狗（约 1 s），官方那种 `delay_ms(300)`、`while` 等应答的写法会直接复位，
  所以所有等待都改成了状态机 + 时间戳（详见 §11）。
- 不能 1:1 照抄的地方只有两类：**阻塞改非阻塞**、**引脚/型号按 VET6 板改**（官方节点版继电器地址 0x07、网关版 0x01；本工程取 0x01）。

### 1.2.1 仓库内容一览

| 路径 | 内容 |
|---|---|
| `Application/` | 全部业务代码：角色调度、CLI、板级驱动、Modbus/LoRa/4G/JSON |
| `Core/` | CubeMX 生成层（时钟、中断、外设初始化） |
| `Drivers/` | ST HAL + CMSIS（原厂代码，未改） |
| `ThirdParty/cJSON/` | JSON 库 |
| `VET6_Project.ioc` | CubeMX 工程（引脚与外设的唯一真相源） |
| `tools/build_headless.py` | 命令行构建脚本（`--clean` / `--syntax-only` / `--define`） |
| `docs/` | 对照与遗留清单 |
| `CMakeLists.txt`、`cmake/`、`.eide/` | 三种构建入口（CMake / EIDE） |
| `验收报告-与参考例程一致性.md` | 移植阶段的历史验收记录 |

### 1.3 目录总览

```
VET6_Project/
├─ Application/          ← 业务代码（本工程新增的全部逻辑都在这）
│  ├─ App/               ← 角色调度 + 命令台
│  ├─ BSP/               ← 板级驱动（ADC/按键/板级/电机/PWM/传感器…）
│  └─ Middle/            ← 中间件（Modbus/RS485 总线/LoRa/4G/JSON）
├─ Core/                 ← CubeMX 生成层（时钟/中断/外设初始化）
├─ Drivers/              ← STM32F1 HAL + CMSIS
├─ ThirdParty/cJSON/     ← 官方同款 cJSON
├─ tools/build_headless.py ← 命令行构建脚本
├─ cmake/, CMakeLists.txt, .eide/  ← 两套工程文件
└─ VET6_Project.ioc      ← CubeMX 配置（外设唯一真相源）
```

---

## 2. 构建

### 2.1 方式 A：命令行脚本（推荐，最快）

```bash
python tools/build_headless.py --clean            # 全量编译 + 链接
python tools/build_headless.py                    # 增量
python tools/build_headless.py --syntax-only      # 只查语法，不产 .o（改完代码先跑这个，约 4 s）
```

- 编译器默认取 `c:\Users\qinghan\.eide\tools\gcc_arm\bin\arm-none-eabi-gcc.exe`，
  换机器时设环境变量 `ARM_GCC_BIN=<bin 目录>`。
- 产物：`build/Debug/VET6_Project.elf` + `.hex`；对象在 `build/Debug/.obj_headless/`。
- 需要 `arm-none-eabi-size` 看体积时它就在同一目录。

### 2.2 切换角色（关键）

`Application/App/Role/role.h` 里三个宏**必须恰好一个为 1**，否则编译期 `#error` 直接拦住。
不要改头文件（会污染 git 历史），用编译宏覆盖：

```bash
# 采集节点（默认，不用加参数）
python tools/build_headless.py --clean

# 电机节点
python tools/build_headless.py --clean --define APP_ROLE_NODE1=0 --define APP_ROLE_NODE2=1

# 网关
python tools/build_headless.py --clean --define APP_ROLE_NODE1=0 --define APP_ROLE_GATEWAY=1
```

> ⚠ 注意：`build_headless.py` 只认 `--define`，**不认 `-D`**（`-Dxxx` 会被静默忽略，
> 编出来的还是 NODE1，体积一模一样）。用 EIDE/CMake 时才写 `-DAPP_ROLE_...`。

三种角色的实测体积（`-Og`，2026-12-12）：

| 角色 | text | data | bss | RAM 占用 |
|---|---:|---:|---:|---:|
| NODE1 | 80 584 | 484 | 14 184 | 约 14.8 KB / 64 KB |
| NODE2 | 80 128 | 480 | 13 720 | 约 14.1 KB / 64 KB |
| GATEWAY | 85 264 | 484 | 14 544 | 约 15.0 KB / 64 KB |

### 2.3 方式 B：CMake + Ninja

```bash
export PATH="/c/Users/qinghan/.eide/tools/gcc_arm/bin:/d/mingw64/bin:$PATH"
cmake --preset Debug -B build/cmake
cmake --build build/cmake --parallel 8
```

宏在 `CMakeLists.txt` 的 `add_compile_definitions` 里加（换角色时加 `APP_ROLE_NODE1=0 APP_ROLE_NODE2=1`）。
`build/cmake` 是用完可删的临时目录（`.gitignore` 已忽略 `build/`）。

### 2.4 方式 C：EIDE（团队原来的方式）

打开 `VET6_Project` 目录（认 `.eide/eide.yml`），Build。
换角色：在 EIDE 的「预处理宏」里加 `APP_ROLE_NODE1=0;APP_ROLE_NODE2=1`。
`eide.yml` 的 `srcDirs` 已是 `Drivers/Core/Application/ThirdParty` 四目录，新增文件会自动纳入。

### 2.5 编译通过的判定

- 脚本输出末行 `link rc=0`；
- 全量应为 `compiled 57/57 sources`，**0 warning**（`-Wall` 开着，有告警就是真问题）；
- `mem` 表里 text 不应超过 512 K（当前只占 ~16 %）。

---

## 3. 烧录与接线

### 3.1 烧录

- ST-Link（SWD）：PA13=SWDIO、PA14=SWCLK、GND、3.3V。
- 工具任选：STM32CubeProgrammer / ST-Link Utility / pyocd / Keil。
- 烧完按复位键；**不要只按板载 RESET 后马上松手看串口**，LoRa/4G 模组初始化要 1~5 s。

### 3.2 串口（现场调试的唯一窗口）

| 端口 | 引脚 | 波特率 | 用途 |
|---|---|---|---|
| USART1 | PA9 / PA10 | 115200 | **调试口**：所有 `printf`、CLI 命令台 |
| UART4 | PC10 / PC11 | 115200 | 4G 模组 EC600M（网关） |
| USART3 | PD8 / PD9 | 115200 | LoRa255（三角色都用） |
| UART5 | PC12 / PD2 | 9600 | RS485：温湿度、继电器（0x03/0x10）、电机（0xFA） |
| USART2 | PA2 / PA3 | 115200 | 预留（WiFi/BLE，本方案未用） |

接线只有三根：TX/RX 交叉 + GND。**调试口千万别接到 UART4/RS485 上**，电平虽然都是 3.3 V，但一边是 AT 指令一边是人类可读文本，接错了会互相污染。

---

## 4. 上电自检输出（逐角色实录）

### 4.1 NODE1（采集节点）

```
Hello, VET6!
[UART] debug(USART1)=115200 4g(UART4)=115200 rs485(UART5)=9600 lora(USART3)=115200 wifi(USART2)=115200
[ROLE] NODE1
[ROLE] init NODE1 (采集节点)
[ROLE] NODE1 report=5000ms
[CLI] ready, 23 cmds, type 'help'
```
之后每 5 s：

```
[ROLE] NODE1 tx {"Temp":"25.2","Hum":"54.1","ILL":"12345","SMOKE":"678"}
```
LoRa 没配好时是 `[ROLE] NODE1 lora CONFIG, drop: {...}`（不阻塞、不丢节奏，配好后自动开始发）。
温湿度读不到时发 `"--"`：`{"Temp":"--","Hum":"--",...}`。

### 4.2 NODE2（电机节点）

```
[ROLE] NODE2
[ROLE] init NODE2 (电机节点)
[ROLE] NODE2 motor init: mode=05 home(dir0,sp100) origin=0xC640 then Home
[ROLE] NODE2 report=5000ms
```
之后按键动作会打：
```
[ROLE] NODE2 status HOME
[ROLE] NODE2 tx {"motor":"0"}
```
上电**不应该**出现 `{"motor":"2"}`（急停）；出现说明电机没回零成功（查 §13 第 4 条）。

### 4.3 GATEWAY（网关）

```
[ROLE] GATEWAY
[ROLE] init GATEWAY (网关)
[CELL] EC600M 后端初始化：UART4(PC10/PC11) 115200，113.249.110.7:1883
[ROLE] GATEWAY pub=5000ms
```
4G 连上后：
```
[ROLE] GATEWAY rx {"Temp":"25.2",...}
[ROLE] GATEWAY tx [{"id":"Temp","value":"25.2"},{"id":"Hum","value":"54.1"},...]
```
平台下发 `[{"id":"led","value":"50"}]` 时：
```
[ROLE] GATEWAY downlink led=50%
[ROLE] GATEWAY state [{"id":"led","value":"50"}]
```

---

## 5. CLI 命令手册（23 条，USART1）

输入 `help` 看全部；命令区分大小写、按行（回车）执行，**没有超时、不会卡死**。

| 命令 | 用法 | 干什么 / 预期输出 |
|---|---|---|
| `help` | `help` | 列出全部命令与说明 |
| `stat` | `stat` | 总览：角色、各模块状态、关键参数 |
| `role` | `role` | 当前角色 + 各模块状态（`Role_Print`） |
| `adc` | `adc` | 三路原始值/毫伏/换算后的 lux、ppm、按键档位 |
| `sensor` | `sensor` | 温湿度、光照、烟雾、继电器 DI/DO、valid_mask |
| `relay` | `relay` / `relay di` / `relay do` / `relay <0-3> <0\|1>` / `relay mask <0-15>` | 读全部 / 只读 DI / 只读 DO / 写单路 / 写掩码；无硬件时打印超时原因 |
| `motor` | `motor` / `motor <0\|1\|2>` / `motor home\|stop\|left\|right` / `motor abs <坐标>` | 查状态；平台语义（0=回零 1=右 -1…）；快捷动作；绝对坐标（如 -102400、51200） |
| `lora` | `lora` / `lora send <json>` | 状态/INFO；透传一条 JSON |
| `cell` | `cell` / `cell pub <json>` | 4G 状态与统计；手动发一条 MQTT |
| `mqtt` | `mqtt status` / `mqtt pub <json>` | 同 `cell`（官方命令名别名） |
| `json` | `json` | 组一条采集报文并打印（看格式、不发送） |
| `selftest` | `selftest` / `selftest <模块>` | 跑自检：`json\|lora\|modbus\|adc\|sensor\|motor\|cell\|relay`；不带参数跑当前角色的全套 |
| `rfid` | `rfid` | 打印 RC522 轮询到的卡 UID（需 `EN_RFID=1`） |
| `rfidread` | `rfidread [块0-63]` | 认证 + 读一块（KEY=6×0xFF，默认块 1），打印 UID 与 16 字节数据 |
| `beep` | `beep` | 蜂鸣两声（PC9 高有效） |
| `led` | `led <1-3>` | 翻转对应板载 LED |
| `pwm` | `pwm` / `pwm <0-100>` | 读/设 PA0 调光灯亮度（`EN_PWM_LIGHT=1`） |
| `flash` | `flash info` / `flash read <地址> <长度>` / `flash write <地址> <hex>` / `flash erase <地址>` | 板载 W25Q16 读写擦（单扇区） |
| `rtc` | `rtc` / `rtc set yy-mm-dd hh:mm:ss` | RX8010SJ 读/写时间 |
| `lcd` | `lcd test` / `lcd clear` / `lcd rect <x> <y> <w> <h> [色]` | ILI9341 小块测试（整屏填充超看门狗，故意不给） |
| `touch` | `touch` / `touch raw` / `touch cal <a> <b> <c> <d>` | 电阻触摸状态/物理 AD；校准系数按 ×100000 整数传参 |
| `can` | `can` / `can send <id> <hex>` / `can recv` | CAN 500kbps 收发 |
| `i2c` | `i2c` / `i2c read <地址> <寄存器>` / `i2c write <地址> <寄存器> <值>` | I2C2 扫描/读写 |
| `link` | `link` / `link send <模块> <文本>` / `link selftest` | 看当前链路（含编译期宏值）；手动发一条数据；链路自检 |

**典型现场用法**

```
selftest                 # 上板第一件事：不接外设也能跑，看哪一项 FAIL
json                     # 看节点报文格式对不对
lora                     # 看 LoRa 是否 READY、ATCI 信息
sensor                   # 温湿度有没有值（看 valid=0x01）
relay 0 1                # 手动吸合 COM0 → 听继电器"咔"
motor abs 51200          # 手动让电机走到 +51200（有电机节点时）
adc                      # 看光照/烟雾毫伏是否合理（0~3300）
mqtt status              # 网关看 4G/MQTT 状态
link                     # 看 USART3 现在挂的是 lora 还是 zigbee（宏决定，运行期不能切）
```

### 5.1 `selftest` 输出长什么样

```
[ROLE] selftest NODE1
[ROLE]   json_util   PASS (0)
[ROLE]   adc_sensor  PASS (0)
[ROLE]   modbus      PASS (0)
[ROLE]   sensor      PASS (0)
[ROLE]   lora        PASS (0)
```
FAIL 后面括号是失败项号：`json_util` 第几项断言、`adc_sensor` 1~7 哪一个换算、
`modbus` 1~14 哪条帧/解析、`sensor` 哪个从站或寄存器、`lora` 哪条配置帧/判帧。
**自检全部是纯算法，不依赖外设接线**，所以空板也应全 PASS——FAIL 就是代码/宏配置问题。

---

## 6. 编译开关 `EN_xxx`（`Core/Src/main.c` 顶部）

只控制**旧板级模块**是否参与初始化；实验 13 链路（Role/LoRa/Cell/Modbus/Sensor）由 `Role_Init()` 无条件接管。

> 2026-12-13 用户决定删除赛板上不存在的模块：W5500、ICM20608、ML307 后端、旧三路旋钮 Adc_Knob、片内 Flash 参数 FlashParam，以及 RS485 可选从站（光照 0x02 / CO2 0x03 / O2 0x04 / 气压 0x05 / PM 0x06）。下表与 9.1 已同步。

| 宏 | 默认 | 打开后 |
|---|---:|---|
| `EN_FLASH_CHIP` | **1** | 初始化板载 W25Q16，上电打印 JEDEC |
| `EN_I2C_RTC` | **1** | I2C2 扫描 + RX8010 RTC 读写 |
| `EN_LCD` | **1** | ILI9341 屏（官方实验 13 有界面） |
| `EN_CAN` | **1** | CAN1 500 kbps（PD0/PD1） |
| `EN_BUZZER` | **1** | 蜂鸣器模块 |
| `EN_RFID` | **1** | RC522 读卡轮询（`rfid`/`rfidread` 命令仍可单独用） |
| `EN_4G_LORA_485` | 0 | **旧通道，保持 0**：LoRa/4G/RS485 已由 `Role_Task` 接管，开了会双份初始化 |
| `EN_CLI` | **1** | 命令台 |
| `EN_PWM_LIGHT` | **1** | PA0 调光 PWM（网关 `led` 也用它） |

> **链路硬件（USART3 挂 LoRa 还是 ZigBee）不由 EN 开关控制**，而在
> `Application/BSP/RadioLink/radiolink.h` 顶部的 `LINK_USE_ZIGBEE`：
> `0` = LoRa（255MESH），`1` = ZigBee（E18）。改完**必须重新编译烧录**，
> 烧进去就固定；运行期不提供切换命令（串口敲 `link` 只能看，不能改）。
> 节点和网关必须用同一个值。

---

## 7. 接线表（照这张表接，别照旧文档）

### 7.1 一定要接的（实验 13 链路）

| 外设 | 板端引脚 | 参数 | 说明 |
|---|---|---|---|
| 调试串口 | PA9/PA10 | 115200 | 接 USB-TTL |
| LoRa 255mesh | USART3 PD8/PD9 | 115200 | 选通 PB1=0，复位 PE9 |
| RS485（温湿度+继电器+电机） | UART5 PC12(TX)/PD2(RX) | 9600 8N1 | SP3485 自动换向，**没有 DE 脚** |
| 光照传感器 | PC0 (ADC_IN10) | 0~10 V 经 20 k/10 k 分压 | 原始 mV × 3 × 20000 → lux |
| 烟雾传感器 | PC1 (ADC_IN11) | 4~20 mA 经 160 Ω | mA = mV/160；ppm = (mA-4)×10000/16 |
| ADC 按键 | PC2 (ADC_IN12) | 四档电压 | UP 0.40~0.70 / DOWN 0.80~1.10 / LEFT 1.15~1.35 / RIGHT 1.36~1.90 V |
| 4G 模组 | UART4 PC10/PC11 | 115200 | 选通 PB2=0，复位 PE11 |
| 调光灯 | PA0 (TIM2_CH1) | 1 kHz PWM，反相 | 亮度 0~100 → CCR=1000-b×10 |

### 7.2 Modbus 从站地址

| 模块 | 从站地址 | 寄存器 | 读法 |
|---|---:|---|---|
| 温湿度 | 0x01 | 0x0000 × 2 | `01 03 00 00 00 02 C4 0B` |
| 光照（RS485 型，可选） | 0x02 | 0x0002 × 2 | 默认关闭（板上用 PC0 模拟量） |
| 继电器 | **0x01** | DI=0x012C、DO=0x014C，各 4 路 | `01 03 01 2C 00 04 84 3C` |
| 步进电机 | 0x01 | —（0xFA 私有协议） | 9600，与继电器同一路 485 |

> 继电器官方节点版用 0x07、网关版改 0x01；本工程统一 0x01。若实机拨码是 0x07，
> 只改 `Application/BSP/Sensor/sensor.h` 的 `RELAY_ADDR` 一处即可。

---

## 8. 三条数据链路（看懂这个就懂整个工程）

### 8.1 NODE1 采集上报

```
1 s 节拍                                   5 s 节拍
Modbus 读温湿度(0x01/0x0000) ─┐
ADC DMA 读 PC0/PC1 ───────────┼─► sensor_data_t ─► Json_BuildSensor ─► LoRa_SendJson
                              │                    {"Temp":"25.2","Hum":"54.1",...}
                              └─ valid_mask 标记哪些值可信（读不到发 "--"）
```
- 温湿度负温度按 `int16` 符号扩展后 ÷10；光照/烟雾按 §7.1 公式整数化，量程限幅。
- 发送队列深 2、100 ms 节流；LoRa 没 READY 就丢这一帧并打日志，不阻塞采集。

### 8.2 NODE2 电机

```
LoRa 收 {"cmd":"motor","value":"-1"}
   → Role_OnLoRaRx → Json_ParseMotorCmd → ServoMotor_HandleValue
   → 0xFA 帧入队 → Rs485Bus 独占 UART5 → 发帧 → 状态机等 0xFB 应答（可选）
   → 状态变化 → {"motor":"-1"} 回报
ADC 按键（PC2）→ AdcKey 四档 → 同一条 HandleValue 路径
```
0xFA 语义（与官方一致）：`"0"` 机械回零、`"-1"` 左移（≈0xFFFE7000）、`"1"` 右移（≈0x0000C800）、`"2"` 急停。

### 8.3 GATEWAY 网关

```
上行：LoRa rx {"Temp":...} → gw_store → Json_BuildProperty
      → [{"id":"Temp","value":"25.2"},{"id":"Hum","value":"54.1"},...]
      → Cell_Publish → EC600M → AT+QMTPUB 两步 → 平台 property/post

下行：平台 function/get → +QMTRECV → Ec600m → Cell 回调 → Role_OnMqttDownlink
      led  (0~100) → PwmLight_Set(PA0)          → 回传 [{"id":"led","value":"50"}]
      com0 ("1"=ON) → Sensor_RelayWrite(0,on)   → 回传 [{"id":"com0","value":"1"}]
      motor → LoRa_SendMotorCommand 转发给电机节点
```
平台参数（`Middle/Cell/cell.h`，与官方例程一致）：

```
broker  113.249.110.7:1883
client  S&ZNWLSXYJPT01&152&12      用户 admin / 密码 admin123
上行    /152/ZNWLSXYJPT01/property/post
下行    /152/ZNWLSXYJPT01/function/get
```

---

## 9. 目录与文件职责（逐文件）

> 行数是 2026-12-12 当前值，只作"文件大概多大"的参考；具体实现以文件头注释为准。
> `Application/` 之外的 `Drivers/` 是 ST HAL 原厂代码，不逐个解释。

### 9.1 `Application/` —— 业务代码（本工程的全部逻辑）

| 文件 | 行数 | 干什么 |
|---|---:|---|
| `App/Role/role.c` | 696 | 三角色调度核心：`Role_Init/Task` 按 `#if APP_ROLE_*` 分三块实现；网关的 MQTT 上行/下行、节点上报、电机节点按键映射都在这里 |
| `App/Role/role.h` | 88 | 角色开关 `APP_ROLE_NODE1/NODE2/GATEWAY`（三选一，`#error` 兜底）、上报周期宏 |
| `App/Cli/cli.c` | 1300 | 串口命令台：行缓冲 + 23 条命令 + 自检入口，走 USART1；无屏时唯一的现场交互手段 |
| `App/Cli/cli.h` | 16 | `Cli_Init/Cli_Task/Cli_Exec` 声明 |
| `BSP/Adc_Sensor/adc_sensor.c` | 250 | ADC 采集：`Adc_HwInit()` 校准+循环 DMA；8 点滑均、mV→lux、mV→ppm；`SelfTest` |
| `BSP/Adc_Sensor/adc_sensor.h` | 93 | 通道索引（0=光照 1=烟雾 2=按键）、量程宏、API |
| `BSP/Adc_Key/adc_key.c` | 137 | PC2 电压按键：20 ms 采样 + 50 ms 复采确认，四档 UP/DOWN/LEFT/RIGHT |
| `BSP/Adc_Key/adc_key.h` | 79 | 四档电压阈值宏、`adc_key_t` 枚举、API |
| `BSP/Board/board.c` | 273 | 板级基础：`Board_Millis()` 毫秒基准、`Delay_Ms/Us`、软件定时器、TPL5010 喂狗（PA8 10 µs 高脉冲）、LED/蜂鸣器映射、按键读取 |
| `BSP/Board/board.h` | 72 | `Board_OUTPUT_ch_t`/`Board_INPUT_ch_t` 枚举与板级 API |
| `BSP/Board/board_module.c` | 106 | 模块选通与复位：PB0/PB1/PB2 三组二选一；PE7~PE12 复位脉冲（先拉高→延时→拉低） |
| `BSP/Board/board_module.h` | 45 | `BoardModule_t` 与 `Board_ModuleSelect/Reset/SafeDefault` |
| `BSP/Buzzer/buzzer.c` | 132 | 蜂鸣器（PC9，高电平响）蜂鸣 n 声 |
| `BSP/CAN/can_tja1050.c` | 147 | 寄存器级 CAN1（PD0/PD1，AFIO remap3，500 kbps），不依赖 HAL_CAN |
| `BSP/Flash_W25Q16/w25q16.c` | 183 | 板载 SPI Flash（PB12-15）读写/擦除/忙等超时 |
| `BSP/I2C2/i2c2_bus.c` | 229 | 软件 I2C2（PB10/PB11 开漏），地址扫描与读写 |
| `BSP/LCD/lcd_ili9341.c` | 206 | ILI9341 240×320 初始化（21 条命令与官方 LCD 例程逐字节一致）+ 画点/填充 |
| `BSP/Motor/servo_motor.c` | 1165 | 0xFA 步进协议：组帧/累加和校验、4 深命令队列、应答状态机、状态与坐标、`HandleValue` 平台语义映射 |
| `BSP/Motor/servo_motor.h` | 158 | 命令码、`MOTOR_POS_LEFT/RIGHT`、速度/加速度/超时宏、API |
| `BSP/Pwm/pwm_light.c` | 45 | TIM2_CH1（PA0）PWM2 输出：亮度 0~100 → `CCR = 1000 - pct*10` |
| `BSP/Pwm/pwm_light.h` | 30 | `PwmLight_Init/Set/Get` |
| `BSP/RC522/rc522.c` | 780 | RC522 软 SPI 驱动：寻卡/防冲突/选卡/认证(0x60)/读块(0x30)/写块(0xA0)；`rfidread` 命令用 |
| `BSP/RC522/rc522.h` | 201 | 命令码、超时、API |
| `BSP/RTC/rx8010.c` | 114 | RX8010SJ RTC（软件 I2C2，7 位地址 0x32）：BCD 读写、星期逐位解码 |
| `BSP/Sensor/sensor.c` | 799 | 传感器与继电器：向 Modbus 注册设备表（温湿度 0x01/0x0000、继电器 DI 0x012C/DO 0x014C），解析成 `sensor_data_t`，继电器单路/掩码写 |
| `BSP/Sensor/sensor.h` | 148 | 从站地址、寄存器、周期、`valid_mask` 位、`sensor_data_t`、API |
| `BSP/UART/uart_app.c` | 551 | 5 路串口驱动：USART1/2/3/UART4 用 DMA+IDLE 收进 1 KB 环形缓冲，UART5 逐字节中断；帧就绪/读/清/溢出统计/写/printf 重定向 |
| `BSP/UART/uart_app.h` | 53 | `UART_Debug/4G/RS485/LORA/WIFI` 通道枚举与 API |
| `Middle/LoRa/lora.c` | 910 | LoRa255：8 条二进制配置帧状态机（200 ms/帧）→ ATCI 读模块信息 → READY；透传 JSON，200 ms 静默判帧；发送队列 + 100 ms 节流 |
| `Middle/LoRa/lora.h` | 129 | 网络 ID、功率字节 `LORA_PWR_BYTE`（节点 0x18/网关 0x1B）、周期宏、状态枚举、API |
| `Middle/Modbus/rs485_bus.c` | 268 | UART5 总线仲裁：owner 独占、回显可选丢弃、T3.5(20 ms) 判帧、300 ms 超时、空闲期野帧清理 |
| `Middle/Modbus/rs485_bus.h` | 130 | `rs485_owner_t`、`RS485_DISCARD_ECHO`（默认 0）、长度/超时宏、API |
| `Middle/Modbus/modbus_rtu.c` | 651 | Modbus RTU 主站：设备表轮询（各自周期）、0x03 读 / 0x10 写（插队优先）、CRC16、应答校验、自检 14 项 |
| `Middle/Modbus/modbus_rtu.h` | 170 | 返回码、`mb_read_dev_t`、API |
| `Middle/Cell/cell.c` | 104 | 蜂窝层封装（仅 EC600M 后端）：统一 `Cell_Init/Task/Publish/SetDownlink/Ready` |
| `Middle/Cell/cell.h` | 107 | MQTT 平台参数（host/port/ClientID/账号/上下行主题）、状态枚举、API |
| `Middle/Cell/ec600m.c` | 1525 | EC600M AT 状态机：PE11 复位→5 s 冷启动→AT/CGATT→QMTCFG×2→QMTOPEN→QMTCONN→QMTSUB(QoS0)→QMTPUB 两步发布；+QMTRECV 解析与反转义 |
| `Middle/Cell/ec600m.h` | 58 | cell.c 内部使用的后端函数声明 |
| `Middle/Json/json_util.c` | 1481 | cJSON 封装：节点 JSON 组装/解析、电机状态、`[{id,value}]` 属性数组、下行数组/扁平对象解析、82 项自检 |
| `Middle/Json/json_util.h` | 104 | JSON 缓冲尺寸宏与全部 API |
| `Middle/Key/Key.c` | 144 | 机械按键（PC3/PC13，内部下拉高有效）扫描状态机，20 ms 消抖；实验 13 未接业务 |

### 9.2 `Core/` —— CubeMX 生成层

| 文件 | 行数 | 干什么 |
|---|---:|---|
| `Core/Src/main.c` | — | 上电主流程：`SystemClock_Config` → HAL/外设初始化（GPIO/DMA/5×UART/TIM2/ADC）→ `Adc_HwInit()` → `Uart_Init()` → 各 `EN_xxx` 模块 → `Role_Init()` → 主循环（心跳/喂狗/`Role_Task`/`Cli_Task`） |
| `Core/Src/adc.c` | — | ADC1：3 通道（IN10/11/12）扫描、239.5 周期、连续转换、DMA1_Channel1 循环搬进 `g_adc_dma_buf[3]` |
| `Core/Src/dma.c` | — | DMA1/DMA2 时钟 + USART1/2/3、UART4 的 DMA 中断使能（ADC 的 DMA 不开中断） |
| `Core/Src/gpio.c` | — | 全部 64 个脚的初值与模式（含后加的 23 脚：ETH/I2C2/FLASH/LCD/CAN 与模块复位脚初值 RESET） |
| `Core/Src/tim.c` | — | TIM2：1 ms 时基（PSC 71/ARR 999，中断）+ CH1 PWM2（Pulse 1000 = 0 %） |
| `Core/Src/usart.c` | — | 5 路 UART 初始化：USART1/2/3/UART4 115200 + DMA 循环收；UART5 9600 仅中断 |
| `Core/Src/stm32f1xx_it.c` | — | 中断入口：SysTick、TIM2、USART1/2/3、UART4/5、DMA1_Ch3/5/6、DMA2_Ch3 |
| `Core/Src/stm32f1xx_hal_msp.c` | — | HAL 底层（时钟/引脚/NVIC） |
| `Core/Src/syscalls.c` | — | newlib 桩：`_write` 重定向到 USART1（printf 出口） |
| `Core/Inc/main.h` | — | 全部 User Label 引脚宏（CubeMX 生成）+ `RST_4G_Pin` 补丁 |
| `Core/Inc/adc.h` | — | `hadc1`/`hdma_adc1` 句柄、`ADC_DMA_CH_NUM`、`g_adc_dma_buf` |
| `Core/Inc/usart.h` | — | 5 个 UART 句柄 |
| `Core/Inc/tim.h` | — | `htim2` 句柄 |
| `Core/Inc/gpio.h` | — | GPIO 初始化声明 |
| `Core/Inc/dma.h` | — | DMA 初始化声明 |
| `Core/Inc/stm32f1xx_it.h` | — | 中断服务函数声明 |
| `Core/Inc/stm32f1xx_hal_conf.h` | — | HAL 模块裁剪开关 |

### 9.3 工程文件与第三方

| 文件 | 行数 | 干什么 |
|---|---:|---|
| `tools/build_headless.py` | — | 命令行构建（等价 EIDE 的 gcc flags）：`--clean` / `--syntax-only` / `--define NAME=VAL`，产出 `build/Debug/VET6_Project.{elf,hex}` |
| `CMakeLists.txt` | — | 顶层 CMake：挂 `Application/` 全部源文件与 `ThirdParty/cJSON`（CubeMX 不会覆盖本文件） |
| `cmake/stm32cubemx/CMakeLists.txt` | — | CubeMX 生成的源清单（HAL 11+5 个、`Core/Src/*`）；GUI 重新 Generate 会重写它 |
| `.eide/eide.yml` | — | EIDE 工程（v4.1）：四个源码目录 + 启动文件 + 宏 `STM32F103xE`/`USE_HAL_DRIVER` |
| `VET6_Project.ioc` | — | CubeMX 配置，**外设与引脚的唯一真相源**（64 脚、ADC DMA、TIM2 PWM2、5 路串口、HSE 8 MHz） |
| `STM32F103XX_FLASH.ld` | — | 链接脚本：FLASH 512 K @0x08000000、RAM 64 K @0x20000000 |
| `startup_stm32f103xe.s` | — | 启动文件（向量表 + Reset_Handler） |
| `ThirdParty/cJSON/cJSON.c` | — | 官方同款 cJSON（1.x，定义在 MIT） |

### 9.4 调用关系（谁调谁）

```
main.c
 ├─ Adc_HwInit()                 (adc_sensor.c) 校准 + 循环 DMA
 ├─ Uart_Init()                  (uart_app.c)  5 路串口
 ├─ PwmLight_Init()              (pwm_light.c) PA0 = 0 %
 ├─ PwmLight_Init()/FP/RFID/...  #if EN_xxx 的旧模块
 ├─ Role_Init()                  (role.c)
 │   ├─ NODE1: Adc_Sensor_Init → Rs485Bus_Init → Modbus_Init → Sensor_Init → LoRa_Init(+RxHandler)
 │   ├─ NODE2: AdcKey_Init → Rs485Bus_Init → ServoMotor_Init(+上电 4 条命令) → LoRa_Init
 │   └─ GATEWAY: LoRa_Init → Rs485Bus_Init → Modbus_Init → Sensor_Init → Cell_Init(+下行回调)
 └─ Cli_Init()                    (cli.c)
主循环 while(1):
   Led_Heartbeat_Task()  → 500 ms 翻 LED1
   Board_Watchdog_Feed() → TPL5010 喂狗（每圈必须走到）
   Role_Task()           → 角色各自的非阻塞任务
   Cli_Task()            → 收命令行
```

---

## 10. 关键实现约定（改代码前务必知道）

1. **没有长阻塞**：所有 `delay`/`while` 都改成「时间戳 + 状态机」。单次循环里最长的阻塞是 `Uart_Write` 发一包
   （LoRa 一帧 ≈1 ms、4G 一片 16 B ≈1.4 ms），远小于 TPL5010 的 ~1 s。
2. **时间基准**：`Board_Millis()`（SysTick 1 ms）；周期任务一律 `Timer_Expired(&t, period)`，不要 `HAL_Delay`。
3. **看门狗**：TPL5010（PA8 喂狗，10 µs 高脉冲）由 `Board_Watchdog_Feed()` 负责，主循环每圈末尾调用；
   任何新加的长循环都必须自己插入 `Board_Watchdog_Feed()`，否则板子会周期性重启（现象：串口每隔 1 s 重打 `Hello, VET6!`）。
4. **UART5 是共享总线**：温湿度/继电器/电机都挂在它上面，用 `Rs485Bus` 做 owner 独占仲裁；
   谁要用 485，先 `Rs485Bus_Acquire()`，完事 `Rs485Bus_Release()`。**不要直接 `Uart_Write(UART_RS485)`**。
5. **判帧靠静默**：RS485 用 T3.5=20 ms；LoRa 用 200 ms（官方口径）。改小会把相邻帧粘在一起。
6. **ADC 只有一份 DMA 缓冲**：`g_adc_dma_buf[3]`（Rank 顺序 = PC0/PC1/PC2），业务层只读；
   需要 ADC 时调 `Adc_HwInit()`（幂等），**不要**再 `HAL_ADC_Init/Start` 改配置。
7. **JSON 只有一个出口**：节点上报/电机状态/网关属性数组都由 `json_util` 生成，长度宏 `JSON_BUF_*`；
   平台下发两种形状（官方 `[{id,value}]` 数组 + 扁平对象）都认。
8. **网关的上报是"收到即发"**——收到一帧节点数据立刻发一条；5 s 定时器只是 4G 没就绪时的兜底。

---

## 11. 与官方实验 13 的对照（二次核对结论）

### 11.1 一句话

**协议与报文已对齐，架构按 HAL/非阻塞重写；第二轮核对发现的 14 处偏差已全部修入代码。**
明细（每条差异的官方行号、我方行号、判定）见 [`docs/对照与遗留.md`](docs/对照与遗留.md)。

### 11.2 完全一致（逐字节/逐参数）

- Modbus 全部请求帧与 CRC（温湿度、光照、CO2、O2、气压、PM、继电器 DI/DO、0x10 开关）。
- 0xFA 帧格式、地址、累加和、坐标/速度/加速度的大端布局与各命令长度。
- LoRa255 8 条配置帧的字节内容与顺序（含按角色的功率字节）、透传语义。
- EC600M 的 AT 入网序列、QMT 六条指令参数、QMTPUB 两步发布、主题与客户端参数。
- 节点/电机 JSON 的键名、键序、小数位；网关属性数组 `[{id,value}]` 形状。
- 电机 `0/-1/1/2` 四个平台命令的语义映射。

### 11.3 本轮二次核对后修的 14 处

| # | 问题 | 影响 | 修复 |
|---|---|---|---|
| 1 | LoRa 功率帧第 7 字节节点版应为 0x18 | 采集节点被配成 Mesh 网关模式 | `LORA_PWR_BYTE` 按角色选 0x18/0x1B |
| 2 | LoRa 网络 ID 网关侧写 0x000001 | 自身网关与节点不同网 | 统一 0x000000（以官方字节为准） |
| 3 | LoRa 判帧静默 30 ms 太短 | 两节点同拍时粘包丢帧 | 改 200 ms（官方口径） |
| 4 | ATCI 只判首字节 0x41 | ATWR 回显被误当 ATCI，模块没答也进 READY | 判 5 字节前缀 `41 54 43 49 2D` |
| 5 | RS485 默认丢弃回显 | 板子无回显时把真应答的 `01 03` 吞掉，读全失败 | `RS485_DISCARD_ECHO` 默认改 0 |
| 6 | 空闲期残留帧不清理 | 电机完成帧落下后总线永久锁死 | 空闲静默 >20 ms 丢残留 |
| 7 | 网关不跑 Modbus | 平台 com0 写入永不生效 | 网关 `Role_Init/Task` 补总线/Modbus/Sensor |
| 8 | NODE2 不启动 ADC | ADC 按键恒 0，电机按键全失效 | 抽 `Adc_HwInit()` 在 main 无条件调用 |
| 9 | `Adc_Knob` 运行期改 `hadc1` | 开 `EN_KEY_ADC` 会打乱 3 通道 DMA | 模块已删除（2026-12-13） |
| 10 | 网关上行是"字符串数组" | 平台按 id 取属性解析不到任何数据 | 新增 `Json_BuildProperty` → `[{id,value}]` |
| 11 | 网关下行只认扁平对象 | 官方 `[{id,value}]` 下行整条被丢弃 | `Json_ParseDownlink` 增加数组分支 |
| 12 | `led` 被当开关量点板载 LED | 平台调光无效；且亮度 50 被判非法 | `led` 0~100 → `PwmLight_Set(PA0)` |
| 13 | `com0` 极性反（0=吸合） | 平台开实际关 | 改官方语义 `"1"`=吸合，并回传状态 |
| 14 | 电机 `"0"` 多发 `0x82 00`；强依赖应答 | 回零后电机可能彻底不动；无应答时命令被丢/重发重复动作 | 删 `0x82 00`；超时按"已下发"收尾，不重发不置 FAULT |

附带对齐的细节：电机 F5 速度/加速度改官方 `600/2`（原 500/10）、命令间隔 50→100 ms、
NODE2 上电状态初值改 HOME（原 FAULT 会先报一次"急停"）、EC600M `QMTSUB` QoS 改 0、
4G 上电补 PE11 硬复位 + 5 s 冷启动、`.ioc` 的 `Mcu.UserName` 修正为 VETx。

### 11.4 仍然是差异 / 未做（不算 bug，但上板前要知道）

| 项 | 说明 |
|---|---|
| LCD 界面 | 官方三个工程都有屏显；本工程 `EN_LCD=0`（方案 §7.14 后置），现场靠 CLI 代替 |
| 网关本地按键 | 官方网关 ADC 键调亮度 ±5 %、KEY1 选设备、KEY2 开关并读回；本工程未接业务（`Role_OnAdcKey` 空） |
| WiFi/BLE/ZigBee | 官方实验 13 也没用，只有通道与选通脚 |
| com1~com3 | 官方网关只处理 led/com0/motor，本工程一致 |
| Modbus 轮询周期 | 我方 1 s（官方 5 s）、帧间隔 20 ms（官方 80 ms）——非阻塞化后可以更快，读数等价 |
| 电机状态时机 | 我方等 0xFB 应答后更新（官方按键即置状态）；无应答现已按"已下发"收尾 |
| ML307 后端 | 已删除（2026-12-13）；4G 只保留 EC600M |

---

## 12. 上板必查清单（无硬件只能验到"代码对"，这 9 条要实机确认）

1. **继电器地址**：实机拨码是不是 0x01？不是就改 `sensor.h:RELAY_ADDR`（官方节点版历史值是 0x07）。
2. **LoRa 功率帧**：`lora` 命令看 ATCI 回读，确认功率/角色字节与预期一致（节点 0x18、网关 0x1B）。
3. **LoRa 网络 ID**：两板 `lora` 的 INFO 应显示同一网络 ID（0x000000）。
4. **电机回零**：NODE2 上电应回零并报 `{"motor":"0"}`；若报 2 或不动，先确认 0x82 模式 05 是否被固件接受。
5. **电机速度**：F5 用 600/2（官方值）；行程/冲击不对再调 `servo_motor.h`。
6. **4G**：`cell` 看状态机走到 READY、`mqtt status` 看连接；不通先查 APN/流量卡。
7. **MQTT 字段**：平台侧应看到 `Temp/Hum/ILL/SMOKE` 四个属性；看不到就是 §11.3 第 10 条没生效（核对 `tx` 打印）。
8. **485 回声**：若温湿度总是超时，用 `relay` 观察是否收到自己发的字节；有回显就把 `RS485_DISCARD_ECHO` 改 1。
9. **ADC 分压/取样电阻**：PC0 的 20 k/10 k、PC1 的 160 Ω 若与实物不同，改 `adc_sensor.c` 常量。

---

## 13. 常见问题（FAQ）

**Q1：串口每 1 s 重打 `Hello, VET6!`，像在重启？**
看门狗（TPL5010）没喂到。原因通常是某个 `while`/`Delay_Ms` 太长，或 `Role_Task` 里死等。
检查 `main.c` 主循环末尾的 `Board_Watchdog_Feed()` 是否每圈都执行。

**Q2：改了角色，编出来体积还是一样？**
`build_headless.py` 只认 `--define`，`-D` 会被忽略（见 §2.2 的 ⚠）。

**Q3：`[FP] no record, use default` 正常吗？**
正常，首次上电 Flash 参数区是空的。执行一次 `fp set 1` 后再复位就变 `loaded from flash`。

**Q4：`[I2C2] 112 device(s)` 是坏了？**
不是。I2C 总线悬空时扫描会扫到一堆假地址，属正常现象（`EN_I2C_RTC=0` 时也不会出现）。

**Q5：用 CubeMX 改了外设并点了 GENERATE CODE，要注意什么？**
- 本机 **CubeMX 命令行脚本模式不生效**（`-q`/`-s` 都返回 0 但不生成），只能用 GUI。
- 生成后立刻 `git diff Core/` 检查：GPIO 初值、`tim.c` 的 `TIM_OCMODE_PWM2/Pulse=1000`、`adc.c` 的 3 通道 + DMA 是否被改回去。
- 生成会重写 `cmake/stm32cubemx/CMakeLists.txt`，但**不会动顶层 `CMakeLists.txt`**（Application 的挂载靠顶层）。
- 保险做法：生成后跑 `python tools/build_headless.py --syntax-only`，再 `git diff` 逐条看。

**Q6：`selftest` FAIL 了怎么办？**
括号里是失败项编号，对照 §5.1 的编号含义；纯算法自检失败一般只有两种原因：宏配错（`sensor.h`/`adc_sensor.h`/`servo_motor.h`）或改代码破坏了换算。

**Q7：能只跑一个角色、把其它两个编掉吗？**
可以，`role.h` 的三选一 `#if` 就是干这个的；但 `Role_Task` 之外的通用模块（CLI、Board、UART）仍全部编译，方便现场切换。

**Q8：没有硬件能不能验收？**
能验到「代码层」：`--syntax-only` 57/57、三角色 `link rc=0` 0 warning、`selftest` 纯算法全 PASS、
`.ioc` 与生成代码一致。**电气层必须上板**，按 §12 九条走一遍。

---

## 14. 附：协议速查

### 14.1 Modbus 帧（CRC 低字节先发）

| 用途 | 帧 |
|---|---|
| 温湿度读 | `01 03 00 00 00 02 C4 0B` |
| 继电器 DI 读 | `01 03 01 2C 00 04 84 3C` |
| 继电器 DO 读 | `01 03 01 4C 00 04 84 22` |
| COM0 吸合 | `01 10 01 4C 00 01 02 00 01 79 5C` |
| COM0 断开 | `01 10 01 4C 00 01 02 00 00 B8 9C` |

### 14.2 0xFA 电机帧（`SUM` = 前面所有字节累加低 8 位）

| 动作 | 帧 |
|---|---|
| 设 UART 模式 0x05 | `FA 01 82 05 82` |
| 回零方向/速度 | `FA 01 90 00 00 00 64 00 EF` |
| 回零参数 | `FA 01 94 00 00 C6 40 01 02 58 F0` |
| 机械回零 | `FA 01 91 8C` |
| 急停 | `FA 01 F7 F2` |
| 绝对·左 | `FA 01 F5 02 58 02 FF FE 70 00 B9` |
| 绝对·右 | `FA 01 F5 02 58 02 00 00 C8 00 14` |
| 应答 | `FB <addr> <cmd> <status> <sum>`（status 0/1/2） |

### 14.3 LoRa255 配置（8 帧，每帧 200 ms 间隔）

```
41 54 57 52 05 12 00 00 00 0D   网络 ID（0x000000）
41 54 57 52 03 2E 00 0D         频段 433 MHz
41 54 57 52 03 04 07 0D         信道 1
41 54 57 52 03 3E 00 0D         速率 62.5 kbps
41 54 57 52 03 00 18 0D         功率/角色（节点 0x18 / 网关 0x1B）
41 54 57 52 03 00 18 0D         功能状态（同上）
41 54 57 52 03 1D FF 0D         回环关闭
41 54 43 49 0D                  ATCI 读信息
```

### 14.4 业务 JSON

```
节点上报   {"Temp":"25.2","Hum":"54.1","ILL":"12345","SMOKE":"678"}
电机回报   {"motor":"0"}   （0=回零 / -1=左 / 1=右 / 2=急停）
网关上行   [{"id":"Temp","value":"25.2"},{"id":"Hum","value":"54.1"},...]
平台下行   [{"id":"led","value":"50"}]  [{"id":"com0","value":"1"}]  [{"id":"motor","value":"-1"}]
电机命令   {"cmd":"motor","value":"-1"}   （网关经 LoRa 转发给电机节点）
```

---

## 15. 其它

- 差异明细与上板遗留：[`docs/对照与遗留.md`](docs/对照与遗留.md)
- 引脚定义以 [`VET6_Project.ioc`](VET6_Project.ioc) 为准（CubeMX 配置即外设真相源），`Core/Inc/main.h` 里的 User Label 宏由它生成
- 官方参考例程（不在本仓库）：`STM32 智能物联实训硬件平台-实验例程/13_实验13-农业物联网采集与控制综合实验/{…-节点,…-网关}`

## 16. 许可与免责

- 本仓库为**学习/竞赛用途**的工程代码，按现状提供，不含任何担保；上板前请先读 §12 九条确认项。
- `Application/Middle/Cell/cell.h` 中的 MQTT `host / ClientID / 账号 / 密码 / 主题` 取自**官方实验指导书示例**，
  并非本项目私有凭证；换成自己的平台时请整体替换这些宏。
- `Drivers/`、`startup_stm32f103xe.s`、`STM32F103XX_FLASH.ld` 来自 ST 官方 HAL/CMSIS 与 CubeMX 生成，遵循其原始许可；
  `ThirdParty/cJSON/` 为 cJSON（MIT，`Copyright (c) 2009-2017 Dave Gamble and cJSON contributors`）。
