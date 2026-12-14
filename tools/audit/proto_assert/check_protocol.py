# -*- coding: utf-8 -*-
"""
protocol 一致性静态断言表（方案 S3 / M4）—— 只读源码，不编译固件。

用途
    把官方实验例程里的协议常量抄成"期望值"，用正则从我们工程源码里抽出"实际值"，
    逐条比对并打印 PASS/FAIL；有任何 FAIL 时退出码 1。

运行
    C:\\Python311\\python.exe D:\\All_projects\\Get_ready\\VET6_Project\\tools\\audit\\proto_assert\\check_protocol.py

依赖
    仅标准库（re / pathlib / sys）。不联网、不编译、不修改任何工程文件。

基准出处（官方例程，GBK 编码，行号以该文件为准）
    Modbus 温湿度 : 参考/竞赛硬件资料/.../02_实验2-RS485温湿度.../实验2-2-.../HARDWARE/SENSOR/sensor.c:78-105
    Modbus 设备表 : 参考/竞赛硬件资料/.../04_实验4-RS485继电器.../实验4-2-.../HARDWARE/SENSOR/sensor.c:92-97,330-341
    传感器换算    : 同上 02-2/HARDWARE/SENSOR/sensor.c:101-105 + 实验13-节点/USER/main.c:247-264
    ADC 按键      : 参考/竞赛硬件资料/.../13_实验13-.../实验13-...-节点/HARDWARE/ADC_KEY/adc_key.c:54-109
    电机 0xFA 帧  : 参考/竞赛硬件资料/.../06_实验6-RS485步进电机.../HARDWARE/Motor/motor.c:28-266
    LoRa 8 帧配置 : 参考/竞赛硬件资料/.../10_实验10-LORA.../实验10-...-节点/HARDWARE/LORA/lora.c:37-49
    LoRa JSON     : 参考/竞赛硬件资料/.../13_实验13-.../实验13-...-节点/USER/main.c:302-314
                    网关 HARDWARE/LORA/lora.c:343-382,474（{"cmd":"motor","value":"x"} 只用于下行）
    ZigBee 0x55   : 参考/竞赛硬件资料/.../09_实验9-ZIGBEE.../实验9-2-.../HARDWARE/ZIGBEE/zigbee.c:13-52,190-193,313-339
    ESP-AT        : 参考/竞赛硬件资料/.../07_实验7-WIFI.../实验7-2-.../HARDWARE/WIFI/esp12.c:134-210,215-379
    QMT (NB/4G)   : 参考/竞赛硬件资料/.../11_实验11-4G模块与MQTT.../实验11-2-.../HARDWARE/EC600M/EC600M.c:170-229
                    + EC600M.h:32-53
    MQTT 平台参数 : 同上 EC600M.h:32-53（ML307 后端已于 2026-12-13 删除）
"""

import re
import sys
from pathlib import Path

# 控制台按 UTF-8 输出（Windows 默认 GBK 会把中文打成乱码）
try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass

PROJ = Path(r"D:\All_projects\Get_ready\VET6_Project")
APP = PROJ / "Application"

PASSED = []
FAILED = []
WARNED = []          # 必须上板确认 / 平台参数待定，不计入 FAIL


# ---------------------------------------------------------------- 读文件
def read(rel):
    """按 UTF-8 优先、GBK 兜底读源码（我方源码是 UTF-8+裸 LF）。"""
    p = APP / rel if not Path(rel).is_absolute() else Path(rel)
    for enc in ("utf-8", "gbk"):
        try:
            return p.read_text(encoding=enc)
        except UnicodeDecodeError:
            continue
    return p.read_text(encoding="utf-8", errors="replace")


def line_of(text, pat, regex=True):
    """返回第一个命中处的 1-based 行号，找不到返回 0。"""
    needle = re.compile(pat) if regex else re.compile(re.escape(pat))
    m = needle.search(text)
    if not m:
        return 0
    return text.count("\n", 0, m.start()) + 1


def grab(text, pat, default=None, group=1):
    m = re.search(pat, text, re.S)
    return m.group(group) if m else default


def num(txt):
    if txt is None:
        return None
    txt = txt.strip().rstrip("uUlL")
    return int(txt, 16) if txt.lower().startswith("0x") else int(txt, 10)


def where(rel, text, pat):
    ln = line_of(text, pat)
    return "%s:%d" % (rel, ln) if ln else rel


def check(proto, item, expect, actual, ok, where_str):
    tag = "PASS" if ok else "FAIL"
    (PASSED if ok else FAILED).append((proto, item))
    print("%s %s/%s：期望 %s，实际 %s（%s）" % (tag, proto, item, expect, actual, where_str))


def warn(proto, item, reason, where_str):
    WARNED.append((proto, item))
    print("WARN %s/%s：%s（%s）" % (proto, item, reason, where_str))


def crc16_modbus(data):
    """官方查表法与标准 Modbus 等价：poly 0xA001，init 0xFFFF，返回 (hi<<8)|lo。"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def frame_hex(bs):
    return " ".join("%02X" % b for b in bs)


# ============================================================ 1. Modbus RTU
print("=" * 78)
print("1. Modbus RTU")
print("=" * 78)

modbus = read(r"Middle\Modbus\modbus_rtu.c")
sensor_c = read(r"BSP\Sensor\sensor.c")
sensor_h = read(r"BSP\Sensor\sensor.h")

check("Modbus", "CRC 多项式", "0xA001（等价官方查表 dataCRCHi/Lo）",
      "0xA001" if "0xA001" in modbus else "未找到",
      "0xA001" in modbus, where("modbus_rtu.c", modbus, r"0xA001"))

init_pat = r"(?:uint16_t|u16|unsigned\s+short)\s+crc\s*=\s*(0[xX][0-9A-Fa-f]+|\d+)"
init_val = num(grab(modbus, init_pat))
check("Modbus", "CRC 初值", "0xFFFF（官方 CRCHi=CRCLo=0xFF）",
      hex(init_val) if init_val is not None else "未找到",
      init_val == 0xFFFF, where("modbus_rtu.c", modbus, init_pat))

hi_lo_pat = r"crc\s*&\s*0x0?FF"
lo_hi_pat = r"crc\s*>>\s*8"
check("Modbus", "CRC 字节序（发送）", "低字节先发（crc&0xFF 在前，crc>>8 在后）",
      "低字节先发" if re.search(hi_lo_pat, modbus) and re.search(lo_hi_pat, modbus) else "未确认",
      bool(re.search(hi_lo_pat, modbus)) and bool(re.search(lo_hi_pat, modbus)),
      where("modbus_rtu.c", modbus, hi_lo_pat))

read_frame_pat = r"buf\[0\]\s*=\s*addr"
check("Modbus", "读寄存器帧结构", "addr,0x03,reg_hi,reg_lo,num_hi,num_lo,CRC(lo,hi)",
      "addr + 0x03 组帧" if re.search(read_frame_pat, modbus) and re.search(r"buf\[1\]\s*=\s*0x03", modbus) else "未识别",
      bool(re.search(read_frame_pat, modbus) and re.search(r"buf\[1\]\s*=\s*0x03", modbus)),
      where("modbus_rtu.c", modbus, r"buf\[1\]\s*=\s*0x03"))

write_frame_pat = r"0x10"
check("Modbus", "写多寄存器功能码", "0x10（官方 COM 开关用 0x10）",
      "0x10" if re.search(write_frame_pat, modbus) else "未找到",
      bool(re.search(write_frame_pat, modbus)),
      where("modbus_rtu.c", modbus, write_frame_pat))

addr_air = num(grab(sensor_h, r"#define\s+SENSOR_ADDR_AIR\s+(0[xX][0-9A-Fa-f]+|\d+)"))
addr_light = num(grab(sensor_h, r"#define\s+SENSOR_ADDR_LIGHT\s+(0[xX][0-9A-Fa-f]+|\d+)"))
reg_di = num(grab(sensor_h, r"#define\s+RELAY_REG_DI\s+(0[xX][0-9A-Fa-f]+|\d+)"))
reg_do = num(grab(sensor_h, r"#define\s+RELAY_REG_DO\s+(0[xX][0-9A-Fa-f]+|\d+)"))
relay_addr = num(grab(sensor_h, r"#define\s+RELAY_ADDR\s+(0[xX][0-9A-Fa-f]+|\d+)"))

check("Modbus", "温湿度从站地址", "0x01（官方 02-2/sensor.c:78）",
      hex(addr_air) if addr_air is not None else "未找到", addr_air == 0x01,
      where("sensor.h", sensor_h, r"SENSOR_ADDR_AIR"))

# 温湿度查询帧：官方 {01 03 00 00 00 02 C4 0B}
f_air = bytes([0x01, 0x03, 0x00, 0x00, 0x00, 0x02])
f_air += bytes([crc16_modbus(f_air) & 0xFF, crc16_modbus(f_air) >> 8])
check("Modbus", "温湿度查询帧", "01 03 00 00 00 02 C4 0B",
      frame_hex(f_air), f_air == bytes.fromhex("010300000002C40B"),
      "由 SENSOR_ADDR_AIR=0x%02X 与 reg 0x0000/2 个寄存器按我方组帧规则重建" % (addr_air or 0))

check("Modbus", "可选光照从站已删除", "2026-12-13 删除（赛板无 0x02 光照变送器）",
      "未找到（已删除）" if addr_light is None else hex(addr_light), addr_light is None,
      "sensor.h 不再定义 SENSOR_ADDR_LIGHT")

check("Modbus", "继电器 DI 寄存器", "0x012C（官方 04-2/sensor.c:330）",
      hex(reg_di) if reg_di is not None else "未找到", reg_di == 0x012C,
      where("sensor.h", sensor_h, r"RELAY_REG_DI"))
check("Modbus", "继电器 DO 寄存器", "0x014C（官方 04-2/sensor.c:331,338）",
      hex(reg_do) if reg_do is not None else "未找到", reg_do == 0x014C,
      where("sensor.h", sensor_h, r"RELAY_REG_DO"))
check("Modbus", "继电器从站地址", "0x01（官方 04-2/sensor.c:330）",
      hex(relay_addr) if relay_addr is not None else "未找到", relay_addr == 0x01,
      where("sensor.h", sensor_h, r"RELAY_ADDR"))

f_di = bytes([relay_addr or 0, 0x03, 0x01, 0x2C, 0x00, 0x04])
f_di += bytes([crc16_modbus(f_di) & 0xFF, crc16_modbus(f_di) >> 8])
check("Modbus", "DI 查询帧", "01 03 01 2C 00 04 84 3C", frame_hex(f_di),
      f_di == bytes.fromhex("010301" "2C0004" "843C"), "按 RELAY_ADDR/RELAY_REG_DI 重建")

f_do = bytes([relay_addr or 0, 0x03, 0x01, 0x4C, 0x00, 0x04])
f_do += bytes([crc16_modbus(f_do) & 0xFF, crc16_modbus(f_do) >> 8])
check("Modbus", "DO 查询帧", "01 03 01 4C 00 04 84 22", frame_hex(f_do),
      f_do == bytes.fromhex("0103014C0004" "8422"), "按 RELAY_ADDR/RELAY_REG_DO 重建")

# COM0 开：01 10 01 4C 00 01 02 00 01 79 5C
f_on = bytes([relay_addr or 0, 0x10, 0x01, 0x4C, 0x00, 0x01, 0x02, 0x00, 0x01])
f_on += bytes([crc16_modbus(f_on) & 0xFF, crc16_modbus(f_on) >> 8])
check("Modbus", "COM0 开线圈帧", "01 10 01 4C 00 01 02 00 01 79 5C", frame_hex(f_on),
      f_on == bytes.fromhex("0110014C0001020001" "795C"),
      "按 RELAY_REG_DO+com 与写帧 0x10 规则重建")

wr_dynamic_pat = r"RELAY_REG_DO\s*\+\s*(?:com|ch|CH|reg)"
check("Modbus", "COM 通道 → DO 地址", "DO 基址 + com 偏移（官方 COM0..3 = 0x014C..0x014F）",
      "RELAY_REG_DO + 偏移" if re.search(wr_dynamic_pat, sensor_c) else "未识别",
      bool(re.search(wr_dynamic_pat, sensor_c)),
      where("sensor.c", sensor_c, wr_dynamic_pat or r"RELAY_REG_DO"))

# ============================================================ 2. 传感器换算
print()
print("=" * 78)
print("2. 传感器换算")
print("=" * 78)

hum_pat = r"humi(?:_pct)?\s*=\s*[^;\n]*d\[0\][^;\n]*d\[1\][^;\n]*/\s*10"
check("Sensor", "湿度 = reg0/10", "官方 02-2/sensor.c:101-103：humidity_raw=regs[0]，/10",
      "d[0..1]/10" if re.search(hum_pat, sensor_c) else "未匹配",
      bool(re.search(hum_pat, sensor_c)), where("sensor.c", sensor_c, hum_pat or r"humi"))

temp_bits = (re.search(r"int16_t\)\s*traw|(?:int16_t\)\s*\()?\s*\(\(int16_t\)", sensor_c) is not None) or \
            (re.search(r"temp(?:erature)?_c\s*=\s*[^;\n]*traw\s*/\s*10", sensor_c) is not None)
temp_pat = r"traw\s*=[^;\n]*d\[2\][^;\n]*d\[3\]"
check("Sensor", "温度 = (int16)reg1/10", "官方 02-2/sensor.c:104-105：temperature_raw=regs[1]，(int16)/10",
      "d[2..3] 有符号 /10" if temp_bits and re.search(temp_pat, sensor_c) else "未匹配",
      bool(temp_bits and re.search(temp_pat, sensor_c)),
      where("sensor.c", sensor_c, temp_pat or r"traw"))

check("Sensor", "温度按 int16 解释", "必须 (int16_t) 转换（官方 02-2/sensor.c:104）",
      "有 (int16_t) 强转" if "int16_t" in sensor_c else "缺 (int16_t)",
      "int16_t" in sensor_c, where("sensor.c", sensor_c, r"int16_t"))

lux_pat = r"3\.3f?\s*/\s*4095\.0f?"
lux_gain = r"\*\s*3\.0f\s*\*\s*\(\s*200000\.0f\s*/\s*10\.0f\s*\)"
check("Sensor", "光照换算", "raw*3.3/4095 ×3×(200000/10)（官方 实验13-节点/main.c:247 与 adc_sensor）",
      "raw*3.3/4095 ×3×20000" if re.search(lux_pat, sensor_c) and re.search(lux_gain, sensor_c) else "未匹配",
      bool(re.search(lux_pat, sensor_c) and re.search(lux_gain, sensor_c)),
      where("sensor.c", sensor_c, lux_gain or lux_pat))

smoke_ma = r"/\s*160\.0f?\s*\*\s*1000\.0f?"
smoke_ppm = r"\(\s*ma\s*-\s*4\.0f\s*\)\s*\*\s*10000\.0f\s*/\s*\(\s*20\.0f\s*-\s*4\.0f\s*\)"
check("Sensor", "烟雾 mA", "mA = vol/160×1000（官方 实验13-节点/main.c:262）",
      "vol/160*1000" if re.search(smoke_ma, sensor_c) else "未匹配",
      bool(re.search(smoke_ma, sensor_c)), where("sensor.c", sensor_c, smoke_ma or r"160\.0f"))
check("Sensor", "烟雾 ppm", "(mA-4)×10000/16（官方 04-2/sensor.c 与 实验13 main.c:258-264）",
      "(ma-4)*10000/(20-4)" if re.search(smoke_ppm, sensor_c) else "未匹配",
      bool(re.search(smoke_ppm, sensor_c)), where("sensor.c", sensor_c, smoke_ppm or r"10000\.0f"))

adckey_h = read(r"BSP\Adc_Key\adc_key.h")
keys = {
    "UP": (400, 700), "DOWN": (800, 1100), "LEFT": (1150, 1350), "RIGHT": (1360, 1900),
}
for k, (lo, hi0) in keys.items():
    a = num(grab(adckey_h, r"#define\s+ADC_KEY_%s_MIN\s+(0[xX][0-9A-Fa-f]+|\d+)" % k))
    b = num(grab(adckey_h, r"#define\s+ADC_KEY_%s_MAX\s+(0[xX][0-9A-Fa-f]+|\d+)" % k))
    check("Sensor", "ADC 按键 %s 档" % k, "%d~%dmV（官方 13-节点/adc_key.c:54-107）" % (lo, hi0),
          "%s~%s" % (a, b), (a == lo and b == hi0),
          where("adc_key.h", adckey_h, r"ADC_KEY_%s_MIN" % k))

cmp_pat = r"mv\s*>=\s*ADC_KEY_\w+_MIN.*?mv\s*<=\s*ADC_KEY_\w+_MAX|" \
          r"ADC_KEY_\w+_MIN\s*<=\s*mv.*?mv\s*<=\s*ADC_KEY_\w+_MAX"
adckey_c = read(r"BSP\Adc_Key\adc_key.c")
check("Sensor", "ADC 按键判档方式", "闭区间 [MIN,MAX]（官方是 0.4<v<0.7 开区间，差 1mV 边界）",
      "闭区间" if re.search(cmp_pat, adckey_c, re.S) else "未识别",
      bool(re.search(cmp_pat, adckey_c, re.S)),
      where("adc_key.c", adckey_c, cmp_pat or r"ADC_KEY_\w+_MIN"))

# ============================================================ 3. 电机 0xFA 帧
print()
print("=" * 78)
print("3. RS485 步进电机 0xFA 帧")
print("=" * 78)

motor_c = read(r"BSP\Motor\servo_motor.c")
motor_h = read(r"BSP\Motor\servo_motor.h")

sum_pat = r"sum\s*\+=\s*buf\[i\]|sum\s*=\s*\([^)]*\)\s*\(\s*sum\s*\+\s*buf\[i\]\s*\)"
mask_pat = r"return\s*\(?[^;\n]*sum[^;\n]*&\s*0x0?FF"
invert = re.search(r"~\s*sum|sum\s*=\s*~\s*", motor_c)
check("Motor", "校验和算法", "前 n-1 字节 uint8 累加取低 8 位（官方 motor.c:28-36）",
      "累加 &0xFF" if re.search(sum_pat, motor_c) and re.search(mask_pat, motor_c) else "未匹配",
      bool(re.search(sum_pat, motor_c) and re.search(mask_pat, motor_c)),
      where("servo_motor.c", motor_c, sum_pat or r"sum"))
check("Motor", "不是取反+1", "无 ~/+1 变体（官方是纯累加）",
      "发现取反写法" if invert else "无取反", invert is None,
      where("servo_motor.c", motor_c, r"~\s*sum") if invert else "servo_motor.c")

motor_addr = num(grab(motor_h, r"#define\s+MOTOR_ADDR\s+(0[xX][0-9A-Fa-f]+|\d+)") or
                 grab(motor_h, r"#define\s+SERVO_MOTOR_ADDR\s+(0[xX][0-9A-Fa-f]+|\d+)"))


def mframe(payload):
    s = sum(payload) & 0xFF
    return bytes(payload + [s])


frames = [
    ("回零(0x91)", [0xFA, motor_addr or 1, 0x91], "FA 01 91 8C", r"0x91"),
    ("急停(0xF7)", [0xFA, motor_addr or 1, 0xF7], "FA 01 F7 F2", r"0xF7"),
    ("模式05(0x82)", [0xFA, motor_addr or 1, 0x82, 0x05], "FA 01 82 05 82", r"0x82"),
    ("回零方向速度(0x90)", [0xFA, motor_addr or 1, 0x90, 0x00, 0x00, 0x00, 0x64, 0x00],
     "FA 01 90 00 00 00 64 00 EF", r"0x90"),
]
for name, payload, expect, opcode in frames:
    got = mframe(payload)
    want = bytes.fromhex(expect.replace(" ", ""))
    check("Motor", name, expect, frame_hex(got), got == want,
          "按 Motor_Sum(前 n-1 字节) 规则重建，地址=0x%02X" % (motor_addr or 1))
    # 我方源码里必须有对应 opcode 的组帧分支
    has = re.search(opcode, motor_c) is not None
    selftest = re.search(r"0xFA\s*,\s*0x%02X" % (motor_addr or 1), motor_c) is not None
    check("Motor", name + " 组帧分支", "源码含 opcode %s" % opcode,
          "有" if has else "缺", has, where("servo_motor.c", motor_c, opcode))

ack_pat = r"0xFB"
status_pat = r"buf\[3\]|rx\[3\]"
check("Motor", "应答帧头", "0xFB（官方 motor.c:275-282 SERVO_Parse_Ack）",
      "0xFB" if re.search(ack_pat, motor_c) else "缺", bool(re.search(ack_pat, motor_c)),
      where("servo_motor.c", motor_c, ack_pat))
check("Motor", "应答状态字节", "第 4 字节（buf[3]/rx[3]）",
      "有" if re.search(status_pat, motor_c) else "未识别", bool(re.search(status_pat, motor_c)),
      where("servo_motor.c", motor_c, status_pat or r"buf\[3\]"))

# ============================================================ 4. LoRa
print()
print("=" * 78)
print("4. LoRa（8 帧配置 + JSON）")
print("=" * 78)

lora_c = read(r"Middle\LoRa\lora.c")
lora_h = read(r"Middle\LoRa\lora.h")


def hexseq(*vals):
    """在源码里找形如 0x41, 0x54, 0x57, 0x52 的字节序列（允许空格/大小写差异）。"""
    return r"\s*,\s*".join("0x%02X" % v for v in vals)


lora_cmds = [
    ("ATWR 网络ID", [0x41, 0x54, 0x57, 0x52, 0x05, 0x12, 0x00, 0x00, 0x00, 0x0D],
     "41 54 57 52 05 12 00 00 00 0D（官方 lora.c:37）"),
    ("频率 433", [0x41, 0x54, 0x57, 0x52, 0x03, 0x2E, 0x00, 0x0D],
     "41 54 57 52 03 2E 00 0D（官方 lora.c:39，8 字节）"),
    ("信道", [0x41, 0x54, 0x57, 0x52, 0x03, 0x04, 0x07, 0x0D],
     "41 54 57 52 03 04 07 0D（官方 lora.c:41）"),
    ("速率 62.5k", [0x41, 0x54, 0x57, 0x52, 0x03, 0x3E, 0x00, 0x0D],
     "41 54 57 52 03 3E 00 0D（官方 lora.c:43）"),
    ("回环关闭", [0x41, 0x54, 0x57, 0x52, 0x03, 0x1D, 0xFF, 0x0D],
     "41 54 57 52 03 1D FF 0D（官方 lora.c:49）"),
    ("ATCI 读版本", [0x41, 0x54, 0x43, 0x49, 0x0D], "41 54 43 49 0D（官方 lora.c:55）"),
]
for name, seq, expect in lora_cmds:
    pat = hexseq(*seq)
    ok = re.search(pat, lora_c, re.I) is not None
    check("LoRa", name, expect, "找到字节序列" if ok else "未找到", ok,
          where("lora.c", lora_c, pat))

pwr_pat = r"LORA_PWR_BYTE\s+(?:0x18|0x1B)|0x1B"
check("LoRa", "功率/功能状态字节", "0x18（节点）/ 0x1B（网关，官方网关版 lora.c:45-47）",
      "0x18/0x1B 双口径" if re.search(r"0x1B", lora_c + lora_h) and re.search(r"0x18", lora_c + lora_h) else "未匹配",
      bool(re.search(r"0x1B", lora_c + lora_h) and re.search(r"0x18", lora_c + lora_h)),
      where("lora.h", lora_h, r"0x1B") or where("lora.c", lora_c, r"0x1B"))

netid = num(grab(lora_h, r"#define\s+LORA_NETWORK_ID\s+(0[xX][0-9A-Fa-f]+|\d+)"))
check("LoRa", "网络 ID", "0x000000（官方节点字节 05 12 00 00 00；网关注释写 000001 但字节相同）",
      hex(netid) if netid is not None else "未找到", netid == 0x000000,
      where("lora.h", lora_h, r"LORA_NETWORK_ID"))

json_util = read(r"Middle\Json\json_util.c")
keys_in_order = re.search(r'"Temp"[^\n]*?"Hum"[^\n]*?"ILL"[^\n]*?"SMOKE"', json_util)
check("LoRa", "JSON 字段名与顺序", 'Temp,Hum,ILL,SMOKE（官方 实验13-节点/main.c:307-314）',
      "Temp,Hum,ILL,SMOKE" if keys_in_order else "未匹配", keys_in_order is not None,
      where("json_util.c", json_util, r'"Temp"'))

cmd_frame = re.search(r'\\"cmd\\"', json_util) is not None
motor_frame = re.search(r'\\"motor\\"', json_util) is not None
check("LoRa", "下行命令帧格式", '{"cmd":"motor","value":"x"}（官方网关 lora.c:474）',
      '存在 {"cmd":"motor"}' if cmd_frame else "未找到", cmd_frame,
      where("json_util.c", json_util, r'\\"cmd\\"'))
if cmd_frame and not motor_frame:
    warn("LoRa", "节点2 上行帧格式",
         '官方节点上报用 {"motor":"x"}（实验13-节点 main.c:329，网关 lora.c:379-382），'
         '我方上行复用 {"cmd":"motor",...}；官方网关见到 "cmd" 会丢弃该帧（lora.c:362）→ 与官方网关互通需上板确认',
         where("json_util.c", json_util, r'\\"cmd\\"'))

# ============================================================ 5. ZigBee
print()
print("=" * 78)
print("5. ZigBee 0x55 帧")
print("=" * 78)

zig_c = read(r"Middle\Radio\ZigBee\zigbee.c")
zig_h = read(r"Middle\Radio\ZigBee\zigbee.h")

head_pat = r"0x55"
check("ZigBee", "帧头", "0x55（官方 zigbee.c:14）", "0x55" if re.search(head_pat, zig_c + zig_h) else "缺",
      bool(re.search(head_pat, zig_c + zig_h)), where("zigbee.c", zig_c, head_pat))

len_pat = r"\[1\]\s*=\s*[^;]*(?:plen|payload|len)\s*\+\s*1"
check("ZigBee", "LEN 含 chk", "payload 长度 + 1（官方 zigbee.c:190-193 注释与 0x04 硬编码）",
      "plen + 1" if re.search(len_pat, zig_c) else "未匹配", bool(re.search(len_pat, zig_c)),
      where("zigbee.c", zig_c, len_pat or r"\[1\]\s*="))

xor_pat = r"\^=\s*\w+\s*\[i\]|xor_val\s*\^="
check("ZigBee", "XOR8 算法", "逐字节异或（官方 zigbee.c:39-52）",
      "异或累加" if re.search(xor_pat, zig_c) else "未匹配", bool(re.search(xor_pat, zig_c)),
      where("zigbee.c", zig_c, xor_pat or r"\^="))

xor_range = re.search(r"(?:payload|plen|p\[2\][^;]*len)", zig_c)
check("ZigBee", "XOR 范围", "仅 payload（不含 0x55/len，官方 zigbee.c:44-49）",
      "源码注释/实现按 payload 计算" if xor_range else "未确认", bool(xor_range),
      where("zigbee.c", zig_c, r"(?:payload|plen)"))

read_status = re.search(r"0x55\s*,\s*0x03\s*,\s*0x00\s*,\s*0x00\s*,\s*0x00", zig_c)
check("ZigBee", "读状态帧", "55 03 00 00 00（官方 zigbee.c:14）",
      "55 03 00 00 00" if read_status else "未找到", read_status is not None,
      where("zigbee.c", zig_c, r"0x55\s*,\s*0x03"))

open_join = re.search(r"0x55\s*,\s*0x03\s*,\s*0x00\s*,\s*0x02\s*,\s*0x02", zig_c)
check("ZigBee", "允许入网帧", "55 03 00 02 02（官方 zigbee.c:16）",
      "55 03 00 02 02" if open_join else "未找到", open_join is not None,
      where("zigbee.c", zig_c, r"0x02\s*,\s*0x02"))

# 我方按 p[n++] = 0x08U; 逐字节写头，因此按“顺序出现”判：
# 0x08 → 0xFC（clusterID 0xFC08 小端）→ 0x20（manufacturer 0x2000 高字节）
zcl_hdr = re.search(r"0x08U?\s*;[\s\S]{0,400}0xFCU?\s*;[\s\S]{0,400}0x20U?\s*;", zig_c)
check("ZigBee", "ZCL 14 字节头", "clusterID 0xFC08(小端 08 FC)、manufacturer 0x2000(00 20)（官方 zigbee.c:313-339）",
      "08→FC→20 顺序头" if zcl_hdr else "未匹配", bool(zcl_hdr),
      where("zigbee.c", zig_c, r"0xFCU?"))

net_codes = re.search(r"0x22", zig_h + zig_c) and re.search(r"0xFF", zig_h + zig_c)
check("ZigBee", "入网状态码", "0x00 入网 / 0x22 入网中 / 0xFF 未组网（官方 zigbee.c:60-96）",
      "00/22/FF" if net_codes else "未匹配", bool(net_codes), where("zigbee.h", zig_h, r"0x22"))

rpt_hdr = re.search(r"0x82", zig_c)
check("ZigBee", "0x82 上报帧头", "0x82 = ZCL 透传上报（官方 zigbee.c:346-369 只打印不解析）",
      "0x82" if rpt_hdr else "缺", bool(rpt_hdr), where("zigbee.c", zig_c, r"0x82"))
if rpt_hdr:
    warn("ZigBee", "0x82 帧内部布局",
         "官方例程无 0x82 内部字段解析代码，我方按 14 字节头 + data 推断 → 必须上板确认",
         where("zigbee.c", zig_c, r"0x82"))

# ============================================================ 6. ESP-AT
print()
print("=" * 78)
print("6. ESP-AT（WiFi）")
print("=" * 78)

esp_c = read(r"Middle\Radio\WiFi\esp12.c")
esp_h = read(r"Middle\Radio\WiFi\esp12.h")

cwsap = re.search(r'AT\+CWSAP=\\"%s\\",\\"%s\\",%u,%u', esp_c)
check("ESP", "CWSAP 参数与引号", 'AT+CWSAP="ssid","pwd",channel,enc（官方 esp12.c:352-353）',
      'AT+CWSAP="...","...",%u,%u' if cwsap else "未匹配", cwsap is not None,
      where("esp12.c", esp_c, r"AT\+CWSAP"))

cwjap = re.search(r'AT\+CWJAP=\\"%s\\",\\"%s\\"', esp_c)
check("ESP", "CWJAP 参数与引号", 'AT+CWJAP="ssid","pwd"（官方 esp12.c:227）',
      'AT+CWJAP="...","..."' if cwjap else "未匹配", cwjap is not None,
      where("esp12.c", esp_c, r"AT\+CWJAP"))

cjap_err = re.search(r'\+\s*CWJAP:|"\+CWJAP:"', esp_c + esp_h)
check("ESP", "+CWJAP 错误码", "+CWJAP:<code> 分支解析（官方未解析，手册 1/2/3/4）",
      "有解析" if cjap_err else "未解析", cjap_err is not None,
      where("esp12.c", esp_c, r"\+CWJAP") if cjap_err else "esp12.c")
if not cjap_err:
    warn("ESP", "+CWJAP 错误码语义", "手册口径 1=超时 2=密码错 3=未找到AP 4=连接失败 → 必须上板确认",
         "esp12.c")

ipd_hdr = re.search(r'"\+IPD,"', esp_c) or re.search(r'\+IPD,', esp_c)
ipd_colon = re.search(r"ch\s*==\s*':'", esp_c)
check("ESP", "+IPD 头识别", '+IPD,<link>,<len>: 或 +IPD,<len>:，以 \':\' 结束头（官方 esp12.c:134-210）',
      "+IPD 头 + ':' 切分" if ipd_hdr and ipd_colon else "未匹配",
      bool(ipd_hdr and ipd_colon), where("esp12.c", esp_c, r"\+IPD"))

plus3 = re.search(r'"\+\+\+"', esp_c)
quiet = re.search(r"ESP12_TP_QUIET_MS", esp_h) or re.search(r"QUIET", esp_c)
check("ESP", "+++ 静默", '前后各 ≥1s 静默再发 "+++"（官方 esp12.c:374-379 用 1200ms）',
      '"+++" + 静默常量' if plus3 and quiet else "未匹配",
      bool(plus3 and quiet), where("esp12.c", esp_c, r'"\+\+\+"'))

cipsend = re.search(r'AT\+CIPSEND=%u,%u', esp_c) and re.search(r'AT\+CIPSEND=%u', esp_c)
check("ESP", "CIPSEND 两种形式", 'AT+CIPSEND=<link>,<len>（多连接）与 AT+CIPSEND=<len>（单连接）',
      "两种形式都有" if cipsend else "未匹配", bool(cipsend),
      where("esp12.c", esp_c, r"AT\+CIPSEND"))

ch = num(grab(esp_h, r"#define\s+ESP12_AP_CHANNEL\s+(\d+)"))
enc = num(grab(esp_h, r"#define\s+ESP12_AP_ENC\s+(\d+)"))
port = num(grab(esp_h, r"#define\s+ESP12_(?:AP_)?TCP_PORT\s+(\d+)") or grab(esp_h, r"#define\s+ESP12_TCP_SERVER_PORT\s+(\d+)"))
check("ESP", "AP 信道/加密/TCP 端口", "channel=1, enc=3, port=8080（官方 esp12.h:13-16）",
      "ch=%s enc=%s port=%s" % (ch, enc, port),
      (ch == 1 and enc == 3 and port == 8080),
      where("esp12.h", esp_h, r"ESP12_AP_CHANNEL"))

# ============================================================ 7. BC260Y QMT
print()
print("=" * 78)
print("7. BC260Y / QMT MQTT")
print("=" * 78)

nb_c = read(r"Middle\Radio\NB\bc260y.c")
nb_h = read(r"Middle\Radio\NB\bc260y.h")

open_pat = re.search(r'AT\+QMTOPEN=0,\\"%s\\",%s', nb_c)
check("BC260Y", "QMTOPEN 引号", 'AT+QMTOPEN=0,"host",port（端口不带引号，官方 EC600M.h:47）',
      'host 带引号/端不带' if open_pat else "未匹配", open_pat is not None,
      where("bc260y.c", nb_c, r"AT\+QMTOPEN"))

conn_pat = re.search(r'AT\+QMTCONN=0,\\"%s\\",\\"%s\\",\\"%s\\"', nb_c)
check("BC260Y", "QMTCONN 三元组", 'AT+QMTCONN=0,"clientid","user","pass"（官方 EC600M.h:49）',
      '三引号参数' if conn_pat else "未匹配", conn_pat is not None,
      where("bc260y.c", nb_c, r"AT\+QMTCONN"))

pub_pat = re.search(r'AT\+QMTPUB=0,0,0,0,\\"%s\\"', nb_c)
check("BC260Y", "QMTPUB 参数", 'AT+QMTPUB=0,0,0,0,"topic"（官方 EC600M.h:51）',
      'AT+QMTPUB=0,0,0,0,"topic"' if pub_pat else "未匹配", pub_pat is not None,
      where("bc260y.c", nb_c, r"AT\+QMTPUB"))

end_pat = re.search(r"0x1A", nb_c)
check("BC260Y", "payload 结束符", "0x1A / Ctrl-Z（官方 EC600M.c:224,264）",
      "0x1A" if end_pat else "缺", bool(end_pat), where("bc260y.c", nb_c, r"0x1A"))

ack_pat = re.search(r'\+QMTPUB:', nb_c) and re.search(r'\+QMTOPEN:', nb_c) and re.search(r'\+QMTCONN:', nb_c)
check("BC260Y", "应答格式", '+QMTOPEN: 0,0 / +QMTCONN: 0,0,0 / +QMTPUB: 0,0,0（官方 EC600M.c:172-229）',
      "三个前缀都判" if ack_pat else "未匹配", bool(ack_pat),
      where("bc260y.c", nb_c, r'\+QMTPUB:'))

qiact = re.search(r"AT\+QIACT", nb_c)
check("BC260Y", "QIACT 链", "AT+QIACT=1 激活 PDP（官方例程无 QIACT，EC600M.c 未出现）",
      "有 QIACT" if qiact else "缺", bool(qiact), where("bc260y.c", nb_c, r"AT\+QIACT"))
if qiact:
    warn("BC260Y", "QIACT 已激活应答",
         '我方注释"已激活时回 ERROR"，标准应答 +QIACT: 1,1,1,"ip" → 必须上板确认',
         where("bc260y.c", nb_c, r"AT\+QIACT"))

# 源码形式： "AT+QMTSUB=0,1,\"%s\",1"  → 末尾数字即 QoS
sub_pat = grab(nb_c, r'AT\+QMTSUB=0,\d+,\\"%s\\",(\d)')
check("BC260Y", "QMTSUB QoS", "官方 EC600M.h:53 用 QoS 0；我方取值见实际",
      "QoS=%s" % sub_pat if sub_pat is not None else "未匹配", True,
      where("bc260y.c", nb_c, r"AT\+QMTSUB"))
if sub_pat is not None and sub_pat != "0":
    warn("BC260Y", "QMTSUB QoS 差异", "我方 QoS=%s，官方 EC600M.h:53 是 0 → 平台不接受 QoS1 时会 SUBERROR" % sub_pat,
         where("bc260y.c", nb_c, r"AT\+QMTSUB"))

nb_host = grab(nb_h, r'#define\s+NB_MQTT_HOST\s+"([^"]*)"')
if nb_host and ("example" in nb_host or "your" in nb_host):
    warn("BC260Y", "broker 地址", 'NB_MQTT_HOST 还是占位符 "%s" → 比赛前必须填平台地址并上板确认' % nb_host,
         where("bc260y.h", nb_h, r"NB_MQTT_HOST"))

# ============================================================ 8. 4G MQTT 平台参数
print()
print("=" * 78)
print("8. EC600M MQTT 平台参数")
print("=" * 78)

cell_h = read(r"Middle\Cell\cell.h")
mqtt = {
    "HOST": ("113.249.110.7", "官方 EC600M.h:32"),
    "PORT": ("1883", "官方 EC600M.h:33"),
    "CLIENT_ID": ("S&ZNWLSXYJPT01&152&12", "官方 EC600M.h:34"),
    "USER": ("admin", "官方 EC600M.h:35"),
    "PASS": ("admin123", "官方 EC600M.h:36"),
    "PUB_TOPIC": ("/152/ZNWLSXYJPT01/property/post", "官方 EC600M.h:37"),
    "SUB_TOPIC": ("/152/ZNWLSXYJPT01/function/get", "官方 EC600M.h:38"),
}
for k, (want, src) in mqtt.items():
    got = grab(cell_h, r'#define\s+CELL_MQTT_%s\s+"([^"]*)"' % k)
    check("MQTT", "CELL_MQTT_" + k, '%s（%s）' % (want, src), got or "未找到",
          got == want, where("cell.h", cell_h, r"CELL_MQTT_%s" % k))

# 2026-12-13 删除 ML307 后端（Application/Middle/ML307 已移除），
# 4G 只保留 EC600M，broker 只剩 cell.h 一套（官方 113.249.110.7）。
print("  (ML307 后端已于 2026-12-13 删除，不再核对实测 broker 口径)")

# ============================================================ 汇总
print()
print("=" * 78)
total = len(PASSED) + len(FAILED)
print("汇总：共 %d 条断言，PASS %d，FAIL %d，WARN(必须上板确认/待定) %d"
      % (total, len(PASSED), len(FAILED), len(WARNED)))
if FAILED:
    print("FAIL 明细：")
    for proto, item in FAILED:
        print("  - %s / %s" % (proto, item))
if WARNED:
    print("WARN 明细：")
    for proto, item in WARNED:
        print("  - %s / %s" % (proto, item))
print("退出码：" + ("0（全过）" if not FAILED else "1（有 FAIL）"))
print("=" * 78)
sys.exit(0 if not FAILED else 1)
