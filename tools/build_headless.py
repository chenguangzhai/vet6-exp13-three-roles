#!/usr/bin/env python
"""无 IDE 的命令行构建脚本（等价 EIDE Debug 配置，供 CI / 无 GUI 环境验证用）。

用法（在 VET6_Project 目录下）：
    python tools/build_headless.py            # 编译 + 链接，输出 build/Debug/VET6_Project.elf
    python tools/build_headless.py --clean    # 先清对象目录

生成物：
    build/Debug/VET6_Project.elf  /  .hex（若 arm-none-eabi-objcopy 可用）

说明：gcc 默认用 EIDE 自带工具链；可用环境变量 ARM_GCC_BIN 覆盖：
    set ARM_GCC_BIN=D:\\tools\\gcc-arm\\bin
"""
import os
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OBJ = os.path.join(ROOT, "build", "Debug", ".obj_headless")
OUT_ELF = os.path.join(ROOT, "build", "Debug", "VET6_Project.elf")
LD = os.path.join(ROOT, "STM32F103XX_FLASH.ld")

GCC_BIN = os.environ.get("ARM_GCC_BIN", r"c:\Users\qinghan\.eide\tools\gcc_arm\bin")
GCC = os.path.join(GCC_BIN, "arm-none-eabi-gcc.exe")
OBJCOPY = os.path.join(GCC_BIN, "arm-none-eabi-objcopy.exe")
SIZE = os.path.join(GCC_BIN, "arm-none-eabi-size.exe")

# 与 .eide/eide.yml 的 srcDirs 保持一致
SRC_DIRS = ["Drivers", "Core", "Application", "ThirdParty"]
EXTRA_SRC = ["startup_stm32f103xe.s"]

extra_defs = []          # --define 收集到的额外宏（模块级，DEFS 要用）
DEFS = ["-DSTM32F103xE", "-DUSE_HAL_DRIVER"] + extra_defs   # extra_defs 来自 --define
CFLAGS = ["-c", "-xc", "-std=c11", "-mcpu=cortex-m3", "-mthumb", "-Og", "-Wall",
          "-g", "-ffunction-sections", "-fdata-sections", "-funsigned-char",
          "--specs=nano.specs", "--specs=nosys.specs"]
ASFLAGS = ["-c", "-x", "assembler-with-cpp", "-mcpu=cortex-m3", "-mthumb", "-g"]
LDFLAGS = ["-mcpu=cortex-m3", "-mthumb", "-T", LD, "--specs=nano.specs",
           "--specs=nosys.specs", "-Wl,--gc-sections", "-Wl,-Map=" +
           os.path.join(ROOT, "build", "Debug", "VET6_Project.map"), "-lm"]


def rel(p):
    return os.path.relpath(p, ROOT).replace("\\", "/")


def collect():
    srcs, incs = [], []
    for d in SRC_DIRS:
        for dirpath, _dirnames, filenames in os.walk(os.path.join(ROOT, d)):
            for f in filenames:
                if f.lower().endswith(".h"):
                    incs.append(dirpath)
            for f in filenames:
                if f.endswith((".c", ".s", ".S")):
                    srcs.append(os.path.join(dirpath, f))
    for f in EXTRA_SRC:
        p = os.path.join(ROOT, f)
        if os.path.isfile(p):
            srcs.append(p)
    return sorted(srcs, key=rel), sorted(set(incs), key=rel)


def run(cmd):
    p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, errors="replace")
    return p.returncode, (p.stdout or "") + (p.stderr or "")


def main():
    syntax_only = "--syntax-only" in sys.argv
    # --define NAME[=VAL]：追加宏，用来切角色 / 切后端，不必改头文件
    global extra_defs
    extra_defs = []
    for i, a in enumerate(sys.argv):
        if (a == "--define") and ((i + 1) < len(sys.argv)):
            extra_defs.append("-D" + sys.argv[i + 1])
        elif a.startswith("--define="):
            extra_defs.append("-D" + a.split("=", 1)[1])
    if "--clean" in sys.argv and os.path.isdir(OBJ):
        shutil.rmtree(OBJ)
    if not os.path.isfile(GCC):
        print("compiler not found: %s (set ARM_GCC_BIN)" % GCC)
        return 1
    os.makedirs(os.path.dirname(OUT_ELF), exist_ok=True)
    srcs, incs = collect()
    incflags = ["-I" + rel(d) for d in incs]

    t0 = time.time()
    objs, errors, warns = [], [], []
    for s in srcs:
        flags = ASFLAGS if s.endswith((".s", ".S")) else CFLAGS
        if syntax_only:
            rc, out = run([GCC] + flags + incflags + DEFS + extra_defs + ["-fsyntax-only", rel(s)])
        else:
            obj = os.path.join(OBJ, rel(s) + ".o")
            os.makedirs(os.path.dirname(obj), exist_ok=True)
            rc, out = run([GCC] + flags + incflags + DEFS + extra_defs + ["-o", obj, rel(s)])
        if rc != 0:
            errors.append((rel(s), out))
            print("FAIL  " + rel(s))
        else:
            for line in out.splitlines():
                if "warning:" in line:
                    warns.append("%s: %s" % (rel(s), line.strip()))
        if not syntax_only:
            objs.append(obj)
    print("compiled %d/%d sources in %.1fs" % (len(srcs) - len(errors), len(srcs), time.time() - t0))
    for s, out in errors:
        print("\n===== %s =====\n%s" % (s, out))
    print("warnings: %d" % len(warns))
    for w in warns[:40]:
        print("  " + w)
    if len(warns) > 40:
        print("  ... (%d more)" % (len(warns) - 40))
    if errors:
        print("\nBUILD FAILED: %d source file(s) with errors" % len(errors))
        return 1
    if syntax_only:
        print("SYNTAX OK")
        return 0

    rc, out = run([GCC] + LDFLAGS + ["-o", OUT_ELF] + objs)
    print("link rc=%d" % rc)
    if out.strip():
        print(out)
    if rc != 0:
        return 1
    if os.path.isfile(OBJCOPY):
        run([OBJCOPY, "-O", "ihex", OUT_ELF, OUT_ELF[:-4] + ".hex"])
    if os.path.isfile(SIZE):
        rc, out = run([SIZE, OUT_ELF])
        print(out)
    print("output: " + rel(OUT_ELF))
    return 0


if __name__ == "__main__":
    try:
        sys.stdout.reconfigure(errors="replace")
    except Exception:
        pass
    sys.exit(main())
