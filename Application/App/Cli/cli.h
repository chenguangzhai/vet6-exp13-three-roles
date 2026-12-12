#ifndef __CLI_H
#define __CLI_H

#include <stdint.h>

/* 一行命令的最大字节数（含结尾 '\0'）。
   超过这个长度的整行会被丢弃并回提示，不会写穿缓冲。
   2026-12-11 由 64 提到 128：4G 调试要透传
   AT+MQTTCONN=1,"111.230.92.227",1883,"team_1_1","admin","admin123"
   这种 70+ 字节的长指令，64 会直接截断。 */
#define CLI_LINE_MAX      128U

void Cli_Init(void);
void Cli_Task(void);

#endif
