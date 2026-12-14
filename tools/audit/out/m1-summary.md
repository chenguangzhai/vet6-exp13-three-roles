# M1 静态扫描汇总（2026-12-13 16:28）

| 规则 | 命中数 |
|---|---|
| 1 浮点格式化 %f/%e/%g | 10 |
| 2 阻塞延时 HAL_Delay/Delay_Ms/Delay_Us | 48 |
| 3 while 循环 | 59 |
| 4 非安全字符串 sprintf/strcpy/strcat | 9 |
| 5 malloc/free | 2 |
| 6 递归嫌疑（函数调自身名） | 91 |

明细：`tools/audit/out/m1-hits.txt`
