/**
  * 宿主测试断言宏：统计通过/失败，打印失败位置与期望/实际值。
  * 每个测试文件包含本头后定义 main()，最后用 TEST_REPORT 输出机器可读结果。
  */
#ifndef HOST_TEST_UTIL_H
#define HOST_TEST_UTIL_H

#include <stdio.h>
#include <string.h>

static int t_pass;
static int t_fail;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (cond) {                                                            \
            t_pass++;                                                          \
        } else {                                                               \
            t_fail++;                                                          \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);             \
        }                                                                      \
    } while (0)

#define CHECK_STR_EQ(actual, expect)                                           \
    do {                                                                       \
        const char *a_ = (actual);                                             \
        const char *e_ = (expect);                                             \
        if ((a_ != NULL) && (e_ != NULL) && (strcmp(a_, e_) == 0)) {           \
            t_pass++;                                                          \
        } else {                                                               \
            t_fail++;                                                          \
            printf("FAIL %s:%d: expected \"%s\", got \"%s\"\n",                \
                   __FILE__, __LINE__, (e_ != NULL) ? e_ : "(null)",           \
                   (a_ != NULL) ? a_ : "(null)");                              \
        }                                                                      \
    } while (0)

#define CHECK_INT_EQ(actual, expect)                                           \
    do {                                                                       \
        long a_ = (long)(actual);                                              \
        long e_ = (long)(expect);                                              \
        if (a_ == e_) {                                                        \
            t_pass++;                                                          \
        } else {                                                               \
            t_fail++;                                                          \
            printf("FAIL %s:%d: expected %ld, got %ld\n",                      \
                   __FILE__, __LINE__, e_, a_);                                \
        }                                                                      \
    } while (0)

#define TEST_REPORT(name)                                                      \
    do {                                                                       \
        printf("RESULT %s %s %d %d\n", name,                                   \
               (t_fail == 0) ? "PASS" : "FAIL", t_pass, t_pass + t_fail);      \
        printf("%s: %s %d/%d\n", name, (t_fail == 0) ? "PASS" : "FAIL",        \
               t_pass, t_pass + t_fail);                                       \
        return (t_fail == 0) ? 0 : 1;                                          \
    } while (0)

#endif /* HOST_TEST_UTIL_H */
