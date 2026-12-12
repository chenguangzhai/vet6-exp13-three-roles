/**
  * 蜂窝（4G）统一入口 + 后端分发
  *
  * 为什么要有这一层（对应 cell.h 的设计意图）：
  *   官方实验 13 网关用 EC600M + QMT 系列 AT；手上只有 ML307C + MIPCALL/MQTT 系列。
  *   两者指令集不同，但上层（角色任务、CLI）只该看到 Cell_Init/Task/Publish/...
  *   这个文件里只有「转调」，一行 AT 都不写：
  *     CELL_BACKEND_EC600M = 1 → 全部转给 ec600m.c（主实现，官方协议）
  *     CELL_BACKEND_ML307  = 1 → 全部转给现成 ml307.c（手上有模块时调试用）
  *
  * 注意：cell.h 里两个后端宏是无条件 #define 的，所以只能用同一个头文件改宏，
  *       不能在编译命令行 -D 覆盖（会被头文件里的值盖回去，见回报隐患）。
  */
#include "cell.h"
#include <stddef.h>   /* NULL：CELL_ENABLE=0 时 cell.h 不再带 uart_app.h，得自己引 */

#if CELL_ENABLE

#if CELL_BACKEND_EC600M

#include "ec600m.h"

#elif CELL_BACKEND_ML307

#include "ml307.h"
/* 自检用的纯逻辑（QMT 组包/下行解析）与后端无关，仍从 ec600m.c 取；
   它在 ML307 编译配置下只是「被编译但没人调用」，链接时 --gc-sections 会丢掉。 */
#include "ec600m.h"

/* ML307 后端目前没有下行注册接口（ml307.h 缺口），先把回调缓存下来 */
static cell_downlink_cb_t s_ml_cb;

#else
#error "cell.h 的 CELL_BACKEND_EC600M / CELL_BACKEND_ML307 必须选一个（当前两个都是 0）"
#endif

/* ==================== 对外接口 ==================== */
void Cell_Init(void)
{
#if CELL_BACKEND_EC600M
    Ec600m_Init();
#else
    Ml307_Init();
#endif
}

void Cell_Task(void)
{
#if CELL_BACKEND_EC600M
    Ec600m_Task();
#else
    Ml307_Task();
#endif
}

bool Cell_Ready(void)
{
#if CELL_BACKEND_EC600M
    return Ec600m_Ready();
#else
    return Ml307_Ready();
#endif
}

bool Cell_Publish(const char *json)
{
#if CELL_BACKEND_EC600M
    return Ec600m_Publish(json);
#else
    /* 缺口（已在交割回报里写明）：ml307.h 只有 Ml307_PublishDemo()，
       它内部拼的是固定演示 JSON，没有「把任意 JSON 发出去」的接口。
       所以 ML307 后端下 json 参数暂时用不上，只触发一次演示上报。
       等 ml307.c 重写补出 Ml307_Publish(const char *) 后，改这一行即可。 */
    (void)json;
    return Ml307_PublishDemo();
#endif
}

void Cell_SetDownlink(cell_downlink_cb_t cb)
{
#if CELL_BACKEND_EC600M
    Ec600m_SetDownlink(cb);
#else
    if (s_ml_cb == cb)
    {
        return;
    }
    s_ml_cb = cb;
    Uart_Printf(UART_Debug, "[CELL] ML307 后端暂无下行注册口，回调先缓存不生效\r\n");
#endif
}

const char *Cell_StateStr(void)
{
#if CELL_BACKEND_EC600M
    return Ec600m_StateStr();
#else
    return Ml307_StateStr();
#endif
}

void Cell_Stats(uint32_t *ok, uint32_t *err)
{
#if CELL_BACKEND_EC600M
    Ec600m_Stats(ok, err);
#else
    /* ML307 的计数口径：PubCount = 已发布条数，ErrCount = AT 错误行数（近似） */
    if (ok != NULL)
    {
        *ok = Ml307_PubCount();
    }
    if (err != NULL)
    {
        *err = Ml307_ErrCount();
    }
#endif
}

int Cell_SelfTest(void)
{
    /* 两侧都跑同一套「AT 组包文本 / 两步发布中间态 / +QMTRECV 解析 /
       转义还原 / 长度上限」纯逻辑自检，保证换后端时自检不会变成空跑。 */
    return Ec600m_SelfTest();
}

#else /* CELL_ENABLE == 0：全部编成空函数，业务代码不用改 */

void Cell_Init(void)
{
}

void Cell_Task(void)
{
}

bool Cell_Ready(void)
{
    return false;
}

bool Cell_Publish(const char *json)
{
    (void)json;
    return false;
}

void Cell_SetDownlink(cell_downlink_cb_t cb)
{
    (void)cb;
}

const char *Cell_StateStr(void)
{
    return "OFF";
}

void Cell_Stats(uint32_t *ok, uint32_t *err)
{
    if (ok != NULL)
    {
        *ok = 0U;
    }
    if (err != NULL)
    {
        *err = 0U;
    }
}

int Cell_SelfTest(void)
{
    return 0; /* 后端关掉时无 AT 逻辑可验，按通过处理 */
}

#endif /* CELL_ENABLE */
