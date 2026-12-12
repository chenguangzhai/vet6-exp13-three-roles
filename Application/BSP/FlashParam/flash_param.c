/**
  * 内部 Flash 参数存储实现
  *
  * 设计取舍（为什么不用 ST 官方的 EEPROM 模拟库 X-CUBE-EEPROM）：
  *   官方库按 16 位"虚拟地址"做追加写 + 页面轮换，功能强但代码量大、状态机复杂。
  *   本工程只需要保存一组几十字节的配置，用"整页一条记录、双页交替"就够了：
  *   每次保存 = 擦另一页 + 写 32 字节，逻辑一眼看得懂，出问题也好查。
  *   代价：每次保存都要擦一页（约 20~40ms），寿命按擦写次数算（约 1 万次）。
  *   按键手动配置的频率下，这个寿命完全够用。
  */
#include "flash_param.h"
#include "stm32f1xx_hal.h"
#include <stdio.h>
#include <string.h>

/* 程序区末端（链接脚本提供）：用来判断"参数区会不会压到代码"。
   计算方式：.data 在 Flash 里的装载地址 + .data 的实际长度。 */
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;

#define FP_RECORD_WORDS     (sizeof(fp_record_t) / 4U)

/* 一条记录 32 字节：magic + version + length + seq + payload + crc */
typedef struct
{
  uint32_t magic;
  uint16_t version;
  uint16_t length;
  uint32_t seq;
  uint8_t  payload[sizeof(fp_params_t)];
  uint32_t crc;
} fp_record_t;

/* 编译器对齐差异会让 size 变成 34/36，那样后面的 32 位编程就错位了 */
typedef char fp_record_size_check[(sizeof(fp_record_t) == 32U) ? 1 : -1];
typedef char fp_param_size_check[(sizeof(fp_params_t) == 16U) ? 1 : -1];

static fp_params_t s_params;              /* 当前生效参数（缓存） */
static uint32_t    s_seq;                 /* 当前记录序号，每次保存 +1 */
static uint32_t    s_valid_addr;          /* 当前有效记录所在页，0 = 无 */
static uint8_t     s_from_flash;          /* 1 = 上电时确实读到了记录 */

/* ---------------- CRC32（多项式 0xEDB88320，逐位算，不占表空间） ---------------- */
static uint32_t fp_crc32(const uint8_t *data, uint32_t len)
{
  uint32_t crc = 0xFFFFFFFFUL;
  uint32_t i;
  uint8_t  bit;

  for (i = 0U; i < len; i++)
  {
    crc ^= data[i];

    for (bit = 0U; bit < 8U; bit++)
    {
      if ((crc & 1U) != 0U)
      {
        crc = (crc >> 1) ^ 0xEDB88320UL;
      }
      else
      {
        crc >>= 1;
      }
    }
  }

  return ~crc;
}

/* ---------------- 保护：参数区不能压在程序上 ---------------- */
static uint8_t fp_program_fits(void)
{
  uint32_t flash_end = (uint32_t)&_sidata + ((uint32_t)&_edata - (uint32_t)&_sdata);

  return (flash_end < FP_SLOT_A_ADDR) ? 1U : 0U;
}

/* ---------------- 读一条记录，返回 1 = 有效 ---------------- */
static uint8_t fp_slot_read(uint32_t addr, fp_record_t *rec, fp_params_t *out)
{
  const fp_record_t *src = (const fp_record_t *)addr;
  uint32_t crc;

  memcpy(rec, src, sizeof(fp_record_t));

  if ((rec->magic != FP_MAGIC) ||
      (rec->version != FP_VERSION) ||
      (rec->length != (uint16_t)sizeof(fp_params_t)))
  {
    return 0U;
  }

  /* crc 字段本身不参与计算：它前面正好 28 字节 */
  crc = fp_crc32((const uint8_t *)rec, sizeof(fp_record_t) - 4U);
  if (crc != rec->crc)
  {
    return 0U;      /* 半截数据 / 空片 / 被擦过 */
  }

  if (out != NULL)
  {
    memcpy(out, rec->payload, sizeof(fp_params_t));
  }

  return 1U;
}

/* ---------------- 写一页：擦除 -> 逐字编程 -> 回读校验 ---------------- */
static uint8_t fp_slot_write(uint32_t addr, const fp_record_t *rec)
{
  FLASH_EraseInitTypeDef erase;
  uint32_t page_error = 0U;
  const uint32_t *words = (const uint32_t *)rec;
  uint32_t i;

  if (fp_program_fits() == 0U)
  {
    return 0U;      /* 程序太大，宁可丢参数也不能擦掉代码 */
  }

  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPERR);

  erase.TypeErase   = FLASH_TYPEERASE_PAGES;
  erase.Banks       = FLASH_BANK_1;
  erase.PageAddress = addr;
  erase.NbPages     = 1U;

  if (HAL_FLASHEx_Erase(&erase, &page_error) == HAL_OK)
  {
    for (i = 0U; i < FP_RECORD_WORDS; i++)
    {
      if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                            addr + (i * 4U),
                            (uint64_t)words[i]) != HAL_OK)
      {
        break;
      }
    }
  }

  HAL_FLASH_Lock();

  /* 写 flash 最忌讳"以为写进去了"：这里原样读回来逐字节比对 */
  return (memcmp((const void *)addr, rec, sizeof(fp_record_t)) == 0) ? 1U : 0U;
}

/* ---------------- 内部：把参数写入另一页 ---------------- */
static uint8_t fp_save(const fp_params_t *p)
{
  fp_record_t rec;
  uint32_t target;

  /* 写"当前没在用的那一页"：现在有效的是 A 就写 B，反之亦然 */
  target = (s_valid_addr == FP_SLOT_A_ADDR) ? FP_SLOT_B_ADDR : FP_SLOT_A_ADDR;

  memset(&rec, 0, sizeof(rec));
  rec.magic   = FP_MAGIC;
  rec.version = FP_VERSION;
  rec.length  = (uint16_t)sizeof(fp_params_t);
  rec.seq     = s_seq + 1U;
  memcpy(rec.payload, p, sizeof(fp_params_t));
  rec.crc     = fp_crc32((const uint8_t *)&rec, sizeof(fp_record_t) - 4U);

  if (fp_slot_write(target, &rec) == 0U)
  {
    return 0U;
  }

  s_seq        = rec.seq;
  s_valid_addr = target;
  memcpy(&s_params, p, sizeof(fp_params_t));
  s_from_flash = 1U;

  return 1U;
}

/* ---------------- 对外接口 ---------------- */

void FlashParam_FillDefault(fp_params_t *out)
{
  if (out == NULL)
  {
    return;
  }

  out->device_id     = 1U;
  out->report_ms     = 2000U;
  out->temp_high_x10 = 350;        /* 35.0 ℃ */
  out->humi_high_x10 = 800;        /* 80.0 % */
  memset(out->station, 0, sizeof(out->station));
  memcpy(out->station, "NODE01", 6U);
}

uint8_t FlashParam_Init(void)
{
  fp_record_t rec_a;
  fp_record_t rec_b;
  uint8_t  ok_a;
  uint8_t  ok_b;
  uint32_t chosen = 0U;      /* 0 = 没有有效记录；否则是选中的那一页地址 */

  s_seq        = 0U;
  s_valid_addr = 0U;
  s_from_flash = 0U;

  ok_a = fp_slot_read(FP_SLOT_A_ADDR, &rec_a, NULL);
  ok_b = fp_slot_read(FP_SLOT_B_ADDR, &rec_b, NULL);

  if ((ok_a != 0U) && (ok_b != 0U))
  {
    /* 两页都有效：取 seq 大的那条（最后写进去的那条） */
    chosen = (rec_b.seq > rec_a.seq) ? FP_SLOT_B_ADDR : FP_SLOT_A_ADDR;
  }
  else if (ok_a != 0U)
  {
    chosen = FP_SLOT_A_ADDR;
  }
  else if (ok_b != 0U)
  {
    chosen = FP_SLOT_B_ADDR;
  }
  else
  {
    chosen = 0U;
  }

  if (chosen != 0U)
  {
    const fp_record_t *rec = (chosen == FP_SLOT_A_ADDR) ? &rec_a : &rec_b;

    memcpy(&s_params, rec->payload, sizeof(fp_params_t));
    s_seq        = rec->seq;
    s_valid_addr = chosen;
    s_from_flash = 1U;
  }
  else
  {
    /* 第一次开机 / 记录损坏：回默认值，但**不主动写 flash**
       （没改过配置就不该消耗一次擦写寿命） */
    FlashParam_FillDefault(&s_params);
  }

  printf("[FP] %s\r\n", (s_from_flash != 0U) ? "loaded from flash" : "no record, use default");

  return s_from_flash;
}

const fp_params_t *FlashParam_Get(void)
{
  return &s_params;
}

uint8_t FlashParam_Set(const fp_params_t *p)
{
  if (p == NULL)
  {
    return 0U;
  }

  return fp_save(p);
}

uint8_t FlashParam_ResetToDefault(void)
{
  fp_params_t def;

  FlashParam_FillDefault(&def);

  return fp_save(&def);
}

void FlashParam_Print(void)
{
  const fp_params_t *p = &s_params;
  int32_t t_int = (int32_t)p->temp_high_x10 / 10;
  int32_t t_dec = (int32_t)p->temp_high_x10 % 10;
  int32_t h_int = (int32_t)p->humi_high_x10 / 10;
  int32_t h_dec = (int32_t)p->humi_high_x10 % 10;

  if (t_dec < 0) { t_dec = -t_dec; }
  if (h_dec < 0) { h_dec = -h_dec; }

  printf("[FP] id=%u period=%ums temp<=%ld.%ld humi<=%ld.%ld station=%s\r\n",
         (unsigned)p->device_id,
         (unsigned)p->report_ms,
         (long)t_int, (long)t_dec,
         (long)h_int, (long)h_dec,
         p->station);
}
