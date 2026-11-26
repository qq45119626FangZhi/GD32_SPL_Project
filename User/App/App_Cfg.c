#include "App_Cfg.h"

#include "stm32f10x_flash.h"

#include <stdio.h>

/* ---------------- 参数 ---------------- */

#define APP_CFG_MAGIC        0x4346U   /* 'CF' */
#define APP_CFG_VER          2U        /* v2：reserved -> beep（布局不变） */
#define APP_CFG_VER_V1       1U        /* 兼容已保存的 v1 数据 */
#define APP_CFG_PAGE_SIZE    1024UL    /* 末页固定 1KB */

/*
 * 编译期默认值 = 2026-11-19 已验收固件里那组宏，
 * 因此 Flash 里没有有效参数时行为与改造前完全一致。
 */
#define APP_CFG_DEF_R_MOHM        100U
#define APP_CFG_DEF_LEN_M         100U
#define APP_CFG_DEF_P1_WET_MV     8U
#define APP_CFG_DEF_P1_DRY_MV     4U
#define APP_CFG_DEF_P5_WET_MV     8U
#define APP_CFG_DEF_P5_DRY_MV     4U
#define APP_CFG_DEF_DRIVE_MIN_MV  1500U
#define APP_CFG_DEF_WET_LO_MV     200U
#define APP_CFG_DEF_WET_HI_MV     3000U
#define APP_CFG_DEF_LINE_ALARM    0U
#define APP_CFG_DEF_BEEP          1U    /* 默认响，与改造前行为一致 */

/* ---------------- 状态 ---------------- */

static App_Cfg_t app_cfg;
static uint8_t   app_cfg_from_flash;

/* ---------------- 内部实现 ---------------- */

/* CRC16（Modbus 多项式 0xA001，初值 0xFFFF） */
static uint16_t App_Cfg_Crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t  b;

    for (i = 0U; i < len; i++) {
        crc ^= (uint16_t)data[i];
        for (b = 0U; b < 8U; b++) {
            if ((crc & 0x0001U) != 0U) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001U);
            } else {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

/* Flash 末页地址：按芯片容量寄存器动态算，避免写死 C8T6 的 64KB */
static uint32_t App_Cfg_FlashAddr(void)
{
    uint16_t kb = *(volatile uint16_t *)0x1FFFF7E0U;

    if ((kb < 32U) || (kb > 1024U)) {
        kb = 64U;                                  /* 读不到就按 64KB 处理 */
    }
    return 0x08000000UL + ((uint32_t)kb * 1024UL) - APP_CFG_PAGE_SIZE;
}

/* 参数合理性校验（防止 Flash 里是别的固件留下的垃圾） */
static uint8_t App_Cfg_Valid(const App_Cfg_t *c)
{
    if ((c->r_mohm == 0U) || (c->r_mohm > 100000U)) {
        return 0U;
    }
    if ((c->len_m == 0U) || (c->len_m > 10000U)) {
        return 0U;
    }
    if ((c->p1_wet_mv <= c->p1_dry_mv) || (c->p5_wet_mv <= c->p5_dry_mv)) {
        return 0U;
    }
    if ((c->p1_wet_mv > 3300U) || (c->p5_wet_mv > 3300U)) {
        return 0U;
    }
    if ((c->drive_min_mv < 100U) || (c->drive_min_mv > 3300U)) {
        return 0U;
    }
    if ((c->wet_lo_mv >= c->wet_hi_mv) || (c->wet_hi_mv > 3400U)) {
        return 0U;
    }
    if (c->line_alarm > 1U) {
        return 0U;
    }
    if (c->beep > 1U) {
        return 0U;
    }
    return 1U;
}

static void App_Cfg_FillDefault(void)
{
    app_cfg.magic        = APP_CFG_MAGIC;
    app_cfg.ver          = APP_CFG_VER;
    app_cfg.r_mohm       = APP_CFG_DEF_R_MOHM;
    app_cfg.len_m        = APP_CFG_DEF_LEN_M;
    app_cfg.p1_wet_mv    = APP_CFG_DEF_P1_WET_MV;
    app_cfg.p1_dry_mv    = APP_CFG_DEF_P1_DRY_MV;
    app_cfg.p5_wet_mv    = APP_CFG_DEF_P5_WET_MV;
    app_cfg.p5_dry_mv    = APP_CFG_DEF_P5_DRY_MV;
    app_cfg.drive_min_mv = APP_CFG_DEF_DRIVE_MIN_MV;
    app_cfg.wet_lo_mv    = APP_CFG_DEF_WET_LO_MV;
    app_cfg.wet_hi_mv    = APP_CFG_DEF_WET_HI_MV;
    app_cfg.line_alarm   = APP_CFG_DEF_LINE_ALARM;
    app_cfg.beep         = APP_CFG_DEF_BEEP;
    app_cfg.crc          = 0U;
}

/* ---------------- 对外接口 ---------------- */

void App_Cfg_Init(void)
{
    const App_Cfg_t *p = (const App_Cfg_t *)App_Cfg_FlashAddr();
    uint16_t crc;
    uint8_t  ok = 1U;

    App_Cfg_FillDefault();
    app_cfg_from_flash = 0U;

    crc = App_Cfg_Crc16((const uint8_t *)p, (uint16_t)(sizeof(App_Cfg_t) - 2U));
    if ((p->magic != APP_CFG_MAGIC) || (p->crc != crc)) {
        ok = 0U;
    }
    if ((p->ver != APP_CFG_VER) && (p->ver != APP_CFG_VER_V1)) {
        ok = 0U;
    }
    if (App_Cfg_Valid(p) == 0U) {
        ok = 0U;
    }

    if (ok != 0U) {
        app_cfg            = *p;
        app_cfg.ver        = APP_CFG_VER;
        app_cfg_from_flash = 1U;

        if (p->ver != APP_CFG_VER) {
            /*
             * v1 的最后一个字节是 reserved（恒 0）。直接当 beep=0 会让"以前能响"的设备
             * 升级后莫名静音，所以迁移时强制回默认值 1；要落盘需再执行一次 SAVE。
             */
            app_cfg.beep = APP_CFG_DEF_BEEP;
            (void)printf("[CFG] v1 -> v2 migrate: BEEP=%u (SAVE to keep)\r\n",
                         (unsigned)app_cfg.beep);
        }
    }

    (void)printf("[CFG] src=%s\r\n", (app_cfg_from_flash != 0U) ? "flash" : "default");
    App_Cfg_Print();
}

const App_Cfg_t *App_Cfg_Get(void)
{
    return &app_cfg;
}

uint8_t App_Cfg_IsFromFlash(void)
{
    return app_cfg_from_flash;
}

void App_Cfg_SetDefault(void)
{
    App_Cfg_FillDefault();
}

const char *App_Cfg_NameOf(App_CfgItem_t item)
{
    switch (item) {
    case APP_CFG_R_MOHM:      return "R";
    case APP_CFG_LEN_M:       return "L";
    case APP_CFG_P1_WET_MV:   return "P1W";
    case APP_CFG_P1_DRY_MV:   return "P1D";
    case APP_CFG_P5_WET_MV:   return "P5W";
    case APP_CFG_P5_DRY_MV:   return "P5D";
    case APP_CFG_DRIVE_MIN_MV:return "DW";
    case APP_CFG_WET_LO_MV:   return "WL";
    case APP_CFG_WET_HI_MV:   return "WH";
    case APP_CFG_LINE_ALARM:  return "ALARM";
    case APP_CFG_BEEP:        return "BEEP";
    default:                  return "?";
    }
}

uint32_t App_Cfg_ValueOf(App_CfgItem_t item)
{
    switch (item) {
    case APP_CFG_R_MOHM:      return app_cfg.r_mohm;
    case APP_CFG_LEN_M:       return app_cfg.len_m;
    case APP_CFG_P1_WET_MV:   return app_cfg.p1_wet_mv;
    case APP_CFG_P1_DRY_MV:   return app_cfg.p1_dry_mv;
    case APP_CFG_P5_WET_MV:   return app_cfg.p5_wet_mv;
    case APP_CFG_P5_DRY_MV:   return app_cfg.p5_dry_mv;
    case APP_CFG_DRIVE_MIN_MV:return app_cfg.drive_min_mv;
    case APP_CFG_WET_LO_MV:   return app_cfg.wet_lo_mv;
    case APP_CFG_WET_HI_MV:   return app_cfg.wet_hi_mv;
    case APP_CFG_LINE_ALARM:  return app_cfg.line_alarm;
    case APP_CFG_BEEP:        return app_cfg.beep;
    default:                  return 0UL;
    }
}

uint8_t App_Cfg_Set(App_CfgItem_t item, uint32_t value)
{
    switch (item) {
    case APP_CFG_R_MOHM:
        if ((value < 1UL) || (value > 100000UL)) {
            return 0U;
        }
        app_cfg.r_mohm = (uint16_t)value;
        break;

    case APP_CFG_LEN_M:
        if ((value < 1UL) || (value > 10000UL)) {
            return 0U;
        }
        app_cfg.len_m = (uint16_t)value;
        break;

    case APP_CFG_P1_WET_MV:
        if ((value < 1UL) || (value > 3300UL) || (value <= app_cfg.p1_dry_mv)) {
            return 0U;
        }
        app_cfg.p1_wet_mv = (uint16_t)value;
        break;

    case APP_CFG_P1_DRY_MV:
        if ((value > 3300UL) || (value >= app_cfg.p1_wet_mv)) {
            return 0U;
        }
        app_cfg.p1_dry_mv = (uint16_t)value;
        break;

    case APP_CFG_P5_WET_MV:
        if ((value < 1UL) || (value > 3300UL) || (value <= app_cfg.p5_dry_mv)) {
            return 0U;
        }
        app_cfg.p5_wet_mv = (uint16_t)value;
        break;

    case APP_CFG_P5_DRY_MV:
        if ((value > 3300UL) || (value >= app_cfg.p5_wet_mv)) {
            return 0U;
        }
        app_cfg.p5_dry_mv = (uint16_t)value;
        break;

    case APP_CFG_DRIVE_MIN_MV:
        if ((value < 100UL) || (value > 3300UL)) {
            return 0U;
        }
        app_cfg.drive_min_mv = (uint16_t)value;
        break;

    case APP_CFG_WET_LO_MV:
        if ((value < 10UL) || (value >= app_cfg.wet_hi_mv)) {
            return 0U;
        }
        app_cfg.wet_lo_mv = (uint16_t)value;
        break;

    case APP_CFG_WET_HI_MV:
        if ((value <= app_cfg.wet_lo_mv) || (value > 3400UL)) {
            return 0U;
        }
        app_cfg.wet_hi_mv = (uint16_t)value;
        break;

    case APP_CFG_LINE_ALARM:
        if (value > 1UL) {
            return 0U;
        }
        app_cfg.line_alarm = (uint8_t)value;
        break;

    case APP_CFG_BEEP:
        if (value > 1UL) {
            return 0U;
        }
        app_cfg.beep = (uint8_t)value;
        break;

    default:
        return 0U;
    }
    return 1U;
}

uint8_t App_Cfg_Save(void)
{
    const uint16_t *src;
    uint32_t addr = App_Cfg_FlashAddr();
    uint16_t i;
    uint16_t words = (uint16_t)(sizeof(App_Cfg_t) / 2U);
    uint8_t  ok = 1U;

    app_cfg.magic = APP_CFG_MAGIC;
    app_cfg.ver   = APP_CFG_VER;
    app_cfg.crc   = App_Cfg_Crc16((const uint8_t *)&app_cfg,
                                  (uint16_t)(sizeof(App_Cfg_t) - 2U));

    src = (const uint16_t *)&app_cfg;

    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);

    if (FLASH_ErasePage(addr) != FLASH_COMPLETE) {
        ok = 0U;
    }
    if (ok != 0U) {
        for (i = 0U; i < words; i++) {
            if (FLASH_ProgramHalfWord(addr + ((uint32_t)i * 2UL), src[i]) != FLASH_COMPLETE) {
                ok = 0U;
                break;
            }
        }
    }
    FLASH_Lock();

    if (ok != 0U) {
        /* 回读校验 */
        const App_Cfg_t *p = (const App_Cfg_t *)addr;
        if ((p->magic != APP_CFG_MAGIC) || (p->ver != APP_CFG_VER) ||
            (p->crc != App_Cfg_Crc16((const uint8_t *)p,
                                     (uint16_t)(sizeof(App_Cfg_t) - 2U)))) {
            ok = 0U;
        } else {
            app_cfg_from_flash = 1U;
        }
    }

    (void)printf("[CFG] save %s @0x%08lX\r\n", (ok != 0U) ? "OK" : "FAILED",
                 (unsigned long)addr);
    return ok;
}

void App_Cfg_Print(void)
{
    (void)printf("[CFG] R=%lumohm/m L=%lum | P1 %lu/%lumV P5 %lu/%lumV | "
                 "drive>=%lumV wet %lu..%lumV | alarm=%u beep=%u\r\n",
                 (unsigned long)app_cfg.r_mohm,
                 (unsigned long)app_cfg.len_m,
                 (unsigned long)app_cfg.p1_wet_mv,
                 (unsigned long)app_cfg.p1_dry_mv,
                 (unsigned long)app_cfg.p5_wet_mv,
                 (unsigned long)app_cfg.p5_dry_mv,
                 (unsigned long)app_cfg.drive_min_mv,
                 (unsigned long)app_cfg.wet_lo_mv,
                 (unsigned long)app_cfg.wet_hi_mv,
                 (unsigned)app_cfg.line_alarm,
                 (unsigned)app_cfg.beep);
}
