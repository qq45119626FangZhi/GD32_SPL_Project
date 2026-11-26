#ifndef APP_CFG_H
#define APP_CFG_H

#include "stm32f10x.h"

/*
 * 运行期参数 + 内部 Flash 掉电保存（需求文档 §二.3 / §五.3）
 *
 * 存放位置：芯片内部 Flash 的最后一页（按 0x1FFFF7E0 读出的容量动态计算，
 *           C8T6 为 0x0800FC00，1KB 一页），不占用程序区。
 * 校验：magic + version + CRC16，任一不符 → 整页当无效，回落到编译期默认值。
 *
 * 所有参数都有取值范围校验，防止串口命令把门限写反（湿门限必须大于干门限）。
 * 默认值 = 2026-11-19 已验收固件里那组宏，因此"不保存"时行为与之前完全一致。
 *
 * 版本记录：
 *   v1 = 初版（R/L/P1/P5/DW/WL/WH/ALARM），结构体末字节是 reserved；
 *   v2 = 2026-11-19 把 reserved 改作 beep（§二.3「蜂鸣器开关」）。
 *        布局与 v1 完全相同（只改语义），v1 数据可直接通过 CRC 校验，
 *        载入时把 beep 强制为 1（v1 的 reserved 恒为 0，不能当成"关蜂鸣"）。
 */

/* 可配置项（顺序固定，与串口命令的 key 无关） */
typedef enum {
    APP_CFG_R_MOHM = 0,      /* 单位长度电阻，mΩ/m（100 = 0.100Ω/m） */
    APP_CFG_LEN_M,           /* 线缆总长，m */
    APP_CFG_P1_WET_MV,       /* P1 湿门限，mV */
    APP_CFG_P1_DRY_MV,       /* P1 干门限，mV */
    APP_CFG_P5_WET_MV,       /* P5 湿门限，mV */
    APP_CFG_P5_DRY_MV,       /* P5 干门限，mV */
    APP_CFG_DRIVE_MIN_MV,    /* 阶段二：激励链最低电压，mV */
    APP_CFG_WET_LO_MV,       /* 阶段二：水浸区下限，mV */
    APP_CFG_WET_HI_MV,       /* 阶段二：水浸区上限，mV */
    APP_CFG_LINE_ALARM,      /* 阶段二是否联动报警，0/1 */
    APP_CFG_BEEP,            /* 蜂鸣器总开关，0/1（0 = 继电器照常吸合，只是不响） */
    APP_CFG_NUM
} App_CfgItem_t;

/* 落盘结构（必须 2 字节对齐、总长为偶数） */
typedef struct {
    uint16_t magic;
    uint16_t ver;
    uint16_t r_mohm;
    uint16_t len_m;
    uint16_t p1_wet_mv;
    uint16_t p1_dry_mv;
    uint16_t p5_wet_mv;
    uint16_t p5_dry_mv;
    uint16_t drive_min_mv;
    uint16_t wet_lo_mv;
    uint16_t wet_hi_mv;
    uint8_t  line_alarm;
    uint8_t  beep;           /* v2：原 reserved，语义改为蜂鸣器开关，布局不变 */
    uint16_t crc;
} App_Cfg_t;

/* 上电调用一次：读 Flash → 校验 → 无效则用默认值（并打印 [CFG]） */
void App_Cfg_Init(void);

/* 当前生效参数（只读，不要直接改） */
const App_Cfg_t *App_Cfg_Get(void);

/* 是否成功从 Flash 载入（1 = 来自 Flash，0 = 使用默认值） */
uint8_t App_Cfg_IsFromFlash(void);

/* 恢复编译期默认值（不会自动写 Flash，需再调 App_Cfg_Save） */
void App_Cfg_SetDefault(void);

/* 修改一项，带范围校验；返回 1 = 已写入，0 = 越界被拒绝 */
uint8_t App_Cfg_Set(App_CfgItem_t item, uint32_t value);

/* 读取一项的当前值 */
uint32_t App_Cfg_ValueOf(App_CfgItem_t item);

/* 项的短名（用于命令与打印） */
const char *App_Cfg_NameOf(App_CfgItem_t item);

/* 写 Flash（整页擦除 + 逐半字写入）；返回 1 = 成功 */
uint8_t App_Cfg_Save(void);

/* 打印一行 [CFG] 摘要 */
void App_Cfg_Print(void);

#endif /* APP_CFG_H */
