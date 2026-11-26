#include "App_Detect.h"

#include "App_Cfg.h"
#include "App_Cmd.h"

#include "Dri_Mux.h"
#include "Dri_Adc.h"
#include "Int_Sgm58031.h"
#include "Dri_Gpio.h"
#include "Int_Oled.h"
#include "Dri_Bezz.h"
#include "Dri_Relay.h"
#include "Dri_Uart485.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdio.h>

/* ---------------- 参数 ---------------- */

#define APP_DETECT_TASK_STACK       512U
#define APP_DETECT_TASK_PRIO        2U

/*
 * P1 测量方式（2026-11-19 改成与 P5 对称的四线式，实测定论）：
 *
 *   老方案（激励加绿线、读 1Z = YELLOW）在外部 ADC 下检不出来：
 *     老的"激励"= GREEN 拉地，而 P1 端子是 YELLOW + BLACK，两根线都没有 3V3 源；
 *     短接/泡水只是把两个浮空节点连在一起，读数仍是 ADC 输入偏置（raw≈250），
 *     所以"干燥短接不响、泡水也不响"。
 *
 *   现方案（和 P5 完全对称，3V3 加在一根线、4k 下拉加在另一根线，读被下拉的那根）：
 *     3V3 --R16 100Ω-- YELLOW --[R水]-- BLACK --4k-- GND
 *     V(BLACK 节点) = 3.3 × 4k / (4.1k + R水)     -> 2Z / ADC1 / AIN1
 *       干燥（R水=∞）-> 0mV ；短接（R水≈0）-> 3.22V ；泡水（100k）-> 127mV
 *     V(YELLOW 节点) ≈ 3.3V 基本不变（1Z，只当激励自检用）
 *
 *   判据改用 mV（内部/外部 ADC 通用）：湿 >= 8mV、干 <= 4mV。
 *   内部 ADC 回退时 mv 由 raw 换算（0.8mV/LSB），8/4mV 与老门限 10/6 raw 等价。
 */
#define APP_DETECT_P1_PAIR          DRI_MUX_PAIR_YEL_BLK    /* ch0：YELLOW -> 1Z，BLACK -> 2Z */
#define APP_DETECT_P1_DRIVE         ((uint8_t)(DRI_MUX_DRIVE_YELLOW | DRI_MUX_DRIVE_BLACK))
#define APP_DETECT_P1_NODE          1U                      /* 采 2Z / ADC1 / AIN1（BLACK 节点） */
/* P1 判据门限（默认 8/4mV）已移到运行期参数 App_Cfg：串口 SET P1W/P1D 改，SAVE 掉电保存 */

/*
 * P5 通道（2026-11-19 重新启用，改走 ch2 + 2Z 节点，用外部 ADC 的高分辨率）：
 *   端子 = P5 pin1 红线（RED 网络）+ pin2 黑线（GREEN 网络）
 *   注意 P5 的“黑线”接的是 GREEN 网络，与 P1 的黑线（BLACK 网络）不是同一根线。
 *
 *   接线事实（原理图 + 实测）：
 *     RED  —— SW1(1E=PB4) 闭合时经 R16 100Ω 接 3V3        = 3V3 激励线
 *     GREEN—— SW3(3E=PA15) 闭合时经 节点A + R11 3.9k + R12 100Ω ≈ 4k 下拉到地
 *     ch1（PB6=1,PB7=0）：1Z ← GREEN(1Y1)   ；2Z ← YELLOW(2Y1)
 *     ch2（PB6=0,PB7=1）：1Z ← RED  (1Y2)   ；2Z ← GREEN (2Y2)
 *
 *   测量模型（湿了才有分压回路）：
 *     3V3 --R16 100Ω-- RED --[R水]-- GREEN --4k-- GND
 *     V(GREEN 节点) = 3.3 × 4k / (4.1k + R水)
 *       R水=10k -> 0.936V ；100k -> 127mV ；1M -> 13mV ；干燥 -> 0V
 *
 *   ⚠️ 为什么用 ch1 而不是 ch2（2026-11-19 实测定论）：
 *      · ch2 读 2Z(GREEN) 时读数一直饱和（±2.048V 档也到 2047mV），而同一轮
 *        ch2 读 1Z(RED) 稳定 3178mV、ch1 读 2Z(YELLOW) 稳定 4087 —— 说明
 *        4052 的 2Y2/R27 那条 GREEN→2Z 支路不通，RED→1Z、GREEN→1Z 都是通的。
 *      · ch1 把 GREEN 送到 1Z，V8 实测 1raw（≈0.8mV）= GREEN 的 4k 下拉确实有效。
 *      所以 P5 改走 ch1 + 1Z：既避开通不了的 2Y2 支路，又直接量到随水变化的 GREEN 节点。
 *
 *   门限单位是 mV（不是 raw）：湿 >= 8mV、干 <= 4mV（回差 4mV）。
 *   老方案（内部 ADC，0.8mV/LSB + ch3）在 MΩ 级水阻下只剩十几 mV，实测 0~2 读不出来；
 *   现在 SGM58031 + PGA（1LSB≈62.5µV）判据直接用 mV，不再压回 12 位等效值。
 */
#define APP_DETECT_P5_PAIR          DRI_MUX_PAIR_GRN_YEL    /* ch1：GREEN -> 1Z（可测），YELLOW -> 2Z */
#define APP_DETECT_P5_DRIVE         ((uint8_t)(DRI_MUX_DRIVE_RED | DRI_MUX_DRIVE_GREEN))
#define APP_DETECT_P5_NODE          0U                      /* 采 1Z / ADC0 / AIN0（GREEN 节点） */
/* P5 判据门限（默认 8/4mV）同样在 App_Cfg：串口 SET P5W/P5D */

/*
 * P5 总开关：
 *   0 = 完全不测 P5：不驱动 RED、不打 [P5] 日志、OLED 显示 "P5 NOT USED"
 *   1 = 测 P5（ch2 + RED3V3 + GREEN 拉地，采 2Z，测完泄放 RED）
 * 2026-11-18 曾因"投水仍读 0~2"暂停；2026-11-19 改走外部 ADC 高增益后重新启用。
 */
#define APP_DETECT_P5_ENABLE        1U

/*
 * P5 是否参与报警（蜂鸣器 + 继电器）：
 *   0 = 只测量/显示/打印 [P5]，不联动报警
 *   1 = P5 判湿也拉响蜂鸣器
 * 2026-11-19 实测干态基线 grn=0mV / red=3295mV（P1 246raw 同时正常），
 * 门限 8/4mV 有足够余量，故置 1。
 * ⚠️ 换线/改端子后若 grn 干态又跳到 2000mV 以上（端子红黑低阻、或探头线短路），
 *    会立刻误报 —— 那时先把这里改回 0，再用万用表查端子。
 */
#define APP_DETECT_P5_ALARM_ENABLE  1U

/* ---------------- ADC 来源（2026-11-19 用户要求） ---------------- */
/*
 * 1 = 全部走外部 ADC（SGM58031，16 位 + PGA，I2C 与 OLED 共用 PB1/PB2），
 *     内部 ADC（PA1/PA2）不初始化，即"禁用内部 ADC"。
 * 0 = 走内部 ADC（PA1/PA2，12 位）。
 * 外部 ADC 上电探测失败时自动退回内部 ADC（保证不漏报），
 * 想强制只用外部 ADC 就把 APP_DETECT_ADC_EXT_FALLBACK 置 0。
 */
#define APP_DETECT_ADC_EXT          1U
#define APP_DETECT_ADC_EXT_FALLBACK 1U

/*
 * 两个端口各自独立的 PGA 档位：
 *   P1 节点可能被激励顶到 3.3V -> 用 ±4.096V；
 *   P5 的 2Z（GREEN 节点）实测干态就已经 >1.0V（±1.024V 档饱和在 1023mV），
 *   所以先用 ±2.048V（1LSB≈62.5µV，仍远好于内部 ADC 的 800µV）。
 *   干态基线确认后再按实际幅度收紧档位（越小分辨率越高）。
 * 两者分别配置，互不影响。
 */
#define APP_DETECT_P1_PGA           INT_SGM58031_PGA_4096
#define APP_DETECT_P5_PGA           INT_SGM58031_PGA_2048

/* 激励保持窗口（实测：干 2~3，泡水 13~14 时的最佳点） */
#define APP_DETECT_WINDOW_MS        300U

/* 主动泄放：节点高阻，关断激励后电荷没有对地通路，必须先拉低 */
#define APP_DETECT_DRAIN1_MS        20U
#define APP_DETECT_DRAIN2_MS        10U

#define APP_DETECT_ADC_TIMEOUT_MS   10U

/* 报警节奏：浸水时 响 100ms / 停 ≈1s 循环；未浸水立即静音 */
#define APP_DETECT_BEEP_ON_MS       100U
#define APP_DETECT_CYCLE_MS         1000U

/*
 * OLED 显示（E 项，2026-11-19 用户改版要求）：
 *   - 一屏 8 行（page 0~7，一行一页，不隔行、不折行），21 字符宽；
 *   - 屏 1 = 主屏：把核心检测/状态数据全部塞进这 8 行；
 *   - 屏 2 = 扩展屏：放 8 行放不下的内容（V1~V10 电压等）；
 *   - 两屏按时间轮换，以后新增数据继续往扩展屏加（或把 PAGE_NUM 加 3 再加一屏）。
 *   - 2026-11-20：按用户要求暂时只显示屏 1（PAGE_ENABLE=0）；屏 2 代码保留，
 *     改回 1 即恢复每 2s 轮换。
 */
#define APP_DETECT_OLED_PAGE_ENABLE 0U
#define APP_DETECT_OLED_PAGE_MS     2000U
#define APP_DETECT_OLED_PAGE_NUM    2U

/*
 * RS485 实时上报（B 项，2026-11-19）：
 *   1 = 每轮向 USART3（PB10/PB11 -> MAX13487E）发两行 ASCII：
 *         $LD,<P1湿>,<P1mV>,<P5湿>,<P5mV>,<断线>,<水浸>,<L1dm>,<EXC>
 *         $VS,<V1>,<V2>,...,<V10>   （单位 mV）
 *   0 = 只初始化、不发送。
 * 9600 8N1 下每轮约 90 字节（≈94ms 阻塞），对 1s 检测周期无影响。
 */
#define APP_DETECT_RS485_ENABLE     1U

/* 上电前几轮只测量不判定（冷启动残余电荷会让首轮虚高） */
#define APP_DETECT_STARTUP_SKIP     2U

/*
 * V1~V10 十点电压扫描（需求文档 §二阶段一 / §四电压总表，R2）：
 *   1 = 在 P1 循环的空闲延时里，每 APP_DETECT_VSCAN_PERIOD_MS 扫一轮并打印 [VS]；
 *   0 = 关闭。
 * 只读电压、不做任何判定，也不改变 P1 的通道/激励/时序/门限/报警节奏。
 */
#define APP_DETECT_VSCAN_ENABLE     1U
#define APP_DETECT_VSCAN_PERIOD_MS  2000U   /* 扫描周期（用户要求 2s 一次） */
#define APP_DETECT_VSCAN_SETTLE_MS  20U     /* 每次切换后的稳定延时（文档要求 >10ms） */
#define APP_DETECT_VSCAN_DRAIN_MS   10U     /* 每步前把 PA1 拉低 10ms，清掉上一步残压 */
#define APP_DETECT_VSCAN_NUM        10U     /* V1~V10 */
#define APP_DETECT_VSCAN_CHUNK_MS   50U     /* 空闲延时切片，用于按周期插入扫描 */

/*
 * 读数稳定性门限（原始 ADC 值）：
 * 检测线悬空时，4052 公共端没有直流回路，读数会被 ADC 采样电荷带跑，
 * 同一测点两轮之间可以 0 <-> 4095 来回跳（实测）。这类值不能当电压用，
 * 也不能拿去做判定。两轮同点最大差值 > 此门限即判"不稳定"，本轮判据作废。
 */
#define APP_DETECT_VSCAN_STABLE_RAW 300U

/*
 * 逐点稳定性门限（mV）：同一测点两轮差 <= 此值才认为该点可当电压用。
 * 300 raw ≈ 240mV，与上面的 raw 门限等价；用于辅助差分判据（默认关闭）。
 */
#define APP_DETECT_VSCAN_STABLE_MV  240U

/*
 * 阶段二：断线 / 水浸 / 定位判据（需求文档 §三 核心功能逻辑、§四 电压总表）
 *   1 = 每轮 V1~V10 扫描后按表格计算判据，打印 [LN] 行，并联动蜂鸣器/继电器；
 *   0 = 只打印电压（[VS]），不做任何判定。
 */
#define APP_DETECT_LINE_ENABLE      1U

/*
 * ---------------- 阶段二判据：全部 mV 口径（2026-11-19 改造，A 项） ----------------
 * 原判据用的是内部 ADC 的 raw 门限（200/20/3800），在外部 SGM58031 下：
 *   ① raw 要经过 12 位压缩（0.8mV/LSB），P5 那种十几 mV 的小信号直接丢精度；
 *   ② AIN0/AIN1 两个通道的输入偏置不同，同一对浮空节点能差 1000~3000 raw，
 *      V1≈V2 / V3≈V4 的差分判据必然误判断线 → 拉响蜂鸣器 + 吸合继电器。
 * 所以现在统一按 mV 判定，并把断线判据改成"绝对电压"而不是"两通道相等"。
 *
 * 断线判据的现实能力（必须知道）：
 *   · 4052/4066/激励电源全在板内，PA1/PA2 测的都是板内节点；
 *   · 线缆某一芯在远端断掉，板内该网络仍被 3V3 顶住 → 单端测量测不出来；
 *   · 能可靠测出的是"激励链故障"：V2(黄/ch0 1Z)、V4(红/ch2 1Z) 本来应≈3.3V，
 *     掉到 <1500mV 说明 4066 某一路没闭合 / R16 断 / 4052 通道没切换；
 *   · V1(V2 的配对点=黑) 与 V3(绿) 在 4052 的 2Y2/R27 支路上（实机不通），
 *     它们的差分判据只在"线缆远端短接"的工装下才有意义，故做成可选开关。
 */
/* 激励链门限（默认 1500mV）在水浸区间（默认 200..3000mV）同样已移到 App_Cfg：DW / WL / WH */
#define APP_DETECT_LINE_BREAK_DIFF_MV   200L    /* 辅助差分：两配对点相差 >200mV 判断线 */
#define APP_DETECT_LINE_BREAK_LOW_MV    20L     /* <20mV 视为 0V */
#define APP_DETECT_LINE_BREAK_CONFIRM   2U      /* 连续 N 轮成立才置断线，抗单次抖动 */

/*
 * 辅助差分判据（V1 vs V2、V3 vs V4）：
 *   0 = 关闭（默认）。本板 V3 所在的 2Y2/R27 支路实测不通，开了必误报；
 *   1 = 只在"该点两轮稳定"时才参与，且仍受 LINE_ALARM_ENABLE 约束。
 */
#define APP_DETECT_LINE_AUX_DIFF_ENABLE 0U

/* 水浸区间（默认 200..3000mV）见 App_Cfg 的 WL / WH，这里不再定义 */

/*
 * 阶段二是否参与蜂鸣器 / 继电器联动 ── 已改为运行期参数（2026-11-19 D 项）：
 *   App_Cfg 的 ALARM（默认 0）→ 串口 `SET ALARM 1` 立即生效，`SAVE` 掉电保存。
 *   0 = 只判定 + 打印 + OLED 显示；1 = 断线/水浸也拉响蜂鸣器并吸合继电器 PB14。
 */

/* 定位参数 r（mΩ/m）与 L（m）见 App_Cfg 的 R / L，默认 100 / 100 */

/* 定位状态（对外查询用） */
#define APP_DETECT_WET_DRY      0U
#define APP_DETECT_WET_WET      1U
#define APP_DETECT_WET_UNKNOWN  2U

/* 定位无效标记（分母≈0 / 未水浸 / 采样失败时填入） */
#define APP_DETECT_L1_INVALID   (-2147483647L)

/* 需要“测完把 RED 上的 3V3 泄放掉”的功能：P5 / V 扫描任一开启时 */
#if ((APP_DETECT_P5_ENABLE != 0U) || (APP_DETECT_VSCAN_ENABLE != 0U))
#define APP_DETECT_NEED_BLEED       1U
#else
#define APP_DETECT_NEED_BLEED       0U
#endif

/* ---------------- 状态 ---------------- */
static volatile uint8_t  app_detect_ok;      /* P1 采样是否成功 */
static volatile uint16_t app_detect_raw;     /* P1 原始 ADC 值 */
static volatile uint32_t app_detect_mv;      /* P1 电压 mV */
static volatile uint8_t  app_detect_leak;    /* P1 判定（1 = 漏水） */

static volatile uint8_t  app_detect_p5ok;    /* P5 采样是否成功 */
static volatile uint16_t app_detect_p5raw;   /* P5 原始 ADC 值（12 位等效，仅参考） */
static volatile uint32_t app_detect_p5mv;    /* P5 判据量：2Z = GREEN 节点电压 mV */
static volatile uint8_t  app_detect_p5leak;  /* P5 判定（1 = 漏水） */

/* V1~V10 最近一轮扫描结果（v[0]~v[9] 对应 V1~V10） */
static volatile uint16_t app_detect_v[APP_DETECT_VSCAN_NUM];
static volatile uint32_t app_detect_v_mv[APP_DETECT_VSCAN_NUM];  /* 同一点的 mV（判据用这个） */
static volatile uint16_t app_detect_v_pjit[APP_DETECT_VSCAN_NUM];/* 逐点两轮差（mV），0 = 首轮 */
static volatile uint8_t  app_detect_v_ok;
static volatile uint8_t  app_detect_v_stable;   /* 1 = 两轮一致，读数可信 */
static volatile uint16_t app_detect_v_jitter;   /* 两轮同点最大差值（原始 ADC） */

/* 阶段二判据结果 */
static volatile uint8_t  app_line_break;     /* 1 = 断线 */
static volatile uint8_t  app_line_wet;       /* APP_DETECT_WET_xxx */
static volatile int32_t  app_line_va1b1_mv;  /* V9 - V10 */
static volatile int32_t  app_line_va2b2_mv;  /* V5 - V6 */
static volatile int32_t  app_line_l1_dm;     /* 定位距离，单位 0.1m；APP_DETECT_L1_INVALID = 无效 */
static volatile uint8_t  app_line_brk_cnt;   /* 断线连续确认计数（抗单次抖动） */
static volatile uint8_t  app_line_exc;       /* 本轮的激励链异常位图（未确认，OLED 显示用） */

/* ---------------- 内部实现 ---------------- */

/* 运行期 ADC 来源：1 = 外部 ADC（SGM58031），0 = 内部 ADC（PA1/PA2） */
static uint8_t app_detect_use_ext;

/*
 * 读当前 4052 通道上的一个节点，同时给出两种口径：
 *   raw = 12 位等效原始值（0~4095 对应 0~3.3V），给沿用 raw 门限的调用方；
 *   mv  = 电压 mV，给需要"毫伏级小信号"的 P5 用（外部 ADC 的 16 位精度只在这里不被截断）。
 *   node = 0 -> 1Z / ADC0（外部 AIN0、内部 PA1）
 *   node = 1 -> 2Z / ADC1（外部 AIN1、内部 PA2）
 * pga 只在外部 ADC 生效：P1 用 ±4.096V，P5 用 ±1.024V。
 * raw / mv 任一可传 NULL 表示不需要。
 */
static uint8_t App_Detect_SampleNodeMv(uint8_t node, uint8_t pga,
                                       uint16_t *raw, uint32_t *mv)
{
#if (APP_DETECT_ADC_EXT != 0U)
    if (app_detect_use_ext != 0U) {
        int32_t v;

        if (Int_Sgm58031_ReadSeMv(node, pga, &v) == 0U) {
            return 0U;
        }
        if (raw != 0) {
            *raw = Dri_Adc_MilliVoltToRaw(v);
        }
        if (mv != 0) {
            *mv = (v > 0L) ? (uint32_t)v : 0UL;
        }
        return 1U;
    }
#else
    (void)pga;
#endif

    {
        uint16_t r = 0U;

        if (Dri_Adc_ReadCh((node == 0U) ? DRI_ADC_CH_A0 : DRI_ADC_CH_A1,
                           &r, APP_DETECT_ADC_TIMEOUT_MS) != DRI_ADC_OK) {
            return 0U;
        }
        if (raw != 0) {
            *raw = r;
        }
        if (mv != 0) {
            *mv = Dri_Adc_ToMilliVolt(r);
        }
    }
    return 1U;
}

/* 只要 raw 的旧接口（P1 / V 扫描 / 矩阵诊断沿用） */
static uint8_t App_Detect_SampleNode(uint8_t node, uint8_t pga, uint16_t *raw)
{
    return App_Detect_SampleNodeMv(node, pga, raw, 0);
}

/*
 * 泄放：4052 的公共端直接连 PA1/PA2，测哪个节点就泄放哪个脚。
 * node = 0 -> 泄放 PA1（1Z）；node = 1 -> 泄放 PA2（2Z）。
 */
static void App_Detect_Drain(uint8_t pair, uint8_t node)
{
    uint16_t dummy;

    Dri_Mux_SetDrive(DRI_MUX_DRIVE_NONE);
    Dri_Mux_SelectPair(pair);

    if (node == 0U) {
        Dri_Adc_DrainPa1(APP_DETECT_DRAIN1_MS);
    } else {
        Dri_Adc_DrainPa2(APP_DETECT_DRAIN1_MS);
    }

    /*
     * 空读只是为了刷新内部 ADC 的采样电容；外部 ADC 每次都是独立转换，
     * 不需要这一步（也就不必多花一次 ~8ms 的转换时间）。
     */
    if (app_detect_use_ext == 0U) {
        (void)App_Detect_SampleNode(node, APP_DETECT_P1_PGA, &dummy);
    }

    if (node == 0U) {
        Dri_Adc_DrainPa1(APP_DETECT_DRAIN2_MS);
    } else {
        Dri_Adc_DrainPa2(APP_DETECT_DRAIN2_MS);
    }
}

#if (APP_DETECT_NEED_BLEED != 0U)
/*
 * 测完把 RED 线上残留的 3V3 放掉。
 * RED 只经 R16 100Ω 接到 3V3（SW1 闭合时），SW1 一断就成了悬空高阻节点，
 * 电荷能保持很久；下一轮 P1 测 YELLOW 时，水会把 RED 的 3.3V 耦合到 YELLOW
 * 上，让 P1 在自身干燥时也报漏水（破坏已验收的 P1 行为）。
 * 这里把 4052 选回 ch2（1Z -> 1Y2 -> R26 2k -> RED），再把 PA1 拉低 10ms，
 * 等于通过 2kΩ 把 RED 拽回 0V。
 */
static void App_Detect_BleedRed(void)
{
    Dri_Mux_SetDrive(DRI_MUX_DRIVE_NONE);
    Dri_Mux_SelectPair(DRI_MUX_PAIR_RED_GRN);
    Dri_Adc_DrainPa1(APP_DETECT_DRAIN2_MS);
}
#endif /* APP_DETECT_NEED_BLEED */

#if (APP_DETECT_LINE_ENABLE != 0U)
/* ---------------- 阶段二：断线 / 水浸 / 定位 ---------------- */

/*
 * 水浸定位距离（需求文档 §三.3）：
 *   VA2B2 = V5 - V6 ，VA1B1 = V9 - V10
 *   L1 = 1/(2r) * [ rL + 4000*(VA1B1/(VA1B1-3.3)) - 4000*(VA2B2/(VA2B2-3.3)) ]
 * 单位：输入 mV，输出 0.1m。返回 0 表示分母接近 0（电极开路/短路），本轮定位无效。
 */
static uint8_t App_Detect_CalcL1(int32_t va1b1_mv, int32_t va2b2_mv, int32_t *l1_dm)
{
    const App_Cfg_t *cfg = App_Cfg_Get();      /* r / L 可串口改并掉电保存 */
    float v1 = (float)va1b1_mv / 1000.0f;
    float v2 = (float)va2b2_mv / 1000.0f;
    float d1 = v1 - 3.3f;
    float d2 = v2 - 3.3f;
    float r  = (float)cfg->r_mohm / 1000.0f;
    float L  = (float)cfg->len_m;
    float l1;

    if ((d1 > -0.10f) && (d1 < 0.10f)) {
        return 0U;                          /* 分母≈0，公式发散 */
    }
    if ((d2 > -0.10f) && (d2 < 0.10f)) {
        return 0U;
    }

    l1 = (1.0f / (2.0f * r)) * (r * L
                                + 4000.0f * (v1 / d1)
                                - 4000.0f * (v2 / d2));

    /* 四舍五入到 0.1m（直接截断会因为 0.1 的浮点误差少 1） */
    l1 = l1 * 10.0f;
    *l1_dm = (int32_t)((l1 >= 0.0f) ? (l1 + 0.5f) : (l1 - 0.5f));
    return 1U;
}

/*
 * 用一轮 V1~V10 的 mV 结果做阶段二判定（2026-11-19 A 项改造：全 mV 口径）：
 *
 *   断线 brk（位图，连续 APP_DETECT_LINE_BREAK_CONFIRM 轮才置位）：
 *     bit0 = V2(黄/ch0 1Z) < DRIVE_MIN → 黄线激励链异常
 *            （4066 SW2/PB3、R16 100Ω、R24 2k、4052 1Y0 任一不通）
 *     bit1 = V4(红/ch2 1Z) < DRIVE_MIN → 红线激励链异常
 *            （4066 SW1/PB4、R16 100Ω、R26 2k、4052 1Y2 任一不通）
 *     bit2/bit3 = 辅助差分（V1↔V2、V3↔V4），默认关闭，见 AUX_DIFF_ENABLE
 *
 *   水浸 wet：直接采用本轮 P1/P5 的判定（两者都已实机验收，且判据就是本需求的
 *     "水浸"物理量）；V5/V6 的区间归属只作交叉校验打印（wetv），不参与结论——
 *     本硬件 ch1 下 V5/V6 的干燥画像与需求文档（V6≈3.3V 且 V5≈0V）不一致。
 *
 *   定位 L1：仅在水浸成立时按需求 §三.3 公式计算，否则无效。
 *
 * 注意：不再用"整轮稳定"作废判定。干燥时黑/绿节点悬空必然漂移，
 *       旧的全局 stable 门槛会让 [LN] 永远是 invalid，判据等于没跑。
 *       现在只对"真正参与判定的点"看稳定性（见 AUX 分支）。
 */
static void App_Detect_LineCheck(const uint32_t *mv, uint8_t ok, uint8_t stable)
{
    int32_t  va1b1;
    int32_t  va2b2;
    int32_t  l1;
    uint8_t  brk = 0U;
    uint8_t  exc = 0U;                  /* 激励链异常位图（未确认） */
    uint8_t  wet;
    const App_Cfg_t *cfg = App_Cfg_Get();   /* 门限取自运行期参数（可串口改、可掉电保存） */

    (void)stable;                       /* 仅辅助差分判据使用（AUX 关闭时无引用） */

    if (ok == 0U) {
        app_line_break    = 0U;
        app_line_wet      = APP_DETECT_WET_UNKNOWN;
        app_line_va1b1_mv = 0L;
        app_line_va2b2_mv = 0L;
        app_line_l1_dm    = APP_DETECT_L1_INVALID;
        app_line_brk_cnt  = 0U;
        app_line_exc      = 0U;
        return;
    }

    /* 1) 激励链／断线：被 3V3 顶住的线，1Z 上必须真的到 3.3V */
    if ((int32_t)mv[1] < (int32_t)cfg->drive_min_mv) {
        exc |= 0x01U;
    }
    if ((int32_t)mv[3] < (int32_t)cfg->drive_min_mv) {
        exc |= 0x02U;
    }

#if (APP_DETECT_LINE_AUX_DIFF_ENABLE != 0U)
    /*
     * 辅助差分：只有"线缆远端短接/浸水建立回路"时 V1≈V2、V3≈V4 才成立。
     * 干燥时 V1/V3 是悬空节点（逐点差 > STABLE_MV），跳过，避免漂移误判断线。
     */
    if (stable != 0U) {
        if ((app_detect_v_pjit[0] <= APP_DETECT_VSCAN_STABLE_MV) &&
            ((mv[0] < APP_DETECT_LINE_BREAK_LOW_MV) ||
             (((mv[1] >= mv[0]) ? (mv[1] - mv[0]) : (mv[0] - mv[1]))
              > APP_DETECT_LINE_BREAK_DIFF_MV))) {
            exc |= 0x04U;
        }
        if ((app_detect_v_pjit[2] <= APP_DETECT_VSCAN_STABLE_MV) &&
            ((mv[2] < APP_DETECT_LINE_BREAK_LOW_MV) ||
             (((mv[3] >= mv[2]) ? (mv[3] - mv[2]) : (mv[2] - mv[3]))
              > APP_DETECT_LINE_BREAK_DIFF_MV))) {
            exc |= 0x08U;
        }
    }
#endif

    /* 连续 N 轮成立才置位；只要有一轮正常就清零 */
    if (exc != 0U) {
        if (app_line_brk_cnt < APP_DETECT_LINE_BREAK_CONFIRM) {
            app_line_brk_cnt++;
        }
        if (app_line_brk_cnt >= APP_DETECT_LINE_BREAK_CONFIRM) {
            brk = exc;
        }
    } else {
        app_line_brk_cnt = 0U;
    }
    app_line_exc = exc;              /* 未确认的原始位图，OLED 线缆页显示用 */

    /* 2) 水浸：采用 P1/P5 已验收结论（同一个任务里先测 P1/P5，再跑 V 扫描） */
    wet = (((app_detect_leak != 0U) || (app_detect_p5leak != 0U)))
          ? APP_DETECT_WET_WET : APP_DETECT_WET_DRY;

    /* 3) 定位（只有水浸成立才算） */
    va1b1 = (int32_t)mv[8] - (int32_t)mv[9];
    va2b2 = (int32_t)mv[4] - (int32_t)mv[5];

    l1 = APP_DETECT_L1_INVALID;
    if (wet == APP_DETECT_WET_WET) {
        if (App_Detect_CalcL1(va1b1, va2b2, &l1) == 0U) {
            l1 = APP_DETECT_L1_INVALID;
        }
    }

    app_line_break    = brk;
    app_line_wet      = wet;
    app_line_va1b1_mv = va1b1;
    app_line_va2b2_mv = va2b2;
    app_line_l1_dm    = l1;
}

#endif /* APP_DETECT_LINE_ENABLE */

#if (APP_DETECT_VSCAN_ENABLE != 0U)
/*
 * R2：V1~V10 十点电压扫描（严格按需求文档 §四 电压测量总表）
 *
 *   步骤   控制引脚                        4052 通道             读数
 *   ①V1,V2 PB3(YEL)=1 + PB4(RED)=1        ch0 (PB6=0,PB7=0)     A1=V1  A0=V2
 *   ②V3,V4 PB3(YEL)=1 + PB4(RED)=1        ch2 (PB6=0,PB7=1)     A1=V3  A0=V4
 *   ③V5,V6 PB4(RED)=1 + PB5(BLK)=1        ch1 (PB6=1,PB7=0)     A1=V5  A0=V6
 *   ④V7,V8 PB3(YEL)=1 + PA15(GRN)=1       ch1 (PB6=1,PB7=0)     A1=V7  A0=V8
 *   ⑤V9,V10 PB4(RED)=1 + PB5(BLK)=1       ch2 -> A0=V9，再切 ch0 -> A1=V10
 *
 * 每一步：断激励 -> 选通道 -> PA1 拉低泄放 -> 加激励 -> 稳定 20ms -> 真实双通道读取。
 * 只读电压，不做任何断线/水浸判定，测完立刻断激励并泄放 RED 残压。
 */
static void App_Detect_VScanPrep(uint8_t pair, uint8_t drive)
{
    Dri_Mux_SetDrive(DRI_MUX_DRIVE_NONE);
    Dri_Mux_SelectPair(pair);
    Dri_Adc_DrainPa1(APP_DETECT_VSCAN_DRAIN_MS);
    vTaskDelay(pdMS_TO_TICKS(APP_DETECT_VSCAN_SETTLE_MS));

    Dri_Mux_SetDrive(drive);
    vTaskDelay(pdMS_TO_TICKS(APP_DETECT_VSCAN_SETTLE_MS));
}

static void App_Detect_VScanEnd(void)
{
    Dri_Mux_SetDrive(DRI_MUX_DRIVE_NONE);
#if (APP_DETECT_NEED_BLEED != 0U)
    App_Detect_BleedRed();
#endif
}

/*
 * 单步双通道：同一通道组合下同时取 A0=PA1(1Z) 与 A1=PA2(2Z)，
 * 每路同时给出 12 位等效 raw（打印用）与 mV（判据用）。
 * 判据全部走 mV，避免外部 ADC 的 16 位精度被 12 位压缩丢掉。
 */
static uint8_t App_Detect_VScanDual(uint8_t pair, uint8_t drive,
                                    uint16_t *rawA0, uint32_t *mvA0,
                                    uint16_t *rawA1, uint32_t *mvA1)
{
    uint8_t ok = 1U;

    App_Detect_VScanPrep(pair, drive);
    if (App_Detect_SampleNodeMv(0U, APP_DETECT_P1_PGA, rawA0, mvA0) == 0U) {
        ok = 0U;
    }
    if (App_Detect_SampleNodeMv(1U, APP_DETECT_P1_PGA, rawA1, mvA1) == 0U) {
        ok = 0U;
    }
    App_Detect_VScanEnd();

    return ok;
}

static void App_Detect_VScan(void)
{
    uint16_t vraw[APP_DETECT_VSCAN_NUM];    /* vraw[0]~[9] 对应 V1~V10（12 位等效，打印用） */
    uint32_t vmv[APP_DETECT_VSCAN_NUM];     /* 同一点的 mV（判据用） */
    uint16_t pjit[APP_DETECT_VSCAN_NUM];    /* 逐点两轮差（mV） */
    uint16_t a0r = 0U;
    uint16_t a1r = 0U;
    uint32_t a0m = 0UL;
    uint32_t a1m = 0UL;
    uint16_t jitter = 0U;
    uint8_t  ok = 1U;
    uint8_t  stable;
    uint8_t  i;

    for (i = 0U; i < APP_DETECT_VSCAN_NUM; i++) {
        vraw[i] = 0U;
        vmv[i]  = 0UL;
        pjit[i] = 0U;
    }

    /* ① V1(ADC1/PA2) V2(ADC0/PA1)：PB3=1 PB4=1 PB6=0 PB7=0 */
    if (App_Detect_VScanDual(DRI_MUX_PAIR_YEL_BLK,
                             (uint8_t)(DRI_MUX_DRIVE_YELLOW | DRI_MUX_DRIVE_RED),
                             &a0r, &a0m, &a1r, &a1m) != 0U) {
        vraw[1] = a0r;  vmv[1] = a0m;
        vraw[0] = a1r;  vmv[0] = a1m;
    } else {
        ok = 0U;
    }

    /* ② V3(ADC1) V4(ADC0)：PB3=1 PB4=1 PB6=0 PB7=1 */
    if (App_Detect_VScanDual(DRI_MUX_PAIR_RED_GRN,
                             (uint8_t)(DRI_MUX_DRIVE_YELLOW | DRI_MUX_DRIVE_RED),
                             &a0r, &a0m, &a1r, &a1m) != 0U) {
        vraw[3] = a0r;  vmv[3] = a0m;
        vraw[2] = a1r;  vmv[2] = a1m;
    } else {
        ok = 0U;
    }

    /* ③ V5(ADC1) V6(ADC0)：PB4=1 PB5=1 PB6=1 PB7=0 */
    if (App_Detect_VScanDual(DRI_MUX_PAIR_GRN_YEL,
                             (uint8_t)(DRI_MUX_DRIVE_RED | DRI_MUX_DRIVE_BLACK),
                             &a0r, &a0m, &a1r, &a1m) != 0U) {
        vraw[5] = a0r;  vmv[5] = a0m;
        vraw[4] = a1r;  vmv[4] = a1m;
    } else {
        ok = 0U;
    }

    /* ④ V7(ADC1) V8(ADC0)：PB3=1 PA15=1 PB6=1 PB7=0 */
    if (App_Detect_VScanDual(DRI_MUX_PAIR_GRN_YEL,
                             (uint8_t)(DRI_MUX_DRIVE_YELLOW | DRI_MUX_DRIVE_GREEN),
                             &a0r, &a0m, &a1r, &a1m) != 0U) {
        vraw[7] = a0r;  vmv[7] = a0m;
        vraw[6] = a1r;  vmv[6] = a1m;
    } else {
        ok = 0U;
    }

    /* ⑤ V9(ADC0) V10(ADC1)：PB4=1 PB5=1，先 ch2 读 V9，再切 ch0 读 V10 */
    App_Detect_VScanPrep(DRI_MUX_PAIR_RED_GRN,
                         (uint8_t)(DRI_MUX_DRIVE_RED | DRI_MUX_DRIVE_BLACK));
    if (App_Detect_SampleNodeMv(0U, APP_DETECT_P1_PGA, &a0r, &a0m) != 0U) {
        vraw[8] = a0r;  vmv[8] = a0m;
    } else {
        ok = 0U;
    }

    Dri_Mux_SelectPair(DRI_MUX_PAIR_YEL_BLK);
    vTaskDelay(pdMS_TO_TICKS(APP_DETECT_VSCAN_SETTLE_MS));
    if (App_Detect_SampleNodeMv(1U, APP_DETECT_P1_PGA, &a1r, &a1m) != 0U) {
        vraw[9] = a1r;  vmv[9] = a1m;
    } else {
        ok = 0U;
    }

    App_Detect_VScanEnd();

    /*
     * 逐点稳定性（mV）：只有真正参与判定的点需要稳定。
     * 干燥时黑/绿节点悬空，两轮必然大幅漂移 —— 这里记下逐点差给辅助差分判据用，
     * 但不再作废整轮判定（旧逻辑用全局 stable 作废，导致 [LN] 永远 invalid）。
     */
    if ((app_detect_v_ok != 0U) && (ok != 0U)) {
        for (i = 0U; i < APP_DETECT_VSCAN_NUM; i++) {
            uint16_t a  = vraw[i];
            uint16_t b  = app_detect_v[i];
            uint16_t d  = (a >= b) ? (uint16_t)(a - b) : (uint16_t)(b - a);
            uint32_t ma = vmv[i];
            uint32_t mb = app_detect_v_mv[i];
            uint32_t dm = (ma >= mb) ? (ma - mb) : (mb - ma);

            if (d > jitter) {
                jitter = d;
            }
            pjit[i] = (dm > 0xFFFFUL) ? 0xFFFFU : (uint16_t)dm;
        }
        stable = (jitter <= APP_DETECT_VSCAN_STABLE_RAW) ? 1U : 0U;
    } else {
        stable = 0U;                        /* 首轮 / 采样失败：不给结论 */
    }

    /* 保存本轮结果，供判据 / 对外查询使用 */
    for (i = 0U; i < APP_DETECT_VSCAN_NUM; i++) {
        app_detect_v[i]      = vraw[i];
        app_detect_v_mv[i]   = vmv[i];
        app_detect_v_pjit[i] = pjit[i];
    }
    app_detect_v_ok     = ok;
    app_detect_v_stable = stable;
    app_detect_v_jitter = jitter;

#if (APP_DETECT_LINE_ENABLE != 0U)
    /* 阶段二判据：断线（激励链）/ 水浸（P1+P5 结论）/ 定位（打印 [LN]） */
    App_Detect_LineCheck(vmv, ok, stable);
#endif

}

/*
 * 把 P1 循环的“空闲等待”切片：每 APP_DETECT_VSCAN_CHUNK_MS 醒一次，
 * 到 APP_DETECT_VSCAN_PERIOD_MS 就插一轮 V 扫描。
 * 扫描只在等待期间执行，不插进 P1 的通道/激励/采样时序里。
 */
static TickType_t app_detect_vscan_last;

static void App_Detect_IdleWait(uint32_t ms)
{
    uint32_t chunk;

    while (ms > 0U) {
        chunk = (ms > APP_DETECT_VSCAN_CHUNK_MS) ? APP_DETECT_VSCAN_CHUNK_MS : ms;
        vTaskDelay(pdMS_TO_TICKS(chunk));
        ms -= chunk;

        /* 空闲期间也解析串口命令：命令响应从"最多 4s"降到 <100ms */
        App_Cmd_Poll();

        if ((xTaskGetTickCount() - app_detect_vscan_last) >=
            pdMS_TO_TICKS(APP_DETECT_VSCAN_PERIOD_MS)) {
            app_detect_vscan_last = xTaskGetTickCount();
            App_Detect_VScan();
        }
    }
}
#else
static void App_Detect_IdleWait(uint32_t ms)
{
    App_Cmd_Poll();
    vTaskDelay(pdMS_TO_TICKS(ms));
}
#endif /* APP_DETECT_VSCAN_ENABLE */




/*
 * OLED 双屏显示（2026-11-19 按用户要求改版）：
 *   屏 1（8 行）= 检测信息：P1 / P5 / ANY / BRK / WET / 位置 / EXC / 参数
 *   屏 2（8 行）= V1~V10 电压 + 稳定性 + 门限
 * 8 行 = page 0~7，一行一页、行距 8 像素，不再隔行留白，也不折行。
 * 每屏 21 个字符宽（128 / 6），sprintf 一律控制在 21 字符内。
 * 2026-11-20：APP_DETECT_OLED_PAGE_ENABLE=0，固定显示屏 1；
 *             屏 2 的代码保留，改回 1 即恢复按 tick 轮换。
 */
static void App_Detect_Show(uint16_t raw, uint32_t mv, uint8_t ok, uint8_t leak,
                            uint16_t p5raw, uint32_t p5mv, uint8_t p5ok, uint8_t p5leak)
{
    char line[24];
    uint8_t page = 0U;
    const App_Cfg_t *cfg = App_Cfg_Get();

#if (APP_DETECT_OLED_PAGE_ENABLE != 0U)
    page = (uint8_t)((xTaskGetTickCount() / pdMS_TO_TICKS(APP_DETECT_OLED_PAGE_MS))
                     % APP_DETECT_OLED_PAGE_NUM);
#endif

    if (page == 0U) {
        /* ---------------- 屏 1：8 行检测信息 ---------------- */
        Int_Oled_ShowStr(0U, 0U, "LEAK DETECT  P1/P5");

        if (ok != 0U) {
            (void)sprintf(line, "P1%5u %4luMV %s", (unsigned)raw, (unsigned long)mv,
                          (leak != 0U) ? "LEAK" : "OK");
        } else {
            (void)sprintf(line, "P1 ---- ----MV ????");
        }
        Int_Oled_ShowStr(0U, 1U, line);

#if (APP_DETECT_P5_ENABLE != 0U)
        if (p5ok != 0U) {
            (void)sprintf(line, "P5%5u %4luMV %s", (unsigned)p5raw, (unsigned long)p5mv,
                          (p5leak != 0U) ? "LEAK" : "OK");
        } else {
            (void)sprintf(line, "P5 ---- ----MV ????");
        }
        Int_Oled_ShowStr(0U, 2U, line);

        Int_Oled_ShowStr(0U, 3U,
                         ((leak != 0U) || (p5leak != 0U)) ? "ANY: LEAK" : "ANY: DRY");
#else
        (void)p5raw;
        (void)p5mv;
        (void)p5ok;
        (void)p5leak;

        Int_Oled_ShowStr(0U, 2U, "P5 NOT USED");
        Int_Oled_ShowStr(0U, 3U, (leak != 0U) ? "ANY: LEAK" : "ANY: DRY");
#endif

#if (APP_DETECT_LINE_ENABLE != 0U)
        (void)sprintf(line, "BRK:%-3s WET:%s",
                      (app_line_break != 0U) ? "YES" : "NO",
                      (app_line_wet == APP_DETECT_WET_WET) ? "WET" :
                      ((app_line_wet == APP_DETECT_WET_DRY) ? "DRY" : "???"));
        Int_Oled_ShowStr(0U, 4U, line);

        /* 浸水位置点：单位 m，0.1m 精度；无效（未湿/公式发散）时显示 POS:---- */
        if (app_line_l1_dm == APP_DETECT_L1_INVALID) {
            (void)sprintf(line, "POS:----");
        } else if (app_line_l1_dm < 0) {
            (void)sprintf(line, "POS:-%ld.%ldM",
                          (long)((-app_line_l1_dm) / 10L),
                          (long)((-app_line_l1_dm) % 10L));
        } else {
            (void)sprintf(line, "POS:%ld.%ldM",
                          (long)(app_line_l1_dm / 10L),
                          (long)(app_line_l1_dm % 10L));
        }
        Int_Oled_ShowStr(0U, 5U, line);

        /* 诊断显示：D1 = VA1B1 = V9-V10（红-黑），D2 = VA2B2 = V5-V6（黄-绿），单位 mV。
         * 定位公式要求 |D-3300| > 100mV，否则判无效（POS 显示 ----）。 */
        (void)sprintf(line, "D1=%ld D2=%ld",
                      (long)app_line_va1b1_mv, (long)app_line_va2b2_mv);
        Int_Oled_ShowStr(0U, 6U, line);

        /* A = 阶段二是否参与报警（ALARM），B = 蜂鸣器开关（BEEP） */
        (void)sprintf(line, "EXC:%02u A%u B%u", (unsigned)app_line_exc,
                      (unsigned)cfg->line_alarm, (unsigned)cfg->beep);
        Int_Oled_ShowStr(0U, 7U, line);
#else
        Int_Oled_ShowStr(0U, 4U, "LINE DISABLED");
        Int_Oled_ShowStr(0U, 5U, " ");
        Int_Oled_ShowStr(0U, 6U, " ");
        Int_Oled_ShowStr(0U, 7U, " ");
#endif
    } else {
        /* ---------------- 屏 2：8 行电压/门限 ---------------- */
        Int_Oled_ShowStr(0U, 0U, "VOLTAGE V1-V10");

        (void)sprintf(line, "V1=%4lu V2=%4lu",
                      (unsigned long)App_Detect_GetVMv(0U),
                      (unsigned long)App_Detect_GetVMv(1U));
        Int_Oled_ShowStr(0U, 1U, line);

        (void)sprintf(line, "V3=%4lu V4=%4lu",
                      (unsigned long)App_Detect_GetVMv(2U),
                      (unsigned long)App_Detect_GetVMv(3U));
        Int_Oled_ShowStr(0U, 2U, line);

        (void)sprintf(line, "V5=%4lu V6=%4lu",
                      (unsigned long)App_Detect_GetVMv(4U),
                      (unsigned long)App_Detect_GetVMv(5U));
        Int_Oled_ShowStr(0U, 3U, line);

        (void)sprintf(line, "V7=%4lu V8=%4lu",
                      (unsigned long)App_Detect_GetVMv(6U),
                      (unsigned long)App_Detect_GetVMv(7U));
        Int_Oled_ShowStr(0U, 4U, line);

        (void)sprintf(line, "V9=%4lu VA=%4lu",
                      (unsigned long)App_Detect_GetVMv(8U),
                      (unsigned long)App_Detect_GetVMv(9U));
        Int_Oled_ShowStr(0U, 5U, line);

        (void)sprintf(line, "jit=%3u st=%u",
                      (unsigned)app_detect_v_jitter, (unsigned)app_detect_v_stable);
        Int_Oled_ShowStr(0U, 6U, line);

        (void)sprintf(line, "W%lu/%lu DW%lu",
                      (unsigned long)cfg->p1_wet_mv, (unsigned long)cfg->p1_dry_mv,
                      (unsigned long)cfg->drive_min_mv);
        Int_Oled_ShowStr(0U, 7U, line);
    }
}

#if (APP_DETECT_RS485_ENABLE != 0U)
/*
 * 485 上报（需求 §五.1）：每轮两行 ASCII，便于串口助手/上位机解析。
 *   $LD,<P1湿>,<P1mV>,<P5湿>,<P5mV>,<断线>,<水浸>,<L1dm>,<EXC>
 *   $VS,<V1>,<V2>,...,<V10>        （单位 mV）
 * L1 无效时填 -1；水浸 0=干 1=湿 2=未知。
 */
static void App_Detect_Report485(uint32_t mv, uint8_t leak,
                                 uint32_t p5mv, uint8_t p5leak)
{
    char buf[96];
    int32_t l1 = app_line_l1_dm;

    (void)sprintf(buf, "$LD,%u,%lu,%u,%lu,%u,%u,%ld,%u\r\n",
                  (unsigned)leak, (unsigned long)mv,
                  (unsigned)p5leak, (unsigned long)p5mv,
                  (unsigned)app_line_break, (unsigned)app_line_wet,
                  (long)((l1 == APP_DETECT_L1_INVALID) ? (-1L) : l1),
                  (unsigned)app_line_exc);
    Dri_Uart485_SendString(buf);

    (void)sprintf(buf, "$VS,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\r\n",
                  (unsigned long)App_Detect_GetVMv(0U),
                  (unsigned long)App_Detect_GetVMv(1U),
                  (unsigned long)App_Detect_GetVMv(2U),
                  (unsigned long)App_Detect_GetVMv(3U),
                  (unsigned long)App_Detect_GetVMv(4U),
                  (unsigned long)App_Detect_GetVMv(5U),
                  (unsigned long)App_Detect_GetVMv(6U),
                  (unsigned long)App_Detect_GetVMv(7U),
                  (unsigned long)App_Detect_GetVMv(8U),
                  (unsigned long)App_Detect_GetVMv(9U));
    Dri_Uart485_SendString(buf);
}
#endif /* APP_DETECT_RS485_ENABLE */

static void App_DetectTask(void *argument)
{
    uint16_t raw;
    uint16_t p5raw;
    uint32_t mv;
    uint32_t p5mv;
    uint8_t  ok;
    uint8_t  p5ok;
    uint8_t  leak = 0U;
    uint8_t  p5leak = 0U;
    uint8_t  skip = APP_DETECT_STARTUP_SKIP;
    uint8_t  alarm = 0U;

    (void)argument;

    for (;;) {
        /* 串口命令：每轮解析一次（字符由 USART1 RX 中断进环形缓冲，不会丢） */
        App_Cmd_Poll();

        /*
         * ---- P1：ch0，YELLOW 上 3V3 + BLACK 4k 下拉，采 2Z = BLACK 节点，判 mV ----
         */
        App_Detect_Drain(APP_DETECT_P1_PAIR, APP_DETECT_P1_NODE);
        Dri_Mux_SetDrive(APP_DETECT_P1_DRIVE);
        vTaskDelay(pdMS_TO_TICKS(APP_DETECT_WINDOW_MS));

        ok = App_Detect_SampleNodeMv(APP_DETECT_P1_NODE, APP_DETECT_P1_PGA, &raw, &mv);
        if (ok == 0U) {
            mv = 0UL;
        }
        Dri_Mux_SetDrive(DRI_MUX_DRIVE_NONE);

        if (skip > 0U) {
            leak = 0U;
        } else if (ok != 0U) {
            /* 湿 = BLACK 节点被水阻抬起来；干 = 只有 4k 下拉，接近 0mV */
            if (mv >= (uint32_t)App_Cfg_Get()->p1_wet_mv) {
                leak = 1U;
            } else if (mv <= (uint32_t)App_Cfg_Get()->p1_dry_mv) {
                leak = 0U;
            }
            /* 中间回差带保持上一轮 */
        }

#if (APP_DETECT_P5_ENABLE != 0U)
        /*
         * ---- P5：ch1（PB6=1/PB7=0）把 GREEN 送到 1Z ----
         * 判据取 1Z（GREEN 节点，水阻抬高它）。
         */
        App_Detect_Drain(APP_DETECT_P5_PAIR, APP_DETECT_P5_NODE);
        Dri_Mux_SetDrive(APP_DETECT_P5_DRIVE);
        vTaskDelay(pdMS_TO_TICKS(APP_DETECT_WINDOW_MS));

        p5ok = App_Detect_SampleNodeMv(APP_DETECT_P5_NODE, APP_DETECT_P5_PGA,
                                       &p5raw, &p5mv);
        if (p5ok == 0U) {
            p5mv = 0UL;
        }
        Dri_Mux_SetDrive(DRI_MUX_DRIVE_NONE);

        /* 必须放掉 RED 上的 3V3 残留，否则会通过水耦合抬高下一轮 P1 的 YELLOW */
        App_Detect_BleedRed();

        if (skip > 0U) {
            p5leak = 0U;
        } else if (p5ok != 0U) {
            /* 湿 = GREEN 节点被水阻抬起来；干 = 只有 4k 下拉，接近 0mV */
            if (p5mv >= (uint32_t)App_Cfg_Get()->p5_wet_mv) {
                p5leak = 1U;
            } else if (p5mv <= (uint32_t)App_Cfg_Get()->p5_dry_mv) {
                p5leak = 0U;
            }
            /* 回差带保持上一轮 */
        }
#else
        p5raw  = 0U;
        p5mv   = 0UL;
        p5ok   = 0U;
        p5leak = 0U;
#endif

        if (skip > 0U) {
            skip--;                                 /* 上电初期只测不判 */
        }

        app_detect_raw    = raw;
        app_detect_mv     = mv;
        app_detect_ok     = ok;
        app_detect_leak   = leak;
        app_detect_p5raw  = p5raw;
        app_detect_p5mv   = p5mv;
        app_detect_p5ok   = p5ok;
        app_detect_p5leak = p5leak;

        App_Detect_Show(raw, mv, ok, leak, p5raw, p5mv, p5ok, p5leak);

#if (APP_DETECT_RS485_ENABLE != 0U)
        /* RS485 上报：每轮两行（状态 + V1~V10） */
        App_Detect_Report485(mv, leak, p5mv, p5leak);
#endif

        /*
         * 报警联动：P1 漏水（+ P5 漏水，见 P5_ALARM_ENABLE）必报；
         * 阶段二（断线/水浸）是否参与由运行期参数 App_Cfg 的 ALARM 决定，
         * 默认 0 = 只判定/打印/显示，不改变已验收的 P1/P5 报警行为。
         *   - 蜂鸣器：响 100ms / 停 ≈1s
         *   - 继电器：报警期间吸合，故障消失立即断开
         */
        alarm = (leak != 0U) ? 1U : 0U;
#if (APP_DETECT_LINE_ENABLE != 0U)
        /* 运行期参数：SET ALARM 1 立即生效，默认 0（阶段二只判定不联动） */
        if ((App_Cfg_Get()->line_alarm != 0U) && (App_Detect_IsLineFault() != 0U)) {
            alarm = 1U;
        }
#endif
#if ((APP_DETECT_P5_ENABLE != 0U) && (APP_DETECT_P5_ALARM_ENABLE != 0U))
        if (p5leak != 0U) {
            alarm = 1U;
        }
#endif
        Dri_Relay_Set(alarm);

        /*
         * 蜂鸣器受 App_Cfg 的 BEEP 开关控制（§二.3「蜂鸣器开关」）：
         *   BEEP=0 时继电器照常吸合，只是不响；检测节拍与原来一致。
         */
        if (alarm != 0U) {
            if (App_Cfg_Get()->beep != 0U) {
                Dri_Bezz_Beep(APP_DETECT_BEEP_ON_MS);
                App_Detect_IdleWait(APP_DETECT_CYCLE_MS - APP_DETECT_BEEP_ON_MS);
            } else {
                Dri_Bezz_Off();
                App_Detect_IdleWait(APP_DETECT_CYCLE_MS);
            }
        } else {
            Dri_Bezz_Off();
            App_Detect_IdleWait(APP_DETECT_CYCLE_MS);
        }
    }
}

/* ---------------- 对外接口 ---------------- */

void App_Detect_Init(void)
{
    app_detect_ok     = 0U;
    app_detect_raw    = 0U;
    app_detect_mv     = 0UL;
    app_detect_leak   = 0U;
    app_detect_p5ok   = 0U;
    app_detect_p5raw  = 0U;
    app_detect_p5mv   = 0UL;
    app_detect_p5leak = 0U;

    app_detect_v_ok     = 0U;
    app_detect_v_stable = 0U;
    app_detect_v_jitter = 0U;
    app_line_break    = 0U;
    app_line_wet      = APP_DETECT_WET_UNKNOWN;
    app_line_va1b1_mv = 0L;
    app_line_va2b2_mv = 0L;
    app_line_l1_dm    = APP_DETECT_L1_INVALID;
    app_line_brk_cnt  = 0U;
    app_line_exc      = 0U;

    Dri_Mux_Init();
    Dri_Relay_Init();                               /* PB14 继电器，默认断开 */
    Dri_Uart485_Init();                             /* USART3 PB10/PB11，MAX13487E 自动方向 */

    /*
     * ADC 来源选择：优先外部 ADC（SGM58031）。
     * 注意内部 ADC 只在回退时才 Init —— 走外部 ADC 时内部 ADC 保持不使能，
     * 即用户要求的"禁用内部 ADC"；但 PA1/PA2 仍配置成模拟输入，
     * 让泄放（Dri_Adc_DrainPa1）和节点保持高阻不泄漏。
     */
#if (APP_DETECT_ADC_EXT != 0U)
    if (Int_Sgm58031_Init() != 0U) {
        app_detect_use_ext = 1U;
        Dri_Gpio_AdcPinInit();                      /* PA1/PA2 置模拟输入，不启用 ADC1 */
        (void)printf("[ADC] external SGM58031 @0x%02X, internal ADC disabled\r\n",
                     (unsigned)Int_Sgm58031_GetAddr());
    } else {
#if (APP_DETECT_ADC_EXT_FALLBACK != 0U)
        app_detect_use_ext = 0U;
        Dri_Adc_Init();
        (void)printf("[ADC] SGM58031 not found -> fallback to internal ADC\r\n");
#else
        app_detect_use_ext = 1U;
        (void)printf("[ADC] SGM58031 not found, external only (no fallback)\r\n");
#endif
    }
#else
    app_detect_use_ext = 0U;
    Dri_Adc_Init();
#endif

#if (APP_DETECT_P5_ENABLE != 0U)
    (void)printf("[DET] win=%ums P1 ch0(YEL3V3+BLK_GND)->2Z | P5 ch1(RED3V3+GRN_GND)->1Z\r\n",
                 (unsigned)APP_DETECT_WINDOW_MS);
#else
    (void)printf("[DET] win=%ums P1 ch0(YEL3V3+BLK_GND)->2Z | P5 disabled\r\n",
                 (unsigned)APP_DETECT_WINDOW_MS);
#endif

#if (APP_DETECT_VSCAN_ENABLE != 0U)
    (void)printf("[DET] V-scan V1~V10 every %ums (settle %ums)\r\n",
                 (unsigned)APP_DETECT_VSCAN_PERIOD_MS,
                 (unsigned)APP_DETECT_VSCAN_SETTLE_MS);
#endif

#if (APP_DETECT_LINE_ENABLE != 0U)
    (void)printf("[DET] line confirm=%u rounds | thresholds see [CFG]\r\n",
                 (unsigned)APP_DETECT_LINE_BREAK_CONFIRM);
#endif

    (void)printf("[CMD] type HELP for commands (SET <KEY> <VAL> / SAVE)\r\n");

    (void)xTaskCreate(App_DetectTask, "Detect", APP_DETECT_TASK_STACK,
                      NULL, APP_DETECT_TASK_PRIO, NULL);
}

uint8_t App_Detect_IsOk(void)
{
    return app_detect_ok;
}

uint16_t App_Detect_GetRaw(void)
{
    return app_detect_raw;
}

uint32_t App_Detect_GetVoltMv(void)
{
    return app_detect_mv;
}

uint8_t App_Detect_IsLeak(void)
{
    return app_detect_leak;
}

uint16_t App_Detect_GetP5Raw(void)
{
    return app_detect_p5raw;
}

uint32_t App_Detect_GetP5VoltMv(void)
{
    return app_detect_p5mv;
}

uint8_t App_Detect_IsP5Leak(void)
{
    return app_detect_p5leak;
}

/* ---------------- 阶段二：断线 / 水浸 / 定位 ---------------- */

uint8_t App_Detect_IsLineBreak(void)
{
    return app_line_break;
}

uint8_t App_Detect_GetWetState(void)
{
    return app_line_wet;
}

uint8_t App_Detect_IsLineFault(void)
{
    if ((app_line_break != 0U) || (app_line_wet == APP_DETECT_WET_WET)) {
        return 1U;
    }
    return 0U;
}

int32_t App_Detect_GetL1DeciMeter(void)
{
    return app_line_l1_dm;
}

int32_t App_Detect_GetVa1b1Mv(void)
{
    return app_line_va1b1_mv;
}

int32_t App_Detect_GetVa2b2Mv(void)
{
    return app_line_va2b2_mv;
}

uint16_t App_Detect_GetV(uint8_t idx)
{
    if (idx >= APP_DETECT_VSCAN_NUM) {
        return 0U;
    }
    return app_detect_v[idx];
}

uint32_t App_Detect_GetVMv(uint8_t idx)
{
    if (idx >= APP_DETECT_VSCAN_NUM) {
        return 0UL;
    }
    return app_detect_v_mv[idx];
}

uint8_t App_Detect_IsAdcExternal(void)
{
    return app_detect_use_ext;
}

uint8_t App_Detect_IsVStable(void)
{
    return app_detect_v_stable;
}

uint16_t App_Detect_GetVJitter(void)
{
    return app_detect_v_jitter;
}
