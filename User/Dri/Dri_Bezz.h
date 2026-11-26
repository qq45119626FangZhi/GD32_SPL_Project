#ifndef DRI_BEZZ_H
#define DRI_BEZZ_H

#include "stm32f10x.h"

/*
 * 蜂鸣器接口层（Dri_Bezz）
 *
 * 硬件：PA4 推挽输出 -> R10 2k -> Q3(MMS9013, NPN) 基极，低边驱动
 *       高电平 = Q3 导通 = 蜂鸣器得电（高电平有效）
 * 器件：BUZZER1 标注 2.7kHz，按无源蜂鸣器处理，用 2.7kHz 方波驱动发声
 * 引脚：由 Dri_Gpio_BezzPinInit() 统一配置，本模块不再直接操作 GPIO 初始化
 */

/* 默认鸣叫时长（毫秒） */
#define DRI_BEZZ_SHORT_MS    20U
#define DRI_BEZZ_LONG_MS     500U

/* 初始化（调用 Dri_Gpio 的引脚配置），并保持静音 */
void Dri_Bezz_Init(void);

/* 直接控制引脚电平（高电平有效） */
void Dri_Bezz_On(void);
void Dri_Bezz_Off(void);

/* 以约 2.7kHz 方波鸣叫 ms 毫秒（阻塞式，调用者所在任务会在此期间让出 CPU 之外的等待） */
void Dri_Bezz_Beep(uint16_t ms);

/* 短鸣（DRI_BEZZ_SHORT_MS） */
void Dri_Bezz_Short(void);

/* 长鸣（DRI_BEZZ_LONG_MS） */
void Dri_Bezz_Long(void);

#endif /* DRI_BEZZ_H */
