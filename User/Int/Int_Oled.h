#ifndef INT_OLED_H
#define INT_OLED_H

#include "stm32f10x.h"

/*
 * OLED 显示（HS96L03W2C03 模组，SSD1306 兼容控制器，128x64）
 * 引脚：PB1 = SCL，PB2 = SDA（软件 I2C，见 Dri_I2cSoft）
 *
 * 坐标约定：
 *   x    = 列 0~127
 *   page = 页 0~7（每页 8 行像素，一个字符占 1 页）
 *
 * 字库：内置 5x7 点阵，只包含上电自检画面用到的字符
 *       （空格 0 2 3 7 D E G H K L M O z），后续做完整界面时再补全。
 */

/* 初始化：配置引脚 -> SSD1306 初始化序列 -> 全屏点亮 200ms -> 显示自检画面 */
void Int_Oled_Init(void);

/* 清屏（全黑） */
void Int_Oled_Clear(void);

/* 全屏填充：0xFF = 全亮，0x00 = 全灭（用于点亮/坏点自检） */
void Int_Oled_Fill(uint8_t value);

/* 在 (x, page) 处显示字符串，字符宽 6 列（5 列点阵 + 1 列间隔） */
void Int_Oled_ShowStr(uint8_t x, uint8_t page, const char *str);

#endif /* INT_OLED_H */
