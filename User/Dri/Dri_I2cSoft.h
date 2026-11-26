#ifndef DRI_I2CSOFT_H
#define DRI_I2CSOFT_H

#include "stm32f10x.h"

/*
 * 软件 I2C 底层（OLED 专用）
 * 引脚：PB1 = SCL，PB2 = SDA（由 Dri_Gpio_OledPinInit() 配置为推挽输出、默认高）
 *
 * 说明：
 *   1. 引脚是推挽输出，主机端无法真正“释放”SDA，因此本模块只做单向“写”，
 *      不读从机 ACK（第 9 个时钟照常发出，SDA 由主机保持低，从机拉低不冲突）。
 *   2. 时序约 200kHz（SSD1306 上限 400kHz）。
 *   3. 全部使用标准外设库 GPIO 接口，不直接操作寄存器。
 */

/* OLED 模组 I2C 从机地址（7 位 0x3C，左移后为写地址 0x78） */
#define DRI_I2CSOFT_ADDR_OLED     0x78U

/* 初始化引脚并释放总线（SCL/SDA 都为高） */
void Dri_I2cSoft_Init(void);

/* 起始 / 停止条件 */
void Dri_I2cSoft_Start(void);
void Dri_I2cSoft_Stop(void);

/* 写一个字节（高位在前，含第 9 个应答时钟，不读取应答值） */
void Dri_I2cSoft_WriteByte(uint8_t byte);

/*
 * 组合写：START + 从机地址 + 控制字节 + data[0..len-1] + STOP
 *   ctrl：0x00 = 命令，0x40 = 显示数据
 */
void Dri_I2cSoft_Write(uint8_t ctrl, const uint8_t *data, uint16_t len);

/* ---------------- 读支持（外部 ADC 用） ---------------- */

/*
 * 带应答采集的写字节：返回 1 = 从机回了 ACK，0 = NACK/无器件。
 * 只在需要判应答时用；OLED 的写路径仍走 Dri_I2cSoft_WriteByte（不读应答）。
 */
uint8_t Dri_I2cSoft_WriteByteAck(uint8_t byte);

/*
 * 读一个字节（SDA 期间切换为输入）：ack=1 主机回 ACK，ack=0 回 NACK。
 * 读完自动把 SDA 恢复成推挽输出高。
 */
uint8_t Dri_I2cSoft_ReadByteAck(uint8_t ack);

/* 重新发出 START（重复起始，用于 "写寄存器地址 -> 读数据" ） */
void Dri_I2cSoft_StartRepeat(void);

#endif /* DRI_I2CSOFT_H */
