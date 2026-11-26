#ifndef DRI_UART_H
#define DRI_UART_H

#include "stm32f10x.h"

/*
 * 调试串口接口层（USART1）
 * 引脚：PA9 = TX（复用推挽），PA10 = RX（浮空输入），由 Dri_Gpio_Uart1PinInit() 配置
 * 参数：115200 8N1，无硬件流控
 * 说明：printf 已重定向到本串口（fputc 在本模块实现）
 */

#define DRI_UART_BAUD        115200UL

/* 初始化引脚 + USART1 + printf 重定向 */
void Dri_Uart_Init(void);

/* 发送一个字节 / 一个字符串（阻塞到发送寄存器空） */
void Dri_Uart_SendByte(uint8_t byte);
void Dri_Uart_SendString(const char *str);

/* ---------------- 接收（串口命令用，2026-11-19 新增） ---------------- */
/*
 * USART1 RX 中断把字节塞进 256 字节环形缓冲，任务上下文用 Dri_Uart_RxPop 取。
 * 这样 P1/P5 测量里的 vTaskDelay 期间也不会丢命令字符（硬件只有 1 字节 FIFO）。
 */
void     Dri_Uart_RxIrqEnable(void);
uint16_t Dri_Uart_RxCount(void);
uint8_t  Dri_Uart_RxPop(uint8_t *byte);   /* 1 = 取到，0 = 空 */
void     Dri_Uart_IRQHandler(void);       /* 由 stm32f10x_it.c 的 USART1_IRQHandler 调用 */

#endif /* DRI_UART_H */

