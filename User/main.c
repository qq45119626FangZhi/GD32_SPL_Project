#include "stm32f10x.h"

#include "FreeRTOS.h"
#include "task.h"

#include "Dri_Clock.h"
#include "Dri_Gpio.h"
#include "Dri_Bezz.h"
#include "Dri_Uart.h"
#include "Int_Oled.h"
#include "App_Main.h"

/*
 * 主函数只做三件事：
 *   1. 系统时钟（72MHz）
 *   2. 引脚与功能模块初始化（引脚配置统一在 Dri_Gpio）
 *   3. 创建任务并启动 FreeRTOS 调度器
 * 原来 main 里的 while(1) 死循环和空循环延时全部去掉，业务运行在任务中。
 */
int main(void)
{
    /* 1. 系统时钟：HSE 8MHz × 9 = 72MHz */
    Dri_Clock_Init();

    /* 2. 引脚：端口时钟 + 释放 PB3/PB4/PA15(JTAG) + 全部功能引脚 */
    Dri_Gpio_Init();
    Dri_Gpio_InitAllPins();

    /* 3. 功能模块初始化 */
    Dri_Bezz_Init();
    Dri_Uart_Init();
    Int_Oled_Init();

    /* 4. 创建任务并启动调度器 */
    App_Main_Init();
    vTaskStartScheduler();

    /* 正常情况下不会到这里（调度器启动失败，例如堆内存不足） */
    for (;;) {
    }
}
