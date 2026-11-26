#ifndef DRI_GPIO_H
#define DRI_GPIO_H

#include "stm32f10x.h"
#include "stm32f10x_gpio.h"

/*
 * 引脚集中初始化模块
 *
 * 约定：
 *   1. 全工程所有引脚的“引脚级配置”都写在本模块，业务模块不直接配置 GPIO；
 *   2. 按功能拆成独立函数（Bezz/Uart1/Relay/Oled/Mux/Drive/Adc），互不影响；
 *   3. 业务模块的 Init 只调用对应的引脚初始化，例如 Dri_Bezz_Init() -> Dri_Gpio_BezzPinInit()。
 */

/* ---------------- 引脚定义（按原理图） ---------------- */
/* 蜂鸣器：PA4 -> R10 2k -> Q3(NPN) -> BUZZER，高电平有效 */
#define DRI_GPIO_BEZZ_PORT        GPIOA
#define DRI_GPIO_BEZZ_PIN         GPIO_Pin_4

/* 调试串口 USART1：PA9 = TX，PA10 = RX */
#define DRI_GPIO_UART1_PORT       GPIOA
#define DRI_GPIO_UART1_TX_PIN     GPIO_Pin_9
#define DRI_GPIO_UART1_RX_PIN     GPIO_Pin_10

/* 继电器：PB14 -> R30 2k -> Q4(NPN) -> K1，高电平吸合 */
#define DRI_GPIO_RELAY_PORT       GPIOB
#define DRI_GPIO_RELAY_PIN        GPIO_Pin_14

/* OLED（软件 I2C）：PB1 = SCL，PB2 = SDA */
#define DRI_GPIO_OLED_PORT        GPIOB
#define DRI_GPIO_OLED_SCL_PIN     GPIO_Pin_1
#define DRI_GPIO_OLED_SDA_PIN     GPIO_Pin_2

/* HEF4052 通道选择：PB6 = S1(IO1)，PB7 = S2(IO2) */
#define DRI_GPIO_MUX_PORT         GPIOB
#define DRI_GPIO_MUX_S1_PIN       GPIO_Pin_6
#define DRI_GPIO_MUX_S2_PIN       GPIO_Pin_7

/* 74HC4066 四线激励控制（高电平使能）：PB3 / PB4 / PB5 / PA15 */
#define DRI_GPIO_DRIVE_PORT_B     GPIOB
#define DRI_GPIO_DRIVE_PORT_A     GPIOA
#define DRI_GPIO_DRIVE_B3_PIN     GPIO_Pin_3
#define DRI_GPIO_DRIVE_B4_PIN     GPIO_Pin_4
#define DRI_GPIO_DRIVE_B5_PIN     GPIO_Pin_5
#define DRI_GPIO_DRIVE_A15_PIN    GPIO_Pin_15

/* 内部 ADC：PA1 = ADC0（4052 的 1Z），PA2 = ADC1（4052 的 2Z），模拟输入
 * 注意：PA0_WAKEUP 在原理图上是未连接（×），不要用 PA0 */
#define DRI_GPIO_ADC_PORT         GPIOA
#define DRI_GPIO_ADC0_PIN         GPIO_Pin_1
#define DRI_GPIO_ADC1_PIN         GPIO_Pin_2

/* 外部 ADC（U5 SGM58031）专用软件 I2C：PB8 = SCL_1，PB9 = SDA_1
 * 板上 R17/R18 各 4.7kΩ 上拉到 3V3，ADDR 接地 -> 7 位地址 0x48 */
#define DRI_GPIO_ADCI2C_PORT      GPIOB
#define DRI_GPIO_ADCI2C_SCL_PIN   GPIO_Pin_8
#define DRI_GPIO_ADCI2C_SDA_PIN   GPIO_Pin_9

/* ---------------- RS485（B 项，2026-11-19） ----------------
 * 收发器 U3 = MAX13487EESA+（自动方向，本板没有 DE/RE 控制脚）
 *   原理图：RS485_RX -> RO -> PB11，RS485_TX -> DI -> PB10
 *   PB10 = USART3_TX，PB11 = USART3_RX  ==> 默认走 USART3
 *
 * ⚠️ 不能用 USART2（PA2=TX / PA3=RX）：PA2 是 4052 的 2Z / ADC1 节点，
 *    被 P1 漏液检测占用（P1 就是采这一路）。只有当硬件确实改线到 PA2/PA3、
 *    并且放弃 P1 的 2Z 采样时，才把 DRI_RS485_USE_USART2 置 1。
 */
#ifndef DRI_RS485_USE_USART2
#define DRI_RS485_USE_USART2      0
#endif

#define DRI_GPIO_UART3_PORT       GPIOB
#define DRI_GPIO_UART3_TX_PIN     GPIO_Pin_10
#define DRI_GPIO_UART3_RX_PIN     GPIO_Pin_11

#define DRI_GPIO_UART2_PORT       GPIOA
#define DRI_GPIO_UART2_TX_PIN     GPIO_Pin_2
#define DRI_GPIO_UART2_RX_PIN     GPIO_Pin_3

/* ---------------- 对外接口 ---------------- */

/* 端口时钟 + AFIO 时钟 + 释放 PB3/PB4/PA15（关闭 JTAG，保留 SWD），只需调用一次 */
void Dri_Gpio_Init(void);

/* 按功能分别初始化引脚（可被各自模块的 Init 调用） */
void Dri_Gpio_BezzPinInit(void);      /* PA4  推挽输出，默认低（不响） */
void Dri_Gpio_Uart1PinInit(void);     /* PA9 复用推挽，PA10 浮空输入 */
void Dri_Gpio_RelayPinInit(void);     /* PB14 推挽输出，默认低（断开） */
void Dri_Gpio_OledPinInit(void);      /* PB1/PB2 推挽输出，默认高（总线空闲） */
void Dri_Gpio_MuxPinInit(void);       /* PB6/PB7 推挽输出，默认低（通道 0） */
void Dri_Gpio_DrivePinInit(void);     /* PB3/PB4/PB5/PA15 推挽输出，默认低（不使能） */
void Dri_Gpio_AdcPinInit(void);       /* PA1/PA2 模拟输入（ADC0/ADC1） */
void Dri_Gpio_AdcI2cPinInit(void);    /* PB8/PB9 推挽输出，默认高（外部 ADC 软件 I2C 空闲） */
void Dri_Gpio_Uart485PinInit(void);   /* USART3：PB10 复用推挽 / PB11 浮空输入（默认） */

/* 一次性初始化上述全部功能引脚 */
void Dri_Gpio_InitAllPins(void);

#endif /* DRI_GPIO_H */
