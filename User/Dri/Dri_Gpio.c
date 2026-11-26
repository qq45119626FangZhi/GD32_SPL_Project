#include "Dri_Gpio.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"

/* 引脚级小工具：配置为推挽输出 */
static void Dri_Gpio_ConfigOut(GPIO_TypeDef *port, uint16_t pins)
{
    GPIO_InitTypeDef gpio;

    gpio.GPIO_Pin   = pins;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(port, &gpio);
}

void Dri_Gpio_Init(void)
{
    /* 用到的端口时钟一次开齐（A/B/C/D）+ AFIO（重映射） */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC | RCC_APB2Periph_GPIOD |
                           RCC_APB2Periph_AFIO, ENABLE);

    /*
     * PB3 / PB4 / PA15 复位后默认是 JTAG 功能（JTDO/NJTRST/JTDI），
     * 本板用作 74HC4066 的控制脚，必须关闭 JTAG（保留 SWD 调试）。
     */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
}

void Dri_Gpio_BezzPinInit(void)
{
    Dri_Gpio_ConfigOut(DRI_GPIO_BEZZ_PORT, DRI_GPIO_BEZZ_PIN);
    GPIO_ResetBits(DRI_GPIO_BEZZ_PORT, DRI_GPIO_BEZZ_PIN);   /* 默认不响 */
}

void Dri_Gpio_Uart1PinInit(void)
{
    GPIO_InitTypeDef gpio;

    /* PA9：USART1_TX，复用推挽 */
    gpio.GPIO_Pin   = DRI_GPIO_UART1_TX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DRI_GPIO_UART1_PORT, &gpio);

    /* PA10：USART1_RX，浮空输入 */
    gpio.GPIO_Pin   = DRI_GPIO_UART1_RX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(DRI_GPIO_UART1_PORT, &gpio);
}

void Dri_Gpio_RelayPinInit(void)
{
    Dri_Gpio_ConfigOut(DRI_GPIO_RELAY_PORT, DRI_GPIO_RELAY_PIN);
    GPIO_ResetBits(DRI_GPIO_RELAY_PORT, DRI_GPIO_RELAY_PIN); /* 默认断开 */
}

void Dri_Gpio_OledPinInit(void)
{
    Dri_Gpio_ConfigOut(DRI_GPIO_OLED_PORT, DRI_GPIO_OLED_SCL_PIN | DRI_GPIO_OLED_SDA_PIN);
    GPIO_SetBits(DRI_GPIO_OLED_PORT, DRI_GPIO_OLED_SCL_PIN | DRI_GPIO_OLED_SDA_PIN); /* 空闲为高 */
}

void Dri_Gpio_MuxPinInit(void)
{
    Dri_Gpio_ConfigOut(DRI_GPIO_MUX_PORT, DRI_GPIO_MUX_S1_PIN | DRI_GPIO_MUX_S2_PIN);
    GPIO_ResetBits(DRI_GPIO_MUX_PORT, DRI_GPIO_MUX_S1_PIN | DRI_GPIO_MUX_S2_PIN);    /* 通道 0 */
}

void Dri_Gpio_DrivePinInit(void)
{
    Dri_Gpio_ConfigOut(DRI_GPIO_DRIVE_PORT_B,
                       DRI_GPIO_DRIVE_B3_PIN | DRI_GPIO_DRIVE_B4_PIN | DRI_GPIO_DRIVE_B5_PIN);
    Dri_Gpio_ConfigOut(DRI_GPIO_DRIVE_PORT_A, DRI_GPIO_DRIVE_A15_PIN);

    /* 4066 高电平使能，默认全关 */
    GPIO_ResetBits(DRI_GPIO_DRIVE_PORT_B,
                   DRI_GPIO_DRIVE_B3_PIN | DRI_GPIO_DRIVE_B4_PIN | DRI_GPIO_DRIVE_B5_PIN);
    GPIO_ResetBits(DRI_GPIO_DRIVE_PORT_A, DRI_GPIO_DRIVE_A15_PIN);
}

void Dri_Gpio_AdcPinInit(void)
{
    GPIO_InitTypeDef gpio;

    gpio.GPIO_Pin  = DRI_GPIO_ADC0_PIN | DRI_GPIO_ADC1_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(DRI_GPIO_ADC_PORT, &gpio);
}

void Dri_Gpio_AdcI2cPinInit(void)
{
    Dri_Gpio_ConfigOut(DRI_GPIO_ADCI2C_PORT,
                       DRI_GPIO_ADCI2C_SCL_PIN | DRI_GPIO_ADCI2C_SDA_PIN);
    GPIO_SetBits(DRI_GPIO_ADCI2C_PORT,
                 DRI_GPIO_ADCI2C_SCL_PIN | DRI_GPIO_ADCI2C_SDA_PIN);   /* 总线空闲为高 */
}

void Dri_Gpio_Uart485PinInit(void)
{
    GPIO_InitTypeDef gpio;

#if (DRI_RS485_USE_USART2 != 0)
    /* USART2：PA2 = TX，PA3 = RX（⚠️ PA2 与 P1 的 2Z/ADC1 冲突，仅改线后使用） */
    gpio.GPIO_Pin   = DRI_GPIO_UART2_TX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DRI_GPIO_UART2_PORT, &gpio);

    gpio.GPIO_Pin   = DRI_GPIO_UART2_RX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(DRI_GPIO_UART2_PORT, &gpio);
#else
    /* USART3：PB10 = TX，PB11 = RX（RO->PB11 / DI->PB10，与原理图一致） */
    gpio.GPIO_Pin   = DRI_GPIO_UART3_TX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DRI_GPIO_UART3_PORT, &gpio);

    gpio.GPIO_Pin   = DRI_GPIO_UART3_RX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(DRI_GPIO_UART3_PORT, &gpio);
#endif
}

void Dri_Gpio_InitAllPins(void)
{
    Dri_Gpio_BezzPinInit();
    Dri_Gpio_Uart1PinInit();
    Dri_Gpio_RelayPinInit();
    Dri_Gpio_OledPinInit();
    Dri_Gpio_MuxPinInit();
    Dri_Gpio_DrivePinInit();
    Dri_Gpio_AdcPinInit();
    Dri_Gpio_AdcI2cPinInit();
    Dri_Gpio_Uart485PinInit();
}
