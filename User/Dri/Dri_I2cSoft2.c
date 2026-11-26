#include "Dri_I2cSoft2.h"
#include "Dri_Gpio.h"
#include "stm32f10x_gpio.h"

/*
 * 半周期延时：72MHz 下约 2us，SCL 约 200kHz。
 * 用 volatile 防止被编译器优化掉；改频率只需改这个次数。
 */
#define DRI_I2CSOFT2_DELAY_LOOP    30U

/* ---------------- 引脚级操作（标准库） ---------------- */
static void Dri_I2cSoft2_Delay(void)
{
    volatile uint32_t n = DRI_I2CSOFT2_DELAY_LOOP;

    while (n != 0U) {
        n--;
    }
}

static void Dri_I2cSoft2_SclHigh(void)
{
    GPIO_SetBits(DRI_GPIO_ADCI2C_PORT, DRI_GPIO_ADCI2C_SCL_PIN);
}

static void Dri_I2cSoft2_SclLow(void)
{
    GPIO_ResetBits(DRI_GPIO_ADCI2C_PORT, DRI_GPIO_ADCI2C_SCL_PIN);
}

static void Dri_I2cSoft2_SdaHigh(void)
{
    GPIO_SetBits(DRI_GPIO_ADCI2C_PORT, DRI_GPIO_ADCI2C_SDA_PIN);
}

static void Dri_I2cSoft2_SdaLow(void)
{
    GPIO_ResetBits(DRI_GPIO_ADCI2C_PORT, DRI_GPIO_ADCI2C_SDA_PIN);
}

/* SDA 切成上拉输入（板上 4.7k 上拉），用来采从机输出 */
static void Dri_I2cSoft2_SdaInput(void)
{
    GPIO_InitTypeDef gpio;

    gpio.GPIO_Pin   = DRI_GPIO_ADCI2C_SDA_PIN;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_Init(DRI_GPIO_ADCI2C_PORT, &gpio);
}

/* SDA 恢复推挽输出，并把输出寄存器预置成高（避免切回瞬间拉低总线） */
static void Dri_I2cSoft2_SdaOutput(void)
{
    GPIO_InitTypeDef gpio;

    GPIO_SetBits(DRI_GPIO_ADCI2C_PORT, DRI_GPIO_ADCI2C_SDA_PIN);

    gpio.GPIO_Pin   = DRI_GPIO_ADCI2C_SDA_PIN;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_Init(DRI_GPIO_ADCI2C_PORT, &gpio);
}

static uint8_t Dri_I2cSoft2_SdaRead(void)
{
    return (GPIO_ReadInputDataBit(DRI_GPIO_ADCI2C_PORT, DRI_GPIO_ADCI2C_SDA_PIN) != Bit_RESET)
           ? 1U : 0U;
}

/* ---------------- 对外接口 ---------------- */
void Dri_I2cSoft2_Init(void)
{
    /* 引脚配置集中在 Dri_Gpio，本模块只负责时序 */
    Dri_Gpio_AdcI2cPinInit();

    /* 总线空闲：SCL / SDA 都为高 */
    Dri_I2cSoft2_SdaHigh();
    Dri_I2cSoft2_SclHigh();
}

void Dri_I2cSoft2_BusRecover(void)
{
    uint8_t i;

    /* SDA 必须放开为输入（只由上拉/从机决定），否则会和从机对拉 */
    Dri_I2cSoft2_SdaInput();
    Dri_I2cSoft2_SclHigh();
    Dri_I2cSoft2_Delay();

    /* 9 个时钟：把卡在数据位中间的从机走完一个字节 */
    for (i = 0U; i < 9U; i++) {
        Dri_I2cSoft2_SclLow();
        Dri_I2cSoft2_Delay();
        Dri_I2cSoft2_SclHigh();
        Dri_I2cSoft2_Delay();
    }

    /* 补一个 STOP（内部会把 SDA 切回推挽输出） */
    Dri_I2cSoft2_Stop();
}

void Dri_I2cSoft2_Start(void)
{
    Dri_I2cSoft2_SdaHigh();
    Dri_I2cSoft2_SclHigh();
    Dri_I2cSoft2_Delay();

    /* SCL 为高时 SDA 由高变低 = 起始条件 */
    Dri_I2cSoft2_SdaLow();
    Dri_I2cSoft2_Delay();

    Dri_I2cSoft2_SclLow();
    Dri_I2cSoft2_Delay();
}

void Dri_I2cSoft2_Stop(void)
{
    Dri_I2cSoft2_SdaOutput();
    Dri_I2cSoft2_SdaLow();
    Dri_I2cSoft2_SclLow();
    Dri_I2cSoft2_Delay();

    Dri_I2cSoft2_SclHigh();
    Dri_I2cSoft2_Delay();

    /* SCL 为高时 SDA 由低变高 = 停止条件 */
    Dri_I2cSoft2_SdaHigh();
    Dri_I2cSoft2_Delay();
}

void Dri_I2cSoft2_StartRepeat(void)
{
    /* 重复起始：SDA 先放开成高，SCL 高电平期间 SDA 再拉低 */
    Dri_I2cSoft2_SdaOutput();
    Dri_I2cSoft2_SdaHigh();
    Dri_I2cSoft2_Delay();
    Dri_I2cSoft2_SclHigh();
    Dri_I2cSoft2_Delay();
    Dri_I2cSoft2_SdaLow();
    Dri_I2cSoft2_Delay();
    Dri_I2cSoft2_SclLow();
    Dri_I2cSoft2_Delay();
}

uint8_t Dri_I2cSoft2_WriteByteAck(uint8_t byte)
{
    uint8_t i;
    uint8_t ack;

    for (i = 0U; i < 8U; i++) {
        if ((byte & 0x80U) != 0U) {
            Dri_I2cSoft2_SdaHigh();
        } else {
            Dri_I2cSoft2_SdaLow();
        }
        Dri_I2cSoft2_Delay();

        Dri_I2cSoft2_SclHigh();
        Dri_I2cSoft2_Delay();
        Dri_I2cSoft2_SclLow();
        Dri_I2cSoft2_Delay();

        byte = (uint8_t)(byte << 1);
    }

    /* 第 9 拍：放开 SDA，让从机拉低（ACK） */
    Dri_I2cSoft2_SdaInput();
    Dri_I2cSoft2_Delay();
    Dri_I2cSoft2_SclHigh();
    Dri_I2cSoft2_Delay();
    ack = (Dri_I2cSoft2_SdaRead() == 0U) ? 1U : 0U;   /* 低电平 = 应答 */
    Dri_I2cSoft2_SclLow();
    Dri_I2cSoft2_Delay();

    Dri_I2cSoft2_SdaOutput();
    return ack;
}

uint8_t Dri_I2cSoft2_ReadByteAck(uint8_t ack)
{
    uint8_t i;
    uint8_t val = 0U;

    Dri_I2cSoft2_SdaInput();

    for (i = 0U; i < 8U; i++) {
        Dri_I2cSoft2_Delay();
        Dri_I2cSoft2_SclHigh();
        Dri_I2cSoft2_Delay();
        val = (uint8_t)((val << 1) | Dri_I2cSoft2_SdaRead());
        Dri_I2cSoft2_SclLow();
        Dri_I2cSoft2_Delay();
    }

    /* 第 9 拍：主机应答（ACK=拉低，NACK=放开） */
    Dri_I2cSoft2_SdaOutput();
    if (ack != 0U) {
        Dri_I2cSoft2_SdaLow();
    } else {
        Dri_I2cSoft2_SdaHigh();
    }
    Dri_I2cSoft2_Delay();
    Dri_I2cSoft2_SclHigh();
    Dri_I2cSoft2_Delay();
    Dri_I2cSoft2_SclLow();
    Dri_I2cSoft2_Delay();

    Dri_I2cSoft2_SdaOutput();
    Dri_I2cSoft2_SdaHigh();

    return val;
}
