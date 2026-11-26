#include "Int_Sgm58031.h"
#include "Dri_I2cSoft2.h"

/*
 * SGM58031（与 ADS1115 寄存器兼容）：
 *   0x00 Conversion（16 位，有符号，MSB 先）
 *   0x01 Config
 * Config 位：OS[15] MUX[14:12] PGA[11:9] MODE[8] DR[7:5] COMP_MODE[4] COMP_POL[3]
 *            COMP_LAT[2] COMP_QUE[1:0]
 *   本模块统一用：MODE=1（单次）、DR=100（128SPS）、COMP_QUE=11（关闭比较器）
 */

#define INT_SGM58031_REG_CONV       0x00U
#define INT_SGM58031_REG_CFG        0x01U

/* OS=0、MUX=100(AIN0-GND)、PGA=001(±4.096V)、MODE=1、DR=100、COMP=11 */
#define INT_SGM58031_CFG_PROBE      0x4383U

/* 探测时比较的有效位（OS/MUX/PGA/MODE/DR/COMP） */
#define INT_SGM58031_CFG_MASK       0x7FFFU

static uint8_t int_sgm58031_addr;       /* 0 = 未找到，否则 0x48~0x4B */
static uint8_t int_sgm58031_ok;

static int32_t Int_Sgm58031_FsrMv(uint8_t pga)
{
    switch (pga) {
    case INT_SGM58031_PGA_6144: return 6144L;
    case INT_SGM58031_PGA_4096: return 4096L;
    case INT_SGM58031_PGA_2048: return 2048L;
    case INT_SGM58031_PGA_1024: return 1024L;
    case INT_SGM58031_PGA_0512: return 512L;
    case INT_SGM58031_PGA_0256: return 256L;
    default:                    return 4096L;
    }
}

/* 写 16 位寄存器：START + ADDR|W + reg + hi + lo + STOP */
static uint8_t Int_Sgm58031_WriteReg(uint8_t addr, uint8_t reg, uint16_t val)
{
    uint8_t ack;

    Dri_I2cSoft2_Start();
    ack  = Dri_I2cSoft2_WriteByteAck((uint8_t)(addr << 1));
    ack &= Dri_I2cSoft2_WriteByteAck(reg);
    ack &= Dri_I2cSoft2_WriteByteAck((uint8_t)(val >> 8));
    ack &= Dri_I2cSoft2_WriteByteAck((uint8_t)(val & 0xFFU));
    Dri_I2cSoft2_Stop();

    return ack;
}

/* 读 16 位寄存器：START + ADDR|W + reg + 重复START + ADDR|R + hi + lo + STOP */
static uint8_t Int_Sgm58031_ReadReg(uint8_t addr, uint8_t reg, uint16_t *val)
{
    uint8_t ack;
    uint8_t hi;
    uint8_t lo;

    Dri_I2cSoft2_Start();
    ack  = Dri_I2cSoft2_WriteByteAck((uint8_t)(addr << 1));
    ack &= Dri_I2cSoft2_WriteByteAck(reg);
    Dri_I2cSoft2_StartRepeat();
    ack &= Dri_I2cSoft2_WriteByteAck((uint8_t)((addr << 1) | 1U));
    hi = Dri_I2cSoft2_ReadByteAck(1U);
    lo = Dri_I2cSoft2_ReadByteAck(0U);
    Dri_I2cSoft2_Stop();

    *val = (uint16_t)(((uint16_t)hi << 8) | (uint16_t)lo);
    return ack;
}

uint8_t Int_Sgm58031_Init(void)
{
    uint8_t  addr;
    uint8_t  ok = 0U;
    uint16_t val;

    int_sgm58031_addr = 0U;
    int_sgm58031_ok   = 0U;

    /* 走外部 ADC 专用软件 I2C（PB8/PB9），先确保总线空闲；与 OLED 的 PB1/PB2 互不影响 */
    Dri_I2cSoft2_Init();

    /*
     * 复位前若正在读 SGM58031，从机会一直拉住 SDA，导致复位后首次探测全部 NACK
     * （实机现象：Init 失败回退内部 ADC，紧接着 BusScan 又能读到 0x48）。
     * 探测前先做一次总线恢复。
     */
    Dri_I2cSoft2_BusRecover();

    for (addr = INT_SGM58031_ADDR_BASE;
         addr < (uint8_t)(INT_SGM58031_ADDR_BASE + INT_SGM58031_ADDR_NUM);
         addr++) {
        if (Int_Sgm58031_WriteReg(addr, INT_SGM58031_REG_CFG, INT_SGM58031_CFG_PROBE) == 0U) {
            continue;                       /* 该地址无应答 */
        }
        if (Int_Sgm58031_ReadReg(addr, INT_SGM58031_REG_CFG, &val) == 0U) {
            continue;
        }
        if ((val & INT_SGM58031_CFG_MASK) != INT_SGM58031_CFG_PROBE) {
            continue;                       /* 读回不一致：不是本器件 */
        }

        int_sgm58031_addr = addr;
        int_sgm58031_ok   = 1U;
        ok = 1U;
        break;
    }

    return ok;
}

uint8_t Int_Sgm58031_IsPresent(void)
{
    return int_sgm58031_ok;
}

uint8_t Int_Sgm58031_GetAddr(void)
{
    return int_sgm58031_addr;
}

uint8_t Int_Sgm58031_ReadSeMv(uint8_t ain, uint8_t pga, int32_t *mv)
{
    uint16_t cfg;
    uint16_t val;
    int32_t  fsr;
    int16_t  raw;
    uint8_t  i;

    if ((int_sgm58031_ok == 0U) || (mv == 0) || (ain > 3U) ||
        (pga > INT_SGM58031_PGA_0256)) {
        return 0U;
    }

    /* OS=1 启动一次单次转换；MUX=100+ain 选单端输入；PGA 按量程 */
    cfg = (uint16_t)(0x8000U
                     | (uint16_t)((uint16_t)(4U + ain) << 12)
                     | (uint16_t)((uint16_t)pga << 9)
                     | 0x0100U      /* MODE = 单次 */
                     | 0x0080U      /* DR = 128SPS */
                     | 0x0003U);    /* 关闭比较器 */

    if (Int_Sgm58031_WriteReg(int_sgm58031_addr, INT_SGM58031_REG_CFG, cfg) == 0U) {
        return 0U;
    }

    /* 等转换结束：读回 Config 的 OS 位变 1（128SPS 约 8ms，轮询 48 次足够） */
    for (i = 0U; i < 48U; i++) {
        if (Int_Sgm58031_ReadReg(int_sgm58031_addr, INT_SGM58031_REG_CFG, &val) == 0U) {
            return 0U;
        }
        if ((val & 0x8000U) != 0U) {
            break;
        }
    }
    if (i >= 48U) {
        return 0U;                          /* 转换超时 */
    }

    if (Int_Sgm58031_ReadReg(int_sgm58031_addr, INT_SGM58031_REG_CONV, &val) == 0U) {
        return 0U;
    }

    raw = (int16_t)val;
    fsr = Int_Sgm58031_FsrMv(pga);
    *mv = ((int32_t)raw * fsr) / 32768L;

    return 1U;
}
