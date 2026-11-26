#include "Int_Oled.h"
#include "Dri_I2cSoft.h"

/* ---------------- 面板参数 ---------------- */
#define INT_OLED_WIDTH          128U        /* 列数 */
#define INT_OLED_PAGES          8U          /* 页数（8 行/页，共 64 行） */
#define INT_OLED_CTRL_CMD       0x00U       /* I2C 控制字节：命令 */
#define INT_OLED_CTRL_DATA      0x40U       /* I2C 控制字节：显示数据 */
#define INT_OLED_FONT_W         5U          /* 字模宽度（列） */
#define INT_OLED_FONT_STEP      6U          /* 字符步进 = 5 列 + 1 列间隔 */

/* ---------------- 5x7 点阵字库 ----------------
 * 每个字符 5 字节，一字节一列，bit0 = 最上面一行，bit6 = 第 7 行。
 * 目前只放自检画面用到的字符，后续做界面时按同样格式补全即可。
 */
typedef struct {
    char          ch;
    const uint8_t col[INT_OLED_FONT_W];
} Int_Oled_Glyph_t;

static const Int_Oled_Glyph_t Int_Oled_Font[] = {
    { ' ', { 0x00U, 0x00U, 0x00U, 0x00U, 0x00U } },
    { '0', { 0x3EU, 0x51U, 0x49U, 0x45U, 0x3EU } },
    { '1', { 0x00U, 0x42U, 0x7FU, 0x40U, 0x00U } },
    { '2', { 0x42U, 0x61U, 0x51U, 0x49U, 0x46U } },
    { '3', { 0x22U, 0x41U, 0x49U, 0x49U, 0x36U } },
    { '4', { 0x18U, 0x14U, 0x12U, 0x7FU, 0x10U } },
    { '5', { 0x27U, 0x45U, 0x45U, 0x45U, 0x39U } },
    { '6', { 0x3CU, 0x4AU, 0x49U, 0x49U, 0x30U } },
    { '7', { 0x01U, 0x71U, 0x09U, 0x05U, 0x03U } },
    { '8', { 0x36U, 0x49U, 0x49U, 0x49U, 0x36U } },
    { '9', { 0x06U, 0x49U, 0x49U, 0x29U, 0x1EU } },
    { 'A', { 0x7EU, 0x11U, 0x11U, 0x11U, 0x7EU } },
    { 'B', { 0x7FU, 0x49U, 0x49U, 0x49U, 0x36U } },
    { 'C', { 0x3EU, 0x41U, 0x41U, 0x41U, 0x22U } },
    { 'D', { 0x7FU, 0x41U, 0x41U, 0x22U, 0x1CU } },
    { 'E', { 0x7FU, 0x49U, 0x49U, 0x49U, 0x41U } },
    { 'F', { 0x7FU, 0x09U, 0x09U, 0x09U, 0x01U } },
    { 'G', { 0x3EU, 0x41U, 0x49U, 0x49U, 0x7AU } },
    { 'H', { 0x7FU, 0x08U, 0x08U, 0x08U, 0x7FU } },
    { 'I', { 0x00U, 0x41U, 0x7FU, 0x41U, 0x00U } },
    { 'J', { 0x20U, 0x40U, 0x41U, 0x3FU, 0x01U } },
    { 'K', { 0x7FU, 0x08U, 0x14U, 0x22U, 0x41U } },
    { 'L', { 0x7FU, 0x40U, 0x40U, 0x40U, 0x40U } },
    { 'M', { 0x7FU, 0x02U, 0x0CU, 0x02U, 0x7FU } },
    { 'N', { 0x7FU, 0x04U, 0x08U, 0x10U, 0x7FU } },
    { 'O', { 0x3EU, 0x41U, 0x41U, 0x41U, 0x3EU } },
    { 'P', { 0x7FU, 0x09U, 0x09U, 0x09U, 0x06U } },
    { 'Q', { 0x3EU, 0x41U, 0x51U, 0x21U, 0x5EU } },
    { 'R', { 0x7FU, 0x09U, 0x19U, 0x29U, 0x46U } },
    { 'S', { 0x46U, 0x49U, 0x49U, 0x49U, 0x31U } },
    { 'T', { 0x01U, 0x01U, 0x7FU, 0x01U, 0x01U } },
    { 'U', { 0x3FU, 0x40U, 0x40U, 0x40U, 0x3FU } },
    { 'V', { 0x1FU, 0x20U, 0x40U, 0x20U, 0x1FU } },
    { 'W', { 0x3FU, 0x40U, 0x38U, 0x40U, 0x3FU } },
    { 'X', { 0x63U, 0x14U, 0x08U, 0x14U, 0x63U } },
    { 'Y', { 0x07U, 0x08U, 0x70U, 0x08U, 0x07U } },
    { 'Z', { 0x61U, 0x51U, 0x49U, 0x45U, 0x43U } },
    { 'z', { 0x44U, 0x64U, 0x54U, 0x4CU, 0x44U } },
    { ':', { 0x00U, 0x36U, 0x36U, 0x00U, 0x00U } },
    { '.', { 0x00U, 0x60U, 0x60U, 0x00U, 0x00U } },
    { '-', { 0x08U, 0x08U, 0x08U, 0x08U, 0x08U } },
    { '/', { 0x20U, 0x10U, 0x08U, 0x04U, 0x02U } },
};

/* ---------------- 内部函数 ---------------- */

/* 空循环延时（初始化画面的全亮自检用，不追求精度） */
static void Int_Oled_DelayMs(uint32_t ms)
{
    volatile uint32_t n;

    while (ms != 0U) {
        for (n = 0U; n < 12000U; n++) {
        }
        ms--;
    }
}

/* 发送一条命令 */
static void Int_Oled_WriteCmd(uint8_t cmd)
{
    Dri_I2cSoft_Write(INT_OLED_CTRL_CMD, &cmd, 1U);
}

/* 发送一串显示数据 */
static void Int_Oled_WriteData(const uint8_t *buf, uint16_t len)
{
    Dri_I2cSoft_Write(INT_OLED_CTRL_DATA, buf, len);
}

/* 设置写入位置（页寻址模式：页 + 列低 4 位 + 列高 4 位） */
static void Int_Oled_SetPos(uint8_t x, uint8_t page)
{
    Int_Oled_WriteCmd((uint8_t)(0xB0U | (page & 0x07U)));
    Int_Oled_WriteCmd((uint8_t)(x & 0x0FU));
    Int_Oled_WriteCmd((uint8_t)(0x10U | ((x >> 4) & 0x0FU)));
}

/* 查字模，找不到返回空指针（按空白处理） */
static const uint8_t *Int_Oled_FindGlyph(char ch)
{
    uint8_t i;

    for (i = 0U; i < (uint8_t)(sizeof(Int_Oled_Font) / sizeof(Int_Oled_Font[0])); i++) {
        if (Int_Oled_Font[i].ch == ch) {
            return Int_Oled_Font[i].col;
        }
    }
    return 0;
}

/* SSD1306 上电初始化序列（128x64，内部电荷泵） */
static void Int_Oled_InitSeq(void)
{
    static const uint8_t seq[] = {
        0xAEU,              /* 关显示 */
        0xD5U, 0x80U,       /* 显示时钟分频 */
        0xA8U, 0x3FU,       /* 复用率 1/64 */
        0xD3U, 0x00U,       /* 显示偏移 0 */
        0x40U,              /* 起始行 0 */
        0x8DU, 0x14U,       /* 电荷泵使能 */
        0x20U, 0x02U,       /* 页寻址模式 */
        0xA1U,              /* 段重映射（左右不镜像） */
        0xC8U,              /* COM 反向扫描（上下不镜像） */
        0xDAU, 0x12U,       /* COM 引脚配置 */
        0x81U, 0xCFU,       /* 对比度 */
        0xD9U, 0xF1U,       /* 预充电周期 */
        0xDBU, 0x40U,       /* VCOMH 电压 */
        0xA4U,              /* 显示内容跟随 RAM */
        0xA6U,              /* 正常显示（非反白） */
        0x2EU,              /* 关闭滚动 */
        0xAFU               /* 开显示 */
    };
    uint16_t i;

    for (i = 0U; i < (uint16_t)sizeof(seq); i++) {
        Int_Oled_WriteCmd(seq[i]);
    }
}

/* ---------------- 对外接口 ---------------- */
void Int_Oled_Init(void)
{
    Dri_I2cSoft_Init();
    Int_Oled_InitSeq();

    /* 上电自检 1：全屏点亮 200ms，确认 128x64 像素与对比度正常 */
    Int_Oled_Fill(0xFFU);
    Int_Oled_DelayMs(200U);

    /* 上电自检 2：清屏后显示两行信息 */
    Int_Oled_Clear();
    Int_Oled_ShowStr(0U, 0U, "GD32 OLED");
    Int_Oled_ShowStr(0U, 2U, "72MHz");
}

void Int_Oled_Fill(uint8_t value)
{
    uint8_t buf[32];
    uint8_t page;
    uint8_t col;
    uint16_t i;

    for (i = 0U; i < (uint16_t)sizeof(buf); i++) {
        buf[i] = value;
    }

    for (page = 0U; page < INT_OLED_PAGES; page++) {
        Int_Oled_SetPos(0U, page);
        for (col = 0U; col < INT_OLED_WIDTH; col = (uint8_t)(col + (uint8_t)sizeof(buf))) {
            Int_Oled_WriteData(buf, (uint16_t)sizeof(buf));
        }
    }
}

void Int_Oled_Clear(void)
{
    Int_Oled_Fill(0x00U);
}

void Int_Oled_ShowStr(uint8_t x, uint8_t page, const char *str)
{
    const uint8_t *cols;
    uint8_t buf[INT_OLED_FONT_STEP];
    uint8_t i;

    if (str == 0) {
        return;
    }

    while ((*str != '\0') && (((uint32_t)x + INT_OLED_FONT_STEP) <= INT_OLED_WIDTH)) {
        cols = Int_Oled_FindGlyph(*str);

        for (i = 0U; i < INT_OLED_FONT_W; i++) {
            buf[i] = (cols != 0) ? cols[i] : 0x00U;
        }
        buf[INT_OLED_FONT_W] = 0x00U;      /* 字符间 1 列空白 */

        Int_Oled_SetPos(x, page);
        Int_Oled_WriteData(buf, INT_OLED_FONT_STEP);

        x = (uint8_t)(x + INT_OLED_FONT_STEP);
        str++;
    }
}
