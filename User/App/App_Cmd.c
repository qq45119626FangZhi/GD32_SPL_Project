#include "App_Cmd.h"

#include "App_Cfg.h"
#include "Dri_Uart.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---------------- 参数 ---------------- */

#define APP_CMD_LINE_MAX    48U     /* 一条命令最长 47 字符 */

/*
 * 兼容不带回车/换行的串口工具（SSCOM 默认不勾"发送新行"时发出去只有字符）：
 * 收到最后一个字节后静默这么久，就把缓冲区当成完整一行执行。
 * 仍保留 \r / \n 立即执行，两种方式都能用。
 */
#define APP_CMD_IDLE_EXEC_MS    500U

/* ---------------- 状态 ---------------- */

static char     app_cmd_line[APP_CMD_LINE_MAX];
static uint8_t  app_cmd_len;
static uint32_t app_cmd_last_tick;   /* 最后一个字节到达的 tick */

/* ---------------- 内部实现 ---------------- */

static uint8_t App_Cmd_FindKey(const char *name, App_CfgItem_t *item)
{
    uint8_t i;

    for (i = 0U; i < (uint8_t)APP_CFG_NUM; i++) {
        const char *n = App_Cfg_NameOf((App_CfgItem_t)i);

        if (strcmp(name, n) == 0) {
            *item = (App_CfgItem_t)i;
            return 1U;
        }
    }
    return 0U;
}

static void App_Cmd_Help(void)
{
    (void)printf("[CMD] HELP | GET | SET <KEY> <VAL> | SAVE | RESET | VER\r\n");
    (void)printf("[CMD] KEY: R L P1W P1D P5W P5D DW WL WH ALARM BEEP\r\n");
    (void)printf("[CMD] e.g. SET P1W 10   then   SAVE\r\n");
}

static void App_Cmd_Exec(char *line)
{
    char    *argv[3];
    uint8_t  argc = 0U;
    char    *p = line;

    /* 原地转大写 + 按单个空格分词（最多 3 段：CMD KEY VALUE） */
    while ((*p != '\0') && (argc < 3U)) {
        while (*p == ' ') {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        argv[argc] = p;
        argc++;
        while ((*p != '\0') && (*p != ' ')) {
            if ((*p >= 'a') && (*p <= 'z')) {
                *p = (char)(*p - ('a' - 'A'));
            }
            p++;
        }
        if (*p == ' ') {
            *p = '\0';
            p++;
        }
    }

    if (argc == 0U) {
        return;
    }

    if (strcmp(argv[0], "HELP") == 0) {
        App_Cmd_Help();
    } else if (strcmp(argv[0], "GET") == 0) {
        App_Cfg_Print();
    } else if (strcmp(argv[0], "VER") == 0) {
        (void)printf("[CMD] LEAK-DETECT FW 2026-11-20 (cfg v2)\r\n");
    } else if (strcmp(argv[0], "SAVE") == 0) {
        (void)App_Cfg_Save();
    } else if (strcmp(argv[0], "RESET") == 0) {
        App_Cfg_SetDefault();
        (void)printf("[CMD] defaults in RAM (SAVE to keep)\r\n");
        App_Cfg_Print();
    } else if (strcmp(argv[0], "SET") == 0) {
        App_CfgItem_t item;
        uint32_t      value;

        if (argc < 3U) {
            (void)printf("[CMD] usage: SET <KEY> <VALUE>\r\n");
            return;
        }
        if (App_Cmd_FindKey(argv[1], &item) == 0U) {
            (void)printf("[CMD] unknown key '%s'\r\n", argv[1]);
            return;
        }
        value = (uint32_t)strtoul(argv[2], 0, 10);
        if (App_Cfg_Set(item, value) == 0U) {
            (void)printf("[CMD] rejected: %s=%lu out of range\r\n",
                         App_Cfg_NameOf(item), (unsigned long)value);
            return;
        }
        (void)printf("[CMD] %s=%lu (RAM)  SAVE to keep\r\n",
                     App_Cfg_NameOf(item), (unsigned long)App_Cfg_ValueOf(item));
    } else {
        (void)printf("[CMD] unknown command '%s' (try HELP)\r\n", argv[0]);
    }
}

/* ---------------- 对外接口 ---------------- */

void App_Cmd_Init(void)
{
    app_cmd_len       = 0U;
    app_cmd_last_tick = 0UL;
    Dri_Uart_RxIrqEnable();
}

void App_Cmd_Poll(void)
{
    uint8_t byte;

    while (Dri_Uart_RxPop(&byte) != 0U) {
        app_cmd_last_tick = xTaskGetTickCount();

        if ((byte == '\r') || (byte == '\n')) {
            if (app_cmd_len > 0U) {
                app_cmd_line[app_cmd_len] = '\0';
                App_Cmd_Exec(app_cmd_line);
                app_cmd_len = 0U;
            }
        } else if ((byte == 0x08U) || (byte == 0x7FU)) {     /* 退格 / DEL */
            if (app_cmd_len > 0U) {
                app_cmd_len--;
            }
        } else if (app_cmd_len < (uint8_t)(APP_CMD_LINE_MAX - 1U)) {
            app_cmd_line[app_cmd_len] = (char)byte;
            app_cmd_len++;
        } else {
            /* 超长：丢弃整行，避免半条命令被误执行 */
            app_cmd_len = 0U;
        }
    }

    /*
     * 没有 \r / \n 的收尾：静默 APP_CMD_IDLE_EXEC_MS 后当成完整一行执行。
     * 这样 SSCOM 不勾"发送新行"也能用（2026-11-19 现场踩过：发出 'RLY 1' 无任何回显）。
     */
    if ((app_cmd_len > 0U) &&
        ((uint32_t)(xTaskGetTickCount() - app_cmd_last_tick) >=
         (uint32_t)pdMS_TO_TICKS(APP_CMD_IDLE_EXEC_MS))) {
        app_cmd_line[app_cmd_len] = '\0';
        App_Cmd_Exec(app_cmd_line);
        app_cmd_len = 0U;
    }
}
