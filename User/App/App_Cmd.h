#ifndef APP_CMD_H
#define APP_CMD_H

#include "stm32f10x.h"

/*
 * 串口命令（USART1，115200 8N1，回车/换行结束，命令不区分大小写）
 * 需求文档 §二.3 / §五.3 的"参数配置入口"——本板无按键，串口是唯一入口。
 *
 *   HELP                 打印命令表
 *   GET                  打印当前参数
 *   SET <KEY> <VALUE>    改一项（只改 RAM，重启丢失）
 *   SAVE                 写入内部 Flash 末页（掉电保存）
 *   RESET                恢复默认值（只改 RAM，需要 SAVE 才生效到 Flash）
 *   VER                  打印固件标识
 *
 * KEY：R（mΩ/m）、L（m）、P1W/P1D（P1 湿/干门限 mV）、P5W/P5D、
 *      DW（激励链最低电压 mV）、WL/WH（水浸区间 mV）、ALARM（0/1）、
 *      BEEP（0/1，蜂鸣器总开关：0 = 继电器照常吸合但不响）
 */

/* 初始化：打开 USART1 接收中断（任务调度器启动前调用） */
void App_Cmd_Init(void);

/* 在任务上下文周期调用（建议 1s 内至少一次），解析已收到的完整行 */
void App_Cmd_Poll(void);

#endif /* APP_CMD_H */
