#ifndef APP_MAIN_H
#define APP_MAIN_H

/*
 * 应用层入口
 * 职责：创建业务任务（所有业务逻辑都运行在 FreeRTOS 任务里）
 * 约束：本层不直接操作寄存器，硬件访问一律通过 Int_xxx 接口
 */
void App_Main_Init(void);

#endif /* APP_MAIN_H */
