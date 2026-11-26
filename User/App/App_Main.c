#include "App_Main.h"
#include "App_Cfg.h"
#include "App_Cmd.h"
#include "App_Detect.h"

void App_Main_Init(void)
{
    /*
     * 顺序有依赖：
     *   1) App_Cfg_Init：先读 Flash 参数（无效则用默认值），检测任务要用它；
     *   2) App_Cmd_Init：打开 USART1 接收中断，命令只改 RAM，不依赖检测任务；
     *   3) App_Detect_Init：初始化 Dri_Mux/ADC/继电器并创建 Detect 任务。
     * 三者都在调度器启动前执行（见 main.c）。
     */
    App_Cfg_Init();
    App_Cmd_Init();
    App_Detect_Init();
}
