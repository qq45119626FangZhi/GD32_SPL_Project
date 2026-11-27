# 漏水检测仪固件（STM32 + SPL + FreeRTOS）

基于 GD32F103 系列 MCU 与标准外设库（SPL）开发的线缆漏水检测设备固件。系统通过 4052 模拟开关与 4066 四路开关切换激励/采样通道，使用内部 ADC 或外置 SGM58031 采集电压，完成 **P1 / P5 双路漏液检测**、**断线与水浸判定**、**简易故障定位**，并通过 OLED 本地显示、RS485 上报、蜂鸣器与继电器实现人机交互和报警联动。

> 工程已更名为 `GD32_SPL`，工程文件为 `GD32_SPL.uvprojx`，输出名为 `GD32_SPL`；此前的 `Led` 命名仅为历史遗留，并非 LED 例程。

## 功能特性

- **双路漏液检测**
  - P1：黄线加 3V3 激励、黑线经 4kΩ 下拉，4052 ch0，ADC1/PA2 采样。
  - P5：红线加 3V3 激励、绿线经 4kΩ 下拉，4052 ch1，ADC0/PA1 采样。
  - 默认判定：湿门限 ≥ 8 mV，干门限 ≤ 4 mV，中间值保持上一状态（回差）。
- **阶段二诊断**：支持断线检测、水浸状态判断（0 干燥 / 1 水浸 / 2 未知）与故障距离 L1 估算；每 2 秒扫描 V1~V10 十点电压。
- **本地显示**：SSD1306 OLED（软件 I2C），显示检测状态与扩展电压信息。
- **通信接口**
  - USART1：115200 8N1 调试口，支持命令 `HELP / GET / SET / SAVE / RESET / VER`。
  - USART3 + MAX13487E：9600 8N1 RS485 上报口，每轮输出 `$LD` 与 `$VS` 两行 ASCII 数据。
- **报警联动**：漏水时继电器吸合，蜂鸣器以“响 100 ms / 停约 1 s”节奏提示；可通过参数独立关闭蜂鸣或阶段二联动。
- **参数掉电保存**：运行期参数写入芯片内部 Flash 末页，采用 magic + 版本 v2 + CRC16 校验，并带取值范围校验（防止湿/干门限写反）。
- **软件架构**：`main()` 仅负责时钟、引脚和模块初始化，随后启动 FreeRTOS 调度器；检测业务运行在独立任务中。

## 目录结构

```text
STM32_SPL_Project/
├── User/
│   ├── main.c                  # 入口：时钟、GPIO、模块初始化、启动调度器
│   ├── stm32f10x_conf.h        # SPL 外设开关配置
│   ├── stm32f10x_it.c/.h       # 中断服务程序（仅保留 USART1）
│   ├── App/                    # 应用层：主初始化、Flash 参数、串口命令、检测任务
│   ├── Dri/                    # 驱动层：时钟/GPIO/ADC/蜂鸣器/继电器/I2C/串口/模拟开关
│   ├── Int/                    # 器件接口层：OLED、SGM58031 外置 ADC
│   ├── Doc/                    # GD32F103 数据手册、漏水检测仪原理图
│   └── thirdpart/FreeRTOS/     # FreeRTOS 内核、移植层与配置
├── FWLIB/                      # STM32F10x 标准外设库 SPL V3.5.0（src/inc）
├── CMSIS/                      # Cortex-M3 核心文件与器件头文件
├── Startup/                    # startup_stm32f10x_hd.s 启动文件
├── DebugConfig/                # Keil 调试器 MCU 配置
├── GD32_SPL.uvprojx / GD32_SPL.uvoptx    # Keil MDK 工程与选项
└── README.md
```

## 硬件与外设映射

实际硬件以 **GD32F103C8T6** 为目标；Keil 工程中配置为 STM32F103ZE / HD（512 KB Flash 算法），使用时请按实际芯片容量核对器件型号、启动文件与 Flash 算法。

| 功能 | 引脚 / 参数 |
| --- | --- |
| 系统时钟 | HSE 8 MHz × 9 = 72 MHz（代码中提供 GD32 108 MHz 切换宏）；SysTick 1000 Hz |
| 蜂鸣器 | PA4，高电平有效，GPIO 翻转产生约 2.7 kHz 方波 |
| 继电器 | PB14，高电平吸合 |
| OLED 软件 I2C | PB1 = SCL，PB2 = SDA |
| 4052 通道选择 | PB6 = S1，PB7 = S2 |
| 4066 激励控制 | PB3 / PB4 / PB5 / PA15，高电平使能 |
| 内部 ADC | PA1 = ADC0（4052 1Z），PA2 = ADC1（4052 2Z），12 位，3.3 V / 4095 |
| 外置 ADC 软件 I2C | PB8 = SCL，PB9 = SDA，SGM58031 地址 0x48（4.7 kΩ 上拉） |
| 调试串口 USART1 | PA9 = TX，PA10 = RX，115200 8N1，RX 中断 + 环形缓冲 |
| RS485（USART3） | PB10 = TX，PB11 = RX，9600 8N1，MAX13487E 自动方向，无 DE/RE 控制脚 |

> 注意：PA0（WAKEUP）原理图上未连接，ADC 不使用 PA0；RS485 不使用 USART2，因为 PA2 已被 P1 检测占用。

## 编译与烧录

1. 使用 **Keil MDK uVision**（工程配置为 AC5 V5.06 update 7）打开 `GD32_SPL.uvprojx`。
2. 预定义宏：`USE_STDPERIPH_DRIVER, STM32F10X_HD`。
3. 包含路径：`.\User`、`.\User\Int`、`.\User\Dri`、`.\User\App`、`.\User\thirdpart\FreeRTOS\include`、`.\FWLIB\inc`、`.\FWLIB\src`、`.\CMSIS`。
4. 执行 Build / Rebuild，输出位于 `.\Objects\`（默认为 `GD32_SPL.axf`；若需要独立 `.hex` 文件，请在 Output 中勾选 **Create HEX File**）。
5. 通过 ST-Link（SWD）烧录；请按实际芯片容量核对 Flash 算法（工程预设 `STM32F10x_512.FLM`）。

中断说明：`SVC_Handler`、`PendSV_Handler`、`SysTick_Handler` 由 FreeRTOS 的 `port.c` 接管，`stm32f10x_it.c` 中不可重复定义；该文件仅保留 `USART1_IRQHandler()` 并转调 `Dri_Uart_IRQHandler()`。

## 使用说明

### 调试串口命令（USART1，115200 8N1）

命令自动转换为大写，支持 `\r` / `\n` 立即执行；若串口工具未发送换行，停止输入 500 ms 后也会执行当前行。

| 命令 | 说明 |
| --- | --- |
| `HELP` | 打印命令与参数 key 列表 |
| `GET` | 打印当前所有参数 |
| `SET <KEY> <VALUE>` | 修改 RAM 中的参数（需 `SAVE` 才能掉电保存） |
| `SAVE` | 将当前参数写入 Flash 末页 |
| `RESET` | 恢复编译期默认值（仅 RAM，需 `SAVE` 保存） |
| `VER` | 查看固件版本信息 |


参数 key 与默认值：

| Key | 含义 | 默认值 |
| --- | --- | --- |
| `R` | 单位长度电阻，单位 mΩ/m（100 = 0.100 Ω/m） | 100 |
| `L` | 线缆总长，单位 m | 100 |
| `P1W` | P1 湿门限，单位 mV | 8 |
| `P1D` | P1 干门限，单位 mV | 4 |
| `P5W` | P5 湿门限，单位 mV | 8 |
| `P5D` | P5 干门限，单位 mV | 4 |
| `DW` | 激励链最低电压，单位 mV | 1500 |
| `WL` | 水浸区下限，单位 mV | 200 |
| `WH` | 水浸区上限，单位 mV | 3000 |
| `ALARM` | 阶段二故障是否联动报警，0/1 | 0 |
| `BEEP` | 蜂鸣器总开关，0/1 | 1 |

<img width="1183" height="842" alt="原理图" src="https://github.com/user-attachments/assets/cd37b710-ae5f-4f6c-a904-cad01b2ba2c2" />
<img width="444" height="625" alt="PCB-布线图-正" src="https://github.com/user-attachments/assets/be1e5b78-5d94-4f24-8573-d611aeff1623" />
<img width="449" height="633" alt="PCB-布线图-反" src="https://github.com/user-attachments/assets/a6b6e7a8-1af8-43eb-a3cc-cc880991d9a6" />
<img width="540" height="761" alt="PCB-3D预览-正" src="https://github.com/user-attachments/assets/7d7f3338-697e-4ec1-83eb-27790b875770" />
<img width="528" height="734" alt="PCB-3D预览-反" src="https://github.com/user-attachments/assets/8363ae39-1e05-4736-8518-a712f47ad463" />


