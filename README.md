# HELIOS 2026 电控考核

三个任务的代码、文档与测试数据统一放在这一个仓库里。

| 任务 | 主要内容 | 目录 | 状态 |
|---|---|---|---|
| 任务 01 Frameworks | Interface / BSP / Device / Model / App 分层框架（C 语言实现），FreeRTOS | `firmware/` | 🚧 60% |
| 任务 02 Gimbal Master | yaw-pitch 二轴自稳云台 + 上位机 | `firmware/` + `host/` | 🚧 50%（闭环受硬件故障阻塞） |
| 任务 03A 倒立摆仿真 | Webots 一阶倒立摆建模与控制对比 | `sim/` | ⬜ 未开始 |

## 当前状态（提交前更新）

**已完成并验证**

- MPU6050 + DMP 姿态解算（曾正常运行，10Hz 上报、0 错帧）
- 双舵机 PWM（TIM3 CH1/CH2，50Hz，500~2500us）
- 位置式 PID、上电自校准、传感器掉线保护（100ms 无数据停止输出）
- FreeRTOS 四任务（Sensor / Control / Comm / Idle），堆 12KB，栈余量 >60%
- 串口协议（帧头 + CRC16 + 状态机解析），10 帧/秒
- 上位机实时波形（PyQt5 + pyqtgraph）
- 串口下发指令：设目标角（0x10）、在线改 PID（0x11），带 ACK
- 分层：`interface`（iuart / ipwm）、`bsp`（uart_stm32 / pwm_stm32）、`device`（servo）、`model`（pid）

**未完成 / 已知问题**

- **MPU6050 的 DMP 固件加载失败**（`mpu_init_ret = 4`），闭环无法现场验证；
  基础 I2C 通信正常（WHO_AM_I 可读），怀疑与接线接触/总线速率有关，尚未解决
- App 层未拆分：`Gimbal_Init/Update` 仍在 `main.c`（计划见 `docs/09-任务01实施计划.md`）
- 未加统一错误码、日志接口
- 未做 UART 中断/DMA 第二种传输方式
- 未移植到第二块板（无 F407 实物）
- 演示视频未录制
- 任务 03A 未开始

## 目录说明

```
helios-2026/
├── firmware/
│   ├── Core/          CubeMX 生成：HAL 初始化、任务创建、main.c
│   ├── interface/     接口层：iuart.h / ipwm.h（与芯片无关）
│   ├── bsp/           板级实现：uart_stm32 / pwm_stm32
│   ├── device/        器件抽象：servo（角度→脉宽）
│   ├── model/         算法：pid
│   ├── common/        通用组件：crc16 / frame（协议打包与解析）
│   └── build/         构建产物（不提交）
├── host/              上位机：monitor.py（波形）/ cmd_test.py（指令测试）
├── docs/              进度、协议、架构、决策、问题记录、AI 会话、代码地图
├── docs/test/         测试证据（CRC 验证、串口记录、波形截图）
└── README.md
```

## 开发环境

| 项 | 版本/型号 |
|---|---|
| 主控 | STM32F103C8T6（最小系统板） |
| 工具链 | arm-none-eabi-gcc 14.3（STM32Cube 自带）+ CMake 4.4 + Ninja |
| RTOS | FreeRTOS（CubeMX 生成，CMSIS-RTOS V1） |
| 调试 | J-Link + SEGGER Ozone 3.32 |
| 上位机 | Python 3.11 + pyserial + PyQt5 + pyqtgraph |

> F407 移植未做：没有该板实物，移植步骤只写在文档里，未实测。

## 编译

```bash
cd firmware
cmake -S . -B build/Debug -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build/Debug
```

产物：`firmware/build/Debug/duoji.elf`

## 运行上位机

```bash
py host/monitor.py            # 实时波形
py host/cmd_test.py COM7 0 0  # 下发目标角，验证 ACK
```

## 关于 AI 的使用

本项目使用 AI Agent 辅助理解概念、排查问题和生成部分代码。
所有关键结论都经过**手册核对 / 代码验证 / 实测现象**确认，
走错的路也保留在会话记录里。

- 完整披露（用了什么、哪些是 AI 写的、怎么验证的）：[`docs/13-AI使用说明.md`](docs/13-AI使用说明.md)
- 会话摘录（17 节）：[`docs/ai-logs/01-会话摘录.md`](docs/ai-logs/01-会话摘录.md)

## 文档索引

| 文档 | 内容 |
|---|---|
| [01-进度](docs/01-进度.md) | 各项完成情况与提交物清单 |
| [02-通信协议](docs/02-通信协议.md) | 帧格式、命令定义、带宽核算 |
| [03-软件架构](docs/03-软件架构.md) | 分层与依赖方向 |
| [04-决策记录](docs/04-决策记录.md) | 8 条技术取舍（ADR） |
| [05-问题记录](docs/05-问题记录.md) | 踩过的坑与排查过程 |
| [06-电器拓扑](docs/06-电器拓扑.md) | 供电与信号连接 |
| [08-代码地图](docs/08-代码地图.md) | 文件职责、主链路、必会函数 |
| [09-任务01实施计划](docs/09-任务01实施计划.md) | 剩余步骤与所需知识 |
| [10-停止推进说明](docs/10-停止推进说明.md) | 云台停止推进的真实原因与证据 |
| [11-项目复盘](docs/11-项目复盘.md) | 完整流程、分工、关键决策、面试问答 |
| [13-AI使用说明](docs/13-AI使用说明.md) | AI 使用范围与验证方式（主动披露） |
| [00-提交规范](docs/00-提交规范.md) | commit message 规范 |
| [AI 会话摘录](docs/ai-logs/01-会话摘录.md) | 与 AI 的关键对话 |
