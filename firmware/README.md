# firmware — CYT4BB7 下位机

本目录对应比赛工程中的 `mcu-V1.1`，运行在 CYT4BB7 上，负责编码器 / IMU 采样、10 ms 控制、舵机与电机输出、H5 串口协议和屏幕显示。

## 入口与目录

- `PID2.0 - XY/iar/cyt4bb7.eww`：IAR 工作区，包含 CM7_0 与 CM7_1 两个工程。
- `PID2.0 - XY/user/`：应用源码（控制、协议、IMU、VOFA、显示、参数）。
- `PID2.0 - XY/iar/icf/`：链接脚本。
- `PID2.0 - XY/iar/project_config/`：IAR 工程文件。
- `libraries/`：**外部依赖，未随仓库分发**。下载与放置方式见 [libraries/README.md](libraries/README.md)。

## 当前实现摘要

- 应用逻辑运行在 `CM7_0`；`CM7_1` 的 `main` 目前只为空循环占位，不做 IPC，不承担业务功能。
- PIT 两个通道都以 10 ms 为基准：
  - `PIT_CH0`（优先级 2）：编码器采样、IMU 姿态更新、视觉偏差读取、`control_update()`；
  - `PIT_CH1`（优先级 3）：按键消抖、VOFA 遥测；每 3 拍（30 ms）执行上位机帧收发和握手超时判断。
- 转向：外环每 6 个控制拍（60 ms）把视觉偏差映射为目标航向；内环每 10 ms 追航向，D 项取陀螺角速度。视觉偏差来自串口 0x06，30 ms 一帧，400 ms 未更新则释放偏置、回退到航向保持。
- 速度：左右轮各自 PI + 前馈，输出限幅 ±50；未发车、终点锁存或目标速度为 0 时电机与方向环冻结，舵机回中。
- 停车：0x02 走“反打 100 ms → 零输出 400 ms → 自动恢复”；0x03 走终点锁存，只能通过板载按键复位。
- 发车：板载按键 `P20_3`（消抖 30 ms，启动前 100 ms 开环死区）。上位机 `0x07` 的发车路径见 [KNOWN_ISSUES.md](../docs/KNOWN_ISSUES.md)。
- 通信：UART4（香橙派 H5）115200，帧格式 `AA 55 CMD LEN PAYLOAD CRC8 0D`，CRC8 多项式 0x07。完整定义见 [link.h](<PID2.0 - XY/user/link.h>)。

## 构建

1. 打开 [PID2.0 - XY/iar/cyt4bb7.eww](<PID2.0 - XY/iar/cyt4bb7.eww>)。
2. 确认 `libraries/` 已按 [libraries/README.md](libraries/README.md) 放好。
3. 使用 IAR EW for Arm 9.40.1（工程头注释中的开发环境）编译 CM7_0 工程。
4. 通过 CMSIS-DAP / J-Link 等调试器下载；下载前确认电机供电和车体安全。

> 本包不包含逐飞库；未恢复 `libraries/` 时工程不能链接。引脚和接线见 [hardware/README.md](../hardware/README.md) 与 [docs/BUILD_AND_RUN.md](../docs/BUILD_AND_RUN.md)。

## 说明

- `user/key.h` 是早期接口遗留，当前应用源码没有 include，也没有对应的 `key.c`。当前发车按键配置在 `param.h`。
- `main_cm7_1.c` 是双核占位入口，当前不参与控制。
- 本仓库自有代码的许可说明见 [DEPENDENCIES.md](../docs/DEPENDENCIES.md)；逐飞库按 GPL-3.0 分发。
