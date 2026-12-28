# hardware — 硬件说明

本项目使用一块 Orange Pi Zero 2W 主控板和一块 CYT4BB7 下位机板。整车由 3S 电池供电，主要执行器为两路电机和一路舵机，主要反馈为左右编码器和 IMU。硬件细节以队伍原始设计文件为准；本仓库不直接提交原理图 / PCB / 3D 建模源文件。

## 引脚与串口

以下配置取自 [`firmware/PID2.0 - XY/user/param.h`](../firmware/PID2.0%20-%20XY/user/param.h)：

| 功能 | 配置 |
|---|---|
| 左电机 PWM / 方向 | `TCPWM_CH09_P05_0` / `P05_1` |
| 右电机 PWM / 方向 | `TCPWM_CH24_P09_0` / `P09_1` |
| 左编码器 | `TC_CH27`，`P19_2 / P19_3` |
| 右编码器 | `TC_CH07`，`P07_6 / P07_7` |
| 舵机 | `TCPWM_CH13_P00_3` |
| 香橙派 H5 串口（MCU 侧） | `UART4`，`P14_1 (TX) / P14_0 (RX)`，115200，8N1 |
| 启动按键 | `P20_3`，上电后按下接地触发 |
| 无线调试口 | `UART1` 的硬件定义仍保留，但当前 `vofa.c` 只启用 H5 的 `UART4` 链路 |

板间协议与命令定义见 [link.h](../firmware/PID2.0%20-%20XY/user/link.h) 和 [../docs/ARCHITECTURE.md](../docs/ARCHITECTURE.md)。

## 原理图 / PCB / 3D 模型

以下原始文件由队伍保存，**不随本源码仓库分发**：

| 文件 | 说明 |
|---|---|
| `car_pcb.epro2` | 嘉立创 EDA Pro 工程（含原理图、PCB 和封装） |
| `C车模前端摄像头和雷达支撑板.SLDPRT` | C 车模前端摄像头 / 雷达支撑板 SolidWorks 零件 |
| `C车模缩小模型.SLDPRT` | C 车模缩小模型 |
| `USB摄像头固定.SLDPRT` | USB 摄像头固定件 |

这些文件是二进制 CAD 工程，体积和格式都不适合放进 Git 源码仓库。后续会以压缩包形式上传到本仓库的 **Releases**；上传后请把实际链接补到本节。压缩包建议命名为 `aic-hardware-cad.zip`，内含上述四个文件。

> 如果你正在复现硬件：请先确认板子供电、串口电平和电机方向，再按 `param.h` 的引脚表接线。舵机中位 / 左右限幅、电机方向和编码器极性都需要按实车重新标定，不能只依赖源码默认值。

## 资料入口

- 逐飞科技 CYT4BB7 开源库（含核心板原理图、封装、文档）：<https://gitee.com/seekfree/CYT4BB7_Library>
- 逐飞科技官网资料中心：<https://www.seekfree.com.cn/>
