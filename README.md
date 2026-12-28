# AIC 智能车视觉规划赛 · 双核视觉智能车

> 2026 AIC 智能车视觉规划赛全国总决赛二等奖  
> 耄耋先锋队（3 人团队）· 队长：郭林波

**English:** A vision-guided smart car built around two processors: an Orange Pi Zero 2W runs ROS 2 Jazzy, OpenCV and NCNN for perception/decision, while a CYT4BB7 executes the 10 ms control loop. The two boards communicate over UART with an AA55 + CRC8 framed protocol.

本仓库是比赛结束后的源码整理版，包含上车代码、IAR 工程、构建说明和逐文件说明。源码快照日期：**2026-12-28**，对应上位机 `host-V3.0` 与下位机 `mcu-V1.1`。当前仍在重建，发布前请先阅读 [docs/KNOWN_ISSUES.md](docs/KNOWN_ISSUES.md) 中的开放项。

## 项目结果

| 项目 | 记录 |
|---|---|
| 分辨率 / 全链路 | 320 × 240，30.5 fps（单次板端快照） |
| 单帧视觉处理 | 11.02 ms，约 33 ms 帧预算的 33% |
| 数字识别 | 32 类 NCNN（8 数字 × 4 朝向），验证 / 测试 92.1% / 90.2%（n=139 / 133）；可选 TTA 后 92.8% / 94.7% |
| 在线参数 | 180 项，`/params` 读写，写后回读校验 |
| 主控 / 下位机 | Orange Pi Zero 2W / CYT4BB7（IAR EW for Arm） |
| 控制节拍 | 10 ms；转向串级外环 60 ms、内环 10 ms |
| 板间接口 | UART 115200，8N1；AA55 + CMD + LEN + PAYLOAD + CRC8(0x07) + 0D |

> 性能数字来自比赛技术报告和板端记录；部分项目是单次快照或验收目标，不代表长时间统计。完整说明见 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) 和 [docs/KNOWN_ISSUES.md](docs/KNOWN_ISSUES.md)。

## 系统结构

```mermaid
flowchart LR
    CAM["USB UVC 相机"] --> CAP
    PC["PC 地面站<br/>观察 / 调参 / 标定"] -->|WiFi/TCP 8080-8083| CAP
    CAP -->|状态 / 图像| PC
    subgraph PI["Orange Pi Zero 2W · Ubuntu 24.04 · ROS 2 Jazzy"]
        CAP["capture_cv<br/>采集 / 分割 / IPM / 决策 / 偏差合成"]
        BR["serial_bridge_node<br/>ROS 2 串口桥"]
        CAP -->|"/track/steer_cmd"| BR
        BR -->|"/vehicle/telemetry"| CAP
    end
    BR -->|"UART4 115200<br/>0x06 偏差 · 30 ms"| LINK
    subgraph MCU["CYT4BB7 · CM7_0"]
        LINK["link.c<br/>AA55 + CRC8 协议"] --> CTRL["contro.c<br/>10 ms 控制"]
        CTRL --> OUT["电机 / 舵机"]
        FB["编码器 / IMU / ADC"] --> CTRL
    end
    LINK -->|"0x10 姿态 · 0x11 轮速 · 30 ms"| BR
```

- 视觉是软实时：采集、二值化、逆透视、状态机、数字识别都只取“最新值”，不排队。
- 下位机是硬实时：PIT 10 ms 定拍，编码器 / IMU 采样、串级转向和速度闭环在这里完成。
- CYT4BB7 当前启用 `CM7_0`；`CM7_1` 为空闲占位，不参与控制。
- 图像顶部无贡献区域会被抹除；主要感知识别使用 HSV、分段 Otsu、逆透视映射和方位角偏差，数字识别使用 NCNN。

## 仓库结构

| 路径 | 内容 |
|---|---|
| [`vision/`](vision/README.md) | Orange Pi 主控源码、ROS 2 串口桥、NCNN 模型、标定文件和运维脚本（原 `host-V3.0`） |
| [`firmware/`](firmware/README.md) | CYT4BB7 下位机源码与 IAR 工程（原 `mcu-V1.1`）；逐飞库按说明单独下载 |
| [`hardware/`](hardware/README.md) | 原理图 / PCB / 3D 模型说明；二进制 CAD 文件不随源码仓库分发 |
| [`docs/`](docs/README.md) | 架构、文件说明、构建方法、外部依赖和已知问题 |

## 快速开始

### 上位机（Orange Pi）

```bash
# 需要 Ubuntu 24.04、ROS 2 Jazzy、OpenCV、NCNN（~/ncnn-install）
# 目录约定见 vision/README.md 和 docs/BUILD_AND_RUN.md
```

上位机已经包含 `capture_cv`、`serial_bridge_node`、`dataset_capture_node` 三个可执行目标；`package/` 是 ROS 2 包骨架，`src/` 是主程序源码。**不要直接在 `vision/` 里执行 `colcon build`，按文档部署到板端的 `~/code` 和 `~/code/robot_ws` 后再编译。**

### 下位机（CYT4BB7）

```text
1. 从官方 Gitee 下载 CYT4BB7 开源库，放入 firmware/libraries/
2. 用 IAR EW for Arm 打开 firmware/PID2.0 - XY/iar/cyt4bb7.eww
3. 编译 CM7_0 工程并下载到 CYT4BB7
```

逐飞库不在本仓库内，获取方式和许可证见 [docs/DEPENDENCIES.md](docs/DEPENDENCIES.md) 与 [firmware/libraries/README.md](firmware/libraries/README.md)。

## 文件说明

- [docs/FILE_MAP.md](docs/FILE_MAP.md)：按目录解释每个源码文件的职责。
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)：系统数据流、控制时序、协议和降级策略。
- [docs/BUILD_AND_RUN.md](docs/BUILD_AND_RUN.md)：板端部署、编译、烧录和接线。
- [docs/DEPENDENCIES.md](docs/DEPENDENCIES.md)：逐飞库、工具链、模型和第三方许可。
- [docs/KNOWN_ISSUES.md](docs/KNOWN_ISSUES.md)：当前快照的限制、未完成项和验证边界。

## 设计与实现要点

1. **计算分层**：把图像处理和状态机放在 Orange Pi，把确定性控制留在 CYT4BB7，两者只用 30 ms 周期、只传最新值的偏差帧连接。
2. **可解释视觉**：用分段 Otsu、逆透视和方位角构造循迹偏差；用状态机处理环岛、岔道、直角弯、红区、坡道、终点等赛道特征。
3. **数字识别与决策解耦**：32 类 NCNN 只负责数字及朝向分类；`digit_target` 等纯逻辑模块负责目标选择、投票和超时，不把相机细节带进决策层。
4. **控制安全边界**：未发车、终点锁存或目标速度为 0 时冻结方向环并回中；停车由独立状态机接管，超时和缺帧都有门限。
5. **可观测性**：180 项参数在线可调，`/state` 输出状态和阶段耗时；每个时序约束都以明确的常量写在 `param.h` 中。

## 团队与责任

- 项目：2026 AIC 智能车视觉规划赛，全国总决赛二等奖。
- 耄耋先锋队共 3 人。郭林波担任队长，主导识别、路径决策、控制与板间接口方案，统筹车辆装配、硬件适配和整车联调。其余模块由团队共同完成，见[团队分工](TEAM.md)。
- 比赛代码、报告和现场记录归团队所有。
- 第三方依赖：逐飞 CYT4BB7 开源库为 GPL-3.0，未随本仓库分发；下载和使用时请遵守其许可证。
- 团队自有代码在 `vision/package/package.xml` 中标记为 `Proprietary`；本仓库没有为团队代码附加额外开源许可证。若计划以开源许可证发布，请先与团队成员确认，并检查与 GPL 依赖的兼容性。

如果对实现细节感兴趣，建议先看 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)，再对照 [docs/FILE_MAP.md](docs/FILE_MAP.md)。

三个竞赛工程的合并源码包见 [Releases](https://github.com/glb66615/21-SmartCar/releases)。
