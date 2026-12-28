# 外部依赖与资料

## 1. 必装：逐飞 CYT4BB7 开源库

- 仓库：<https://gitee.com/seekfree/CYT4BB7_Library>
- 官网资料中心：<https://www.seekfree.com.cn/>
- 许可证：**GPL-3.0**（以官方仓库的 LICENSE 为准）
- 用途：CYT4BB7 的芯片驱动、外设接口、IAR 工程编译所需的 SDK / 头文件 / 静态库。

本仓库**不包含**该库。原因是它会显著增大仓库、并与上游源码重复；另外，使用时应以官方仓库为准，而不是使用一份来源不明的副本。下载后请按 [../firmware/libraries/README.md](../firmware/libraries/README.md) 放回 `firmware/libraries/`。

官方仓库在整理本快照时显示的 `master` 版本为 **V3.11.0**。本快照没有保留原始 `libraries/doc` 中的版本文件，所以没有在源码中锁定具体 commit；如果编译时发现 API 不一致，请对照 IAR 工程和 `user/` 的 include，选择兼容的官方版本。

## 2. 工具链

| 工具 / 库 | 用途 | 备注 |
|---|---|---|
| IAR Embedded Workbench for Arm 9.40.1 | 编译 CYT4BB7 下位机 | 商业软件；版本来自源码头部注释 |
| CMSIS-DAP / J-Link | 下载固件 | 在 IAR Debugger 设置中按实际调试器选择 |
| Ubuntu 24.04（aarch64） | Orange Pi Zero 2W 板端系统 | 比赛时记录的内核为 6.1.31-sun50iw9 |
| ROS 2 Jazzy | 串口桥、launch 和系统集成 | Apache-2.0 |
| C++17 / CMake / colcon | 编译上位机 | Ubuntu 24.04 工具链 |
| OpenCV 4 | 图像采集和处理 | Apache-2.0 |
| NCNN | 数字分类推理 | BSD-3-Clause；板端使用静态库 |
| OpenMP | NCNN / 视觉线程并行 | 随编译器运行时提供 |
| 逐飞 CYT4BB7 开源库 | MCU 驱动与 SDK | GPL-3.0，不在仓库内 |

上位机 CMake 期望 NCNN 在 `~/ncnn-install` 下，并且包含 `include/ncnn/net.h` 与 `lib/libncnn.a`；如果不同，请修改 `vision/package/CMakeLists.txt` 的 `NCNN_ROOT`，或者在板端使用相同路径。

## 3. 硬件和模型

- 主控：Orange Pi Zero 2W（Allwinner H618，4×Cortex-A53）。
- 下位机：CYT4BB7（IAR，CM7_0 运行应用）。
- 传感器：USB UVC 相机、IMU660RC、左右增量式编码器、母线电压 ADC。
- 执行器：左右两路电机、一个舵机。
- 代码包含 YDLIDAR X3Pro 串口接口，但本项目的核心闭环以相机、编码器、IMU 为主；如果需要雷达，请自行确认型号、供电和串口。
- 数字模型：`vision/models/digit_cls/digit_cls.ncnn.param` / `.bin`。模型和训练数据属于团队的比赛资产，本仓库未额外声明模型的复用许可。

## 4. 没有随仓库分发的资料

| 资料 | 当前状态 | 建议 |
|---|---|---|
| `libraries/` 逐飞库 | 不在仓库内 | 从官方 Gitee 下载并放到 `firmware/libraries/` |
| 原理图 / PCB / 3D 模型 | 不在源码包内，后续以压缩包上传 Release | 见 [hardware/README.md](../hardware/README.md) |
| PC 地面站 | 源码 / 可执行文件不在本包内 | 若后续公开，建议单独放 Release 或独立仓库 |
| 原始技术报告 / 答辩材料 | 不在本包内，含个人信息 | 如要公开，请先脱敏姓名、学号、联系方式 |
| 单元测试源码 | 不在本包内 | CMake 中 `TRACK_ROBOT_BUILD_TESTS` 需要 `tests/` 才能生成目标 |

## 5. 许可说明

- 逐飞 CYT4BB7 库是 GPL-3.0；下载、修改或再分发该库时，必须遵守其许可证和版权声明。`firmware/PID2.0 - XY/user/cm7_0_isr.c` 等带有逐飞 GPL 头的文件，也应保留原声明。
- `vision/package/package.xml` 中团队自有代码的 license 字段为 `Proprietary`；本仓库没有另加 MIT / Apache 等授权文件。是否开源、采用什么许可证，应由团队决定，并检查与 GPL 依赖的兼容性。
- 在未取得团队许可前，建议把本仓库当作“可查看的作品集”而不是可自由再分发的开源库。
