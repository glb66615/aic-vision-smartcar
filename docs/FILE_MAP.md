# 文件说明

本文件按“目录 → 职责”解释当前源码快照。源码快照来源于 `host-V3.0` 与 `mcu-V1.1`；打包时对部分与当前常量不一致的时序注释做了校正，并在 [KNOWN_ISSUES.md](KNOWN_ISSUES.md) 中保留待确认项。

## 1. 顶层

```text
aic-vision-smartcar/
├─ README.md                 项目入口
├─ docs/                     架构、文件说明、构建、依赖和已知问题
├─ hardware/                 引脚说明与 CAD 下载说明
├─ vision/                   Orange Pi 主控（原 host-V3.0）
└─ firmware/                 CYT4BB7 下位机（原 mcu-V1.1）
```

| 路径 | 说明 |
|---|---|
| `README.md` | 项目结果、系统结构、快速开始和仓库入口 |
| `docs/ARCHITECTURE.md` | 数据流、控制时序、协议和降级行为 |
| `docs/FILE_MAP.md` | 本文件 |
| `docs/BUILD_AND_RUN.md` | 板端编译、部署、IAR 构建和接线 |
| `docs/DEPENDENCIES.md` | 逐飞库、外部工具和许可 |
| `docs/KNOWN_ISSUES.md` | 已知限制、未闭环项和验证边界 |
| `hardware/README.md` | 引脚、串口和 CAD 源文件说明 |
| `.gitignore` | 过滤 Keil/IAR 编译产物、缓存、CAD 二进制和外部库 |

## 2. vision — Orange Pi 主控

### 2.1 `src/capture_cv.cpp`

单进程主程序，承担相机采集、视觉流水线、场景状态机装配、控制偏差合成、HTTP 接口和 MJPEG 推流。相机线程、控制接口和数字识别 worker 的边界都在这一层明确起来。代码约 3243 行，具体模块由下方 `src/vision/`、`src/modules/`、`src/platform/` 提供。

### 2.2 `src/vision/` — 基础视觉

| 文件 | 职责 |
|---|---|
| `digit_marginalize.hpp` | 把 32 类（8 数字 × 4 朝向）CNN logits 合并成 8 个数字的对数概率；纯头文件，可脱离 OpenCV/NCNN 单测 |
| `hsv_targets.hpp` | 用 HSV 阈值和形状特征检测红区 / 黄色等目标；替代早期模型推理，降低板端负载 |
| `ipm_map.hpp` | 逆透视（鸟瞰）映射表；基于标定参数的整数双线性查表 |
| `map_status_text.hpp` | 地图 / 场景状态的 HUD 文本和字形数据 |
| `red_gate.hpp` | 红区候选框大小闸门（红色像素数、外接框占比等），抑制把红色立柱误判为红区 |
| `road_params.hpp` | 路面掩码和取点参数快照；算法侧显式接收参数，不依赖全局调参表 |
| `road_runs.hpp` | 按行提取路面游程，供边缘和中线使用 |
| `sticker_digit.hpp` | 数字贴纸矫正、NCNN 分类和多帧投票 |
| `stop_status_text.hpp` | 终点 / 停车状态的 HUD 文本和字形数据 |
| `track_edges.hpp` | 一帧循迹结果的数据载体（边线、拐点、掩码和时间戳等） |
| `yellow_line_detect.hpp` | 黄线检测器 |
| `yellow_stop.hpp` | 黄线停车触发逻辑；不等待下位机 0x12 回执 |

### 2.3 `src/modules/` — 纯逻辑状态机

多数文件不依赖 OpenCV / ROS，输入输出由调用方显式传入，便于在本机编译测试。

| 文件 | 职责 |
|---|---|
| `blind_right_turn.hpp` | 盲右弯兜底：岔道地图、里程、航向、丢线条件下产生一次性偏置 |
| `centerline.hpp` | 中线取点、帧间滤波、行内平滑和前视路线 |
| `corner_detect.hpp` | 边线拐点检测器（直线 / 二次拟合、滑窗和角度门限） |
| `digit_scan.hpp` | 数字贴纸扫描流程：检测、矫正、分类、投票；不拥有线程，由 worker 驱动 |
| `digit_target.hpp` | 数字目标选择：数字大小优先、迟滞、丢失保持和观测年龄门限 |
| `end_stop.hpp` | 赛道到头 / 终点停车判定：上边缘、全黑、缺路和起点里程门控 |
| `fork_route.hpp` | 岔道路径状态机：右窗口尖点与左折角确认 |
| `left_corner.hpp` | 左侧黑块 Γ 形折角检测 |
| `pick_ramp.hpp` | 数字瞄准注入的斜坡化：渐入 / 渐出，避免走完贴纸后横向突变 |
| `red_avoid.hpp` | 红区避让：触发、自由侧布线、保持和回正 |
| `red_edges.hpp` | 红区上边缘 / 下边缘投影及使用规则 |
| `right_tip.hpp` | 右上黑块向下楔形尖角检测 |
| `ring2_gate.hpp` | 环岛 2 号数字牌“丢牌后等待窗口”的锁存逻辑 |
| `roundabout.hpp` | 环岛 / 岔道地图状态机，输出地图类型和窗口 |
| `start_odometer.hpp` | 起点里程：从速度达标点累计左右轮平均脉冲，给终点停车 / 转弯分类做门控 |
| `steer_control.hpp` | 近端 / 远端两点方位角合成，输出 ±100 转向偏差 |
| `turn_class.hpp` | 转弯类型识别：在岔道地图和里程门控下区分直角 / 大弯道 |

### 2.4 `src/platform/` — 平台服务和编排

| 文件 | 职责 |
|---|---|
| `digit_worker.hpp` | 数字识别单槽 worker；主线程只投递，worker 忙则丢弃旧帧 |
| `frame_report.hpp` | 上报 / 显示用的值类型，例如分段计时、取点、识别结论 |
| `gcs_control.hpp` | HTTP 接口、180 项参数、`/state`、标定和命令入口；本工程最大的平台头文件 |
| `lidar_x3.hpp` | YDLIDAR X3Pro 串口解析（代码保留该通道，主闭环仍以视觉和编码器 / IMU 为主） |
| `mjpeg_streamer.hpp` | 8080 / 8081 / 8083 的图像流服务 |
| `overlay.cpp` / `overlay.hpp` | 调试叠加层绘制 |
| `runtime_cpu.hpp` | Orange Pi Zero 2W 的线程绑核封装 |
| `snapshot.cpp` / `snapshot.hpp` | `/state` 和调试快照生成 |
| `tta_pool.hpp` | 数字识别的 TTA 并行池，默认关闭，带超时和独立网络实例 |

### 2.5 `src/msg/`

| 文件 | 职责 |
|---|---|
| `types.hpp` | 跨层消息：点、黄线信息、地图 / 取点、停车状态等；不依赖 OpenCV / ROS / pthread |

### 2.6 `package/` — ROS 2 包

| 文件 | 职责 |
|---|---|
| `CMakeLists.txt` | 目标 `capture_cv`、`serial_bridge_node`、`dataset_capture_node`；仅当 `tests/` 存在时增加测试目标 |
| `package.xml` | ROS 2 包描述；当前 `license` 字段为 `Proprietary` |
| `include/track_robot/serial_protocol.hpp` | 串口帧编码 / CRC8 / 流解析；还保留旧命令 0x04、0x05、0x12 |
| `src/serial_bridge_node.cpp` | ROS 2 串口桥：订阅 `/track/steer_cmd`、`/control/action`，发布 `/vehicle/telemetry`；心跳、0x06 偏差、0x02 停车、0x03 终点 |
| `src/dataset_capture_node.cpp` | 按间隔保存相机图像的数据采集节点 |
| `launch/track.launch.py` | 启动 `capture_cv` 与 `serial_bridge_node`；两者都设置了 respawn |
| `launch/capture_dataset.launch.py` | 数据集采集启动文件 |
| `systemd/track-robot.service` | 板端 systemd 服务单元 |

### 2.7 其他

| 路径 | 说明 |
|---|---|
| `models/digit_cls/` | NCNN 数字模型（`param` + `bin`），本包保留约 574 KB 权重 |
| `scripts/` | 板端脚本：`build_track.sh`、`boot_guard.sh`、`check_state.sh`、`cpu_watch.sh`、`heartbeat.sh`、`restart_kill.sh`、`rotate_track_log.sh`、`sync_clock.sh`、`clean_shutdown.sh` |
| `calib.json` | 逆透视标定数据 |
| `MANIFEST.md5` | 逐文件 MD5 清单 |
| `README.md` | 原主控 README，包含更详细的线程、端口和已知边界 |
| `track-robot.service` | 原板端服务单元副本 |

### 2.8 本快照没有包含

- `tests/`：CMake 的条件测试目标需要它；当前目录没有。
- PC 地面站源码 / 可执行文件。
- 现场运行快照、比赛日志和原始技术报告。
- 施工中间版本、`code1` 等平行分支。

## 3. firmware — CYT4BB7 下位机

### 3.1 `PID2.0 - XY/user/`

| 文件 | 职责 |
|---|---|
| `main_cm7_0.c` | 应用入口；时钟、IMU、VOFA/H5 串口、屏幕、按键初始化；启动 PIT 后由主循环刷屏 |
| `main_cm7_1.c` | CM7_1 入口，当前为空循环占位，不做 IPC |
| `cm7_0_isr.c` | PIT / UART 中断；10 ms 控制拍、10 ms 慢任务、30 ms 串口任务、按键消抖 |
| `contro.c` / `contro.h` | 串级方向环、速度环、停车状态机、发车门控、PWM / 舵机输出 |
| `pid.c` / `pid.h` | 通用 PID 实现 |
| `imu_app.c` / `imu_app.h` | IMU 采样和姿态更新 |
| `link.c` / `link.h` | H5 二进制帧协议、CRC8、命令分发和遥测 |
| `vofa.c` / `vofa.h` | 文本命令、VOFA 遥测和串口缓冲；当前只启用 H5 的 UART4 |
| `isp.c` / `isp.h` | IPS200 屏幕显示（编码器 / 状态） |
| `prof.c` / `prof.h` | DWT 周期计数探针 |
| `param.h` | 引脚、串口、归一化参考、PID 参数、控制节拍和安全门控 |
| `key.h` | 早期接口遗留；当前没有被任何应用源文件 include，也没有 `key.c`；IAR 工程仍列出该头文件 |

### 3.2 `PID2.0 - XY/iar/`

| 文件 | 说明 |
|---|---|
| `cyt4bb7.eww` | 顶层 IAR 工作区，包含 CM7_0 / CM7_1 工程 |
| `icf/linker_directives_tviibh.icf` | 链接脚本 |
| `project_config/cyt4bb7_cm_7_0.ewp` | CM7_0 工程 |
| `project_config/cyt4bb7_cm_7_1.ewp` | CM7_1 工程 |
| `project_config/*.ewd` / `*.ewt` / `*.ewx` / `*.eww` | IAR 调试、工程模板和配置；随项目保留 |

### 3.3 `libraries/`

逐飞 CYT4BB7 开源库，**本包只有说明文件**。下载、放置方式、版本和 GPL-3.0 许可见 [libraries/README.md](../firmware/libraries/README.md)。被删除后，IAR 工程直接链接会失败，这是预期行为。

## 4. 路径约定

- 上位机目录的部署约束见 [BUILD_AND_RUN.md](BUILD_AND_RUN.md)：`package/` 需要位于板端 `~/code/robot_ws/src/track_robot/`，`src/` 需要位于 `~/code/src/`。
- 下位机 IAR 工程按 `$PROJ_DIR$` 相对路径引用 `firmware/libraries/...`；下载库后必须还原为 `firmware/libraries/`。
- 源码文件中的中文注释为开发记录，路径和参数名以代码本身为准。
