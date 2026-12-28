# 系统架构与实现说明

本文对应的源码快照为 **2026-12-28**：`vision/` 来自 `host-V3.0`，`firmware/` 来自 `mcu-V1.1`。文中数值优先以源码常量、IAR 工程和板端记录为准；与比赛技术报告不一致的地方会在 [KNOWN_ISSUES.md](KNOWN_ISSUES.md) 中列出。

## 1. 设计目标与约束

- 单目 USB 相机，无 GPU、无云端算力，所有感知和决策在板端完成。
- Orange Pi 负责软实时的图像处理与赛道语义；CYT4BB7 负责硬实时的底盘控制。
- 两者通过 115200 的 UART 连接，协议是 `AA55 + CMD + LEN + PAYLOAD + CRC8 + 0D`。
- 上位机按 30 ms 发送循迹偏差；下位机按 10 ms 定拍；视觉偏差在 30 ms 输入下做 60 ms 外环更新。
- 控制、通信和调试都使用显式参数文件，不在多个模块之间隐式共享全局变量。

## 2. 数据流

```text
USB UVC 相机
    │  320×240 BGR 帧
    ▼
capture_cv（Orange Pi 单进程）
    ├─ HSV 目标 / 分段 Otsu / 路面掩码
    ├─ 逆透视映射（标定文件 calib.json）
    ├─ 车道边缘、中线、方位角偏差
    ├─ 赛道特征状态机：环岛 / 岔道 / 直角弯 / 红区 / 坡道 / 终点 ...
    └─ 输出 /track/steer_cmd（±100）与 /control/action
             │
             ▼
serial_bridge_node
    ├─ 0x06 偏差帧（30 ms）
    ├─ 0x01 心跳（200 ms）
    └─ 0x02/0x03 停车请求（按桥侧规则重发）
             │  UART4
             ▼
CYT4BB7（CM7_0）
    ├─ link.c：AA55 帧解析、CRC8、命令分发
    ├─ contro.c：编码器/IMU、速度环、串级方向环、停车状态机
    └─ PWM / GPIO → 左右电机、舵机
             ▲
             │ 编码器、IMU660RC、ADC
             │
    0x10 姿态 / 0x11 轮速 → serial_bridge_node → /vehicle/telemetry
```

PC 地面站通过 WiFi 连接 Orange Pi 的 TCP 8080–8083，只做观察、调参、标定和场景控制；它不参与车上的闭环。地面站源码/可执行文件不在本源码包内，见 [KNOWN_ISSUES.md](KNOWN_ISSUES.md)。

## 3. 上位机实现

### 3.1 主进程和线程

`vision/src/capture_cv.cpp` 是主程序。视觉和状态机大多放在仅头文件模块里，主程序只负责装配和调用；这样可以在 PC 上直接对纯逻辑模块写单测。源码规模、主程序行数和文件数见 [vision/README.md](../vision/README.md)。

线程和核分配在 `vision/src/platform/runtime_cpu.hpp` 中写明：

| 核 | 主要工作 |
|---|---|
| core 0 | 系统中断、ROS 2 及相关线程 |
| core 1 | 相机采集、主视觉循环 |
| core 2 | MJPEG 编码、数字识别 worker |
| core 3 | 激光雷达解析、控制 HTTP 接口 |

数字识别通过单槽 worker 移出主控制线程；TTA 变体又有单独的并行池（`tta_pool.hpp`），当前默认开启（`digit_tta_enable=1`，可用 `/set` 关闭），用独立网络实例并带超时。主循环只读取最新结果，不等待识别完成。

### 3.2 视觉与路线

- 图像尺寸为 320×240 BGR；具体采集、裁剪和 ROI 参数由代码及 `calib.json` 标定文件决定。
- 路面分割结合 HSV 信息、低饱和判断和分段 Otsu（`vision/road_params.hpp`、`modules/centerline.hpp`、`vision/road_runs.hpp`）。
- 逆透视使用预先计算的整数双线性表（`vision/ipm_map.hpp`），避免每帧重新计算映射。
- 控制量不是裸像素误差，而是近端 / 远端相对画幅底边中点的有符号方位角；`modules/steer_control.hpp` 将两点角度合成后限幅到 ±100。
- 赛道特征拆成独立状态机：例如 `roundabout.hpp`、`fork_route.hpp`、`left_corner.hpp`、`right_tip.hpp`、`red_avoid.hpp`、`pick_ramp.hpp`、`end_stop.hpp` 等。特征之间再做优先级仲裁，避免同时进入两个场景。

### 3.3 数字识别

`vision/sticker_digit.hpp` 负责贴纸矫正、NCNN 推理和多帧投票；`modules/digit_scan.hpp` 负责把扫描过程与相机线程、磁盘 I/O 分离；`modules/digit_target.hpp` 负责选目标、迟滞和超时。模型输出 32 类（8 数字 × 4 朝向），`vision/digit_marginalize.hpp` 用 log-sum-exp 合并朝向后得到 8 个数字的对数概率；合并后的数字层可单独在 PC 上测试。

### 3.4 状态和调参

`platform/gcs_control.hpp` 提供 HTTP 接口，其中 8080 / 8081 / 8082 / 8083 分别是识别视图、二值掩码、控制 API 和原图接口。主要接口：

- `/state`：状态、链路、阶段耗时和场景状态；
- `/params`：读取 / 写入在线参数，写入后回读校验；
- `/set`：调参；
- `/calib`：逆透视标定。

`vision/README.md` 记录了 180 项可在线修改的参数和运行性能。参数默认值以源码为准，现场标定结果以 `calib.json` 为准。

## 4. 下位机实现

### 4.1 调度

`main_cm7_0.c` 初始化时钟、IMU、VOFA / H5 串口、屏幕和按键，然后只在主循环轮询 `isp_task()`。真正的业务调度全部在 `cm7_0_isr.c`：

| 中断 | 周期 | 优先级 | 内容 |
|---|---|---|---|
| `PIT_CH0` | 10 ms | 2 | `g_pit_tick++`；编码器读取；IMU 采样与姿态；0x06 偏差有效性和值送入控制；`control_update()` |
| `PIT_CH1` | 10 ms | 3 | 启动按键消抖；VOFA 遥测；每 3 拍（30 ms）执行 H5 帧收发、握手超时和遥测上报 |
| 主循环 | 轮询 | - | ISP200 屏幕分片刷新 |

`CM7_1` 的 `main_cm7_1.c` 目前只调用时钟 / 调试初始化和空循环，没有 IPC，也不参与控制。

### 4.2 控制

`contro.c` 中：

- 速度环：左右轮各自 PI + 独立前馈，输出限幅 ±50；速度归一化到 ±100。
- 方向环：默认串级结构。外环每 6 个控制拍（60 ms）把视觉偏差映射为 ±30° 的目标航向偏置；内环每 10 ms 把航向误差映射到舵机，D 项直接取陀螺角速度。
- IMU 未就绪时退回单环（视觉偏差直连方向控制）；未发车、终点锁存或目标速度小于 0.5 时方向环和舵机冻结，舵机回中。
- 停车状态机 `stop_seq_update()` 在普通控制之前执行：0x02 做一次“反打 → 保持 → 自动恢复”；0x03 做终点反打、锁存 `finished`，只能按键复位。
- 启动按键在 `PIT_CH1` 中做 3 拍消抖（30 ms），通过后调用 `control_start()`；最初 100 ms 用开环死区输出。

### 4.3 当前发车和链路边界

当前固件实际只通过板载按键发车。上位机 `0x07` 在 `serial_bridge_node` 中被翻译成文本 `v13`，但 `vofa.c` 的 `v` 命令在 `g_car_started == 0` 时直接返回；因此“未按键时由上位机发车”这一条路径尚未闭环。详见 [KNOWN_ISSUES.md](KNOWN_ISSUES.md)。

## 5. 时序与接口约定

| 项目 | 值 | 来源 |
|---|---|---|
| 控制拍 | 10 ms | `param.h: CONTROL_PERIOD_MS`，`PIT_CH0` |
| 慢任务 | 10 ms | `param.h: SLOW_TASK_PERIOD_MS`，`PIT_CH1` |
| 上位机帧周期 | 30 ms | `LINK_PERIOD_DIV = 3` |
| 转向外环 | 60 ms | `OUTER_PERIOD_DIV = 6` × 10 ms |
| 转向内环 | 10 ms | 控制拍 |
| 上位机视觉失效 | >200 ms 未更新时桥侧回中 | `serial_bridge_node.cpp` |
| 下位机视觉偏差超时 | 400 ms | `LINK_OFFSET_TIMEOUT_TICKS = 40` × 10 ms |
| 握手超时（下位机） | 3 s | `LINK_HS_TIMEOUT_TICKS = 100` × 30 ms |
| 链路静默（上位机） | 1.5 s | `serial_bridge_node.cpp` |

### 5.1 串口帧

```text
AA 55 | CMD | LEN | PAYLOAD... | CRC8 | 0D
```

- `LEN <= 16`；`CRC8` 多项式 0x07，覆盖 `CMD + LEN + PAYLOAD` 的字节；多字节字段小端。
- MCU 二进制协议直接接受：
  - `0x01` 握手（空负载，回 `0x81`，连续 5 份应答）；
  - `0x02` 普通停车（空负载；反打 100 ms、零输出 400 ms 后自动恢复）；
  - `0x03` 终点停车（空负载；锁存，只能按键复位；停稳后回 `0x13`，超时也回 `0x13` 状态 2）；
  - `0x06` 循迹偏差（4 字节 float，±100；未发车时丢弃）。
- MCU 上报：
  - `0x81` 握手应答（1 字节 status）；
  - `0x10` 姿态（yaw、yaw_rate）；
  - `0x11` 轮速 / 里程（速度 + 左右累计脉冲）；
  - `0x13` 终点完成状态。
- 上位机侧头文件 `serial_protocol.hpp` 另外保留了 `0x04`、`0x05`（旧转向命令）和 `0x12`（旧停车回执）；当前固件不再发送 0x12，桥侧也只把它记日志。0x07 由桥转文本，不属于 MCU 的二进制命令集。

### 5.2 降级行为（以当前源码为准）

- 视觉偏差超过 200 ms 未更新：`serial_bridge_node` 改为发送 0 偏差，避免下位机沿用旧转向角。
- 下位机 400 ms 收不到有效 0x06：释放循迹偏置，回到航向保持；它**不会**因为这条超时自动停车。
- IMU 未就绪：串级控制退回单环。
- 链路丢失的“安全停车”在技术报告中是设计目标，但当前代码未闭环，见 [KNOWN_ISSUES.md](KNOWN_ISSUES.md)。

## 6. 仓库边界

- 团队的 `user/` 源码和 `vision/` 源码保留；逐飞库、CAD 二进制和 PC 地面站文件按 [DEPENDENCIES.md](DEPENDENCIES.md) 单独提供或暂不纳入。
- 本包没有附带 `tests/` 目录；`CMakeLists.txt` 中的测试目标只有在 `tests/test_*.cpp` 存在时才会生成。
- 详细文件职责见 [FILE_MAP.md](FILE_MAP.md)。
