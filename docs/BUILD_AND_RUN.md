# 构建与运行

本仓库分两部分构建：Orange Pi 上的 ROS 2 / C++ 主控，以及 IAR 下的 CYT4BB7 固件。编译产物、IAR `Debug_m7_*` 和 `libraries/` 都不在仓库内。

## 1. 上位机（Orange Pi Zero 2W）

### 1.1 环境

- 板端系统：Ubuntu 24.04，aarch64。
- ROS 2 Jazzy，C++17，CMake / colcon。
- OpenCV 4。
- NCNN：源码编译的静态库，预期位于 `~/ncnn-install`（`include/ncnn/net.h`、`lib/libncnn.a`）；不启用 Vulkan。
- OpenMP。
- 模型：`vision/models/digit_cls/digit_cls.ncnn.param` 与 `.bin`；程序按 `${HOME}/models/digit_cls/` 查找，也可用环境变量 `DIGIT_PARAM` / `DIGIT_BIN` 覆盖。
- 标定：`vision/calib.json`；程序默认读取 `/home/orangepi/code/calib.json`，运行时可经 HTTP `/calib` 更新。

### 1.2 目录约定

`vision/package/CMakeLists.txt` 使用 `../../../src` 引用主程序源码，因此必须按原板端布局部署：

```text
/home/orangepi/
├─ code/
│  ├─ src/                    ← vision/src 的内容
│  ├─ calib.json              ← vision/calib.json
│  ├─ scripts/                ← vision/scripts 的内容
│  ├─ robot_ws/
│  │  └─ src/
│  │     └─ track_robot/      ← vision/package 的内容
│  └─ models/digit_cls/       ← 模型放在 /home/orangepi/models/digit_cls
└─ models/digit_cls/
```

### 1.3 上传与编译

```bash
# 1) 上传源码和 ROS 包
scp -r vision/src/*                  orangepi@<IP>:~/code/src/
scp -r vision/package/*              orangepi@<IP>:~/code/robot_ws/src/track_robot/
scp    vision/models/digit_cls/*     orangepi@<IP>:~/models/digit_cls/
scp    vision/calib.json             orangepi@<IP>:~/code/

# 2) 板端编译（板子没有可靠 RTC，build_track.sh 会先清掉未来 mtime 的 .o）
ssh orangepi@<IP> "bash ~/code/scripts/build_track.sh"

# 3) 启用服务
ssh orangepi@<IP> "sudo cp ~/code/robot_ws/src/track_robot/systemd/track-robot.service /etc/systemd/system/ && \
                   sudo systemctl daemon-reload && sudo systemctl enable --now track-robot"
```

也可以手动启动：

```bash
source /opt/ros/jazzy/setup.bash
source ~/code/robot_ws/install/setup.bash
ros2 launch track_robot track.launch.py \
  enable_capture_cv:=true enable_serial:=true serial_device:=/dev/ttyS0
```

`track.launch.py` 默认 `enable_serial=false`；上位机服务单元显式传 `enable_serial:=true` 和 `serial_device:=/dev/ttyS0`。`capture_cv` 与 `serial_bridge_node` 都设置了 2 s respawn。

### 1.4 接口

- `http://<IP>:8080` 识别视图，`8081` 二值掩码，`8082` 控制 API，`8083` 原图。
- ROS 2 话题：`/track/steer_cmd`（视觉偏差 → 串口桥）、`/control/action`（动作 → 串口桥）、`/vehicle/telemetry`（串口桥 → 上位机）。
- 串口桥下发 0x06 偏差（30 ms）、0x01 心跳（200 ms）；停车/终点按桥侧规则处理，完整时序见 [ARCHITECTURE.md](ARCHITECTURE.md)。

### 1.5 注意

- 当前快照没有 `tests/` 目录；`TRACK_ROBOT_BUILD_TESTS=ON` 只有在对应的 `tests/test_*.cpp` 存在时才会生成测试目标。
- `vision/README.md` 提到部分现场快照和日志目录，这些资料不在本源码包内。
- 板端相机、串口、GPIO 权限由 systemd unit 的 `video` / `dialout` 组提供；手动运行时请确认当前用户有相应权限。

## 2. 下位机（CYT4BB7）

### 2.1 前置

1. 下载逐飞科技 CYT4BB7 开源库：<https://gitee.com/seekfree/CYT4BB7_Library>。
2. 按 [../firmware/libraries/README.md](../firmware/libraries/README.md) 把库内容放到 `firmware/libraries/`。
3. 打开 [../firmware/PID2.0 - XY/iar/cyt4bb7.eww](../firmware/PID2.0%20-%20XY/iar/cyt4bb7.eww)。
4. 使用 IAR EW for Arm 9.40.1（工程头注释记录的版本）；确认工程能在本机找到 `libraries/`。

### 2.2 编译与下载

- 工程包含 `cyt4bb7_cm_7_0.ewp` 和 `cyt4bb7_cm_7_1.ewp`。应用逻辑在 CM7_0；CM7_1 当前为空循环占位，不参与控制。
- 编译 CM7_0；下载器按实际硬件使用 CMSIS-DAP 或 J-Link，具体在 IAR 的 Debugger 设置中选择。
- 下载前确认车辆架空、供电正常，避免上电后电机误动作。
- 首次上电后需要按一次板载启动按键才会进入发车状态；这是固件的当前行为。

### 2.3 接线

按 [../hardware/README.md](../hardware/README.md) 的引脚表连接。最关键的几根线：

```text
CYT4BB7 UART4 TX (P14_1)  ->  香橙派 H5 串口 RX
CYT4BB7 UART4 RX (P14_0)  <-  香橙派 H5 串口 TX
GND 共地
```

串口参数为 115200, 8N1。舵机、电机方向、编码器极性和 IMU 安装方向都需要按实车重新标定；`param.h` 中的系统时钟、PWM 频率和 PID 初值只是当前车的默认值。

### 2.4 验证边界

- 本包不含逐飞库、IAR 二进制产物和完整实物，无法在本环境复现编译。
- 本包不含自动化测试；下位机控制是否满足赛道要求需要实车验证。
- 需要确认的上位机远程发车、链路丢失安全停车和 `launch` ROI 默认值问题见 [KNOWN_ISSUES.md](KNOWN_ISSUES.md)。
