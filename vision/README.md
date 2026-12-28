# vision — 智能车车载主控（Orange Pi Zero 2W）

> 对应原工程 `host-V3.0`，在 AIC 主仓库中的目录名为 `vision/`。下文保留原开发记录；涉及本目录的路径以 `vision/` 为准。

单进程 C++17 / ROS 2 Jazzy，**320×240 @ 30 fps 全链路**，无 GPU、无云端、无外部算力。
视觉识别 → 路径 → 决策 → 运动控制全部在板端一次线程闭环内完成，180 个参数在线可调。

```
PC 地面站 (PySide6)  ──WiFi/TCP 8080~8083──►  【本目录 vision】OrangePi  ──UART /dev/ttyS0──►  CYT4BB7 下位机
                                                 视觉 · 决策 · 控制                              电机 / 舵机 / 编码器 / 陀螺仪
```

| | |
|---|---|
| 源码规模 | 42 个文件（`vision/` 12、`modules/` 17、`platform/` 11、`msg/` 1、主程序 1） |
| 主程序 | `src/capture_cv.cpp`，3243 行，单 TU 完成模块装配 |
| 运行时 | 30.5 fps @ 320×240，帧号 5969 时为 phase 0（`board/state.json`） |
| 可调参数 | 180 项，`/params` 读写，写后回读校验 |
| 板端二进制 | `capture_cv` 7,335,240 B · `serial_bridge_node` 1,492,704 B · `dataset_capture_node` 93,824 B |
| 数字模型 | NCNN，param 976 B / bin 574,232 B |

## 1. 目录结构

```
vision/
├─ src/
│  ├─ capture_cv.cpp        主循环 + 全部模块装配
│  ├─ vision/           12  HSV 目标、Otsu 自适应阈值、IPM 俯视映射、左右边沿、数字贴纸矫正
│  ├─ modules/          17  每个赛道特征一个状态机（环岛/岔道/直角弯/红区/坡道/终点）+ 转向
│  ├─ platform/         11  编排、单槽数字 worker、TTA 线程池、雷达、HUD、/state、CPU 绑核
│  └─ msg/               1  跨模块值类型
├─ package/                  ROS 2 包：CMakeLists、launch、serial_bridge、dataset_capture、串口协议、systemd
├─ models/digit_cls/         板端在用的数字分类模型
├─ scripts/                 板端运维：编译、重启、心跳、CPU 监控、日志轮转
├─ calib.json               逆透视标定
├─ track-robot.service      板上 /etc/systemd/system 的部署单元（Restart=always, RestartSec=2）
├─ README.md                本文件
└─ MANIFEST.md5             逐文件校验
```

## 2. 编译与部署

**前提**：`CMakeLists.txt` 用 `set(TRACK_SRC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../src)`，因此 `package/` 必须位于 `~/code/robot_ws/src/track_robot/`，源码在 `~/code/src/`。**在本目录原地 `colcon build` 会找不到源文件。**

```bash
# 1) 上传
scp -r src/*                  orangepi@<IP>:~/code/src/
scp -r package/*              orangepi@<IP>:~/code/robot_ws/src/track_robot/
scp    models/digit_cls/*     orangepi@<IP>:~/models/digit_cls/
scp    calib.json             orangepi@<IP>:~/code/

# 2) 编译（板子无 RTC，链接产物 mtime 会落在"未来"，make 会跳过链接 —— 必须先删）
ssh orangepi@<IP> "rm -f ~/code/robot_ws/build/track_robot/capture_cv \
                          ~/code/robot_ws/install/track_robot/lib/track_robot/capture_cv && \
                   bash ~/code/scripts/build_track.sh"

# 3) 启动
ssh orangepi@<IP> "sudo systemctl restart track-robot"
```

## 3. 关键设计

1. **一个进程 owns 全部四个端口**：8080 识别视图 / 8081 二值掩码 / 8082 控制 API（`/state` `/set` `/calib`）/ 8083 原图。好处是零进程间拷贝；代价是进程一死全部离线，因此 `track.launch.py` 设 `respawn=True` + `respawn_delay=2.0`，systemd 再兜一层 `Restart=always`。
2. **纯头文件 + 单 TU 装配**：`vision/` `modules/` 全部是 header-only 的纯函数/状态机，`capture_cv.cpp` 一处装配。可单测、可内联、无链接期依赖。
3. **数字识别用单槽 worker + TTA**，主循环只投递不等待，宁可丢帧也不拖慢控制周期——控制时延优先于识别吞吐。
4. **参数总线**：180 项运行时可写，写入后回读校验（上位机绿点/红点即此），重启回编译默认。

## 4. 已知边界

| 现象 | 状态 | 现场判据 |
|---|---|---|
| 环岛 1 运动中贴纸只剩蓝框、读数失败 | 未定位；已用 `digit_ring2_delay_ms=220` 与单槽丢弃缓解 | 看 `[digit] 2s` 行：无输出 = 帧没进 worker；`crop ok=0` = 裁剪几何失败 |
| 近场 38 行地面不进俯视图 | 画布 240 行只映射到原图 y≤202，属标定边界 | 加高画布到 320×288 可解，未实施 |

## 5. 校验与配套材料

- `MANIFEST.md5` — 逐文件 md5，用于核对本包完整性
- 现场运行快照（`/params` 180 项、`/state`、二进制与系统信息）随答辩材料放在 `05_比赛日志/board现场快照/`，不在本源码包内
