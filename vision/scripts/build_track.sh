#!/bin/bash
# 在板端编译 track_robot（capture_cv 的源码在 ~/code/src/capture_cv.cpp，由 CMakeLists 相对路径引入）
set -e
source /opt/ros/jazzy/setup.bash
cd /home/orangepi/code/robot_ws
# 必须显式给 Release：colcon 默认 CMAKE_BUILD_TYPE 为空 = 一个 -O 都没有。本工程有大量手写
# 像素循环（逆透视查表、道路掩码、逐行游程、连通域），-O0 下慢 7 倍。实测（Zero 2W、
# 320x240、IPM 开）：ipm 20.3 → 2.96 ms/帧，det 18.2 → 8.0，单帧 43.3 → 15.0 ms，
# cpu1 100% → 45%，fps 22 → 30（33 fps 上限）。OpenCV 是预编译库，不受此项影响。
# 板子时钟会被 NTP 在开机后回拨，而 .o 的 mtime 留在"未来"，make 会认为目标比源码新、
# 直接跳过编译（现象：colcon 报成功、二进制大小不变、/params 里新默认值没生效）。
# 每次编译前把比当前时间还新的目标文件删掉，代价只有真正需要重编的那几个 TU。
future_stamp="$(date -d '+1 minute' '+%Y-%m-%d %H:%M:%S')"
find build/track_robot -name '*.o' -newermt "$future_stamp" -delete 2>/dev/null || true
colcon build --packages-select track_robot --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1 | tail -40
sync
ls -l /home/orangepi/code/robot_ws/install/track_robot/lib/track_robot/capture_cv
