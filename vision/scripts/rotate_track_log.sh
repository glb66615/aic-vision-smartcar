#!/bin/bash
# track-robot 的 stdout/stderr 会 append 到 /home/orangepi/logs/track-robot.log
# （见 /etc/systemd/system/track-robot.service.d/20-log-to-sd.conf）。
# 这个脚本在服务启动前跑一次：日志超过 30MB 就把它挪成 .old，避免把 SD 写满。
LOG=/home/orangepi/logs/track-robot.log
mkdir -p /home/orangepi/logs
if [ -f "$LOG" ]; then
    SIZE=$(stat -c %s "$LOG" 2>/dev/null || echo 0)
    if [ "$SIZE" -gt 30000000 ]; then
        mv -f "$LOG" "$LOG.old"
    fi
fi
exit 0
