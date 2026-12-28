#!/bin/bash
# 正常关机时打标记（只在 systemctl reboot/poweroff 这种有序关机器上会执行）
mkdir -p /home/orangepi/logs
date -Is > /home/orangepi/logs/.clean_shutdown
sync -d /home/orangepi/logs/.clean_shutdown 2>/dev/null || true
