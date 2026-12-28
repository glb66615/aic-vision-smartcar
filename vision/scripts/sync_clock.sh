#!/bin/bash
# 用法: bash sync_clock.sh "2026-11-17 07:08:00"
if [ -z "$1" ]; then echo "need timestamp"; exit 1; fi
# 不保存明文 sudo 密码：有免密权限时 -n 直接成功，否则由 sudo 交互提示
sudo -n date -u -s "$1" >/dev/null 2>&1 || sudo date -u -s "$1" >/dev/null 2>&1
date -u
systemctl is-active track-robot
curl -s --max-time 4 "http://127.0.0.1:8082/state" | head -c 200; echo
