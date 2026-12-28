#!/bin/bash
# 用用户推荐的方式让 systemd 重新拉起服务（无需 sudo）：
# 杀掉主进程 → Restart=on-failure 触发 → systemd 清掉旧 cgroup 再启动新实例
PID=$(systemctl show -p MainPID --value track-robot.service)
echo "MainPID=$PID"
ps -o pid,args -p "$PID" --no-headers || true
kill -9 "$PID"
for i in $(seq 1 20); do
  sleep 1
  NEW=$(systemctl show -p MainPID --value track-robot.service)
  if [ "$NEW" != "$PID" ] && [ -n "$NEW" ] && [ "$NEW" != "0" ]; then
    echo "restarted after ${i}s: new MainPID=$NEW"
    break
  fi
done
sleep 4
systemctl is-active track-robot
systemctl show -p MainPID --value track-robot.service
ps -eo pid,etime,args | grep -E "track_robot/(capture_cv|serial_bridge)" | grep -v grep
