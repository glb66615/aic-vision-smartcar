#!/bin/bash
# SD 卡黑匣子（2026-12-02 重写）
#
# 背景：这台板子多次"硬复位/(掉电)"，每次 reset 后 /var/log（zram）全被清空，
#       journalctl -b -1 拿不到任何东西，所以查不出原因。
# 做法：把"还活着"的证据和**内核消息**持续追加写到 SD 卡（/home/orangepi/logs）。
#       硬复位时这两个文件停在断前最后一刻：
#         heartbeat.log —— 几秒断的、当时温度/负载/可用内存
#         kmsg.log      —— 内核最后说了什么（panic / oops / mmc 错 / 欠压 / 看门狗）
#       heartbeat.txt 仍然保留（兼容旧脚本读取），内容是最后一拍。
LOGDIR=/home/orangepi/logs
mkdir -p "$LOGDIR"
HB="$LOGDIR/heartbeat.log"
HB_TXT="$LOGDIR/heartbeat.txt"
KMSG="$LOGDIR/kmsg.log"

# 超过 2MB 就轮转一份，避免 SD 被写满
[ -f "$HB" ] && [ "$(stat -c %s "$HB" 2>/dev/null || echo 0)" -gt 2000000 ] && mv -f "$HB" "$HB.old"
[ -f "$KMSG" ] && [ "$(stat -c %s "$KMSG" 2>/dev/null || echo 0)" -gt 2000000 ] && mv -f "$KMSG" "$KMSG.old"

start_kmsg() {
    # -w = follow；先吐出环形缓冲里的历史，再实时跟随
    stdbuf -oL dmesg -w --time-format=iso >> "$KMSG" 2>/dev/null &
    KMSG_PID=$!
}

BOOTID=$(cat /proc/sys/kernel/random/boot_id 2>/dev/null)
printf '\n===== BOOT %s at %s =====\n' "$BOOTID" "$(date -Is)" >> "$HB"
printf '\n===== BOOT %s at %s =====\n' "$BOOTID" "$(date -Is)" >> "$KMSG"
start_kmsg

while true; do
    temp=$(cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null)
    load=$(cut -d' ' -f1-3 /proc/loadavg)
    up=$(cut -d. -f1 /proc/uptime)
    mem=$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo 2>/dev/null)
    line="$(date -Is) up=${up}s temp=${temp} load=${load} memavail=${mem}M"
    printf '%s\n' "$line" >> "$HB"
    printf '%s\n' "$line" > "$HB_TXT"
    # dmesg -w 万一掉了就拉起来
    if [ -n "$KMSG_PID" ] && [ ! -d "/proc/$KMSG_PID" ]; then
        start_kmsg
    fi
    sync -d "$HB" 2>/dev/null || sync
    sync -d "$KMSG" 2>/dev/null || sync
    sleep 5
done
