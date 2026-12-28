#!/bin/bash
# 开机记录：判断上一次是"正常关机"还是"硬复位/掉电"
# 正常关机时 clean_shutdown.service 会留下 .clean_shutdown 标记；
# 开机看到标记 = 正常关机（hard=0），看不到 = 掉电/崩溃（hard=1）。
#
# 用 boot_id 去重：systemd 可能把 oneshot 拉起多次（实测一次开机写了 3 行），
# 同一个 boot_id 只记一次，否则 boots.log 会越来越乱、数不清到底掉了几次电。
LOGDIR=/home/orangepi/logs
mkdir -p "$LOGDIR"
MARK="$LOGDIR/.boot_id"
BOOTID=$(cat /proc/sys/kernel/random/boot_id)
if [ -f "$MARK" ] && [ "$(cat "$MARK")" = "$BOOTID" ]; then
    exit 0
fi
echo "$BOOTID" > "$MARK"
FLAG="$LOGDIR/.clean_shutdown"
if [ -f "$FLAG" ]; then
    hard=0
    rm -f "$FLAG"
else
    hard=1
fi
printf '%s boot hard=%s uptime=%s\n' \
    "$(date -Is)" "$hard" "$(cut -d. -f1 /proc/uptime)" >> "$LOGDIR/boots.log"
sync -d "$LOGDIR/boots.log" 2>/dev/null || sync
