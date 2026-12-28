#!/bin/bash
B=http://127.0.0.1:8082
echo "== params =="
curl -s --max-time 4 "$B/params" | tr ',' '\n' | grep -E 'debug_offset_px|yellow_stop_enable|yellow_near_y'
echo "== vehicle =="
curl -s --max-time 4 "$B/vehicle"; echo
echo "== state =="
curl -s --max-time 4 "$B/state" | head -c 220; echo
