#!/bin/bash
# CPU 排查小工具：连续采样每核占用，并把当时最吃 CPU 的进程记下来。
# 用法: bash scripts/cpu_watch.sh [秒数，默认 60]
# 产物: /tmp/cpu_watch_<时间戳>.log  + 终端汇总（中位数/p95/峰值/超 80% 的采样点）
DUR=${1:-60}
OUT=/tmp/cpu_watch_$(date +%Y%m%d-%H%M%S).log
python3 - "$DUR" "$OUT" <<'PY'
import sys, time, subprocess

dur = int(sys.argv[1]); out_path = sys.argv[2]

def snap():
    d = {}
    for line in open('/proc/stat'):
        p = line.split()
        if len(p) > 8 and p[0].startswith('cpu') and p[0] != 'cpu':
            d[p[0]] = list(map(int, p[1:9]))
    return d

def offenders():
    try:
        r = subprocess.run(['ps', '-eLo', 'pcpu,comm', '--sort=-pcpu'],
                           capture_output=True, text=True, timeout=2).stdout.splitlines()[1:4]
        return ' | '.join(x.strip() for x in r)
    except Exception:
        return '?'

rows = []
prev = snap(); t0 = time.time(); time.sleep(1)
print(f"sampling {dur}s -> {out_path}")
with open(out_path, 'w') as f:
    f.write('# t_s  cpu0..cpuN%   top3\n')
    for _ in range(dur):
        cur = snap(); time.sleep(1)
        ts = time.time() - t0
        vals = []
        for k in sorted(cur):
            d = [cur[k][j] - prev[k][j] for j in range(8)]
            tot = sum(d) or 1
            vals.append((tot - d[3] - d[4]) * 100.0 / tot)
        prev = cur
        rows.append(vals)
        line = ' '.join(f'{v:5.1f}' for v in vals)
        f.write(f'{ts:.0f} {line}\n')
        if int(ts) % 5 == 0:                      # 每 5s 才花一次 ps 的代价
            f.write(f'#t{ts:.0f} {offenders()}\n')

n = len(rows[0])
print('\n=== summary over %d s ===' % len(rows))
for ci in range(n):
    v = sorted(r[ci] for r in rows)
    print(f'  cpu{ci}: median {v[len(v)//2]:5.1f}%  p95 {v[int(len(v)*0.95)]:5.1f}%  max {v[-1]:5.1f}%')
tot = sorted(sum(r) for r in rows)
print(f'  total: median {tot[len(tot)//2]/100:.2f} core  max {tot[-1]/100:.2f} core')
hot = [(i, r) for i, r in enumerate(rows) if max(r) >= 80]
print(f'  samples with any core >=80%%: {len(hot)}/{len(rows)}')
for i, r in hot[:6]:
    print(f'    t={i+1}s  ' + ' '.join(f'{x:5.1f}' for x in r))
print('\nlog: %s' % out_path)
PY
