# -*- coding: utf-8 -*-
"""从 results/truth.csv 统计【车真的没动】的时间，并按 car.log 的状态切片归因。"""
import csv, math, sys, re, os
tru = sys.argv[1] if len(sys.argv) > 1 else "results/truth.csv"
log = sys.argv[2] if len(sys.argv) > 2 else "results/car.log"

rows = []
with open(tru, newline="", encoding="utf-8") as f:
    for r in csv.DictReader(f):
        rows.append((float(r["t"]), float(r["x"]), float(r["z"]), float(r["yaw_deg"])))

# 状态切片：car.log 里的 "心跳 state=xxx"
segs = []
pat = re.compile(r"\[CAR\s+([\d.]+)\].*state=(\w+)")
if os.path.exists(log):
    for ln in open(log, encoding="utf-8", errors="ignore"):
        m = pat.search(ln)
        if m:
            segs.append((float(m.group(1)), m.group(2)))

def state_at(t):
    st = "?"
    for ts, s in segs:
        if ts <= t:
            st = s
        else:
            break
    return st

V_STILL = 0.010   # m/s
W_STILL = 3.0     # deg/s
tot = still = 0.0
by = {}
for i in range(1, len(rows)):
    t0, x0, z0, a0 = rows[i - 1]
    t1, x1, z1, a1 = rows[i]
    dt = t1 - t0
    if dt <= 0 or dt > 0.5:
        continue
    v = math.hypot(x1 - x0, z1 - z0) / dt
    w = abs((a1 - a0 + 180) % 360 - 180) / dt
    tot += dt
    st = state_at(t1)
    d = by.setdefault(st, [0.0, 0.0])
    d[0] += dt
    if v < V_STILL and w < W_STILL:
        still += dt
        d[1] += dt
print("总时长 %.1f s，其中【真不动】%.1f s (%.0f%%)" % (tot, still, 100 * still / max(tot, 1e-9)))
print("%-10s %8s %8s %6s" % ("state", "时长s", "不动s", "占比"))
for st, (a, b) in sorted(by.items(), key=lambda kv: -kv[1][1]):
    print("%-10s %8.1f %8.1f %5.0f%%" % (st, a, b, 100 * b / max(a, 1e-9)))
