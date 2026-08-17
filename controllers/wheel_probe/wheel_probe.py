# -*- coding: utf-8 -*-
"""只做一件事：报三个轮子落稳后的高度和接触点数。10 秒结束。"""
import sys
from controller import Supervisor

sv = Supervisor()
STEP = 4
nodes = {k: sv.getFromDef("WHEEL_%s" % k) for k in ("A", "B", "C")}
R = 0.02975
t = 0.0
nxt = 0.0
while sv.step(STEP) != -1:
    t += STEP / 1000.0
    if t >= nxt:
        nxt = t + 0.5
        row = []
        for k in ("A", "B", "C"):
            n = nodes[k]
            if n is None:
                row.append("%s=缺失" % k)
                continue
            y = n.getField("translation").getSFVec3f()[1]
            try:
                cps = n.getContactPoints()
            except Exception:
                cps = []
            sp = ""
            if len(cps) >= 2:
                pts = [c.getPoint() for c in cps]
                xs = [q[0] for q in pts]; zs = [q[2] for q in pts]
                sp = " 接触线 dx=%.1f dz=%.1f mm" % ((max(xs)-min(xs))*1000, (max(zs)-min(zs))*1000)
            row.append("%s: y=%6.2f mm 触点=%d%s" % (k, y * 1000, len(cps), sp))
        print("[t=%5.2f] %s" % (t, "   ".join(row)))
        sys.stdout.flush()
    if t > 10.0:
        break
print("=" * 70)
print("判读：A 应当停在 29.75 mm。")
for k in ("A", "B", "C"):
    n = nodes[k]
    if n is None:
        continue
    y = n.getField("translation").getSFVec3f()[1] * 1000
    tag = {"A": "Pose 包的 Cylinder（整车现在用的）",
           "B": "裸 Cylinder（修之前的写法）",
           "C": "Sphere 对照组"}[k]
    ok = abs(y - 29.75) < 1.0
    print("  %s  y=%7.2f mm   %-32s %s"
          % (k, y, tag, "正确" if ok else "★ 不对"))
print("A 若不对 -> 问题就在轮子碰撞体这一层；A 若正确 -> 问题在上面几层，与轮子无关。")
sys.stdout.flush()
