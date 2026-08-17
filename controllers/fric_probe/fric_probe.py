# -*- coding: utf-8 -*-
"""每步把角速度清零 -> 圆柱只能【滑】不能【滚】，这样任意方向都是纯滑动摩擦。"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cfg import TESTS
from controller import Supervisor
sv = Supervisor(); S = 4; V = 3.0; DUR = 0.25
nd = {t[0]: sv.getFromDef(t[0]) for t in TESTS}
sv.step(S); sv.step(S)
p0 = {d: list(nd[d].getField("translation").getSFVec3f()) for d, _, _ in TESTS}
for d, lab, v in TESTS:
    nd[d].setVelocity([V * v[0], 0, V * v[1], 0, 0, 0])
t = 0.0
while sv.step(S) != -1:
    t += S / 1000.0
    for d, lab, v in TESTS:
        n = nd[d]; vv = n.getVelocity()
        n.setVelocity([vv[0], vv[1], vv[2], 0, 0, 0])      # 角速度清零，禁止滚动
    if t > DUR:
        break
print("=" * 58)
print("初速度 %.1f m/s，滑 %.1f s（每步清零角速度，纯滑动）" % (V, DUR))
res = {}
for d, lab, v in TESTS:
    p = nd[d].getField("translation").getSFVec3f()
    s = ((p[0]-p0[d][0])**2 + (p[2]-p0[d][2])**2) ** 0.5
    vv = nd[d].getVelocity()
    v1 = (vv[0]**2 + vv[2]**2) ** 0.5
    mu = (V - v1) / (DUR * 9.81) if v1 < V else 0.0
    res[lab] = mu
    print("  %-16s 末速 %5.2f m/s   等效 mu = %.3f" % (lab, v1, mu))
sys.stdout.flush()
