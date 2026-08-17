# -*- coding: utf-8 -*-
"""穿模全面体检：每个【视觉网格】的顶点是不是都被它的【碰撞体】包住。

    python check_clipping.py

【为什么逐顶点查，而不是比包络盒】
包络盒相同不代表包得住 —— 铲板是弯壳、麦轮是带辊子的花瓣形，
包络盒一样但中间可能整块露在碰撞体外面。露出来的部分在仿真里
【看得见、碰不着】：物块会从叶片里穿过去，车会从墙里蹭过去。

【判据】碰撞体必须【不小于】真实件（《下次开工先看》第 1 节定的规矩：
"凸体近似必须不小于真实件，宁可大一点也不能漏碰撞"）。
所以只报"视觉在碰撞体之外"，不报"碰撞体比视觉大"。
"""
from __future__ import annotations

import math
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import car_params as P                                        # noqa: E402
import build_world as B                                       # noqa: E402

MESH = os.path.join(HERE, "meshes")
TOL = 0.0005          # 0.5 mm 以内当建模公差，不报


def verts(path):
    raw = open(path, "rb").read()
    n = struct.unpack("<I", raw[80:84])[0]
    out = []
    for i in range(n):
        off = 84 + i * 50 + 12
        for k in range(3):
            out.append(struct.unpack("<3f", raw[off + k * 12: off + k * 12 + 12]))
    return out


def in_box(p, center, half, yaw=0.0):
    dx, dy, dz = p[0] - center[0], p[1] - center[1], p[2] - center[2]
    if yaw:
        c, s = math.cos(-yaw), math.sin(-yaw)
        dx, dy = dx * c - dy * s, dx * s + dy * c
    return min(half[0] - abs(dx), half[1] - abs(dy), half[2] - abs(dz))


def audit(name, pts, boxes, cyl=None):
    worst, n_out = 0.0, 0
    for p in pts:
        best = -1e9
        if cyl is not None:
            r, hh, c = cyl
            best = max(best, min(r - math.hypot(p[0] - c[0], p[1] - c[1]),
                                 hh - abs(p[2] - c[2])))
        for center, half, yaw in boxes:
            best = max(best, in_box(p, center, half, yaw))
        if best < -TOL:
            n_out += 1
            worst = min(worst, best)
    pct = 100.0 * n_out / max(1, len(pts))
    tag = "OK" if n_out == 0 else ("轻微" if -worst < 0.002 else "★ 严重")
    print("  %-10s 顶点 %6d  露在碰撞体外 %6d (%5.1f%%)  最深 %6.2f mm   %s"
          % (name, len(pts), n_out, pct, -worst * 1000, tag))
    return -worst, pct


def main():
    G = -P.WHEEL_R
    bad = []
    print("=" * 78)
    print("穿模体检：视觉网格 vs 碰撞体（判据：碰撞体必须【不小于】真实件）")
    print("=" * 78)

    print("\n[1] 麦轮  碰撞体 = 轴向 Z 的圆柱 r=%.2f h=%.1f mm"
          % (P.WHEEL_R * 1000, P.WHEEL_W * 1000))
    for nm in ("wheel_l", "wheel_r"):
        p = os.path.join(MESH, nm + ".stl")
        if os.path.exists(p):
            v = verts(p)
            d, _ = audit(nm, v, [], cyl=(P.WHEEL_R, P.WHEEL_W / 2, (0, 0, 0)))
            rmax = max(math.hypot(a[0], a[1]) for a in v)
            print("             实测最大半径 %.2f mm，圆柱只给了 %.2f mm"
                  % (rmax * 1000, P.WHEEL_R * 1000))
            if d > 0.0005:
                bad.append((nm, d))

    print("\n[2] 拨轮叶片  碰撞体 = Box %.1f x %.1f x %.1f mm"
          % ((P.PADDLE_BLADE_R1 - P.PADDLE_BLADE_R0) * 1000,
             P.PADDLE_BLADE_T_COL * 1000, P.PADDLE_W * 1000))
    p = os.path.join(MESH, "paddle.stl")
    if os.path.exists(p):
        cx = (P.PADDLE_COL_X[0] + P.PADDLE_COL_X[1]) / 2
        d, _ = audit("paddle", verts(p),
                     [((cx, 0, 0), ((P.PADDLE_COL_X[1] - P.PADDLE_COL_X[0]) / 2,
                                    P.PADDLE_BLADE_T_COL / 2, P.PADDLE_W / 2), 0.0),
                      ((0, 0, 0), (P.PADDLE_HUB_R, P.PADDLE_HUB_R, P.PADDLE_W / 2), 0.0)])
        if d > 0.0005:
            bad.append(("拨轮叶片", d))

    print("\n[3] 铲板  碰撞体 = 6 块薄板 + 铰轴圆柱")
    p = os.path.join(MESH, "scoop.stl")
    if os.path.exists(p):
        boxes = [(c, (s[0] / 2, s[1] / 2, s[2] / 2), yaw)
                 for c, yaw, s in B.scoop_shell(P.SCOOP_T_COL)]
        d, _ = audit("scoop", verts(p), boxes,
                     cyl=(P.SCOOP_HUB_R, P.SCOOP_W * 0.1, (0, 0, 0)))
        if d > 0.0005:
            bad.append(("铲板", d))

    print("\n[4] 推板")
    p = os.path.join(MESH, "pusher.stl")
    if os.path.exists(p):
        v = verts(p)
        lo = [min(a[i] for a in v) for i in range(3)]
        hi = [max(a[i] for a in v) for i in range(3)]
        c = [(lo[i] + hi[i]) / 2 for i in range(3)]
        h = [(hi[i] - lo[i]) / 2 for i in range(3)]
        h[0] = max(h[0], P.PUSHER_PLATE_T / 2)
        d, _ = audit("pusher", v, [((c[0], c[1], c[2]), (h[0], h[1], h[2]), 0.0)])
        print("             （推板碰撞体按其自身包络给，这里只查网格有没有超出包络）")

    print("\n[5] 底盘  碰撞体 = %d 个凸体盒" % len(B.chassis_pieces()))
    p = os.path.join(MESH, "chassis.stl")
    if os.path.exists(p):
        boxes = [(cc, (cs[0] / 2, cs[1] / 2, cs[2] / 2), a)
                 for nm, c, a, s, cs, cc, col, tr in B.chassis_pieces()]
        d, pct = audit("chassis", verts(p)[::7], boxes)
        if d > 0.002:
            bad.append(("底盘", d))

    print("\n[6] 接地链（车体系，地面 y = %.2f mm）" % (G * 1000))
    lows = [("轮子碰撞体", -P.WHEEL_R)]
    for nm, c, a, s, cs, cc, col, tr in B.chassis_pieces():
        lows.append(("底盘·" + nm, cc[1] - cs[1] / 2))
    lows.sort(key=lambda q: q[1])
    for nm, y in lows[:4]:
        print("  %-18s 最低 %7.2f mm   离地 %+7.2f mm" % (nm, y * 1000, (y - G) * 1000))
    if lows[0][0] != "轮子碰撞体":
        print("  ★★ 最先接地的不是轮子！车会拿这块蹭地，四轮压不住地")
        bad.append(("接地链", 0))

    print("\n" + "=" * 78)
    if bad:
        print("要处理的：")
        for nm, d in bad:
            print("  · %-10s 视觉超出碰撞体 %.2f mm" % (nm, d * 1000))
    else:
        print("视觉件都在碰撞体之内，没有'看得见碰不着'的地方。")
    print("=" * 78)


if __name__ == "__main__":
    main()
