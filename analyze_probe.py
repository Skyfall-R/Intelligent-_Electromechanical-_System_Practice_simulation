# -*- coding: utf-8 -*-
"""把 results/truth.csv（裁判写的真值）和 results/probe_marks.csv（车写的指令时段）
对起来，回答两个问题，并给出该改成什么值。

    python analyze_probe.py

【为什么值得单独做这一步】
"车不动"这个现象，视觉、EKF、状态机、速度环、麦轮摩擦哪一层坏了都会出现。
上一轮就是隔着好几层猜，猜错了两次。这个脚本只用【开环指令】和【真值位移】，
中间不经过任何估计，结论是唯一的。

【单轮测试怎么读】
麦轮的辊子只在一个方向上有摩擦（n 方向），另一个方向（辊子轴 u）几乎自由。
所以只驱动一个轮时，地面给车的力就沿着那个轮的 **n** 方向。
车被推的方向 = n 的方向 —— 这就直接量出了 frictionRotation 该给多少，
不用推公式、不用猜符号。
"""
from __future__ import annotations
import csv, math, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import car_params as P

R = os.path.join(HERE, "results")


def load():
    for nm in ("truth.csv", "probe_marks.csv"):
        if not os.path.exists(os.path.join(R, nm)):
            print("缺 results/%s —— 先跑：" % nm)
            print("    .\\run_headless.ps1 -Mode probe -Blocks 0 -Seed 1 -Headless")
            return [], []
    tr = []
    with open(os.path.join(R, "truth.csv"), encoding="utf-8") as fp:
        for row in csv.DictReader(fp):
            tr.append((float(row["t"]), float(row["x"]), float(row["z"]),
                       math.radians(float(row["yaw_deg"]))))
    mk = []
    with open(os.path.join(R, "probe_marks.csv"), encoding="utf-8") as fp:
        for row in csv.DictReader(fp):
            mk.append((row["name"], row["kind"], float(row["t0"]), float(row["t1"])))
    return tr, mk


def at(tr, t):
    best = min(tr, key=lambda r: abs(r[0] - t))
    return best


def main():
    tr, mk = load()
    if not tr or not mk:
        print("没读到数据。先跑：.\\run_headless.ps1 -Mode probe -Blocks 0 -Seed 1 -Headless")
        return
    print("真值 %d 帧（%.1f~%.1f s），指令时段 %d 个" % (len(tr), tr[0][0], tr[-1][0], len(mk)))
    if mk and mk[-1][3] > tr[-1][0] + 1.0:
        print("⚠ 指令时段最晚到 %.1f s，真值只到 %.1f s —— 两份文件不是同一次跑的，"
              "结论不可信。把 results 里的 truth.csv / probe_marks.csv 删掉重跑。"
              % (mk[-1][3], tr[-1][0]))
    if len(mk) < 14:
        print("⚠ 只有 %d 段（应有 14 段），探针没跑完就被打断了，下面只对已完成的段有效。"
              % len(mk))
    print()
    rows = []
    for name, kind, t0, t1 in mk:
        _, x0, z0, y0 = at(tr, t0)
        _, x1, z1, y1 = at(tr, t1)
        dx, dz = x1 - x0, z1 - z0
        c, s = math.cos(y0), math.sin(y0)
        bx = dx * c - dz * s                 # 车体 +X（前）
        bzr = dx * s + dz * c                # 车体 +Z（右）
        by = -bzr                            # 车体 +Y（左）—— 代码里的 vy 就是它
        dyaw = math.degrees(math.atan2(math.sin(y1 - y0), math.cos(y1 - y0)))
        d = math.hypot(bx, by)
        ang = math.degrees(math.atan2(by, bx)) if d > 0.004 else float("nan")
        rows.append(dict(name=name, kind=kind, bx=bx, by=by, d=d, ang=ang, dyaw=dyaw))
        print("%-22s 前 %+7.1f mm  左 %+7.1f mm  转 %+7.2f°   位移 %5.1f mm  方向 %s"
              % (name, bx * 1000, by * 1000, dyaw, d * 1000,
                 "%6.1f°" % ang if ang == ang else "  太小"))

    print("\n" + "=" * 74)
    g = {r["name"]: r for r in rows}
    ok = True

    def chk(nm, cond, good, bad):
        print(("  [OK] " if cond else "  [X ] ") + (good if cond else bad))
        return cond

    print("【一】整车逆解方向")
    r = g.get("整车 前进 vx+0.15")
    if r:
        ok &= chk("fwd", r["bx"] > 0.02,
                  "vx>0 车确实往前走了 %.0f mm" % (r["bx"] * 1000),
                  "vx>0 车没往前走（前 %+.0f mm 左 %+.0f mm）—— 逆解 vx 列符号反了或根本推不动"
                  % (r["bx"] * 1000, r["by"] * 1000))
    r = g.get("整车 左移 vy+0.15")
    if r:
        ok &= chk("left", r["by"] > 0.02,
                  "vy>0 车确实往左走了 %.0f mm" % (r["by"] * 1000),
                  "vy>0 车没往左走（前 %+.0f mm 左 %+.0f mm）—— 逆解 vy 列符号反了"
                  % (r["bx"] * 1000, r["by"] * 1000))
    r = g.get("整车 左转 wz+0.60")
    if r:
        ok &= chk("ccw", r["dyaw"] > 3,
                  "wz>0 车确实左转了 %.1f°" % r["dyaw"],
                  "wz>0 车没左转（转了 %+.1f°）—— 逆解 wz 列符号反了或转不动" % r["dyaw"])

    print("\n【二】每个轮子的高摩擦方向 n（单轮测试直接量出来的）")
    WH = (("front left", "fl"), ("front right", "fr"),
          ("rear left", "rl"), ("rear right", "rr"))
    cur = {"fl": math.degrees(P.ROLLER_ROT["fl"]), "fr": math.degrees(P.ROLLER_ROT["fr"]),
           "rl": math.degrees(P.ROLLER_ROT["rl"]), "rr": math.degrees(P.ROLLER_ROT["rr"])}
    print("  %-14s %10s %10s %10s   %s" % ("轮", "正转方向", "反转方向", "实测 n", "当前设定"))
    meas = {}
    for full, key in WH:
        a = g.get("单轮 %s 正" % full)
        b = g.get("单轮 %s 反" % full)
        if not a or not b:
            continue
        va = a["ang"]
        vb = (b["ang"] + 180.0) if b["ang"] == b["ang"] else float("nan")
        vals = [v for v in (va, vb) if v == v]
        if not vals:
            print("  %-14s 两个方向位移都太小 —— 这个轮多半没压在地上，或者辊子摩擦给太低"
                  % key)
            meas[key] = None
            continue
        # 取平均（先归一到同一半平面）
        base = vals[0]
        avg = base + sum(math.degrees(math.atan2(math.sin(math.radians(v - base)),
                                                 math.cos(math.radians(v - base))))
                         for v in vals) / len(vals)
        n_mod = ((avg + 90) % 180) - 90            # 摩擦轴以 180° 为周期
        meas[key] = n_mod
        print("  %-14s %9.1f° %9.1f° %9.1f°   %+6.1f°  %s"
              % (key, va, vb, n_mod, cur[key],
                 "一致" if abs(((n_mod - cur[key] + 90) % 180) - 90) < 20 else "**对不上**"))

    print("\n【三】结论")
    bad = [k for k, v in meas.items() if v is not None
           and abs(((v - cur[k] + 90) % 180) - 90) >= 20]
    if not meas or all(v is None for v in meas.values()):
        print("  单轮全都推不动 —— 先查轮子有没有真的压在地上（build_world 的接地检查），")
        print("  或者辊子横向摩擦 coulombFriction[0] 太低。")
    elif bad:
        print("  这几个轮的 frictionRotation 和实测对不上：%s" % "、".join(bad))
        print("  car_params.py 里 ROLLER_ROT 建议改成（单位：度）：")
        for k in ("fl", "fr", "rl", "rr"):
            v = meas.get(k)
            print("      %-3s : %s" % (k, "%.0f" % v if v is not None else "没测出来，保持原值"))
    else:
        print("  四个轮的 frictionRotation 与实测一致，辊子方向没问题。")
        print("  那么车不动就不在摩擦这一层，往上一层查（逆解符号 / 速度环 / 指令）。")
    if not ok:
        print("\n  整车方向有对不上的，见【一】。逆解 _IK 的对应列要改符号。")


if __name__ == "__main__":
    main()
