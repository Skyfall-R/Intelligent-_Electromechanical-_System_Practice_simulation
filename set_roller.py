"""把拨轮的四个尺寸参数化，一条命令改完世界文件里所有相关几何。

    python set_roller.py 150 44.5 40 26        # 轴心X(mm) 轴心离地(mm) 外半径 内半径
    python set_roller.py 150 48 40 8 --dry     # 只打印不写

为什么要这个：拨轮尺寸一改，要同时改铰链 anchor、endPoint translation、
拨板两片 V 的位置和长度、辐条位置、惯量。手改必错，而且改完还要对着
check_intake_geometry.py 复核一遍。参数扫描全靠它。

四个参数的物理含义：
  轴心X / 轴心离地  —— 拨轮转轴在车体坐标里的位置
  外半径 Ro         —— 叶尖回转半径，决定能扫到多低、多远
  内半径 Ri         —— 拨板【内端】的半径。Ri 越大，拨板越短、越靠外，
                        对物块的接触点越低（因为只有外圈那段能碰到）。
                        Ri 太小则拨板从轮毂一直到叶尖，会先压到物块顶棱。
"""

from __future__ import annotations

import math
import re
import sys
from pathlib import Path

FLOOR = -0.0325
WORLD = Path(__file__).with_name("worlds") / "collection_route_study.wbt"
V_HALF = 0.036          # V 形拨板单侧半宽
V_SWEEP = 0.11          # V 单侧后掠角 rad
SPOKE_Z = 0.055         # 辐条横向位置


def build(hx_mm: float, hy_mm: float, ro_mm: float, ri_mm: float) -> dict:
    h = hx_mm / 1000.0
    u = FLOOR + hy_mm / 1000.0
    ro, ri = ro_mm / 1000.0, ri_mm / 1000.0
    blade_len = ro - ri
    blade_mid = (ro + ri) / 2.0            # 拨板中心到轴心的距离
    hinge_r = min(ri * 0.6, 0.010)         # 柔性铰链放在拨板内端里侧
    m = 0.014
    return {
        "h": h, "u": u, "ro": ro, "ri": ri,
        "blade_len": blade_len, "blade_mid": blade_mid, "hinge_r": hinge_r,
        # 拨板 Solid 原点放在拨板中心；铰链在 hinge_r 处
        # 【endPoint Solid 的 translation 是相对【父 Solid】(拨轮轮毂) 的，
        #  不是相对铰链的】。写成 -(blade_mid-hinge_r) 会让拨板整体内移，
        #  26~40 的拨板变成 16~30，几何全错。
        "solid_y": -blade_mid,
        "hinge_y": -hinge_r,
        "hub_r": min(0.008, max(0.004, ri * 0.35)),
        "spoke_len": max(0.004, blade_mid - hinge_r - blade_len / 2.0),
        "tip_ground_mm": (u - ro - FLOOR) * 1000.0,
        "hub_bottom_mm": (u - min(0.008, max(0.004, ri * 0.35)) - FLOOR) * 1000.0,
        "inertia": (m * (blade_len ** 2 + 0.140 ** 2) / 12.0,
                    m * (0.005 ** 2 + 0.140 ** 2) / 12.0,
                    max(m * (0.005 ** 2 + blade_len ** 2) / 12.0, 2.0e-6)),
        "mass": m,
    }


def apply(p: dict) -> None:
    t = WORLD.read_text(encoding="utf-8")
    n = 0
    def sub(pat, rep, text):
        nonlocal n
        text, k = re.subn(pat, rep, text, count=1)
        n += k
        return text
    t = sub(r"anchor 0\.1\d+ [\d.]+ 0\n        dampingConstant 0\.0002",
            f"anchor {p['h']:.4f} {p['u']:.4f} 0\n        dampingConstant 0.0002", t)
    t = sub(r"(endPoint DEF INTAKE_ROLLER Solid \{\n        translation )[-\d.]+ [-\d.]+ 0",
            lambda m: f"{m.group(1)}{p['h']:.4f} {p['u']:.4f} 0", t)
    t = sub(r"geometry Cylinder \{ height 0\.140 radius [\d.]+ subdivision 16 \}",
            f"geometry Cylinder {{ height 0.140 radius {p['hub_r']:.4f} subdivision 16 }}", t)
    t = sub(r"boundingObject Cylinder \{ height 0\.140 radius [\d.]+ subdivision 10 \}",
            f"boundingObject Cylinder {{ height 0.140 radius {p['hub_r']:.4f} subdivision 10 }}", t)
    t = sub(r"anchor 0\.000000 -[\d.]+ 0", f"anchor 0.000000 {p['hinge_y']:.6f} 0", t)
    t = sub(r"(name \"intake blade 0\"[\s\S]{0,400}?translation 0\.000000 )-[\d.]+( 0)",
            lambda m: f"{m.group(1)}{-p['solid_y']:.6f}{m.group(2)}", t)
    # 上面那条其实要改的是 blade Solid 的 translation，它在 name 之前
    t = sub(r"(            endPoint Solid \{\n              translation 0\.000000 )-?[\d.]+( 0)",
            lambda m: f"{m.group(1)}{p['solid_y']:.6f}{m.group(2)}", t)
    # V 形两片
    for sign in (-1, 1):
        t = sub(rf"(Pose \{{ translation )[\d.]+ 0 {'-' if sign < 0 else ''}0\.035"
                rf"( rotation 0 1 0 {'-' if sign < 0 else ''}0\.11 children \[ Shape \{{[\s\S]{{0,160}}?geometry Box \{{ size 0\.005 )[\d.]+",
                lambda m: f"{m.group(1)}{V_HALF * math.sin(V_SWEEP):.4f} 0 "
                          f"{sign * 0.035:.3f}{m.group(2)}{p['blade_len']:.4f}", t)
    for sign in (-1, 1):
        t = sub(rf"(Pose \{{ translation )[\d.]+ 0 {'-' if sign < 0 else ''}0\.035"
                rf"( rotation 0 1 0 {'-' if sign < 0 else ''}0\.11 children \[ Box \{{ size 0\.005 )[\d.]+",
                lambda m: f"{m.group(1)}{V_HALF * math.sin(V_SWEEP):.4f} 0 "
                          f"{sign * 0.035:.3f}{m.group(2)}{p['blade_len']:.4f}", t)
    ix, iy, iz = p["inertia"]
    t = sub(r"inertiaMatrix \[ [\d.e-]+ [\d.e-]+ [\d.e-]+, 0 0 0 \]",
            f"inertiaMatrix [ {ix:.7f} {iy:.7f} {iz:.7f}, 0 0 0 ]", t)
    WORLD.write_text(t, encoding="utf-8")
    print(f"  改了 {n} 处")


def main() -> None:
    if len(sys.argv) < 5:
        raise SystemExit(__doc__)
    p = build(*(float(a) for a in sys.argv[1:5]))
    print(f"轴心({sys.argv[1]}, 离地{sys.argv[2]})  拨板半径 {sys.argv[4]}~{sys.argv[3]} mm")
    print(f"  叶尖离地 {p['tip_ground_mm']:.1f} mm，轮毂下沿离地 {p['hub_bottom_mm']:.1f} mm"
          f"（立着的圆柱顶 30 mm）")
    if "--dry" in sys.argv:
        return
    apply(p)


if __name__ == "__main__":
    main()
