"""改前铲前缘离地高度，并把世界文件里的三块几何一起改对。

    python set_scoop_lip.py 1.5        # 前缘离地 1.5 mm
    python set_scoop_lip.py 5.5 --dry  # 只打印算出来的数，不写文件

为什么要单独做个脚本：前铲是【一块斜板 + 两段楔形碰撞体】，改前缘高度要同时
改倾角、长度、三个 translation 和三个 rotation，手改必错（第四轮就是手改错了
0.5 mm，碰撞体沉到地板下面，ODE 求解器整局报病态）。

坐标约定与 collection_route_study.wbt 一致：地面在车体局部 y = -0.0325。
后端固定接仓底板顶面（离地 12.5 mm），前缘高度是唯一自变量。
"""

from __future__ import annotations

import math
import re
import sys
from pathlib import Path

FLOOR = -0.0325
SCOOP_REAR_X = 0.084       # 后端（接仓口）
SCOOP_FRONT_X = 0.1304     # 前缘（数值表：推铲 X=319.9，恢复原长）
BIN_TOP = -0.020           # 仓底板顶面（离地 12.5 mm）
VIS_THICK = 0.001          # 视觉板厚
FRONT_SEG_LEN = 0.020      # 碰撞体前段长度（薄段）
FRONT_SEG_THICK = 0.0012
REAR_SEG_THICK = 0.0035
WORLD = Path(__file__).with_name("worlds") / "collection_route_study.wbt"


def solve(lip_mm: float) -> dict:
    lip = lip_mm / 1000.0
    front_top = FLOOR + lip
    rise = BIN_TOP - front_top          # 后端比前端高
    run = SCOOP_FRONT_X - SCOOP_REAR_X
    theta = math.atan2(rise, run)       # 正值 = 后高前低
    length = math.hypot(run, rise)
    rot = -theta                        # 绕 +Z 转负角度 = 前端往下压

    def plate(x0: float, x1: float, thick: float) -> tuple[float, float, float]:
        """给一段沿斜面的板，返回 (cx, cy, 板长)；板【顶面】贴在斜面上。"""
        t0 = (x0 - SCOOP_REAR_X) / run
        t1 = (x1 - SCOOP_REAR_X) / run
        y0 = BIN_TOP + (front_top - BIN_TOP) * t0
        y1 = BIN_TOP + (front_top - BIN_TOP) * t1
        cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        # 顶面贴斜面 -> 中心沿法线往下挪半个板厚
        cx += (thick / 2.0) * math.sin(-theta)
        cy -= (thick / 2.0) * math.cos(theta)
        return cx, cy, math.hypot(x1 - x0, y1 - y0)

    vx, vy, vlen = plate(SCOOP_REAR_X, SCOOP_FRONT_X, VIS_THICK)
    fx, fy, flen = plate(SCOOP_FRONT_X - FRONT_SEG_LEN, SCOOP_FRONT_X, FRONT_SEG_THICK)
    rx, ry, rlen = plate(SCOOP_REAR_X, SCOOP_FRONT_X - FRONT_SEG_LEN, REAR_SEG_THICK)
    front_bottom = FLOOR + lip - FRONT_SEG_THICK * math.cos(theta)
    return {
        "lip_mm": lip_mm, "theta_deg": math.degrees(theta), "rot": rot,
        "vis": (vx, vy, vlen), "front": (fx, fy, flen), "rear": (rx, ry, rlen),
        "front_bottom_mm": (front_bottom - FLOOR) * 1000.0,
        "length_mm": length * 1000.0,
    }


def apply(s: dict, text: str) -> str:
    vx, vy, vlen = s["vis"]
    fx, fy, flen = s["front"]
    rx, ry, rlen = s["rear"]
    rot = s["rot"]
    subs = [
        # 视觉斜板
        (r"(translation )[-0-9.]+ [-0-9.]+ 0\n(\s*rotation 0 0 1 )[-0-9.]+\n"
         # 【宽度不能写死】。这里原来写的是 " 0.001 0.090 }"，而货舱内宽后来
         # 按要求从 90 加到了 140 mm，视觉板也跟着变成 0.140 —— 正则就再也匹配不上，
         # 脚本从那天起【静默失效】：每次改前缘都报"找不到要改的那一段"，
         # 而调用方把输出丢进了 Out-Null，于是四次不同前缘跑出完全相同的结果。
         # 教训和之前"改了 maxPosition 没改 maxStop"是同一个：
         # 【三次运行结果字节相同】就是改动没生效的信号，必须立刻查，不能当成"没影响"。
         r"(\s*children \[ Shape \{ appearance PBRAppearance \{ baseColor 0\.30 0\.55 0\.40[^\n]*"
         r"geometry Box \{ size )[-0-9.]+( 0\.001 [\d.]+ \})",
         lambda m: f"{m.group(1)}{vx:.6f} {vy:.6f} 0\n{m.group(2)}{rot:.5f}\n"
                   f"{m.group(3)}{vlen:.6f}{m.group(4)}"),
        # 碰撞体前段
        (r"(# SCOOP_COLLISION_FRONT\n\s*Pose \{ translation )[-0-9.]+ [-0-9.]+ 0"
         r"( rotation 0 0 1 )[-0-9.]+( children \[ Shape \{ geometry Box \{ size )[-0-9.]+",
         lambda m: f"{m.group(1)}{fx:.6f} {fy:.6f} 0{m.group(2)}{rot:.5f}"
                   f"{m.group(3)}{flen:.6f}"),
        # 碰撞体后段
        (r"(# SCOOP_COLLISION_REAR\n\s*Pose \{ translation )[-0-9.]+ [-0-9.]+ 0"
         r"( rotation 0 0 1 )[-0-9.]+( children \[ Shape \{ geometry Box \{ size )[-0-9.]+",
         lambda m: f"{m.group(1)}{rx:.6f} {ry:.6f} 0{m.group(2)}{rot:.5f}"
                   f"{m.group(3)}{rlen:.6f}"),
    ]
    for pattern, repl in subs:
        text, n = re.subn(pattern, repl, text, count=1)
        if n != 1:
            raise SystemExit(f"世界文件里没找到要改的那一段：{pattern[:40]}...\n"
                             "（碰撞体两段需要带 # SCOOP_COLLISION_FRONT / _REAR 标记）")
    return text


def main() -> None:
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    s = solve(float(sys.argv[1]))
    print(f"前缘离地 {s['lip_mm']:.1f} mm -> 倾角 {s['theta_deg']:.2f}°，"
          f"斜面长 {s['length_mm']:.1f} mm，碰撞体前下角离地 {s['front_bottom_mm']:.2f} mm")
    if s["front_bottom_mm"] <= 4.0:
        print("  [!] 前下角低于 4 mm 目标区台面 —— 这个高度下车开不上目标区卸货。")
    if "--dry" in sys.argv:
        return
    WORLD.write_text(apply(s, WORLD.read_text(encoding="utf-8")), encoding="utf-8")
    print(f"  已写入 {WORLD.name}")


if __name__ == "__main__":
    main()
