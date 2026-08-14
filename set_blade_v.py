"""改拨板的 V 形后掠角（只改这一个量，其余全不动，用来单独考察 V 的作用）。

    python set_blade_v.py 0.11     # 当前的 V（单侧后掠 0.11 rad ≈ 6.3°）
    python set_blade_v.py 0        # 平板
    python set_blade_v.py 0.44     # 深 V（25°）

拨板是左右两片，各在 z=±35 mm，绕 Y 轴反向转 ±angle，形成"尖端朝前、
两臂后掠"的 V。V 的物理作用只有一个：**横向对中** —— 扫过来时偏心的物块
会被两条斜边挤向中线。它【不改变接触高度】，也不改变法向力方向的竖直分量。

所以先想清楚再测：如果失效模式是【物块爬不上前铲前缘那道 4.3 mm 台阶】
（接触点实测告诉我们就是这样：物块底棱压在前缘 x=130.4 mm / 高 5.5 mm 处），
那 V 与平板的差别应该很小 —— 因为问题是竖直方向的，V 管的是横向。
反过来，如果失效模式是"物块被扫偏、从侧面溜掉"，V 才该有明显优势。

这个脚本存在的意义就是把上面这段推理【变成可证伪的实验】，而不是嘴上说。
"""

from __future__ import annotations

import math
import re
import sys
from pathlib import Path

WORLD = Path(__file__).with_name("worlds") / "collection_route_study.wbt"


def main() -> None:
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    a = float(sys.argv[1])
    t = WORLD.read_text(encoding="utf-8")
    # 两片各出现两次（视觉 Shape + 碰撞体），共四处
    t, n1 = re.subn(r"rotation 0 1 0 -[\d.]+ children \[ Shape \{\n?\s*appearance",
                    f"rotation 0 1 0 {-a:.4f} children [ Shape {{\n                  appearance", t)
    t, n2 = re.subn(r"rotation 0 1 0 [\d.]+ children \[ Shape \{\n?\s*appearance",
                    f"rotation 0 1 0 {a:.4f} children [ Shape {{\n                  appearance", t)
    t, n3 = re.subn(r"rotation 0 1 0 -[\d.]+ children \[ Box",
                    f"rotation 0 1 0 {-a:.4f} children [ Box", t)
    t, n4 = re.subn(r"rotation 0 1 0 [\d.]+ children \[ Box",
                    f"rotation 0 1 0 {a:.4f} children [ Box", t)
    total = n1 + n2 + n3 + n4
    if total != 4:
        raise SystemExit(f"只改到 {total} 处，应该是 4 处（视觉 2 + 碰撞体 2）——"
                         "世界文件结构变了，先查再跑，别让它静默失效")
    WORLD.write_text(t, encoding="utf-8")
    print(f"拨板后掠角 -> ±{a:.4f} rad (±{math.degrees(a):.1f}°)，"
          f"{'平板' if a == 0 else 'V 形'}；改了 {total} 处")


if __name__ == "__main__":
    main()
