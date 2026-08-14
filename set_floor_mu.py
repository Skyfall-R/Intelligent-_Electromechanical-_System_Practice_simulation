"""改 物块-地面 的摩擦系数（target|floor 的 coulombFriction）。

    python set_floor_mu.py 0.55

为什么这个参数值得单独做个脚本：它同时管着两件事，而且都卡在临界点上。

1) 【物块是滑走还是翻倒】。高宽比 1:1 的物体（Ø30x30 圆柱、25 立方），
   推力作用在高度 h 处时，绕底边翻倒需要 μ_地面 > r/h。
   推在最顶上（h=30）也要 μ > 0.5；推在 20 mm 高要 μ > 0.75。
   μ 不够就只会【滑走】—— 拨片推不倒它，也扒不进去。

2) 【自铲判据】(sinθ + μ_铲·cosθ)/(cosθ − μ_铲·sinθ) < μ_地面。
   8.58° 斜面、μ_铲=0.30 时需要 0.472，而默认值是 0.45 —— 差 5%。

两条判据都要求 μ_地面 ≳ 0.5，而默认 0.45 正好在错误的一侧。

【实机对应】这不是"调参数骗仿真"：μ_地面 由比赛场地表面和物块材料决定。
喷漆木板 / PVC 上的 PLA-ABS 大约 0.3~0.5，橡胶或 EVA 垫上 0.6~1.0。
用哪个值必须以【实际场地实测】为准 —— 拿块物块在场地上做斜面试验，
记下开始下滑的角度 α，μ = tanα。这个数据没量之前，仿真结论都只是条件性的。
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

WORLD = Path(__file__).with_name("worlds") / "collection_route_study.wbt"
PAT = re.compile(r'(material1 "target"\s*\n\s*material2 "floor"\s*\n\s*'
                 r'coulombFriction \[ )([\d.]+)( \])')


def main() -> None:
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    mu = float(sys.argv[1])
    text = WORLD.read_text(encoding="utf-8")
    m = PAT.search(text)
    if not m:
        raise SystemExit("世界文件里没找到 target|floor 的 coulombFriction")
    old = m.group(2)
    text, n = PAT.subn(lambda x: f"{x.group(1)}{mu:.2f}{x.group(3)}", text, count=1)
    if n != 1:
        raise SystemExit("替换失败")
    WORLD.write_text(text, encoding="utf-8")
    print(f"target|floor 摩擦 {old} -> {mu:.2f}（斜面试验对应起滑角 "
          f"{__import__('math').degrees(__import__('math').atan(mu)):.1f}°）")


if __name__ == "__main__":
    main()
