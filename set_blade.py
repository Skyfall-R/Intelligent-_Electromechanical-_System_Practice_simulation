"""在【实心整板】和【V 形中空框】两种拨板之间切换。

    python set_blade.py solid    # 一整块 5x14x140
    python set_blade.py vframe   # 两条 72mm 窄板(V,±6.3°) + 两根辐条

为什么要脚本：手改会漏（视觉 children、boundingObject、physics 三处都要改），
而且改漏了不会报错，只会让下一次实验静默无效 —— 这个坑本项目已经踩过两次
（set_scoop_lip 的宽度写死 0.090、LinearMotor 改了 maxPosition 没改 maxStop）。
所以这里改完会自检：写回去再读一遍，确认目标形态确实在文件里。
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

WORLD = Path(__file__).with_name("worlds") / "collection_route_study.wbt"

SOLID_CHILDREN = """              children [
                Pose { translation 0.0038 0 0 children [ Shape {
                  appearance PBRAppearance { baseColor 0.08 0.34 0.72 roughness 0.7 }
                  geometry Box { size 0.005 0.014 0.140 } } ] }
              ]
              boundingObject Box { size 0.005 0.014 0.140 }
              physics Physics {
                density -1
                mass 0.014
                centerOfMass [ 0 0 0 ]
                inertiaMatrix [ 0.0000231 0.0000229 0.0000020, 0 0 0 ]
              }"""

VFRAME_CHILDREN = """              children [
                Pose { translation 0.0038 0 -0.035 rotation 0 1 0 -0.1100 children [ Shape {
                  appearance PBRAppearance { baseColor 0.08 0.34 0.72 roughness 0.7 }
                  geometry Box { size 0.005 0.014 0.072 } } ] }
                Pose { translation 0.0038 0 0.035 rotation 0 1 0 0.1100 children [ Shape {
                  appearance PBRAppearance { baseColor 0.08 0.34 0.72 roughness 0.7 }
                  geometry Box { size 0.005 0.014 0.072 } } ] }
                Pose { translation 0 0.0165 -0.055 children [ Shape {
                  appearance PBRAppearance { baseColor 0.08 0.34 0.72 roughness 0.7 }
                  geometry Box { size 0.004 0.019 0.006 } } ] }
                Pose { translation 0 0.0165 0.055 children [ Shape {
                  appearance PBRAppearance { baseColor 0.08 0.34 0.72 roughness 0.7 }
                  geometry Box { size 0.004 0.019 0.006 } } ] }
              ]
              boundingObject Group {
                children [
                  Pose { translation 0.0038 0 -0.035 rotation 0 1 0 -0.1100 children [ Box { size 0.005 0.014 0.072 } ] }
                  Pose { translation 0.0038 0 0.035 rotation 0 1 0 0.1100 children [ Box { size 0.005 0.014 0.072 } ] }
                  Pose { translation 0 0.0165 -0.055 children [ Box { size 0.004 0.019 0.006 } ] }
                  Pose { translation 0 0.0165 0.055 children [ Box { size 0.004 0.019 0.006 } ] }
                ]
              }
              physics Physics {
                density -1
                mass 0.014
                centerOfMass [ 0 0 0 ]
                inertiaMatrix [ 0.0000240 0.0000230 0.0000030, 0 0 0 ]
              }"""

# 从 blade Solid 的 name 之后一直吃到 physics 块结束
BLOCK = re.compile(r'(name "intake blade 0"\n              contactMaterial "collector"\n)'
                   r'[\s\S]*?'
                   r'(\n            \}\n          \}\n        \]\n)')


def main() -> None:
    if len(sys.argv) < 2 or sys.argv[1] not in ("solid", "vframe"):
        raise SystemExit(__doc__)
    want = sys.argv[1]
    body = SOLID_CHILDREN if want == "solid" else VFRAME_CHILDREN
    t = WORLD.read_text(encoding="utf-8")
    t2, n = BLOCK.subn(lambda m: m.group(1) + body + m.group(2), t, count=1)
    if n != 1:
        raise SystemExit("没匹配到拨板段落，世界文件结构变了 —— 先查清楚再跑，"
                         "不要让实验静默失效")
    WORLD.write_text(t2, encoding="utf-8")
    # 自检：写回去再读一遍
    back = WORLD.read_text(encoding="utf-8")
    is_solid = "Box { size 0.005 0.014 0.140 }" in back
    got = "solid" if is_solid else "vframe"
    if got != want:
        raise SystemExit(f"自检失败：想要 {want}，文件里是 {got}")
    print(f"拨板 -> {want}（自检通过）")


if __name__ == "__main__":
    main()
