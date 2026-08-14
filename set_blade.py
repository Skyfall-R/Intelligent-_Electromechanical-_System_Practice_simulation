"""拨板形态切换。

    python set_blade.py solid          # 实心整板，径向 26~40（默认，实测能跑）
    python set_blade.py solid 8        # 实心整板，径向 8~40 —— 从轮毂表面长出来，
                                       #   俯视是【一整块】，轮毂和板连成一体
    python set_blade.py vframe         # 旧的 V 形中空框（两条窄板 + 两根辐条）

【关于"两条蓝线"】拨轮子树里只有两个可见物体：
    Cylinder R8 x 长140    轮毂（转轴）
    Box      5 x 14 x 140  拨板
俯视看到的两条线，一条是板，另一条是【轮毂】。改拨板消不掉轮毂那条。
要连成一整块，就得把内半径设成 8（贴着轮毂表面）。

【但内半径不能随便调小，有实测代价】：
    内半径 26（默认）  3物块整局 success=1 / 91.3s，10物块收 8/10，ODE告警 0
    内半径 10          整局立刻瘫：连续 move 事件 45s 超时、车开不动
                       机理：大板扫掠时先压住物块顶棱把它往下按，
                       并把物块楔死在前铲和板之间（和刚性板同一种失效）
所以默认 26。要视觉上连成一体就传 8，但请先跑一遍整局确认能不能接受。
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

WORLD = Path(__file__).with_name("worlds") / "collection_route_study.wbt"
TIP = 0.040                     # 叶尖半径，固定


def solid_body(inner_mm: float) -> tuple:
    """实心拨板 + 【连接腹板】。

    【为什么必须有腹板】：拨板内半径 20、轮毂半径只有 8 —— 中间 12 mm 是空的，
    板悬在半空、和轮毂没有任何连接。物理上不成立，实机也造不出来。
    原来的 V 形版本有两根辐条（z=±55）干的就是这件事，我做"实心"时
    把辐条删掉了却没补连接，等于把叶片做成了悬浮件。

    现在：拨板（inner~40，满宽 140）+ 腹板（轮毂表面 8~inner，满宽 140，薄一点），
    两者同属一个 Solid，是一整块刚体，从轮毂表面一直长到叶尖。
    """
    ri = inner_mm / 1000.0
    hub = 0.008                       # 轮毂外表面
    span = TIP - ri                   # 拨板径向厚度
    web = max(ri - hub, 0.0)          # 腹板径向厚度
    mid = (TIP + ri) / 2.0            # 拨板中心半径
    web_mid = (ri + hub) / 2.0        # 腹板中心半径
    m = 0.014
    ix = m * (span ** 2 + 0.140 ** 2) / 12.0
    iy = m * (0.005 ** 2 + 0.140 ** 2) / 12.0
    iz = max(m * (0.005 ** 2 + span ** 2) / 12.0, 2.0e-6)
    box = f"Box {{ size 0.005 {span:.3f} 0.140 }}"
    # 腹板：薄 3 mm，位置在拨板【内侧】。Solid 原点在拨板中心，
    # 所以腹板相对原点的偏移是 +(mid - web_mid)（朝轮毂方向为 +y）。
    web_off = mid - web_mid
    webbox = f"Box {{ size 0.003 {web:.3f} 0.140 }}"
    web_vis = ""
    web_col = ""
    if web > 0.0005:
        web_vis = (f"""
                Pose {{ translation 0 {web_off:.4f} 0 children [ Shape {{
                  appearance PBRAppearance {{ baseColor 0.08 0.34 0.72 roughness 0.7 }}
                  geometry {webbox} }} ] }}""")
        web_col = (f"""
                  Pose {{ translation 0 {web_off:.4f} 0 children [ {webbox} ] }}""")
    body = f"""              children [
                Pose {{ translation 0.0038 0 0 children [ Shape {{
                  appearance PBRAppearance {{ baseColor 0.08 0.34 0.72 roughness 0.7 }}
                  geometry {box} }} ] }}{web_vis}
              ]
              boundingObject Group {{
                children [
                  Pose {{ translation 0.0038 0 0 children [ {box} ] }}{web_col}
                ]
              }}
              physics Physics {{
                density -1
                mass 0.014
                centerOfMass [ 0 0 0 ]
                inertiaMatrix [ {ix:.7f} {iy:.7f} {iz:.7f}, 0 0 0 ]
              }}"""
    return body, mid


VFRAME_BODY = """              children [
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

BLOCK = re.compile(r'(name "intake blade 0"\n              contactMaterial "collector"\n)'
                   r'[\s\S]*?'
                   r'(\n            \}\n          \}\n        \]\n)')


def main() -> None:
    if len(sys.argv) < 2 or sys.argv[1] not in ("solid", "vframe"):
        raise SystemExit(__doc__)
    want = sys.argv[1]
    if want == "solid":
        inner = float(sys.argv[2]) if len(sys.argv) > 2 else 26.0
        body, mid = solid_body(inner)
        desc = f"实心整板 径向 {inner:.0f}~40 mm x 宽 140 mm"
    else:
        body, mid, inner = VFRAME_BODY, 0.033, 26.0
        desc = "V 形中空框"
    t = WORLD.read_text(encoding="utf-8")
    # 拨板 Solid 的 translation 在 name 之前，不在 BLOCK 范围内，必须单独改
    t = re.sub(r"(endPoint Solid \{\n              translation 0\.000000 )[-\d.]+( 0)",
               lambda m: f"{m.group(1)}{-mid:.6f}{m.group(2)}", t, count=1)
    t2, n = BLOCK.subn(lambda m: m.group(1) + body + m.group(2), t, count=1)
    if n != 1:
        raise SystemExit("没匹配到拨板段落，世界文件结构变了 —— 先查清楚再跑")
    WORLD.write_text(t2, encoding="utf-8")
    back = WORLD.read_text(encoding="utf-8")
    if want == "solid":
        span = (40.0 - inner) / 1000.0
        ok = f"Box {{ size 0.005 {span:.3f} 0.140 }}" in back and "0.003 0.012 0.140" in back
    else:
        ok = "0.004 0.019 0.006" in back
    if not ok:
        raise SystemExit("自检失败：文件里不是目标形态")
    print(f"拨板 -> {desc}（自检通过，中心半径 {mid*1000:.0f} mm）")


if __name__ == "__main__":
    main()
