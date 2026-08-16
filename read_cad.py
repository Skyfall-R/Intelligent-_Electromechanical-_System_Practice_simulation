"""从 CAD 文件里抽出建 Webots 碰撞体需要的那几个数。支持 .stp/.step 和 .stl。

    python read_cad.py 建模/推车/推铲.SLDPRT.stp
    python read_cad.py "D:/.../建模" --all      # 扫整个目录

【为什么要这个脚本，以及为什么 STP 比 STL 好】

我需要的从来不是网格，是【尺寸】：某个面在哪、某个圆柱多大、整体包络多少。

  STL  = 三角面片汤。没有零件名、没有装配结构、没有单位声明，
         圆孔变成几十个小平面，"这是 Ø30 的孔"这件事只能靠拟合猜。
  STEP = B-rep。圆柱面就写着 CYLINDRICAL_SURFACE(...,15.0)，半径是精确值；
         每个零件有 PRODUCT 名字；单位在 SI_UNIT 里明确声明。

【为什么碰撞体不能直接用 STL/网格】
ODE 对三角网格碰撞体的条件数极差，而且本项目的物块只有 10 g、
一步只走 2 mm —— 网格碰撞会直接穿模。所以流程固定为：
    STEP/STL 只用来【读尺寸】-> 人工确认 -> 用 Box/Cylinder 凸体近似搭碰撞体
凸体近似必须【不小于】真实件，宁可大一点也不能漏碰撞。

不装 OpenCASCADE 之类的库：STEP part-21 是纯文本，正则就够取到我要的量，
而装 cadquery/OCP 在这台机器上是几百 MB 的依赖，不值得。
代价是拿不到精确的曲面求交——但我本来就只做凸体近似，不需要。
"""

from __future__ import annotations

import re
import struct
import sys
from pathlib import Path


# ---------------------------------------------------------------- STEP
UNIT_SCALE = {"MILLI": 0.001, "CENTI": 0.01, "$": 1.0, "": 1.0}


def read_step(path: Path) -> dict:
    text = path.read_text(encoding="utf-8", errors="replace")

    # 单位：找 LENGTH_UNIT 那一条的 SI_UNIT 前缀
    scale = 1.0
    m = re.search(r"SI_UNIT\s*\(\s*\.?(\w*)\.?\s*,\s*\.METRE\.\s*\)", text)
    if m:
        scale = UNIT_SCALE.get(m.group(1), 1.0)
    if re.search(r"CONVERSION_BASED_UNIT\s*\(\s*'INCH'", text, re.I):
        scale = 0.0254

    pts = [(float(a), float(b), float(c)) for a, b, c in
           re.findall(r"CARTESIAN_POINT\s*\(\s*'[^']*'\s*,\s*\(\s*"
                      r"(-?[\d.eE+-]+)\s*,\s*(-?[\d.eE+-]+)\s*,\s*(-?[\d.eE+-]+)\s*\)",
                      text)]
    cyls = sorted({round(float(r) * scale * 1000, 3) for r in
                   re.findall(r"CYLINDRICAL_SURFACE\s*\(\s*'[^']*'\s*,\s*#\d+\s*,\s*"
                              r"([\d.eE+-]+)\s*\)", text)})
    names = [n for n in re.findall(r"PRODUCT\s*\(\s*'([^']*)'", text) if n]
    return {"kind": "STEP", "scale": scale, "points": pts,
            "cyl_radii_mm": cyls, "names": sorted(set(names))}


# ---------------------------------------------------------------- STL
def read_stl(path: Path) -> dict:
    raw = path.read_bytes()
    pts = []
    if raw[:5].lower() == b"solid" and b"facet" in raw[:2048]:
        for a, b, c in re.findall(rb"vertex\s+(-?[\d.eE+-]+)\s+(-?[\d.eE+-]+)\s+(-?[\d.eE+-]+)",
                                  raw):
            pts.append((float(a), float(b), float(c)))
        sub = "ASCII"
    else:
        n = struct.unpack("<I", raw[80:84])[0]
        for i in range(n):
            off = 84 + i * 50 + 12
            for k in range(3):
                pts.append(struct.unpack("<3f", raw[off + k * 12: off + k * 12 + 12]))
        sub = f"binary, {n} 三角面"
    # STL 没有单位声明。SolidWorks 默认导出毫米，这里【假定毫米】并明确标注。
    return {"kind": f"STL ({sub})", "scale": 0.001, "points": pts,
            "cyl_radii_mm": [], "names": [],
            "warn": "STL 无单位声明，此处按【毫米】假定；若实际是米/英寸，下面的数会差 1000 倍"}


def report(path: Path) -> None:
    d = read_step(path) if path.suffix.lower() in (".stp", ".step") else read_stl(path)
    pts = d["points"]
    print(f"\n=== {path.name}  [{d['kind']}]  单位比例 x{d['scale']} ===")
    if d.get("warn"):
        print(f"  ⚠ {d['warn']}")
    if not pts:
        print("  没读到任何点，格式可能不对")
        return
    lo = [min(p[i] for p in pts) * d["scale"] * 1000 for i in range(3)]
    hi = [max(p[i] for p in pts) * d["scale"] * 1000 for i in range(3)]
    print(f"  点数 {len(pts)}")
    print(f"  包络 X {lo[0]:9.2f} ~ {hi[0]:9.2f}   跨度 {hi[0]-lo[0]:8.2f} mm")
    print(f"       Y {lo[1]:9.2f} ~ {hi[1]:9.2f}   跨度 {hi[1]-lo[1]:8.2f} mm")
    print(f"       Z {lo[2]:9.2f} ~ {hi[2]:9.2f}   跨度 {hi[2]-lo[2]:8.2f} mm")
    print(f"  => 最小外接 Box  size {(hi[0]-lo[0])/1000:.4f} "
          f"{(hi[1]-lo[1])/1000:.4f} {(hi[2]-lo[2])/1000:.4f}   （Webots 用 米）")
    if d["cyl_radii_mm"]:
        print(f"  圆柱面半径(mm)：{d['cyl_radii_mm'][:12]}"
              f"{' ...' if len(d['cyl_radii_mm']) > 12 else ''}")
        print(f"  （STL 拿不到这一行 —— 这就是 STP 的价值：孔/轴的直径是精确值，不用拟合）")
    if d["names"]:
        print(f"  零件名：{d['names'][:8]}{' ...' if len(d['names']) > 8 else ''}")


def main() -> None:
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    target = Path(sys.argv[1])
    if target.is_dir():
        files = sorted([p for p in target.rglob("*")
                        if p.suffix.lower() in (".stp", ".step", ".stl")])
        if not files:
            raise SystemExit(f"{target} 下没有 .stp/.step/.stl")
        for p in files:
            report(p)
    else:
        report(target)


if __name__ == "__main__":
    main()
