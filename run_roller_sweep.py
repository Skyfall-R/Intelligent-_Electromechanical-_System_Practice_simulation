"""拨轮尺寸扫描：直接用仿真找"黄柱 4/4"的几何。

    python run_roller_sweep.py              # 跑内置候选表
    python run_roller_sweep.py --red        # 同时测红块（默认只测黄柱）

为什么不用解析式：解析模型（check_intake_geometry.py）已经反复误导过我 ——
它能算出"接触点在哪"，但算不出"翻倒过程稳不稳"。圆柱的失败全在后者。
所以这里直接让仿真投票：每组尺寸 × 4 种来料姿态，看成功几个。

跑完自动恢复原始世界文件。
"""

from __future__ import annotations

import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
WORLD = ROOT / "worlds" / "collection_route_study.wbt"
LOG = ROOT / "results" / "headless"
POSES = [(0, 0), (18, 0), (-18, 25), (10, 45)]

# (轴心X, 轴心离地, 外半径, 内半径, 说明)  单位 mm
CANDIDATES = [
    (150, 44.5, 40, 26, "基线"),
    (150, 44.5, 40, 32, "拨板更短更靠外 -> 接触点更低"),
    (150, 44.5, 44, 30, "外半径加大 + 窄band，接触更低更靠前"),
    (150, 40.0, 40, 26, "轴心降低 4.5 -> 接触点整体下移"),
    (150, 38.0, 38, 26, "轴心再降 + 外半径缩小"),
    (155, 42.0, 38, 24, "轴心前移 5、略降"),
]


def run(mode: str, tag: str, lat: int, yaw: int) -> tuple[bool, float]:
    env = dict(os.environ)
    env["PROBE_LATERAL_MM"] = str(lat)
    env["PROBE_YAW_DEG"] = str(yaw)
    subprocess.run(["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
                    str(ROOT / "run_headless.ps1"), "-Mode", mode, "-Tag", tag,
                    "-TimeoutSec", "90"],
                   cwd=ROOT, env=env, capture_output=True, timeout=200)
    log = LOG / f"{tag}.log"
    if not log.exists():
        return False, float("nan")
    for line in log.read_text(encoding="utf-8", errors="replace").splitlines():
        if "PICKUP_PROBE" in line:
            m = re.search(r"stowed_at_s=([0-9.]+)", line)
            e = re.search(r"entered_at_s=([0-9.]+)", line)
            if m and e:
                return True, float(m.group(1)) - float(e.group(1))
            return False, float("nan")
    return False, float("nan")


def main() -> None:
    with_red = "--red" in sys.argv
    backup = WORLD.read_text(encoding="utf-8")
    rows = []
    try:
        for idx, (hx, hy, ro, ri, note) in enumerate(CANDIDATES):
            subprocess.run([sys.executable, str(ROOT / "set_roller.py"),
                            str(hx), str(hy), str(ro), str(ri)],
                           cwd=ROOT, capture_output=True)
            chk = subprocess.run([sys.executable, str(ROOT / "check_intake_geometry.py")],
                                 cwd=ROOT, capture_output=True, text=True, encoding="utf-8",
                                 errors="replace")
            geo_ok = "全部通过" in (chk.stdout or "")
            line = f"[{idx}] 轴心({hx},{hy}) R{ri}~{ro}  几何自检{'过' if geo_ok else '不过'}  {note}"
            print(line)
            kinds = [("黄柱", "pickup_probe_yellow")]
            if with_red:
                kinds.append(("红块", "pickup_probe"))
            for kind, mode in kinds:
                ok, times = 0, []
                for i, (lat, yaw) in enumerate(POSES):
                    good, t = run(mode, f"rs{idx}_{kind}_{i}", lat, yaw)
                    ok += int(good)
                    if good:
                        times.append(t)
                    print(f"     {kind} 偏{lat:+3d} 转{yaw:2d}° -> "
                          f"{'%.1f s' % t if good else '失败'}")
                avg = sum(times) / len(times) if times else float("nan")
                rows.append((idx, hx, hy, ro, ri, note, kind, ok, avg, geo_ok))
    finally:
        WORLD.write_text(backup, encoding="utf-8")
        print("\n（世界文件已恢复原状）")
    print("\n=============== 汇总 ===============")
    print(f"{'#':2s} {'轴心X':>5s} {'离地':>5s} {'内R':>4s} {'外R':>4s} {'物块':4s} "
          f"{'成功':>5s} {'平均':>7s}  说明")
    for idx, hx, hy, ro, ri, note, kind, ok, avg, geo in rows:
        t = "  --  " if avg != avg else f"{avg:5.1f}s"
        print(f"{idx:<2d} {hx:5.0f} {hy:5.1f} {ri:4.0f} {ro:4.0f} {kind:4s} "
              f"{ok:3d}/4 {t:>7s}  {note}{'' if geo else '  [几何自检不过]'}")


if __name__ == "__main__":
    main()
