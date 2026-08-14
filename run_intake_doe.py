"""进料机构方案对比实验（DoE）。

    python run_intake_doe.py            # 跑全部方案
    python run_intake_doe.py A B        # 只跑指定方案

为什么要这个脚本：单项探针原来每次都把物块放在正前方、姿态固定，
跑一次的成败根本说明不了问题 —— 实机上物块的横向偏移和朝向是随机的。
这里把【方案】和【初始姿态】做成两个自变量，每格跑一次，出成功率和用时。

姿态用 PROBE_LATERAL_MM / PROBE_YAW_DEG 注入探针，
方案里凡是"改世界文件"的都通过 set_scoop_lip.py 或直接改 .wbt 的一行，
跑完自动恢复原状，不会把工程留在中间态。
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
WORLD = ROOT / "worlds" / "collection_route_study.wbt"
LOG = ROOT / "results" / "headless"

# (横向偏移 mm, 偏航角 度)。覆盖"正中/偏左/偏右/斜置"四种典型来料姿态。
POSES = [(0, 0), (18, 0), (-18, 25), (10, 45)]

# 每个方案 = (说明, 环境变量增量, 世界文件替换列表)
VARIANTS: dict[str, tuple[str, dict, list]] = {
    "A": ("基线：V 形刚性拨板，触发 158", {}, []),
    "B": ("提前触发 172：让拨板先落在物块顶上，绕前铲刃口把它掀倒",
          {"SWEEP_START_MM": "172"}, []),
    "C": ("再提前到 180（拨板几乎垂直落下）",
          {"SWEEP_START_MM": "180"}, []),
    "D": ("拨板接触带上移：外缘板径向 26~40 -> 20~40，接触点抬高约 6 mm",
          {}, [("geometry Box { size 0.005 0.014 0.072 }",
                "geometry Box { size 0.005 0.020 0.072 }"),
               ("Box { size 0.005 0.014 0.072 }",
                "Box { size 0.005 0.020 0.072 }")]),
    "E": ("拨板加长到叶尖 R46（压缩量从 20.5 加到 26.5 mm）",
          {}, [("translation 0.0038 0 -0.035", "translation 0.0038 -0.006 -0.035"),
               ("translation 0.0038 0 0.035", "translation 0.0038 -0.006 0.035")]),
    "F": ("前铲前缘降到 1.5 mm（已知有效，但与 4 mm 目标区台阶冲突）",
          {}, "LIP1.5"),
    "G": ("拨板中央加深 V 到 25°（只在圆柱所在的中段做兜，两侧仍平）",
          {}, [("rotation 0 1 0 -0.11", "rotation 0 1 0 -0.44"),
               ("rotation 0 1 0 0.11", "rotation 0 1 0 0.44"),
               ("translation 0.0038 0 -0.035", "translation 0.0152 0 -0.035"),
               ("translation 0.0038 0 0.035", "translation 0.0152 0 0.035")]),
    "H": ("漏斗收口从 ±24 收到 ±17（比圆柱半径 15 只宽 2 mm，横向锁死）",
          {}, [("0.185, 0.095", "0.185, 0.095")]),
}


def patch_world(subs) -> str:
    text = WORLD.read_text(encoding="utf-8")
    backup = text
    if subs == "LIP1.5":
        subprocess.run([sys.executable, str(ROOT / "set_scoop_lip.py"), "1.5"],
                       cwd=ROOT, capture_output=True)
        return backup
    for a, b in subs:
        text = text.replace(a, b)
    WORLD.write_text(text, encoding="utf-8")
    return backup


def run_one(mode: str, tag: str, env_extra: dict) -> tuple[bool, float]:
    env = dict(os.environ)
    env.update(env_extra)
    ps = ["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
          str(ROOT / "run_headless.ps1"), "-Mode", mode, "-Tag", tag,
          "-TimeoutSec", "90"]
    subprocess.run(ps, cwd=ROOT, env=env, capture_output=True, timeout=200)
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
    args = [a for a in sys.argv[1:]]
    only = None
    if "--yellow" in args:
        only = "黄柱"; args.remove("--yellow")
    if "--red" in args:
        only = "红块"; args.remove("--red")
    picked = [a.upper() for a in args] or list(VARIANTS)
    print(f"方案 {picked}，每个方案 {len(POSES)} 种姿态 x 2 种物块 = "
          f"{len(picked) * len(POSES) * 2} 次仿真\n")
    rows = []
    for key in picked:
        desc, env_extra, subs = VARIANTS[key]
        backup = patch_world(subs) if subs else None
        try:
            kinds = [("红块", "pickup_probe"), ("黄柱", "pickup_probe_yellow")]
            if only:
                kinds = [k for k in kinds if k[0] == only]
            for kind, mode in kinds:
                ok = 0
                times = []
                for i, (lat, yaw) in enumerate(POSES):
                    env = dict(env_extra)
                    env["PROBE_LATERAL_MM"] = str(lat)
                    env["PROBE_YAW_DEG"] = str(yaw)
                    good, t = run_one(mode, f"doe_{key}_{kind}_{i}", env)
                    ok += int(good)
                    if good:
                        times.append(t)
                    print(f"  {key} {kind} 偏{lat:+3d}mm 转{yaw:2d}° -> "
                          f"{'收进 %.1f s' % t if good else '失败'}")
                avg = sum(times) / len(times) if times else float("nan")
                rows.append((key, desc, kind, ok, len(POSES), avg))
        finally:
            if backup is not None:
                WORLD.write_text(backup, encoding="utf-8")
    print("\n================ 汇总 ================")
    print(f"{'方案':4s} {'物块':4s} {'成功':>7s} {'平均用时':>9s}   说明")
    for key, desc, kind, ok, n, avg in rows:
        t = "  --  " if avg != avg else f"{avg:5.1f} s"
        print(f"{key:4s} {kind:4s} {ok:3d}/{n:<3d} {t:>9s}   {desc[:44]}")


if __name__ == "__main__":
    main()
