# -*- coding: utf-8 -*-
"""夜跑测试台：多组叶片参数 x 多局随机场景，串行跑 Webots，结果落 CSV。

    python3 run_night.py                       # 默认 4 组预设 x 20 局
    python3 run_night.py --blades stock,stiff  # 只跑两组
    python3 run_night.py --n 6 --extreme 2     # 每组 6 局，其中 2 局极端
    python3 run_night.py --resume              # 断点续跑（跳过 CSV 里已有的）

【串行，不并行】并行开多个 Webots 会互相抢 CPU，单局变慢不说，物理步长的
调度抖动还会让结果不可复现 —— 而这套测试的全部意义就是可复现地比较四组叶片。
真要压时间，就把 --n 调小，别加并行。

【每局跑的是什么】
  · 物块位置、朝向（竖/横）、小车初始位姿  —— 全部按 seed 随机，每局都不一样
  · 其中 --extreme 局用【极端配方】：贴墙 x2、墙角 x2、压在车底 x1、叠放 x2、
    压在目标区边线 x1，其余随机。这几种是实机上最容易丢分的，靠常规随机撞不到。

【为什么结果只认裁判的真值】
  控制器自己报的"累计收走"是它的【估计】，会因为漏计/重复计而偏。
  这里一律读 results/summary.json，那里面全是 Supervisor 的真值。

【时间】**不要照搬任何预估**。我在自己机器上量到 6~13 min/局，散得很开
  （极端局里车会反复"顶住-脱离"，比常规局慢一倍），而你的机器又是另一回事。
  脚本会在第一局跑完之后用实测值重算剩余时间。
  跑整晚之前务必先 `--n 1` 试一局：既确认链路通，也拿到你这台机器的单局耗时。
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.join(HERE, "results")
NIGHT = os.path.join(HERE, "results_night")
CSV = os.path.join(NIGHT, "runs.csv")
WORLD = os.path.join(HERE, "worlds", "collection_route_study.wbt")

FIELDS = ["blade", "scenario", "seed", "idx", "n", "captured", "delivered", "score",
          "t_end", "why", "wall_s", "car_pose0", "ok"]


def presets():
    with open(os.path.join(HERE, "blade_presets.json"), encoding="utf-8") as f:
        return list(json.load(f)["presets"])


def done_keys():
    if not os.path.exists(CSV):
        return set()
    with open(CSV, encoding="utf-8") as f:
        return {(r["blade"], r["scenario"], r["seed"]) for r in csv.DictReader(f)}


def one(blade, scenario, seed, budget, timeout_s, quiet):
    """跑一局，返回结果 dict。每局都把 results/ 清干净，免得读到上一局的残留。"""
    for fn in ("summary.json", "referee.log", "car.log", "webots.log", "car_status.txt"):
        p = os.path.join(RESULTS, fn)
        if os.path.exists(p):
            os.remove(p)
    env = dict(os.environ)
    env.update({"BLADE": blade})
    # 【每局先重建世界文件】叶片的几何/刚度/质量都写死在 .wbt 里，
    # 只设环境变量是不够的 —— 那样四组叶片跑的其实是同一个世界，整晚白跑。
    r = subprocess.run([sys.executable, "build_world.py"], env=env, cwd=HERE,
                       capture_output=True, text=True)
    if r.returncode != 0:
        return {"blade": blade, "scenario": scenario, "seed": seed, "wall_s": 0.0,
                "ok": 0, "n": 10, "captured": "", "delivered": "", "score": "",
                "t_end": "", "why": "build_world 失败: " + r.stderr[-200:], "car_pose0": ""}
    env.update({"SCENARIO": scenario, "SEED": str(seed),
                "CAR_POSE": "random", "MODE": "auto", "TRACE": "0",
                "BUDGET_S": str(budget), "N_BLOCKS": "10"})
    # Webots 可执行文件：Windows 上不在 PATH 里，所以允许用环境变量指定。
    # 你们机器上的路径是 D:\Webots\msys64\mingw64\bin\webots.exe（见 启动Webots演示.bat）。
    exe = os.environ.get("WEBOTS_EXE") or "webots"
    cmd = [exe, "--batch", "--mode=fast", "--no-rendering",
           "--stdout", "--stderr", WORLD]
    if os.environ.get("XVFB", "1") == "1" and shutil.which("xvfb-run"):
        cmd = ["xvfb-run", "-a"] + cmd
    t0 = time.time()
    try:
        with open(os.path.join(RESULTS, "webots.log"), "w") as lg:
            subprocess.run(cmd, env=env, cwd=HERE, stdout=lg, stderr=lg,
                           timeout=timeout_s, check=False)
    except subprocess.TimeoutExpired:
        pass
    wall = time.time() - t0
    row = {"blade": blade, "scenario": scenario, "seed": seed, "wall_s": round(wall, 1),
           "ok": 0, "n": 10, "captured": "", "delivered": "", "score": "",
           "t_end": "", "why": "timeout/crash", "car_pose0": ""}
    sp = os.path.join(RESULTS, "summary.json")
    if os.path.exists(sp):
        try:
            with open(sp, encoding="utf-8") as f:
                d = json.load(f)
            row.update({"n": d["n"], "captured": d["captured"], "delivered": d["delivered"],
                        "score": d["score"], "t_end": d["t_end"], "why": d["why"], "ok": 1,
                        "car_pose0": "" if not d.get("car_pose0") else
                        "%.2f,%.2f,%.0f" % (d["car_pose0"][0], d["car_pose0"][1],
                                            d["car_pose0"][2] * 57.2958)})
            # 逐局留档，出了问题能翻回去
            tag = "%s_%s_%03d" % (blade, scenario, seed)
            os.makedirs(os.path.join(NIGHT, "logs"), exist_ok=True)
            for fn in ("summary.json", "referee.log", "car.log"):
                src = os.path.join(RESULTS, fn)
                if os.path.exists(src):
                    shutil.copy(src, os.path.join(NIGHT, "logs", tag + "_" + fn))
        except Exception as e:
            row["why"] = "summary 解析失败: %s" % e
    if not quiet:
        print("  [%s/%s seed=%d] captured=%s delivered=%s score=%s  用时 %.0f s%s"
              % (blade, scenario, seed, row["captured"], row["delivered"], row["score"],
                 wall, "" if row["ok"] else "   ⚠ 没拿到结果"))
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--blades", default="", help="逗号分隔的预设名，默认全部")
    ap.add_argument("--n", type=int, default=20, help="每组多少局")
    ap.add_argument("--extreme", type=int, default=5, help="其中多少局用极端配方")
    ap.add_argument("--budget", type=int, default=600, help="单局仿真时长 s")
    ap.add_argument("--timeout", type=int, default=1800, help="单局真实时间上限 s")
    ap.add_argument("--seed0", type=int, default=1000, help="种子起点")
    ap.add_argument("--resume", action="store_true", help="跳过 CSV 里已有的组合")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--hours", type=float, default=0.0,
                    help="总时长上限（小时）；跑到点就在两局之间干净收手，0=不限")
    a = ap.parse_args()

    blades = [b for b in a.blades.split(",") if b] or presets()
    bad = [b for b in blades if b not in presets()]
    if bad:
        sys.exit("预设不存在：%s（可选 %s）" % (bad, presets()))
    os.makedirs(NIGHT, exist_ok=True)
    os.makedirs(RESULTS, exist_ok=True)
    done = done_keys() if a.resume else set()

    # ---------- 【顺序：按局轮转叶片，不是一组跑完再跑下一组】 ----------
    # 实测单局要 15~20 min（仿真只有 0.55 倍实时，容器只有 2 核），
    # 4 组 x 20 局 = 80 局要跑 20 小时以上，一晚上大概率跑不完。
    # 原来的顺序是 blade1 跑满 20 局再跑 blade2：中途停下来的话，
    # 手里就是"第一组完整数据 + 第四组零数据"，四组根本没法比 —— 整晚白跑。
    # 改成【同一个 seed 下四组各跑一局】再进下一个 seed：
    # 任何时刻停手，四组的局数最多差 1，而且跑的是同一批场景（同 seed
    # = 同物块布局 + 同小车初始位姿），是严格配对比较，统计效率还更高。
    # 极端局也放在最前面几个 seed，先把最容易分出高下的场景跑掉。
    plan = []
    for i in range(a.n):
        sc = "extreme" if i < a.extreme else "random"
        for b in blades:
            plan.append((b, sc, a.seed0 + i))
    todo = [p for p in plan if (p[0], p[1], str(p[2])) not in done]
    # 【单局耗时不假设，跑完第一局就用实测值重算】
    # 我在自己机器上量到的是 6~13 min/局，散得很开：极端局里车会反复"顶住-脱离"，
    # 比常规局慢一倍。所以开头这个预估只是个占位，第一局跑完立刻用真实值替换。
    print("计划 %d 局（跳过已完成 %d 局）。单局耗时先不猜，跑完第一局用实测值重估。"
          % (len(todo), len(plan) - len(todo)))
    print("叶片组：%s ｜ 每组 %d 局（极端 %d）｜ 单局 %d s" % (blades, a.n, a.extreme, a.budget))
    print("-" * 72)

    new = not os.path.exists(CSV)
    with open(CSV, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, FIELDS)
        if new:
            w.writeheader()
        spent = []
        t_start = time.time()
        for k, (b, sc, sd) in enumerate(todo, 1):
            if a.hours > 0 and time.time() - t_start > a.hours * 3600:
                print("到了 --hours %.1f 小时上限，在第 %d 局之前收手。"
                      "续跑：python3 run_night.py --resume" % (a.hours, k))
                break
            print("[%d/%d] %s / %s / seed %d" % (k, len(todo), b, sc, sd))
            row = one(b, sc, sd, a.budget, a.timeout, a.quiet)
            row["idx"] = k
            w.writerow(row)
            f.flush()
            spent.append(row["wall_s"])
            if len(todo) > k:
                avg = sum(spent) / len(spent)
                left = avg * (len(todo) - k)
                print("      单局均值 %.0f s，剩 %d 局，预计还要 %.1f 小时"
                      % (avg, len(todo) - k, left / 3600))
    print("-" * 72)
    print("跑完了。结果：%s" % CSV)
    print("出报告：python3 analyze_night.py")


if __name__ == "__main__":
    main()
