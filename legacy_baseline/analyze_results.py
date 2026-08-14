"""对同一随机场景上的策略结果做配对统计。

不假定完成时间服从正态分布；效应量用配对差值的均值/中位数，并用固定随机种子
bootstrap 给出均值差的 95% 区间。
"""

from __future__ import annotations

import csv
import json
from pathlib import Path
import random
import statistics


ROOT = Path(__file__).parent
INPUT = ROOT / "results" / "episodes.csv"
OUTPUT = ROOT / "results" / "paired_comparison.json"
REFERENCE = "sweep_then_2opt"


def percentile(values: list[float], p: float) -> float:
    values = sorted(values)
    if not values:
        return float("nan")
    x = (len(values) - 1) * p
    lo = int(x)
    hi = min(lo + 1, len(values) - 1)
    return values[lo] * (hi - x) + values[hi] * (x - lo)


def bootstrap_mean_ci(values: list[float], repetitions: int = 5000) -> tuple[float, float]:
    rng = random.Random(20260812)
    n = len(values)
    means = [statistics.fmean(values[rng.randrange(n)] for _ in range(n))
             for _ in range(repetitions)]
    return percentile(means, 0.025), percentile(means, 0.975)


def main() -> None:
    with INPUT.open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    for row in rows:
        for key in ("seed", "target_count", "capacity"):
            row[key] = int(row[key])
        for key in ("time", "distance"):
            row[key] = float(row[key])

    lookup = {(r["capacity"], r["target_count"], r["seed"], r["strategy"]): r
              for r in rows}
    strategies = sorted({r["strategy"] for r in rows if r["strategy"] != REFERENCE})
    output: list[dict] = []
    for capacity in sorted({r["capacity"] for r in rows}):
        for count in sorted({r["target_count"] for r in rows}):
            seeds = sorted({r["seed"] for r in rows
                            if r["capacity"] == capacity and r["target_count"] == count})
            for strategy in strategies:
                # 正值表示该策略比参考策略更慢。
                diffs = [lookup[(capacity, count, seed, strategy)]["time"]
                         - lookup[(capacity, count, seed, REFERENCE)]["time"]
                         for seed in seeds]
                lo, hi = bootstrap_mean_ci(diffs)
                output.append({
                    "capacity": capacity,
                    "target_count": count,
                    "comparison": f"{strategy} - {REFERENCE}",
                    "paired_episodes": len(diffs),
                    "mean_difference_s": statistics.fmean(diffs),
                    "median_difference_s": statistics.median(diffs),
                    "iqr_difference_s": percentile(diffs, 0.75) - percentile(diffs, 0.25),
                    "bootstrap_95ci_mean_s": [lo, hi],
                    "reference_faster_fraction": sum(d > 0 for d in diffs) / len(diffs),
                })
    OUTPUT.write_text(json.dumps(output, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"已写入 {OUTPUT}")


if __name__ == "__main__":
    main()
