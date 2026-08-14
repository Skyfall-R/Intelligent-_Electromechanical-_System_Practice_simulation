"""批量比较路线策略并生成 CSV 与摘要 JSON。"""

from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, replace
import json
from pathlib import Path
import statistics

from route_core import Config, STRATEGIES, simulate


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="随机物块收集路线蒙特卡洛比较")
    p.add_argument("--seeds", type=int, default=100, help="每组场景的随机种子数")
    p.add_argument("--counts", type=int, nargs="+", default=[6, 10, 14])
    p.add_argument("--capacities", type=int, nargs="+", default=[4, 6])
    p.add_argument("--row-pitch", type=float, default=1.0, help="弓字覆盖行距，单位 m")
    p.add_argument("--output", type=Path, default=Path(__file__).parent / "results")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rows: list[dict] = []
    base = Config(row_pitch=args.row_pitch)
    for capacity in args.capacities:
        cfg = replace(base, capacity=capacity)
        for count in args.counts:
            for seed in range(args.seeds):
                for strategy in STRATEGIES:
                    rows.append(asdict(simulate(strategy, seed, count, cfg)) | {"capacity": capacity})

    csv_path = args.output / "episodes.csv"
    fields = [k for k in rows[0] if k != "trace"]
    with csv_path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows({k: row[k] for k in fields} for row in rows)

    summary: list[dict] = []
    for capacity in args.capacities:
        for count in args.counts:
            for strategy in STRATEGIES:
                group = [r for r in rows if r["capacity"] == capacity
                         and r["target_count"] == count and r["strategy"] == strategy]
                times = [r["time"] for r in group]
                distances = [r["distance"] for r in group]
                sorted_times = sorted(times)
                summary.append({
                    "capacity": capacity,
                    "target_count": count,
                    "strategy": strategy,
                    "episodes": len(group),
                    "success_rate": sum(r["collected"] == count for r in group) / len(group),
                    "mean_time_s": statistics.fmean(times),
                    "median_time_s": statistics.median(times),
                    "p90_time_s": sorted_times[max(0, int(0.90 * len(sorted_times)) - 1)],
                    "mean_distance_m": statistics.fmean(distances),
                    "mean_depot_visits": statistics.fmean(r["depot_visits"] for r in group),
                })
    (args.output / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"已写入 {csv_path}")
    print(f"已写入 {args.output / 'summary.json'}")


if __name__ == "__main__":
    main()
