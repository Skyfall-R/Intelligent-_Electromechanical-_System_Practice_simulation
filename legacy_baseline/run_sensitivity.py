"""对尚未确认的出发位和可靠识别半径做敏感性检查。"""

from __future__ import annotations

from dataclasses import replace
import json
from pathlib import Path
import statistics

from route_core import Config, simulate


ROOT = Path(__file__).parent
STARTS = {
    "center": (0.0, 0.0),
    "near_depot": (-1.0, -0.55),
    "far_corner": (1.0, 0.55),
}
RANGES = (0.8, 1.1, 1.4)
STRATEGIES = ("online_nearest", "row_end_greedy", "sweep_then_2opt", "hybrid_2opt")


def main() -> None:
    output: list[dict] = []
    for start_name, start in STARTS.items():
        for sensor_range in RANGES:
            cfg = replace(Config(), start=start, sensor_range=sensor_range, capacity=4)
            for strategy in STRATEGIES:
                results = [simulate(strategy, seed, 10, cfg) for seed in range(100)]
                times = sorted(r.time for r in results)
                output.append({
                    "start": start_name,
                    "sensor_range_m": sensor_range,
                    "strategy": strategy,
                    "episodes": len(results),
                    "success_rate": sum(r.collected == 10 for r in results) / len(results),
                    "mean_time_s": statistics.fmean(times),
                    "median_time_s": statistics.median(times),
                    "p90_time_s": times[89],
                    "mean_distance_m": statistics.fmean(r.distance for r in results),
                })
    path = ROOT / "results" / "sensitivity.json"
    path.write_text(json.dumps(output, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"已写入 {path}")


if __name__ == "__main__":
    main()
