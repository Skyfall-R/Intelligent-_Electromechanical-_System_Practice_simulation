"""二维路线算法测试平台命令入口。"""

from __future__ import annotations

import argparse
import csv
from dataclasses import asdict
import json
from pathlib import Path
import statistics

from platform2d import (PlatformConfig, available_algorithms, generate_scenario,
                        load_algorithm_plugins, run_episode)
from platform2d.svg import write_svg


ROOT = Path(__file__).resolve().parent
load_algorithm_plugins(ROOT / "algorithms")


def config_from_args(args) -> PlatformConfig:
    return PlatformConfig(
        row_pitch_m=args.row_pitch,
        capacity=args.capacity,
        detection_probability=args.detection_probability,
        reliable_range_m=args.sensor_range,
        target_wall_clearance_m=args.target_wall_clearance,
        time_limit_s=args.time_limit,
    )


def result_row(result) -> dict:
    return {
        "algorithm": result.algorithm, "seed": result.seed,
        "targets": result.target_count, "collected": result.collected,
        "success": int(result.success), "score": result.score,
        "time_s": round(result.time_s, 6), "distance_m": round(result.distance_m, 6),
        "turn_angle_deg": round(result.turn_angle_deg, 6),
        "depot_visits": result.depot_visits, "sweeps": result.sweeps,
        "max_load": result.max_load,
        "min_wall_clearance_m": round(result.min_wall_clearance_m, 6),
        "violations": ";".join(result.constraint_violations),
    }


def cmd_single(args) -> None:
    cfg = config_from_args(args)
    result = run_episode(args.algorithm, args.seed, args.targets, cfg)
    print(json.dumps(result_row(result), ensure_ascii=False, indent=2))
    if args.svg:
        path = write_svg(args.svg, result, generate_scenario(args.seed, args.targets, cfg), cfg)
        print(f"轨迹图：{path.resolve()}")


def cmd_batch(args) -> None:
    cfg = config_from_args(args)
    algorithms = available_algorithms() if args.algorithm == "all" else (args.algorithm,)
    rows = []
    for seed in range(args.seed_start, args.seed_start + args.seeds):
        for algorithm in algorithms:
            rows.append(result_row(run_episode(algorithm, seed, args.targets, cfg)))
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary = []
    for algorithm in algorithms:
        group = [r for r in rows if r["algorithm"] == algorithm]
        times = [r["time_s"] for r in group]
        distances = [r["distance_m"] for r in group]
        summary.append({
            "algorithm": algorithm,
            "episodes": len(group),
            "success_rate": sum(r["success"] for r in group) / len(group),
            "mean_time_s": statistics.fmean(times),
            "median_time_s": statistics.median(times),
            "p90_time_s": sorted(times)[max(0, int(0.9 * len(times)) - 1)],
            "mean_distance_m": statistics.fmean(distances),
        })
    summary_path = out.with_suffix(".summary.json")
    summary_path.write_text(json.dumps({"config": asdict(cfg), "summary": summary},
                                       ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print(f"逐局结果：{out.resolve()}")
    print(f"汇总结果：{summary_path.resolve()}")


def cmd_sensitivity(args) -> None:
    pitches = [float(value) for value in args.row_pitches.split(",")]
    rows = []
    for pitch in pitches:
        cfg = PlatformConfig(
            row_pitch_m=pitch, capacity=args.capacity,
            detection_probability=args.detection_probability,
            reliable_range_m=args.sensor_range,
            target_wall_clearance_m=args.target_wall_clearance,
            time_limit_s=args.time_limit,
        )
        group = [run_episode(args.algorithm, seed, args.targets, cfg)
                 for seed in range(args.seed_start, args.seed_start + args.seeds)]
        times = [result.time_s for result in group]
        rows.append({
            "algorithm": args.algorithm, "row_pitch_m": pitch,
            "episodes": len(group),
            "success_rate": sum(result.success for result in group) / len(group),
            "mean_time_s": statistics.fmean(times),
            "p90_time_s": sorted(times)[max(0, int(0.9 * len(times)) - 1)],
            "mean_distance_m": statistics.fmean(result.distance_m for result in group),
        })
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(json.dumps(rows, ensure_ascii=False, indent=2))
    print(f"灵敏度结果：{out.resolve()}")


def add_common(parser, include_row_pitch: bool = True) -> None:
    parser.add_argument("--targets", type=int, default=10, help="物块数")
    parser.add_argument("--capacity", type=int, default=4, help="车厢容量")
    if include_row_pitch:
        parser.add_argument("--row-pitch", type=float, default=0.8, help="覆盖行距/m")
    parser.add_argument("--detection-probability", type=float, default=1.0, help="单次可见时检出概率")
    parser.add_argument("--sensor-range", type=float, default=1.1, help="相机可靠识别距离/m")
    parser.add_argument("--target-wall-clearance", type=float, default=0.26, help="物块离墙最小距离/m；0.035 为压力场景")
    parser.add_argument("--time-limit", type=float, default=600.0, help="限时/s")


def main() -> None:
    parser = argparse.ArgumentParser(description="物块收集任务二维路线算法测试平台")
    sub = parser.add_subparsers(dest="command", required=True)
    listing = sub.add_parser("list", help="列出算法")
    listing.set_defaults(func=lambda _: print("\n".join(available_algorithms())))
    single = sub.add_parser("single", help="运行一局")
    single.add_argument("--algorithm", default="sweep_then_2opt", choices=available_algorithms())
    single.add_argument("--seed", type=int, default=0)
    single.add_argument("--svg", default=str(ROOT / "results" / "latest_route.svg"))
    add_common(single)
    single.set_defaults(func=cmd_single)
    batch = sub.add_parser("batch", help="批量比较")
    batch.add_argument("--algorithm", default="all", choices=("all",) + available_algorithms())
    batch.add_argument("--seeds", type=int, default=100)
    batch.add_argument("--seed-start", type=int, default=0)
    batch.add_argument("--output", default=str(ROOT / "results" / "platform_batch.csv"))
    add_common(batch)
    batch.set_defaults(func=cmd_batch)
    sensitivity = sub.add_parser("sensitivity", help="扫描覆盖行距，寻找速度与成功率折中")
    sensitivity.add_argument("--algorithm", default="sweep_then_2opt",
                             choices=available_algorithms())
    sensitivity.add_argument("--row-pitches", default="0.6,0.7,0.8,0.9,1.0")
    sensitivity.add_argument("--seeds", type=int, default=100)
    sensitivity.add_argument("--seed-start", type=int, default=0)
    sensitivity.add_argument("--output", default=str(ROOT / "results" / "row_pitch_sensitivity.csv"))
    add_common(sensitivity, include_row_pitch=False)
    sensitivity.set_defaults(func=cmd_sensitivity)
    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
