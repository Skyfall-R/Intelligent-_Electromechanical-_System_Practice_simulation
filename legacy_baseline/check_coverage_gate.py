"""检查弓字行距与前向相机视场是否形成几何漏检区。"""

from __future__ import annotations

from dataclasses import replace
import json
from pathlib import Path

from route_core import Config, Episode, coverage_waypoints, generate_targets


ROOT = Path(__file__).parent
PITCHES = (0.6, 0.7, 0.8, 0.9, 1.0)
RANGES = (0.8, 1.0, 1.1)
SEEDS = 1000
TARGETS = 14


def main() -> None:
    rows: list[dict] = []
    for sensor_range in RANGES:
        for pitch in PITCHES:
            cfg = replace(Config(), sensor_range=sensor_range, row_pitch=pitch)
            detected = 0
            total = SEEDS * TARGETS
            complete = 0
            for seed in range(SEEDS):
                targets = generate_targets(seed, TARGETS, cfg)
                episode = Episode("sweep_then_2opt", seed, targets, cfg)
                waypoints = coverage_waypoints(cfg)
                episode.move_to(waypoints[0])
                for point in waypoints[1:]:
                    episode.move_to(point)
                n = len(episode.known)
                detected += n
                complete += n == TARGETS
            rows.append({
                "sensor_range_m": sensor_range,
                "row_pitch_m": pitch,
                "scenes": SEEDS,
                "targets_per_scene": TARGETS,
                "target_detection_rate": detected / total,
                "complete_scene_rate": complete / SEEDS,
            })
    path = ROOT / "results" / "coverage_gate.json"
    path.write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"已写入 {path}")


if __name__ == "__main__":
    main()
