"""任务级收集路线仿真核心。

坐标单位为 m，时间单位为 s。该模块故意不依赖 Webots，便于先做多随机种子
比较；Webots 控制器复用其中的场景参数和路线代价函数。
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import random
from typing import Iterable, Sequence


Point = tuple[float, float]


@dataclass(frozen=True)
class Target:
    ident: int
    pos: Point
    kind: str


@dataclass(frozen=True)
class Config:
    arena_x: float = 3.0
    arena_y: float = 2.0
    wall_margin: float = 0.26
    row_pitch: float = 1.00
    sensor_range: float = 1.10
    sensor_half_fov_deg: float = 34.5
    cruise_speed: float = 0.20
    turn_rate_deg_s: float = 75.0
    pickup_time: float = 1.20
    unload_time: float = 1.50
    capacity: int = 4
    pickup_radius: float = 0.075
    sample_step: float = 0.05
    detour_limit: float = 0.45
    target_clearance: float = 0.08
    depot: Point = (-1.35, -0.90)
    start: Point = (0.0, 0.0)


@dataclass
class Result:
    strategy: str
    seed: int
    target_count: int
    collected: int = 0
    distance: float = 0.0
    turn_angle_deg: float = 0.0
    time: float = 0.0
    depot_visits: int = 0
    coverage_completed: bool = False
    trace: list[Point] = field(default_factory=list)


def distance(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def bearing_deg(a: Point, b: Point) -> float:
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))


def route_cost(order: Sequence[Target], start: Point, depot: Point, capacity: int) -> float:
    """访问顺序的路程；每收满 capacity 个就自动回库再出发。"""
    if not order:
        return 0.0
    total = 0.0
    cur = start
    load = 0
    for target in order:
        if load >= capacity:
            total += distance(cur, depot)
            cur = depot
            load = 0
        total += distance(cur, target.pos)
        cur = target.pos
        load += 1
    total += distance(cur, depot)
    return total


def nearest_order(targets: Iterable[Target], start: Point) -> list[Target]:
    remaining = list(targets)
    cur = start
    out: list[Target] = []
    while remaining:
        nxt = min(remaining, key=lambda t: distance(cur, t.pos))
        remaining.remove(nxt)
        out.append(nxt)
        cur = nxt.pos
    return out


def two_opt_order(targets: Iterable[Target], start: Point, depot: Point, capacity: int) -> list[Target]:
    """容量感知的 2-opt 局部改进；目标少时足够稳定且易部署。"""
    order = nearest_order(targets, start)
    if len(order) < 3:
        return order
    best = route_cost(order, start, depot, capacity)
    improved = True
    while improved:
        improved = False
        for i in range(len(order) - 1):
            for j in range(i + 2, len(order) + 1):
                candidate = order[:i] + list(reversed(order[i:j])) + order[j:]
                cost = route_cost(candidate, start, depot, capacity)
                if cost + 1e-9 < best:
                    order, best, improved = candidate, cost, True
    return order


def coverage_waypoints(cfg: Config) -> list[Point]:
    """沿 3 m 长边往返的弓字覆盖路径。"""
    xmin = -cfg.arena_x / 2 + cfg.wall_margin
    xmax = cfg.arena_x / 2 - cfg.wall_margin
    ymin = -cfg.arena_y / 2 + cfg.wall_margin
    ymax = cfg.arena_y / 2 - cfg.wall_margin
    rows: list[float] = []
    y = ymin
    while y < ymax - 1e-9:
        rows.append(y)
        y += cfg.row_pitch
    if not rows or ymax - rows[-1] > cfg.row_pitch * 0.55:
        rows.append(ymax)
    out: list[Point] = []
    for i, row in enumerate(rows):
        if i % 2 == 0:
            out.extend(((xmin, row), (xmax, row)))
        else:
            out.extend(((xmax, row), (xmin, row)))
    return out


def generate_targets(seed: int, count: int, cfg: Config) -> list[Target]:
    rng = random.Random(seed)
    xmin = -cfg.arena_x / 2 + cfg.wall_margin
    xmax = cfg.arena_x / 2 - cfg.wall_margin
    ymin = -cfg.arena_y / 2 + cfg.wall_margin
    ymax = cfg.arena_y / 2 - cfg.wall_margin
    targets: list[Target] = []
    attempts = 0
    while len(targets) < count and attempts < 10000:
        attempts += 1
        p = (rng.uniform(xmin, xmax), rng.uniform(ymin, ymax))
        if distance(p, cfg.depot) < 0.35 or distance(p, cfg.start) < 0.15:
            continue
        if any(distance(p, t.pos) < cfg.target_clearance for t in targets):
            continue
        kind = "red" if len(targets) % 2 == 0 else "yellow"
        targets.append(Target(len(targets), p, kind))
    if len(targets) != count:
        raise RuntimeError("无法生成互不重叠的目标场景")
    rng.shuffle(targets)
    return targets


class Episode:
    def __init__(self, strategy: str, seed: int, targets: Sequence[Target], cfg: Config):
        self.strategy = strategy
        self.cfg = cfg
        self.targets = {t.ident: t for t in targets}
        self.remaining = set(self.targets)
        self.known: set[int] = set(self.targets) if strategy == "oracle_2opt" else set()
        self.pos = cfg.start
        self.heading = 0.0
        self.load = 0
        self.result = Result(strategy, seed, len(targets), trace=[self.pos])

    def visible(self, pos: Point, heading: float) -> set[int]:
        seen: set[int] = set()
        for ident in self.remaining:
            target = self.targets[ident]
            if distance(pos, target.pos) > self.cfg.sensor_range:
                continue
            err = wrap_deg(bearing_deg(pos, target.pos) - heading)
            if abs(err) <= self.cfg.sensor_half_fov_deg:
                seen.add(ident)
        return seen

    def _turn_to(self, point: Point) -> None:
        if distance(self.pos, point) < 1e-9:
            return
        desired = bearing_deg(self.pos, point)
        angle = abs(wrap_deg(desired - self.heading))
        self.result.turn_angle_deg += angle
        self.result.time += angle / self.cfg.turn_rate_deg_s
        self.heading = desired

    def move_to(self, point: Point, observe: bool = True) -> list[int]:
        """沿直线移动并模拟前向相机发现目标。"""
        length = distance(self.pos, point)
        if length < 1e-9:
            return []
        self._turn_to(point)
        start = self.pos
        steps = max(1, math.ceil(length / self.cfg.sample_step))
        newly_seen: list[int] = []
        for i in range(1, steps + 1):
            ratio = i / steps
            q = (start[0] + (point[0] - start[0]) * ratio,
                 start[1] + (point[1] - start[1]) * ratio)
            if observe:
                for ident in sorted(self.visible(q, self.heading)):
                    if ident not in self.known:
                        self.known.add(ident)
                        newly_seen.append(ident)
        self.pos = point
        self.result.distance += length
        self.result.time += length / self.cfg.cruise_speed
        self.result.trace.append(point)
        return newly_seen

    def unload(self) -> None:
        if self.load == 0:
            return
        self.move_to(self.cfg.depot)
        self.result.time += self.cfg.unload_time
        self.result.depot_visits += 1
        self.load = 0

    def collect(self, ident: int) -> None:
        if ident not in self.remaining:
            return
        if self.load >= self.cfg.capacity:
            self.unload()
        target = self.targets[ident]
        self.move_to(target.pos)
        self.result.time += self.cfg.pickup_time
        self.remaining.remove(ident)
        self.known.discard(ident)
        self.load += 1
        self.result.collected += 1

    def collect_known(self, use_two_opt: bool) -> None:
        while self.known:
            candidates = [self.targets[i] for i in self.known if i in self.remaining]
            if not candidates:
                self.known.clear()
                return
            if self.load >= self.cfg.capacity:
                self.unload()
            if use_two_opt:
                order = two_opt_order(candidates, self.pos, self.cfg.depot,
                                      self.cfg.capacity - self.load)
                ident = order[0].ident
            else:
                ident = min(self.known, key=lambda i: distance(self.pos, self.targets[i].pos))
            self.collect(ident)

    def run_oracle(self) -> None:
        order = two_opt_order(self.targets.values(), self.pos, self.cfg.depot, self.cfg.capacity)
        for target in order:
            self.collect(target.ident)

    def run_coverage_strategy(self) -> None:
        waypoints = coverage_waypoints(self.cfg)
        self.move_to(waypoints[0])
        for index, waypoint in enumerate(waypoints[1:], 1):
            segment_start = self.pos
            newly = self.move_to(waypoint)

            if self.strategy == "online_nearest" and newly:
                resume = waypoint
                self.collect_known(use_two_opt=False)
                self.move_to(resume)

            elif self.strategy == "row_end_greedy" and index % 2 == 0 and self.known:
                resume = waypoint
                self.collect_known(use_two_opt=False)
                self.move_to(resume)

            elif self.strategy == "hybrid_2opt" and self.known:
                close = [i for i in self.known
                         if distance(segment_start, self.targets[i].pos)
                         + distance(self.targets[i].pos, waypoint)
                         - distance(segment_start, waypoint) <= self.cfg.detour_limit]
                for ident in sorted(close, key=lambda i: distance(self.pos, self.targets[i].pos)):
                    self.collect(ident)
                if index % 2 == 0 and self.known:
                    resume = waypoint
                    self.collect_known(use_two_opt=True)
                    self.move_to(resume)

        self.result.coverage_completed = True
        self.collect_known(use_two_opt=self.strategy in {"sweep_then_2opt", "hybrid_2opt"})

        # 行距/视场不足时可能漏看；再扫一遍，避免把漏检伪装成路线成功。
        if self.remaining:
            for waypoint in waypoints:
                self.move_to(waypoint)
            self.collect_known(use_two_opt=True)

    def run(self) -> Result:
        if self.strategy == "oracle_2opt":
            self.run_oracle()
        else:
            self.run_coverage_strategy()
        self.unload()
        return self.result


STRATEGIES = (
    "online_nearest",
    "row_end_greedy",
    "sweep_then_2opt",
    "hybrid_2opt",
    "oracle_2opt",
)


def simulate(strategy: str, seed: int, target_count: int, cfg: Config) -> Result:
    if strategy not in STRATEGIES:
        raise ValueError(f"未知策略：{strategy}")
    targets = generate_targets(seed, target_count, cfg)
    return Episode(strategy, seed, targets, cfg).run()
