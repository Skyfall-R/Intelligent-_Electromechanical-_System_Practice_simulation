"""无第三方依赖的二维收集任务仿真内核。

坐标单位为 m，角度为 degree，时间为 s。场地原点在中心，x 沿 3 m 长边，
y 沿 2 m 短边。车辆不是质点：碰墙检查采用 379 mm × 340 mm 的旋转矩形；
收集要求目标进入车头 90 mm 宽的入口。
"""

from __future__ import annotations

from dataclasses import dataclass, field
import heapq
import importlib.util
import math
from pathlib import Path
import random
from typing import Callable, Iterable


Point = tuple[float, float]


@dataclass(frozen=True)
class Target:
    ident: int
    x: float
    y: float
    kind: str

    @property
    def pos(self) -> Point:
        return (self.x, self.y)


@dataclass(frozen=True)
class PlatformConfig:
    # 课程场地
    arena_length_m: float = 3.0
    arena_width_m: float = 2.0
    wall_height_m: float = 0.25
    zone_size_m: Point = (0.30, 0.20)

    # 新构型数值表（2026-08-12）
    vehicle_length_m: float = 0.379
    vehicle_width_m: float = 0.340
    wheel_track_m: float = 0.310
    wheelbase_m: float = 0.110
    intake_width_m: float = 0.090
    # 光电计数线位于拨轮后方、收纳仓入口内；只有物块整体越过该线才算入仓。
    intake_capture_x_min_m: float = 0.055
    intake_capture_x_max_m: float = 0.175
    camera_forward_m: float = 0.121
    camera_height_m: float = 0.243
    camera_pitch_deg: float = 35.0
    camera_hfov_deg: float = 68.9
    camera_vfov_deg: float = 54.4
    reliable_range_m: float = 1.10

    # 搜索、运动与任务
    row_pitch_m: float = 0.80
    # 不能只按车体半宽给边界留量：Robot 原点与实际轮轴中心相差 33.9 mm，
    # 原地转向时原点实测会画约 44 mm 小圆弧，再加 25 mm 到点容差。
    # 320 mm 边距已在右上墙角实测卡死；400 mm 才能覆盖车身外廓和转向摆幅。
    wall_turn_trigger_m: float = 0.400
    cruise_speed_m_s: float = 0.45   # 与控制器 MAX_LINEAR_SPEED 保持一致，否则规划时间估计全错
    # 75 deg/s 是旧的拍脑袋值。Webots 满舵原地转实测只有 24.6 deg/s
    # （体检项 probe 的 measured_max_yaw_deg_s；指令 31.5 deg/s，滑移转向损失约 22%），
    # 差整整 3 倍。用 75 会让所有路线时间预测严重偏乐观，并且系统性偏袒转弯多的算法。
    # 想提高这个数就得先提高控制器的 MAX_ANGULAR_SPEED（当前 0.55 rad/s），
    # 四个轮子本身的能力上限约 96 deg/s，但高偏航率下滑移损失会显著变大。
    turn_rate_deg_s: float = 24.6
    pickup_time_s: float = 1.20
    # 315 mm 推板行程、约 55 mm/s，另留末端稳定时间。
    unload_time_s: float = 6.50
    # 【全部收集完再卸货】。capacity 是"装满几个就去卸一次"，4 会让车收 4 个就跑一趟。
    # 用户要求的是一趟收完再卸，所以默认设成实际不会触发的大值；
    # 真要研究"分批卸货 vs 一次卸货"哪个快，再把它调小当自变量用。
    capacity: int = 999
    max_sweeps: int = 2
    # 标称随机场景采用可收集安全带；设为 0.035 可做贴墙/角落压力测试。
    target_wall_clearance_m: float = 0.26
    sample_step_m: float = 0.04
    detection_probability: float = 1.0
    time_limit_s: float = 600.0

    # 目标区在左下角；这个位姿对应车头以 45° 斜向接近角落。
    # 卸货位姿位于目标区内。前端直导槽的真实下沿已抬到离地6 mm，
    # 可以越过4 mm台面；前铲仍由连续斜面从地面过渡，不再在坡肩卡住。
    # ===== 卸货位姿（换麦轮后重新标定）=====
    # 旧值 (-1.24, -0.61) 的两条理由【都是差速底盘的镣铐】：
    #   x=-1.24 是为了"车体与西墙有足够的原地转向余量"（x=-1.35 时车在距墙
    #           20 mm 处试图转 45°，轮指令正反摆动而车心只动 1 mm，墙角卡死）；
    #   z=-0.61 是为了"留出四轮转向后的低速对线跑道"。
    # 麦轮在墙边【不需要转向】：横着平移过去，车头一动不动。两条镣铐都可以解开。
    #
    # 实测卸货落点（车在 (-1.2437,-0.6007) 朝 -90°，推板行程 245 mm）：
    #   (-1.2410,-0.7558) (-1.2032,-0.7414) (-1.2375,-0.7012)
    # 相对车心的偏移 z −0.100~−0.155、x −0.003~+0.041。
    # 目标区判定窗口（扣掉物块半宽）是 x∈[-1.489,-1.212]、z∈[-0.988,-0.809]。
    # 把偏移代进去解出车心可行域 z∈[-0.833,-0.709]、x≈-1.29 居中，
    # 旧的 z=-0.61 比可行域北边界还差 100 mm —— 三个物块全部落在区外，
    # 这就是 inside_zone 一直上不去的原因，跟控制精度无关，是【站位站错了】。
    # z 再往南推 30 mm：落点从 −0.84~−0.87 变成 −0.87~−0.90，离目标区北缘
    # （判定线 −0.814）多留 60 mm。因为退场时前铲要从物块底下抽出来，
    # 最靠北的那一个容易被蹭着往北带一点，落点越靠里越经得起这一下。
    depot: Point = (-1.29, -0.78)
    # 【等待点仍留在 x=-1.24，只有 depot 西移】。理由是规划器的可行性判据：
    # _center_point_safe 用【车身外接圆】半径 0.2546 m 收缩场地，
    # 于是 |x| 必须 ≤ 1.5−0.2546 = 1.2454 —— 这正是旧值 -1.24 的由来。
    # 外接圆是【原地旋转】的扫掠半径。车要在等待点转到 -90°，所以等待点确实
    # 得守这条线；但 depot 是【保持 -90° 平移过去】的，占地是那个矩形
    # （朝 -90° 时 x 向半宽只有 0.170），|x| ≤ 1.33 就够。
    # 我先把三个点一起西移，结果规划器直接判 dock_pre_staging_unreachable，
    # 整个卸货段没生成，日志里连一条 dock 事件都没有 —— 正是这条外接圆判据。
    # 麦轮的解法：转向留在安全区做，最后 50 mm 的横向差【斜着平移进去】，
    # 车头全程锁 -90°。_translate_fixed_heading 走的是真实矩形占地，不受影响。
    dock_pre_staging: Point = (-1.24, 0.20)
    dock_staging: Point = (-1.24, -0.30)
    depot_exit: Point = (-1.24, -0.30)
    # 出发点定义为车辆已离开目标区后的安全旋转位姿；目标区内对接位姿见 depot。
    start: Point = (-0.98, -0.48)
    start_heading_deg: float = 45.0

    def __post_init__(self) -> None:
        if self.capacity < 1:
            raise ValueError("capacity 必须至少为 1")
        if self.row_pitch_m <= 0 or self.sample_step_m <= 0:
            raise ValueError("row_pitch_m 和 sample_step_m 必须为正数")
        if not 0.0 <= self.detection_probability <= 1.0:
            raise ValueError("detection_probability 必须在 0 到 1 之间")
        if self.reliable_range_m <= 0 or self.cruise_speed_m_s <= 0:
            raise ValueError("可靠识别距离和巡航速度必须为正数")
        if self.max_sweeps < 1 or self.time_limit_s <= 0:
            raise ValueError("max_sweeps 至少为 1，time_limit_s 必须为正数")


@dataclass(frozen=True)
class Event:
    kind: str
    time_s: float
    position: Point
    heading_deg: float
    target_id: int | None = None
    load: int = 0


@dataclass
class EpisodeResult:
    algorithm: str
    seed: int
    target_count: int
    time_limit_s: float = 600.0
    collected: int = 0
    score: int = 0
    distance_m: float = 0.0
    turn_angle_deg: float = 0.0
    time_s: float = 0.0
    depot_visits: int = 0
    sweeps: int = 0
    max_load: int = 0
    min_wall_clearance_m: float = math.inf
    constraint_violations: list[str] = field(default_factory=list)
    events: list[Event] = field(default_factory=list)

    @property
    def success(self) -> bool:
        return (
            self.collected == self.target_count
            and not self.constraint_violations
            and self.time_s <= self.time_limit_s
        )


def _dist(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _bearing(a: Point, b: Point) -> float:
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))


def _wrap(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def generate_scenario(seed: int, target_count: int, config: PlatformConfig) -> list[Target]:
    """生成可复现的随机物块；只遵守课程给出的“不贴墙”，不偷看算法。"""
    rng = random.Random(seed)
    half_x = config.arena_length_m / 2
    half_y = config.arena_width_m / 2
    targets: list[Target] = []
    for _ in range(20000):
        if len(targets) >= target_count:
            break
        radius = 0.018 if len(targets) % 2 else 0.016
        clearance = max(radius + 0.035, config.target_wall_clearance_m)
        p = (rng.uniform(-half_x + clearance, half_x - clearance),
             rng.uniform(-half_y + clearance, half_y - clearance))
        if _dist(p, config.start) < 0.28:
            continue
        if any(_dist(p, t.pos) < 0.075 for t in targets):
            continue
        kind = "red" if len(targets) % 2 == 0 else "yellow"
        targets.append(Target(len(targets), p[0], p[1], kind))
    if len(targets) != target_count:
        raise RuntimeError("无法生成满足间距约束的随机场景")
    rng.shuffle(targets)
    return targets


def _two_opt(targets: Iterable[Target], start: Point) -> list[Target]:
    remaining = list(targets)
    order: list[Target] = []
    cur = start
    while remaining:
        nxt = min(remaining, key=lambda t: _dist(cur, t.pos))
        remaining.remove(nxt)
        order.append(nxt)
        cur = nxt.pos

    def cost(items: list[Target]) -> float:
        points = [start] + [t.pos for t in items]
        return sum(_dist(a, b) for a, b in zip(points, points[1:]))

    best = cost(order)
    changed = True
    while changed:
        changed = False
        for i in range(len(order) - 1):
            for j in range(i + 2, len(order) + 1):
                candidate = order[:i] + list(reversed(order[i:j])) + order[j:]
                value = cost(candidate)
                if value + 1e-10 < best:
                    order, best, changed = candidate, value, True
    return order


def _coverage_waypoints(cfg: PlatformConfig, reverse: bool = False) -> list[Point]:
    margin = cfg.wall_turn_trigger_m
    xmin, xmax = -cfg.arena_length_m / 2 + margin, cfg.arena_length_m / 2 - margin
    ymin, ymax = -cfg.arena_width_m / 2 + margin, cfg.arena_width_m / 2 - margin
    vehicle_radius = math.hypot(cfg.vehicle_length_m / 2, cfg.vehicle_width_m / 2)
    # 目标区是左下角的实体平台，不是可忽略的地面颜色。覆盖路径按车辆外接圆膨胀它，
    # 否则最低一行会在平台东北角仅 12~20 mm 处原地转向，三维车头必然扫到台阶。
    zone_x_max = -cfg.arena_length_m / 2 + cfg.zone_size_m[0]
    zone_y_max = -cfg.arena_width_m / 2 + cfg.zone_size_m[1]
    zone_safe_x = zone_x_max + vehicle_radius + 0.020
    zone_safe_y = zone_y_max + vehicle_radius + 0.020
    rows = [ymin]
    while rows[-1] + cfg.row_pitch_m < ymax - 1e-9:
        rows.append(rows[-1] + cfg.row_pitch_m)
    if ymax - rows[-1] > cfg.row_pitch_m * 0.5:
        rows.append(ymax)
    if reverse:
        rows.reverse()
    points: list[Point] = []
    for i, y in enumerate(rows):
        row_xmin = max(xmin, zone_safe_x) if y < zone_safe_y else xmin
        points.extend(((row_xmin, y), (xmax, y)) if i % 2 == 0 else ((xmax, y), (row_xmin, y)))
    return points


class _Episode:
    def __init__(self, algorithm: str, seed: int, targets: list[Target], cfg: PlatformConfig):
        self.algorithm = algorithm
        self.seed = seed
        self.cfg = cfg
        self.rng = random.Random(seed ^ 0x5EED)
        self.targets = {t.ident: t for t in targets}
        self.remaining = set(self.targets)
        self.known: set[int] = set(self.remaining) if algorithm == "oracle_2opt" else set()
        self.pos = cfg.start
        self.heading = cfg.start_heading_deg
        self.load = 0
        self.result = EpisodeResult(algorithm, seed, len(targets), cfg.time_limit_s)
        self._event("start")
        self._update_clearance()

    def _event(self, kind: str, target_id: int | None = None) -> None:
        self.result.events.append(Event(kind, self.result.time_s, self.pos,
                                        self.heading, target_id, self.load))

    @property
    def config(self) -> PlatformConfig:
        return self.cfg

    @property
    def collected_count(self) -> int:
        return self.result.collected

    @property
    def expected_target_count(self) -> int:
        return self.result.target_count

    def known_targets(self) -> tuple[Target, ...]:
        """只返回已经由相机发现且尚未收集的目标，不泄露场景真值。"""
        return tuple(self.targets[i] for i in sorted(self.known) if i in self.remaining)

    def coverage_waypoints(self, sweep_index: int = 0) -> tuple[Point, ...]:
        return tuple(_coverage_waypoints(self.cfg, reverse=bool(sweep_index % 2)))

    def _corners(self, pos: Point, heading: float) -> list[Point]:
        h_l = self.cfg.vehicle_length_m / 2
        h_w = self.cfg.vehicle_width_m / 2
        c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
        return [(pos[0] + c * x - s * y, pos[1] + s * x + c * y)
                for x, y in ((h_l, h_w), (h_l, -h_w), (-h_l, h_w), (-h_l, -h_w))]

    def _pose_safe(self, pos: Point, heading: float) -> bool:
        hx, hy = self.cfg.arena_length_m / 2, self.cfg.arena_width_m / 2
        return all(-hx <= x <= hx and -hy <= y <= hy for x, y in self._corners(pos, heading))

    def _rotation_safe(self, pos: Point) -> bool:
        """在该中心点原地旋转一整圈都不会扫到围挡。"""
        radius = math.hypot(self.cfg.vehicle_length_m / 2, self.cfg.vehicle_width_m / 2)
        hx, hy = self.cfg.arena_length_m / 2, self.cfg.arena_width_m / 2
        return abs(pos[0]) <= hx - radius and abs(pos[1]) <= hy - radius

    def _update_clearance(self) -> None:
        hx, hy = self.cfg.arena_length_m / 2, self.cfg.arena_width_m / 2
        corners = self._corners(self.pos, self.heading)
        clearance = min(min(hx - abs(x), hy - abs(y)) for x, y in corners)
        self.result.min_wall_clearance_m = min(self.result.min_wall_clearance_m, clearance)
        if clearance < -1e-8 and "vehicle_crossed_wall" not in self.result.constraint_violations:
            self.result.constraint_violations.append("vehicle_crossed_wall")

    def _target_radius(self, ident: int) -> float:
        return 0.0125 * math.sqrt(2.0) if self.targets[ident].kind == "red" else 0.015

    def _intake_contains(self, ident: int) -> bool:
        """物块必须完整进入车头90 mm入口才算位于捕获区。"""
        target = self.targets[ident]
        radius = self._target_radius(ident)
        dx, dy = target.x - self.pos[0], target.y - self.pos[1]
        c, s = math.cos(math.radians(self.heading)), math.sin(math.radians(self.heading))
        forward = c * dx + s * dy
        lateral = -s * dx + c * dy
        return (self.cfg.intake_capture_x_min_m + radius <= forward
                <= self.cfg.intake_capture_x_max_m - radius
                and abs(lateral) + radius <= self.cfg.intake_width_m / 2)

    def _intake_corridor_contains(self, ident: int) -> bool:
        """前方导轨间的开放通道；进入通道不等于已经完成拾取。"""
        target = self.targets[ident]
        radius = self._target_radius(ident)
        dx, dy = target.x - self.pos[0], target.y - self.pos[1]
        c, s = math.cos(math.radians(self.heading)), math.sin(math.radians(self.heading))
        forward = c * dx + s * dy
        lateral = -s * dx + c * dy
        return (self.cfg.intake_capture_x_min_m + radius <= forward
                <= self.cfg.vehicle_length_m / 2 + radius
                and abs(lateral) + radius <= self.cfg.intake_width_m / 2)

    def _check_target_contacts(self, allowed_intake_id: int | None = None) -> None:
        """车身/车轮不能覆盖未收集物块；唯一例外是指定物块进入前入口。"""
        half_l = self.cfg.vehicle_length_m / 2
        half_w = self.cfg.vehicle_width_m / 2
        c, s = math.cos(math.radians(self.heading)), math.sin(math.radians(self.heading))
        for ident in sorted(self.remaining):
            target = self.targets[ident]
            radius = self._target_radius(ident)
            dx, dy = target.x - self.pos[0], target.y - self.pos[1]
            forward = c * dx + s * dy
            lateral = -s * dx + c * dy
            overlaps_body = (abs(forward) <= half_l + radius
                             and abs(lateral) <= half_w + radius)
            if not overlaps_body:
                continue
            if ident == allowed_intake_id and self._intake_corridor_contains(ident):
                continue
            marker = f"non_intake_contact_target_{ident}"
            if marker not in self.result.constraint_violations:
                self.result.constraint_violations.append(marker)

    def _pose_contacts_non_intake(self, pos: Point, heading: float,
                                  allowed_intake_id: int | None = None) -> bool:
        half_l = self.cfg.vehicle_length_m / 2
        half_w = self.cfg.vehicle_width_m / 2
        c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
        for ident in self.remaining:
            target = self.targets[ident]
            radius = self._target_radius(ident)
            dx, dy = target.x - pos[0], target.y - pos[1]
            forward = c * dx + s * dy
            lateral = -s * dx + c * dy
            if not (abs(forward) <= half_l + radius and abs(lateral) <= half_w + radius):
                continue
            if ident == allowed_intake_id:
                in_corridor = (self.cfg.intake_capture_x_min_m + radius <= forward
                               <= self.cfg.vehicle_length_m / 2 + radius
                               and abs(lateral) + radius <= self.cfg.intake_width_m / 2)
                if in_corridor:
                    continue
            return True
        return False

    def _center_point_safe(self, point: Point) -> bool:
        """保守的局部避障层：用车身外接圆膨胀所有未收集物块。"""
        vehicle_radius = math.hypot(self.cfg.vehicle_length_m / 2,
                                    self.cfg.vehicle_width_m / 2)
        hx, hy = self.cfg.arena_length_m / 2, self.cfg.arena_width_m / 2
        if abs(point[0]) > hx - vehicle_radius or abs(point[1]) > hy - vehicle_radius:
            return False
        return all(_dist(point, self.targets[ident].pos)
                   >= vehicle_radius + self._target_radius(ident) + 0.012
                   for ident in self.remaining)

    def _segment_center_safe(self, a: Point, b: Point) -> bool:
        length = _dist(a, b)
        steps = max(1, math.ceil(length / 0.025))
        return all(self._center_point_safe(
            (a[0] + (b[0] - a[0]) * i / steps,
             a[1] + (b[1] - a[1]) * i / steps)) for i in range(steps + 1))

    def _collision_free_path(self, destination: Point) -> list[Point] | None:
        """在膨胀物块之间做二维A*，避免车头以外任何部分穿过物块。"""
        if self._segment_center_safe(self.pos, destination):
            return [destination]

        vehicle_radius = math.hypot(self.cfg.vehicle_length_m / 2,
                                    self.cfg.vehicle_width_m / 2)
        hx, hy = self.cfg.arena_length_m / 2, self.cfg.arena_width_m / 2
        resolution = 0.06
        xmin, xmax = -hx + vehicle_radius, hx - vehicle_radius
        ymin, ymax = -hy + vehicle_radius, hy - vehicle_radius
        nx = int(math.floor((xmax - xmin) / resolution)) + 1
        ny = int(math.floor((ymax - ymin) / resolution)) + 1

        def point(cell: tuple[int, int]) -> Point:
            return (xmin + cell[0] * resolution, ymin + cell[1] * resolution)

        free = {(ix, iy) for ix in range(nx) for iy in range(ny)
                if self._center_point_safe(point((ix, iy)))}
        if not free:
            return None

        def nearest_free(p: Point) -> tuple[int, int] | None:
            candidates = sorted(free, key=lambda cell: _dist(p, point(cell)))
            for cell in candidates:
                if self._segment_center_safe(p, point(cell)):
                    return cell
            return None

        start_cell = nearest_free(self.pos)
        goal_cell = nearest_free(destination)
        if start_cell is None or goal_cell is None:
            return None
        queue: list[tuple[float, tuple[int, int]]] = [(0.0, start_cell)]
        cost = {start_cell: 0.0}
        parent: dict[tuple[int, int], tuple[int, int]] = {}
        moves = ((1, 0), (-1, 0), (0, 1), (0, -1),
                 (1, 1), (1, -1), (-1, 1), (-1, -1))
        while queue:
            _, current = heapq.heappop(queue)
            if current == goal_cell:
                break
            for dx, dy in moves:
                nxt = (current[0] + dx, current[1] + dy)
                if nxt not in free:
                    continue
                step = resolution * (math.sqrt(2.0) if dx and dy else 1.0)
                new_cost = cost[current] + step
                if new_cost + 1e-12 >= cost.get(nxt, math.inf):
                    continue
                cost[nxt] = new_cost
                parent[nxt] = current
                heuristic = _dist(point(nxt), point(goal_cell))
                heapq.heappush(queue, (new_cost + heuristic, nxt))
        if goal_cell not in cost:
            return None
        cells = [goal_cell]
        while cells[-1] != start_cell:
            cells.append(parent[cells[-1]])
        raw = [self.pos] + [point(cell) for cell in reversed(cells)] + [destination]

        # 删除A*锯齿：从当前点直接连接到最远仍安全的节点。
        smooth: list[Point] = [raw[0]]
        index = 0
        while index < len(raw) - 1:
            next_index = len(raw) - 1
            while next_index > index + 1 and not self._segment_center_safe(
                    raw[index], raw[next_index]):
                next_index -= 1
            smooth.append(raw[next_index])
            index = next_index
        return smooth[1:]

    def _visible(self, pos: Point, heading: float, target: Target) -> bool:
        dx, dy = target.x - pos[0], target.y - pos[1]
        c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
        forward = c * dx + s * dy
        lateral = -s * dx + c * dy
        if forward <= 0 or math.hypot(dx, dy) > self.cfg.reliable_range_m:
            return False
        camera_forward = forward - self.cfg.camera_forward_m
        pitch = math.radians(self.cfg.camera_pitch_deg)
        optical = camera_forward * math.cos(pitch) + self.cfg.camera_height_m * math.sin(pitch)
        vertical = self.cfg.camera_height_m * math.cos(pitch) - camera_forward * math.sin(pitch)
        if optical <= 0:
            return False
        h_angle = abs(math.degrees(math.atan2(lateral, optical)))
        v_angle = abs(math.degrees(math.atan2(vertical, optical)))
        return h_angle <= self.cfg.camera_hfov_deg / 2 and v_angle <= self.cfg.camera_vfov_deg / 2

    def _observe(self, pos: Point, heading: float) -> None:
        for ident in sorted(self.remaining):
            if ident in self.known:
                continue
            if self._visible(pos, heading, self.targets[ident]):
                if self.rng.random() <= self.cfg.detection_probability:
                    self.known.add(ident)
                    self._event("discover", ident)

    def _move_direct(self, destination: Point, observe: bool = True) -> None:
        length = _dist(self.pos, destination)
        if length < 1e-10:
            return
        desired = _bearing(self.pos, destination)
        turn = abs(_wrap(desired - self.heading))
        self.result.turn_angle_deg += turn
        self.result.time_s += turn / self.cfg.turn_rate_deg_s
        self.heading = desired
        self._update_clearance()
        self._check_target_contacts()
        if turn > 1e-9:
            self._event("turn")
        if observe:
            self._observe(self.pos, self.heading)
        start = self.pos
        steps = max(1, math.ceil(length / self.cfg.sample_step_m))
        for i in range(1, steps + 1):
            r = i / steps
            self.pos = (start[0] + (destination[0] - start[0]) * r,
                        start[1] + (destination[1] - start[1]) * r)
            self._update_clearance()
            self._check_target_contacts()
            self.result.time_s += length / steps / self.cfg.cruise_speed_m_s
            if observe:
                self._observe(self.pos, self.heading)
        self.result.distance_m += length
        self._event("move")

    def move_to(self, destination: Point, observe: bool = True,
                require_exact: bool = False) -> bool:
        path = self._collision_free_path(destination)
        if path is None and not require_exact:
            # 覆盖航点恰好被物块占据时，在其附近找安全替代点，而不是压过去。
            candidates: list[Point] = []
            for radius in (0.06, 0.12, 0.18, 0.24, 0.30, 0.36):
                for angle in range(0, 360, 15):
                    rad = math.radians(angle)
                    candidate = (destination[0] + radius * math.cos(rad),
                                 destination[1] + radius * math.sin(rad))
                    if self._center_point_safe(candidate):
                        candidates.append(candidate)
                for candidate in sorted(candidates, key=lambda p: _dist(p, destination)):
                    path = self._collision_free_path(candidate)
                    if path is not None:
                        break
                if path is not None:
                    break
        if path is None:
            return False
        for waypoint in path:
            self._move_direct(waypoint, observe)
        return True

    def _translate_fixed_heading(self, destination: Point, kind: str,
                                 allowed_intake_id: int | None = None) -> None:
        """保持车身朝向平移；用于收集后的直线倒车和离开角落。"""
        length = _dist(self.pos, destination)
        start = self.pos
        steps = max(1, math.ceil(length / self.cfg.sample_step_m))
        for i in range(1, steps + 1):
            r = i / steps
            self.pos = (start[0] + (destination[0] - start[0]) * r,
                        start[1] + (destination[1] - start[1]) * r)
            self._update_clearance()
            self._check_target_contacts(allowed_intake_id)
            self.result.time_s += length / steps / self.cfg.cruise_speed_m_s
            self._observe(self.pos, self.heading)
        self.result.distance_m += length
        self._event(kind)

    def _collection_pose(self, target: Target) -> tuple[Point, Point, float] | None:
        # 目标最终位于拨轮后方、90 mm入口通道内部，而不是停在车头外侧。
        offset = (self.cfg.intake_capture_x_min_m + self.cfg.intake_capture_x_max_m) / 2
        preferred = _bearing(self.pos, target.pos)
        # 5°离散搜索覆盖整圈，避免把“候选方向太少”误报成机构不可达。
        candidates = sorted((float(angle) for angle in range(-180, 180, 5)),
                            key=lambda angle: abs(_wrap(angle - preferred)))
        feasible: list[tuple[float, Point, Point, float]] = []
        for heading in candidates:
            c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
            center = (target.x - c * offset, target.y - s * offset)
            staging = (center[0] - c * 0.28, center[1] - s * 0.28)
            if (self._pose_safe(center, heading) and self._pose_safe(staging, heading)
                    and self._rotation_safe(staging) and self._center_point_safe(staging)):
                approach_safe = True
                for i in range(21):
                    ratio = i / 20
                    q = (staging[0] + (center[0] - staging[0]) * ratio,
                         staging[1] + (center[1] - staging[1]) * ratio)
                    if self._pose_contacts_non_intake(q, heading, target.ident):
                        approach_safe = False
                        break
                if not approach_safe:
                    continue
                turn_cost = abs(_wrap(heading - self.heading)) / 180.0
                feasible.append((_dist(self.pos, staging) + 0.15 * turn_cost,
                                 staging, center, heading))
        if not feasible:
            return None
        # 三片指爪进料是一个有姿态约束的工位，不能只按二维路程最短选任意
        # 5 deg 方向。四固定轮在近场斜向滑移转向时，航向和横向误差强耦合；
        # 实测 -35 deg 黄柱工况在入口前由 -35 deg 漂到 -51.6 deg，造成指爪斜压堵转。
        # 因此优先从可行的正交进料位姿中选最近者；只有四个正交方向都被墙/
        # 其他物块阻断时，才使用任意角备选。
        orthogonal = [item for item in feasible
                      if abs(_wrap(item[3] - round(item[3] / 90.0) * 90.0)) < 1e-9]
        if orthogonal:
            horizontal = [item for item in orthogonal
                          if abs(_wrap(item[3])) < 1e-9 or abs(abs(_wrap(item[3])) - 180.0) < 1e-9]
            pool = horizontal if horizontal else orthogonal
        else:
            pool = feasible
        _, staging, center, heading = min(pool, key=lambda item: item[0])
        return staging, center, heading

    def collect(self, ident: int) -> None:
        if ident not in self.remaining:
            return
        if self.load >= self.cfg.capacity:
            self.unload()
            if self.load >= self.cfg.capacity:
                self.result.constraint_violations.append("capacity_blocked_after_failed_unload")
                return
        target = self.targets[ident]
        pose = self._collection_pose(target)
        if pose is None:
            # 当前方向/位置没有安全进场位姿时先延后，下一遍从另一侧重新发现。
            self.known.discard(ident)
            self._event("pickup_deferred", ident)
            return
        staging, center, final_heading = pose
        if not self.move_to(staging, require_exact=True):
            self.known.discard(ident)
            self._event("pickup_deferred", ident)
            return
        extra_turn = abs(_wrap(final_heading - self.heading))
        self.result.turn_angle_deg += extra_turn
        self.result.time_s += extra_turn / self.cfg.turn_rate_deg_s
        self.heading = final_heading
        self._update_clearance()
        self._check_target_contacts()
        if extra_turn > 1e-9:
            self._event("turn_to_intake", ident)
        self._translate_fixed_heading(center, "intake_approach", ident)

        # 入口契约：目标必须位于车头中心线附近，而不是车体中心附近。
        if not self._intake_contains(ident):
            self.result.constraint_violations.append(f"target_{ident}_missed_intake")
            return
        self.result.time_s += self.cfg.pickup_time_s
        self.remaining.remove(ident)
        self.known.discard(ident)
        self.load += 1
        self.result.max_load = max(self.result.max_load, self.load)
        self.result.collected += 1
        self.result.score += 3 if target.kind == "red" else 2
        self._event("pickup", ident)
        self._translate_fixed_heading(staging, "pickup_retreat")

    def unload(self) -> None:
        if self.load == 0:
            return
        # 卸料等待点是工位的几何契约，不能像普通巡航点一样被规划器
        # 用“附近可行点”替换。否则车转到 -90 deg 后已与对接线横向相差
        # 100 mm 以上，只能斜撞台面或在墙角抽搐。
        if not self.move_to(self.cfg.dock_pre_staging, require_exact=True):
            self.result.constraint_violations.append("dock_pre_staging_unreachable")
            return
        if not self.move_to(self.cfg.dock_staging, require_exact=True):
            self.result.constraint_violations.append("depot_exit_unreachable")
            return
        turn = abs(_wrap(-90.0 - self.heading))
        self.result.turn_angle_deg += turn
        self.result.time_s += turn / self.cfg.turn_rate_deg_s
        self.heading = -90.0
        self._update_clearance()
        self._check_target_contacts()
        if turn > 1e-9:
            self._event("turn_to_dock")
        self._translate_fixed_heading(self.cfg.depot, "dock_approach")
        self.result.time_s += self.cfg.unload_time_s
        self.load = 0
        self.result.depot_visits += 1
        self._update_clearance()
        self._event("unload")
        self._translate_fixed_heading(self.cfg.depot_exit, "depot_exit")

    def collect_known(self, optimize: bool) -> None:
        while self.known:
            candidates = [self.targets[i] for i in self.known if i in self.remaining]
            if not candidates:
                self.known.clear()
                return
            order = _two_opt(candidates, self.pos) if optimize else sorted(
                candidates, key=lambda t: _dist(self.pos, t.pos))
            self.collect(order[0].ident)

    def run_coverage(self, behavior: str) -> None:
        """供算法插件使用的覆盖搜索执行器。

        behavior 决定何时中断覆盖去收集。插件也可以不用本方法，直接组合
        move_to()/collect()/unload() 编写全新的决策过程。
        """
        for sweep_index in range(self.cfg.max_sweeps):
            self.result.sweeps += 1
            waypoints = _coverage_waypoints(self.cfg, reverse=bool(sweep_index % 2))
            for index, waypoint in enumerate(waypoints):
                before = set(self.known)
                self.move_to(waypoint)
                discovered = self.known - before
                if behavior == "online_nearest" and discovered:
                    resume = waypoint
                    self.collect_known(False)
                    self.move_to(resume)
                elif behavior == "row_end_greedy" and index % 2 == 1 and self.known:
                    resume = waypoint
                    self.collect_known(False)
                    self.move_to(resume)
                elif behavior == "hybrid_2opt" and index % 2 == 1 and self.known:
                    resume = waypoint
                    self.collect_known(True)
                    self.move_to(resume)
                elif behavior == "adaptive_batch" and index % 2 == 1 and self.known:
                    # 行末批量收集已经观测到的目标，不再空驶返回旧行端点；
                    # 下一行从当前收集位置直接规划，减少重复横穿与原地转向。
                    self.collect_known(True)
            self.collect_known(behavior in {"sweep_then_2opt", "hybrid_2opt"})
            if not self.remaining:
                break

    def run(self) -> EpisodeResult:
        _ALGORITHMS[self.algorithm](self)
        self.unload()
        if self.remaining:
            self.result.constraint_violations.append("targets_remained_after_max_sweeps")
        if self.result.time_s > self.cfg.time_limit_s:
            self.result.constraint_violations.append("time_limit_exceeded")
        self._event("finish")
        return self.result


AlgorithmRunner = Callable[[_Episode], None]
_ALGORITHMS: dict[str, AlgorithmRunner] = {}


def register_algorithm(name: str) -> Callable[[AlgorithmRunner], AlgorithmRunner]:
    """注册路线算法；新增算法无需修改仿真器。

    算法函数接收一个 session，可调用 run_coverage、move_to、collect、unload。
    普通可部署算法不应读取 session.targets/remaining 真值；oracle 仅作下界。
    """
    if not name or not name.replace("_", "").isalnum():
        raise ValueError("算法名只能包含字母、数字和下划线")

    def decorator(func: AlgorithmRunner) -> AlgorithmRunner:
        _ALGORITHMS[name] = func
        return func
    return decorator


def load_algorithm_plugins(directory: str | Path) -> tuple[str, ...]:
    """加载目录中的算法插件文件，返回本次新注册的算法名。"""
    folder = Path(directory)
    if not folder.exists():
        return ()
    before = set(_ALGORITHMS)
    for path in sorted(folder.glob("*.py")):
        if path.name.startswith("_"):
            continue
        module_name = f"route_algorithm_{path.stem}_{abs(hash(path.resolve()))}"
        spec = importlib.util.spec_from_file_location(module_name, path)
        if spec is None or spec.loader is None:
            raise ImportError(f"无法加载算法插件：{path}")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    return tuple(sorted(set(_ALGORITHMS) - before))


@register_algorithm("online_nearest")
def _online_nearest(session: _Episode) -> None:
    session.run_coverage("online_nearest")


@register_algorithm("row_end_greedy")
def _row_end_greedy(session: _Episode) -> None:
    session.run_coverage("row_end_greedy")


@register_algorithm("sweep_then_2opt")
def _sweep_then_2opt(session: _Episode) -> None:
    session.run_coverage("sweep_then_2opt")


@register_algorithm("hybrid_2opt")
def _hybrid_2opt(session: _Episode) -> None:
    session.run_coverage("hybrid_2opt")


@register_algorithm("oracle_2opt")
def _oracle_2opt(session: _Episode) -> None:
    for target in _two_opt(session.targets.values(), session.pos):
        session.collect(target.ident)


@register_algorithm("adaptive_batch")
def _adaptive_batch(session: _Episode) -> None:
    session.run_coverage("adaptive_batch")


def available_algorithms() -> tuple[str, ...]:
    return tuple(sorted(_ALGORITHMS))


def run_episode(algorithm: str, seed: int, target_count: int,
                config: PlatformConfig | None = None) -> EpisodeResult:
    cfg = config or PlatformConfig()
    if algorithm not in _ALGORITHMS:
        raise ValueError(f"未知算法 {algorithm!r}，可选：{', '.join(available_algorithms())}")
    return run_scenario(algorithm, generate_scenario(seed, target_count, cfg), cfg, seed)


def run_scenario(algorithm: str, targets: Iterable[Target],
                 config: PlatformConfig | None = None, seed: int = 0) -> EpisodeResult:
    """运行调用者给定的可复现场景，供回归测试和针对性压力场景使用。"""
    cfg = config or PlatformConfig()
    if algorithm not in _ALGORITHMS:
        raise ValueError(f"未知算法 {algorithm!r}，可选：{', '.join(available_algorithms())}")
    items = list(targets)
    if len({target.ident for target in items}) != len(items):
        raise ValueError("目标 ident 必须唯一")
    return _Episode(algorithm, seed, items, cfg).run()
