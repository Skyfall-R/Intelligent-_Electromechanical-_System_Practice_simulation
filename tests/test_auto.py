# -*- coding: utf-8 -*-
"""Auto 任务状态机离线走查。**不是物理验证**（物理只能在 Webots 里跑），
只回答三个问题：会不会卡死、能不能跑完"定位->扫视->收集->收尾扫视->卸货"、
十分钟里能走完几轮。

假的部分说清楚：
  · 底盘：一阶惯性 + 12% 平移打滑 / 6% 旋转打滑（数量级取自 DriveCal 离线自检）
  · ToF：由【真值位姿】反算，所以 EKF 是真的在收敛，不是假的
  · 相机：按真实视场（远端 1.34 m、水平 ±35.4 deg）判可见性，加 ±25 mm 的测量噪声
  · 进料：固定 7 s，成功率 70%（真值：物块被搬走）—— 真实成功率要 Webots 才知道
"""
import math, os, random, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(HERE, "fake"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "car_controller"))
sys.path.insert(0, ROOT)
import car_params as P
from localize import Localizer
import car_controller as CC

DT, TAU = 0.012, 0.13
SLIP_LIN, SLIP_ROT = 0.12, 0.06
BUDGET = 600.0
rng = random.Random(int(os.environ.get("SEED", "7")))

# 裁判怎么撒的，这里就怎么撒：10 个，红方块 5 + 黄圆柱 5，随机位置
BLOCKS = []
while len(BLOCKS) < 10:
    x = rng.uniform(-P.ARENA_X / 2 + 0.25, P.ARENA_X / 2 - 0.25)
    z = rng.uniform(-P.ARENA_Z / 2 + 0.25, P.ARENA_Z / 2 - 0.25)
    if any(math.hypot(x - b[1], z - b[2]) < 0.25 for b in BLOCKS):
        continue
    BLOCKS.append(["red" if len(BLOCKS) < 5 else "yellow", x, z, True])   # True = 还在场上


class FakeHAL:
    def __init__(self):
        self.t, self.dt = 0.0, DT
        self.tx, self.tz, self.tth = P.START_POSE
        self.v, self.cmd = [0.0] * 3, [0.0] * 3
        self.truth = Localizer()
        self.sv = {"scoop": 0.0, "paddle": 0.0, "pusher": 0.0}

    def tick(self):
        for i in range(3):
            self.v[i] += (self.cmd[i] - self.v[i]) * self.dt / TAU
        vx, vy, wz = self.v
        c, s = math.cos(self.tth), math.sin(self.tth)
        k = 1 - SLIP_LIN
        nx = self.tx + (vx * c - vy * s) * k * self.dt
        nz = self.tz + (-vx * s - vy * c) * k * self.dt
        # 撞墙就停（假物理里也要有墙，否则状态机的"够不着"分支永远测不到）
        lim_x, lim_z = P.ARENA_X / 2 - 0.19, P.ARENA_Z / 2 - 0.19
        self.tx, self.tz = max(-lim_x, min(lim_x, nx)), max(-lim_z, min(lim_z, nz))
        self.tth += wz * (1 - SLIP_ROT) * self.dt
        self.t += self.dt

    def brake(self):
        self.cmd = [0.0] * 3

    def drive(self, vx, vy=0.0, wz=0.0):
        self.cmd = [vx, vy, wz]

    def body_velocity(self):
        return tuple(self.v)

    def gyro_yaw_rate(self):
        return self.v[2] * (1 - SLIP_ROT) + rng.gauss(0, 0.002)

    def imu_ready(self):
        return self.t > P.IMU_WARMUP_S

    def tof(self, k):
        self.truth.x, self.truth.z, self.truth.th = self.tx, self.tz, self.tth
        e = self.truth.expected(k)
        return None if e is None else e[0] + rng.gauss(0, 0.005)

    def stall_seconds(self):
        return 0.0

    IMPACT_A = 6.0

    def impact(self):
        """走查里不模拟撞击（假物理没有接触力）。返回"没撞"，让防撞逻辑能跑通即可。
        撞击兜底的真实验证只能在 Webots 里做，这里不假装能验。"""
        return (False, 0.0)

    def wheel_angles(self):
        return {w: 0.0 for w in ("front left", "front right", "rear left", "rear right")}

    def wheel_rates(self):
        return {w: 0.0 for w in ("front left", "front right", "rear left", "rear right")}

    def servo(self, n, pos, speed=None):
        self.sv[n] = pos

    def servo_pos(self, n):
        return self.sv[n]

    def draw_hud(self, s=""):
        pass

    def report(self):
        return "（假 HAL）"


class FakeVision:
    """按真实视场判可见性：远端 1.34 m、近端 0.27 m、水平半视场 35.4 deg。"""
    def __init__(self, hal):
        self.h = hal
        self.last_ahead = (None, None)

    def clear_ahead(self):
        """走查里给一个【按真值墙距算】的前方净空，只用来让防撞逻辑跑起来。
        真实的相机测距（找地-墙交线）只能在 Webots 里验，这里不假装能验。"""
        h = self.h
        c, s = math.cos(h.tth), math.sin(h.tth)
        best = 9.9
        for axis, val in (("x", -P.ARENA_X / 2), ("x", P.ARENA_X / 2),
                          ("z", -P.ARENA_Z / 2), ("z", P.ARENA_Z / 2)):
            d = c if axis == "x" else -s
            if abs(d) < 1e-6:
                continue
            t = ((val - h.tx) if axis == "x" else (val - h.tz)) / d
            if 0 < t < best:
                best = t
        self.last_ahead = (best if best < 1.34 else None, None)
        return self.last_ahead

    def detect(self):
        h = self.h
        out = []
        c, s = math.cos(h.tth), math.sin(h.tth)
        for b in BLOCKS:
            if not b[3]:
                continue
            dx, dz = b[1] - h.tx, b[2] - h.tz
            bx = dx * c - dz * s                      # 车体 +X
            bz = dx * s + dz * c                      # 车体 +Z（右）
            d = math.hypot(bx, bz)
            if not (0.27 <= d <= 1.34) or bx <= 0:
                continue
            if abs(math.atan2(bz, bx)) > math.radians(35.4):
                continue
            out.append((b[0], bx + rng.gauss(0, 0.025), bz + rng.gauss(0, 0.025), 60, d))
        return out


class FakeIntake:
    """固定 7 s 一轮，70% 成功。成功就把最近的物块从场上拿掉。"""
    DUR, PSUCC = 7.0, 0.70
    # 真件 Intake 上的常量，走查里也要有：上层用 Intake.CREEP_MAX 算提前交接距离，
    # 用 touch_ang 区分"空扫"和"碰到了没收进去"。
    CREEP_MAX = 0.050
    CREEP_V = 0.045
    CREEP_UNTIL = math.radians(-105.0)

    def __init__(self, hal, log):
        self.h, self.st, self.done_ok, self.t0 = hal, "idle", False, 0.0
        self.vision_gone = None
        self.touch_ang = None
        self.crowded = False

    def busy(self):
        return self.st not in ("idle", "ok", "fail")

    def park_angle(self):
        return P.PADDLE_PARK

    def open_angle(self):
        return P.PADDLE_OPEN

    def start(self, low_entry=False):
        self.st, self.t0, self.done_ok = "sweep", self.h.t, False
        self.touch_ang = None
        self.low_entry = low_entry

    def reset(self):
        self.st, self.done_ok, self.vision_gone = "idle", False, None
        self.touch_ang = None

    def creep_v(self):
        # 真件在扫入段要边爬边扫（见 Intake.creep_v）。假件按同一节奏给个爬行速度，
        # 否则走查里的车在进料段完全不动，"顶到物块/顶到墙"这类分支永远测不到。
        return 0.02 if self.st == "sweep" else 0.0

    def run(self):
        if self.st == "sweep" and self.h.t - self.t0 > self.DUR * 0.7:
            self.st = "verify"
        elif self.st == "verify" and self.h.t - self.t0 > self.DUR:
            c, s = math.cos(self.h.tth), math.sin(self.h.tth)
            best, bd = None, 9
            for b in BLOCKS:
                if not b[3]:
                    continue
                dx, dz = b[1] - self.h.tx, b[2] - self.h.tz
                bx, bz = dx * c - dz * s, dx * s + dz * c
                if bx > 0 and math.hypot(bx, bz) < bd:
                    bd, best = math.hypot(bx, bz), b
            near = best is not None and bd < 0.45
            # touch_ang 是真件里"叶片扫的时候负载起来过"的标志。
            # 走查里就用"车头前 0.45 m 内确实有物块"来代替 ——
            # 上层拿它区分【空扫】和【碰到了没收进去】，假件不给它，
            # 每次失败都会被判成幽灵，走查就测不出真实行为了。
            self.touch_ang = 0.0 if near else None
            ok = near and rng.random() < self.PSUCC
            if ok:
                best[3] = False
            self.done_ok, self.st = ok, "ok" if ok else "fail"


CC.Vision, CC.Intake = FakeVision, FakeIntake
h = FakeHAL()
task = CC.Auto(h)
states = {}
last = None
while h.t < BUDGET:
    task.run()
    h.tick()
    states[task.st] = states.get(task.st, 0) + h.dt
    if task.st != last:
        last = task.st
print("=" * 70)
print("场上剩 %d / 10；车报告：累计收走 %d、卸货 %d 次、地图 %d 条（待收 %d）"
      % (sum(1 for b in BLOCKS if b[3]), task.collected, task.unloaded,
         len(task.map), task.n_todo()))
print("终点真值 (%.2f, %.2f, %.0f deg)  EKF (%.2f, %.2f, %.0f deg)  定位误差 %.0f mm / %.1f deg"
      % (h.tx, h.tz, math.degrees(h.tth), task.loc.x, task.loc.z, math.degrees(task.loc.th),
         1000 * math.hypot(h.tx - task.loc.x, h.tz - task.loc.z),
         abs(math.degrees(h.tth - task.loc.th)) % 360))
print("各状态耗时：" + "  ".join("%s=%.0fs" % (k, v) for k, v in
                              sorted(states.items(), key=lambda kv: -kv[1])))
ghost = [m for m in task.map if not any(
    b[3] is False and math.hypot(b[1] - m[1], b[2] - m[2]) < 0.2 for b in BLOCKS)
    and not any(math.hypot(b[1] - m[1], b[2] - m[2]) < 0.2 for b in BLOCKS)]
print("地图里对不上任何真实物块的条目（鬼影）：%d 条" % len(ghost))
