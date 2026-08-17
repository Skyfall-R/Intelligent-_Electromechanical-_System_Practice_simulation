# -*- coding: utf-8 -*-
"""小车控制器。**只通过 CarHAL 访问硬件，没有 Supervisor、没有真值。**

第一步（现在）只做两件事，目的是把"机构行不行"和"算法行不行"分开：
    MODE=rig        机构工装：开环定序跑铲板/拨轮/推板，物块由裁判摆在车头正前方。
                    不用视觉、不用定位 —— 机构失败就是机构的锅，赖不到算法头上。
    MODE=drivecal   底盘标定：按真实额定电机测最大速度、加速度、扭矩占用。
第二步再加 MODE=auto（ToF+IMU 定位 + OpenMV 找料 + 全自主状态机）。

【写状态机时反复踩过的三个坑，这里逐条防住】
1. "判据不满足就继续顶" —— 上一版收纳段每步发 20 mm/s 前爬、等 30 s 超时，
   物块卡在铲子上跟车走、判据永远不满足，车实打实顶到墙上 600 mm。
   ⇒ 每个"等条件"的状态都必须同时有【位移上限】和【无进展就停】。
2. 相位推进函数不幂等，每周期都调 -> 叶片 83 Hz 空转。
   ⇒ 状态机用 enter()/update() 分开，进入动作只在切换那一步做一次。
3. 保护阈值比实际工况还紧 -> 把能成的一局判死。
   ⇒ 超时值都从实测量级来，且超时只【记录并推进】，不中止整局。
"""
from __future__ import annotations

import math
import os
import sys

from controller import Robot

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))

import car_params as P                                     # noqa: E402
from car_hal import CarHAL, CONTROL_MS                     # noqa: E402
from localize import Localizer                              # noqa: E402
from vision import Vision                                   # noqa: E402
from intake import Intake                                   # noqa: E402

MODE = os.environ.get("MODE", "auto")
N_CYCLES = int(os.environ.get("N_CYCLES", os.environ.get("N_BLOCKS", "10")))


HEARTBEAT_S = 1.0
RESULTS = os.path.join(os.path.dirname(os.path.dirname(HERE)), "results")
_LOG = None


def log(t, s):
    global _LOG
    line = "[CAR %7.2f] %s" % (t, s)
    print(line)
    sys.stdout.flush()
    if _LOG is None:
        try:
            _LOG = open(os.path.join(RESULTS, "car.log"), "w", encoding="utf-8", buffering=1)
        except Exception:
            _LOG = False
    if _LOG:
        _LOG.write(line + "\n")


def status(state, t):
    """给裁判看的状态文件。⚠ 单向：车写、裁判读；车【不读】裁判的任何东西。"""
    try:
        with open(os.path.join(RESULTS, "car_status.txt"), "w", encoding="utf-8") as fp:
            fp.write("state=%s t=%.2f\n" % (state, t))
    except Exception:
        pass


# ==================================================================== 工装
class Rig:
    """开环机构工装。每一步都记录，失败也把日志留全。"""

    CREEP_V = 0.055                  # m/s，进料爬行
    CREEP_FIRST = 0.115              # 第一次要走多远（裁判把第一个物块摆在车头前 0.36 m，
    CREEP_NEXT = 0.160               # 车头在 x=0.297，所以还差约 0.115 m 到叶尖）
    CREEP_CAP = 0.260                # 位移硬上限 —— 防"判据不满足就一直顶"
    NO_PROGRESS_S = 1.5              # 无进展就停

    SWEEP_LO = math.radians(-140)    # 叶片扫到最里（越过铲板驼峰）
    SWEEPS_PER_CYCLE = 2

    def __init__(self, hal):
        self.h = hal
        self.st = "calib"
        self.t0 = 0.0
        self.cycle = 0
        self.sweep = 0
        self.x0 = 0.0
        self.last_x = 0.0
        self.last_move_t = 0.0
        self.gbias = 0.0
        self._gsum, self._gn = 0.0, 0
        self.entered = False

    # ---- 里程：四轮编码器平均（麦轮纯前进时四轮同速）----
    def odo(self):
        a = self.h.wheel_angles()
        return sum(a.values()) / 4.0 * P.WHEEL_R

    def go(self, st):
        self.st = st
        self.t0 = self.h.t
        self.entered = False

    def run(self):
        h, t = self.h, self.h.t
        s = self.st

        if s == "calib":
            if not self.entered:
                self.entered = True
                h.brake()
                h.servo("paddle", P.PADDLE_PARK, speed=P.PADDLE_W_MAX)
                h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
                h.servo("pusher", 0.0, speed=P.PUSHER_V_MAX)
                log(t, "静止标定陀螺零偏（真车上电也必须做这一步）")
            self._gsum += h.gyro_yaw_rate()
            self._gn += 1
            if t - self.t0 > 2.0:
                self.gbias = self._gsum / max(1, self._gn)
                log(t, "陀螺零偏估计 %.4f °/s；三路 ToF: %s"
                    % (math.degrees(self.gbias),
                       ", ".join("%s=%s" % (k, "None" if h.tof(k) is None else "%.3f" % h.tof(k))
                                 for k in ("left_front", "left_rear", "rear"))))
                self.x0 = self.odo()
                self.last_x = self.x0
                self.last_move_t = t
                self.go("creep")

        elif s == "creep":
            if not self.entered:
                self.entered = True
                self.x0 = self.odo()
                self.last_x, self.last_move_t = self.x0, t
                self.target = self.CREEP_FIRST if self.cycle == 0 else self.CREEP_NEXT
                log(t, "循环 %d：前爬 %.0f mm" % (self.cycle + 1, self.target * 1000))
            if h.stall_seconds() > 0.8:
                log(t, "⚠ 连续 %.2f s 超额定扭矩，停止前爬（真车会烧电机）" % h.stall_seconds())
                h.brake(); self.go("sweep"); return True
            d = self.odo() - self.x0
            # 偏航用陀螺闭环（麦轮打滑时编码器是结构性失明的，只有陀螺可信）
            wz = -1.2 * (h.gyro_yaw_rate() - self.gbias)
            h.drive(self.CREEP_V, 0.0, max(-0.6, min(0.6, wz)))
            if abs(self.odo() - self.last_x) > 0.002:
                self.last_x, self.last_move_t = self.odo(), t
            if d >= self.target:
                h.brake(); self.go("sweep")
            elif d >= self.CREEP_CAP:
                log(t, "⚠ 触发位移硬上限 %.0f mm，停" % (self.CREEP_CAP * 1000))
                h.brake(); self.go("sweep")
            elif t - self.last_move_t > self.NO_PROGRESS_S:
                log(t, "⚠ %.1f s 无进展（已走 %.0f mm），停" % (self.NO_PROGRESS_S, d * 1000))
                h.brake(); self.go("sweep")

        elif s == "sweep":
            if not self.entered:
                self.entered = True
                self.sweep = 0
                self.phase = 0
                log(t, "拨轮下扫（叶片柔性，力由扭簧封顶）")
            h.brake()
            tgt = self.SWEEP_LO if self.phase == 0 else P.PADDLE_PARK
            h.servo("paddle", tgt, speed=P.PADDLE_W_MAX)
            if abs(h.servo_pos("paddle") - tgt) < 0.05 or t - self.t0 > 4.0 + 4.0 * self.sweep:
                self.phase ^= 1
                if self.phase == 0:
                    self.sweep += 1
                    if self.sweep >= self.SWEEPS_PER_CYCLE:
                        self.go("lift")

        elif s == "lift":
            if not self.entered:
                self.entered = True
                self.phase = 0
                log(t, "铲板抬起 %.0f°，再扫一次把物块送过门槛" % math.degrees(P.SCOOP_LIFT))
            h.brake()
            h.servo("scoop", P.SCOOP_LIFT, speed=P.SCOOP_W_MAX)
            if h.servo_pos("scoop") > P.SCOOP_LIFT * 0.9 or t - self.t0 > 2.5:
                tgt = self.SWEEP_LO if self.phase == 0 else P.PADDLE_PARK
                h.servo("paddle", tgt, speed=P.PADDLE_W_MAX)
                if abs(h.servo_pos("paddle") - tgt) < 0.05 or t - self.t0 > 6.0:
                    if self.phase == 0:
                        self.phase = 1
                    else:
                        self.go("reset")

        elif s == "reset":
            if not self.entered:
                self.entered = True
                log(t, "铲板落回，准备下一个")
            h.brake()
            h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
            if t - self.t0 > 1.5:
                self.cycle += 1
                self.go("creep" if self.cycle < N_CYCLES else "push")

        elif s == "push":
            if not self.entered:
                self.entered = True
                log(t, "推板出料：行程 %.0f mm（⚠ 储物仓后 %.0f mm 是死区，见冲突 C2）"
                    % (P.PUSHER_STROKE * 1000,
                       (P.PUSHER_DEAD_X[1] - P.PUSHER_DEAD_X[0]) * 1000))
            h.brake()
            h.servo("scoop", P.SCOOP_LIFT, speed=P.SCOOP_W_MAX)
            h.servo("pusher", P.PUSHER_STROKE, speed=P.PUSHER_V_MAX)
            if h.servo_pos("pusher") > P.PUSHER_STROKE * 0.97 or t - self.t0 > 8.0:
                self.go("done")

        elif s == "done":
            h.brake()
            if not self.entered:
                self.entered = True
                log(t, "工装动作序列跑完。" + h.report().replace("\n", "\n            "))
                log(t, "现在开始怠速待命 —— 车静止是【正常结束】，不是卡死。")
            if t - self.t0 > 5.0:
                self.t0 = t
                log(t, "怠速中（裁判到闸口会自己收局）")
        return True


# ==================================================================== 全自主
class Auto:
    """全自主：位姿估计 + 视觉找料 + 力矩闭环进料 + 位姿对接卸料。

    信息来源只有 CarHAL 那几路。位姿是 EKF 估出来的，不是真值；
    物块位置是相机反投影出来的，不是发料表。

    【搜索为什么用弓字形而不是随机游走】
    相机地面视场近端 0.27 m、远端 1.34 m，1 m 处横向半宽 ≈ 0.71 m。
    行距取 0.60 m 有 15% 重叠，2 m 宽的场地三行覆盖完，比随机游走的期望时间短一个量级。

    【为什么转向和平移分开发】
    上一版实测：麦轮各向异性摩擦近似下同时发平移+旋转，合成运动只剩约 50%。
    所以大角度用原地转，直行时只允许小幅航向修正（≤0.25 rad/s）。
    """
    V_CRUISE = 0.22
    V_APPROACH = 0.10
    # 原地转 1.2 rad/s 实测峰值扭矩 320% 额定（麦轮各向异性摩擦下旋转本来就贵）。
    # 降到 0.8，配合 HAL 的电子熔断，让稳态落在额定以内。
    W_TURN = 0.8
    ROW_PITCH = 0.60
    WALL_KEEP = P.WALL_KEEP       # 车头长 + 85 mm。上一版取 0.28 < 车头长 0.297，
                                  # "减速"发生时鼻子已经进墙了 —— 卡墙的直接原因
    JAM_S = 6.0                   # 位姿这么久没动就判卡住
    JAM_MM = 0.030
    DOCK_AT_S = 300.0             # 比赛过半先回仓卸一次（选材清单第六节：不计数就用时间代替）
    CAPACITY = 4

    def __init__(self, hal):
        self.h = hal
        self.loc = Localizer()
        self.eye = Vision(hal)
        self.intake = Intake(hal, log)
        self.st = "calib"
        self.t0 = 0.0
        self.entered = False
        self.gbias = 0.0
        self._gs, self._gn = 0.0, 0
        self.seen = []            # 世界系 [(kind, x, z, 失败次数)]
        self.target = None
        self.got = 0
        self.unloaded = 0
        self.row = 0
        self.wp = None
        self.last_vis = 0.0

    # ------------------------------------------------------------ 基础
    def go(self, st):
        self.st = st
        self.t0 = self.h.t
        self.entered = False

    def step_pose(self):
        """编码器正解 + 陀螺 -> 预测；三路 ToF -> 修正。"""
        h = self.h
        w = h.wheel_rates()
        R = P.WHEEL_R
        fl, fr, rl, rr = (w["front left"], w["front right"], w["rear left"], w["rear right"])
        vx = R / 4 * (fl + fr + rl + rr)
        vy = R / 4 * (fl - fr - rl + rr)
        wz = h.gyro_yaw_rate() - self.gbias
        self.loc.predict(vx, vy, wz, h.dt)
        for k in ("left_front", "left_rear", "rear"):
            self.loc.update(k, h.tof(k))

    def see(self):
        """跑一帧视觉，把结果并进世界系的已知表（去重 10 cm）。
        车转得快时【不采】——图像和位姿不是同一时刻，投影出来会飘。
        上一版没有这一条，同一个黄柱被记成 5 个点、散布 30 cm。"""
        if abs(self.h.gyro_yaw_rate() - self.gbias) > 0.6:
            return
        det = self.eye.detect()
        if det is None:
            return
        self.last_vis = self.h.t
        for kind, bx, bz, npx, d in det:
            wx, wz_ = self.loc.to_world(bx, bz)
            if abs(wx) > P.ARENA_X / 2 - 0.02 or abs(wz_) > P.ARENA_Z / 2 - 0.02:
                continue
            for s in self.seen:
                if math.hypot(s[1] - wx, s[2] - wz_) < 0.10:
                    s[1], s[2] = 0.6 * s[1] + 0.4 * wx, 0.6 * s[2] + 0.4 * wz_
                    break
            else:
                self.seen.append([kind, wx, wz_, 0])
                log(self.h.t, "视觉发现 %s 于 (%.2f, %.2f)，距车 %.2f m（第 %d 个）"
                    % (kind, wx, wz_, d, len(self.seen)))

    def pick_target(self):
        """红块 3 分、黄柱 2 分；同分取近的。试过两次还不成的排到最后。"""
        best, bs = None, -1e9
        x, z, _ = self.loc.pose()
        for s in self.seen:
            if s[3] >= P.INTAKE_MAX_RETRY:
                continue
            # 贴墙 12 cm 以内的够不着（车头本身就有 297 mm），跳过免得一头撞上去
            if (P.ARENA_X / 2 - abs(s[1]) < 0.12) or (P.ARENA_Z / 2 - abs(s[2]) < 0.12):
                continue
            score = (3.0 if s[0] == "red" else 2.0) - 1.2 * math.hypot(s[1] - x, s[2] - z) - 2.0 * s[3]
            if score > bs:
                bs, best = score, s
        return best

    # ------------------------------------------------------------ 运动基元
    def face(self, tx, tz):
        """转到朝向目标。返回是否已对准。"""
        x, z, th = self.loc.pose()
        want = math.atan2(-(tz - z), tx - x)
        err = wrap_pi(want - th)
        if abs(err) < math.radians(4):
            self.h.brake()
            return True
        self.h.drive(0.0, 0.0, max(-self.W_TURN, min(self.W_TURN, 2.2 * err)))
        return False

    def drive_to(self, tx, tz, v, tol=0.05):
        """开到目标点。返回 done / moving / blocked。大角度先原地转。"""
        x, z, th = self.loc.pose()
        d = math.hypot(tx - x, tz - z)
        if d < tol:
            self.h.brake()
            return "done"
        want = math.atan2(-(tz - z), tx - x)
        err = wrap_pi(want - th)
        if abs(err) > math.radians(20):
            self.h.drive(0.0, 0.0, max(-self.W_TURN, min(self.W_TURN, 2.2 * err)))
            return "moving"
        clear = self.loc.wall_clearance()
        if clear < self.WALL_KEEP:
            self.h.brake()
            return "blocked"          # 【硬停】。上一版留了 0.04 m/s 的下限，
                                      # 于是永远在慢慢往墙里钻，停不下来
        vv = min(v, (clear - self.WALL_KEEP) * 1.2)
        self.h.drive(max(0.03, vv), 0.0, max(-0.25, min(0.25, 1.6 * err)))
        return "moving"

    # ------------------------------------------------------------ 主状态机
    def run(self):
        h, t = self.h, self.h.t
        if self.st != "calib":
            self.step_pose()

        if self.st == "calib":
            h.brake()
            if not self.entered:
                self.entered = True
                log(t, "上电：等 IMU 预热 1 s，静止标定陀螺零偏")
            if h.imu_ready():
                self._gs += h.gyro_yaw_rate()
                self._gn += 1
            if t - self.t0 > 3.0:
                self.gbias = self._gs / max(1, self._gn)
                log(t, "零偏 %.4f deg/s | 起点位姿 (%.2f, %.2f, %.0f deg) | ToF %s"
                    % (math.degrees(self.gbias), *self.loc.pose()[:2],
                       math.degrees(self.loc.pose()[2]),
                       " ".join("%s=%s" % (k, "超量程" if h.tof(k) is None else "%.0f" % (h.tof(k) * 1000))
                                for k in ("left_front", "left_rear", "rear"))))
                self.go("search")
            return True

        self.see()

        # 卡死看门狗：位姿 6 s 内没动过就强制脱离。任何"等条件"的状态都必须有这一层，
        # 否则一旦顶住就永远等下去（交接文档里点名的第一类坑）。
        px, pz, pth = self.loc.pose()
        if not hasattr(self, "_jx"):
            self._jx, self._jt, self._jth = (px, pz), t, pth
        # 原地转的时候位置本来就不变，只看 x,z 会把合法的转向判成卡住（上一版就是）。
        # 所以位移和转角任一有进展都算在动。
        if (math.hypot(px - self._jx[0], pz - self._jx[1]) > self.JAM_MM
                or abs(wrap_pi(pth - self._jth)) > math.radians(12)):
            self._jx, self._jt, self._jth = (px, pz), t, pth
        elif t - self._jt > self.JAM_S and self.st not in ("evade", "intake", "unload"):
            log(t, "位姿 %.0f s 内只动了 <%.0f mm，判定卡住，强制脱离"
                % (self.JAM_S, self.JAM_MM * 1000))
            self._jt = t
            self.go("evade")
            return True

        if self.st == "search":
            if not self.entered:
                self.entered = True
                self.wp = self.next_waypoint()
                log(t, "搜索：弓字形第 %d 行，去 (%.2f, %.2f)" % (self.row + 1, *self.wp))
            tgt = self.pick_target()
            if tgt is not None:
                self.target = tgt
                log(t, "选定目标 %s (%.2f, %.2f)" % (tgt[0], tgt[1], tgt[2]))
                self.go("approach")
            elif self.drive_to(self.wp[0], self.wp[1], self.V_CRUISE,
                               tol=0.10) in ("done", "blocked") or t - self.t0 > 40:
                self.row += 1
                self.wp = self.next_waypoint()
                self.t0 = t
                log(t, "到位，转下一段 (%.2f, %.2f)" % self.wp)
            if t > self.DOCK_AT_S and self.unloaded == 0 and self.got > 0:
                log(t, "比赛过半，先回仓卸一次（选材清单：不计数就用时间代替）")
                self.go("dock")

        elif self.st == "approach":
            s = self.target
            # 停在物块前 0.20 m —— 让物块正好落在铲板前刃与叶尖之间
            x, z, th = self.loc.pose()
            d = math.hypot(s[1] - x, s[2] - z)
            stop = P.INTAKE_DOCK_X
            if not self.entered:
                self.entered = True
                log(t, "接近 %s：当前距离 %.2f m，停在 %.2f m 处" % (s[0], d, stop))
            if h.stall_seconds() > 0.4:
                log(t, "接近途中顶住了，退开重来")
                self.go("evade")
            elif d <= stop or t - self.t0 > 25:
                h.brake()
                log(t, "到达进料位：物块在车体 x=%.3f m（甜点 %.3f m）" % (d, stop))
                self.go("intake")
            else:
                r = self.drive_to(s[1], s[2],
                                  self.V_APPROACH if d < 0.5 else self.V_CRUISE, tol=stop)
                if r == "blocked":
                    log(t, "目标够不着（墙距 %.0f mm < 下限 %.0f mm），放弃这一个"
                        % (self.loc.wall_clearance() * 1000, self.WALL_KEEP * 1000))
                    s[3] = P.INTAKE_MAX_RETRY
                    self.go("search")

        elif self.st == "intake":
            h.brake()
            if not self.entered:
                self.entered = True
                self.intake.start()
            self.intake.run()
            if self.intake.st == "verify" and not getattr(self, "_vfed", False):
                self._vfed = True
                det = self.eye.detect()
                if det is not None:
                    near = [d for d in det if d[4] < 0.35]
                    self.intake.vision_gone = (len(near) == 0)
                    log(t, "视觉复核：车头 0.35 m 内还有 %d 个色块 -> %s"
                        % (len(near), "物块已进去" if not near else "还在原地"))
            if self.intake.st != "verify":
                self._vfed = False
            if not self.intake.busy():
                if self.intake.done_ok:
                    self.got += 1
                    if self.target in self.seen:
                        self.seen.remove(self.target)
                    log(t, "已收 %d 个" % self.got)
                    self.go("dock" if self.got >= self.CAPACITY else "search")
                else:
                    self.target[3] += 1
                    self.go("search")

        elif self.st == "evade":
            # 退到【位姿真的退出来了】才算完，不是退够时间就算完。
            # 顶死时轮子空转、按时间算根本没脱离 —— 上一版就在这里反复循环。
            if not self.entered:
                self.entered = True
                self.p0 = self.loc.pose()[:2]
                self.evades = getattr(self, "evades", 0) + 1
                log(t, "脱离第 %d 次：先倒退 140 mm，再转开" % self.evades)
            x0, z0, _ = self.loc.pose()
            moved = math.hypot(x0 - self.p0[0], z0 - self.p0[1])
            if moved < 0.14 and t - self.t0 < 3.0:
                h.drive(-0.14, 0.0, 0.0)
            elif t - self.t0 < 3.0 + math.pi / 2 / self.W_TURN + 0.6:
                h.drive(0.0, 0.0, self.W_TURN)
            else:
                h.brake()
                if moved < 0.05 and self.evades >= 3:
                    log(t, "连退 3 次都没脱离（只退了 %.0f mm），把当前目标标为够不着"
                        % (moved * 1000))
                    if self.target is not None:
                        self.target[3] = P.INTAKE_MAX_RETRY
                    self.evades = 0
                log(t, "脱离完成，实际退了 %.0f mm，回到搜索" % (moved * 1000))
                self.go("search")

        elif self.st == "dock":
            # 目标区在角落，斜 45° 顶进去（车宽 347 > 目标区进深 200，必须斜着）
            zx = -P.ARENA_X / 2 + P.TARGET_ZONE[0] / 2
            zz = -P.ARENA_Z / 2 + P.TARGET_ZONE[1] / 2
            ax, az = zx + 0.34, zz + 0.34
            if not self.entered:
                self.entered = True
                self.docked = False
                log(t, "回仓：先到集结点 (%.2f, %.2f)，再斜 45° 顶进角落" % (ax, az))
            if not self.docked:
                if self.drive_to(ax, az, self.V_CRUISE,
                                  tol=0.08) in ("done", "blocked") or t - self.t0 > 40:
                    self.docked = True
                    self.t0 = t
            else:
                if self.face(zx, zz) and (self.loc.wall_clearance() < 0.34 or t - self.t0 > 12):
                    h.brake()
                    log(t, "对接完成，位姿 (%.2f, %.2f, %.0f deg)，sigma=(%.0f,%.0f) mm"
                        % (*self.loc.pose()[:2], math.degrees(self.loc.pose()[2]),
                           self.loc.sigma()[0] * 1000, self.loc.sigma()[1] * 1000))
                    self.go("unload")
                elif self.face(zx, zz):
                    self.drive_to(zx, zz, 0.08, tol=0.02)

        elif self.st == "unload":
            h.brake()
            if not self.entered:
                self.entered = True
                log(t, "卸料：铲板抬起让路，推板推出 %.0f mm" % (P.PUSHER_STROKE * 1000))
            h.servo("scoop", P.SCOOP_LIFT, speed=P.SCOOP_W_MAX)
            h.servo("pusher", P.PUSHER_STROKE, speed=P.PUSHER_V_MAX * 0.6)
            if h.servo_pos("pusher") > P.PUSHER_STROKE * 0.95 or t - self.t0 > 10:
                h.servo("pusher", 0.0, speed=P.PUSHER_V_MAX)
                h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
                if t - self.t0 > 12:
                    self.unloaded += 1
                    self.got = 0
                    log(t, "卸料完毕（第 %d 次），退出目标区继续搜索" % self.unloaded)
                    self.go("search")
        return True

    def front_offset(self):
        return P.PADDLE_PIVOT[0] + P.PADDLE_BLADE_R1

    def next_waypoint(self):
        """弓字形航点。行距 0.60 m 来自相机 1 m 处的横向半宽 0.71 m，留 15% 重叠。"""
        n = self.row
        rows = int((P.ARENA_Z - 0.5) / self.ROW_PITCH) + 1
        zr = -P.ARENA_Z / 2 + 0.28 + (n // 2 % rows) * self.ROW_PITCH
        xr = (P.ARENA_X / 2 - 0.35) if (n % 2 == 0) else (-P.ARENA_X / 2 + 0.35)
        return (xr, min(P.ARENA_Z / 2 - 0.25, zr))


def wrap_pi(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


# ==================================================================== 巡场
class Patrol:
    """只用【三路 ToF + 陀螺 + 编码器】把车开起来，全程没有真值。

    上一版为什么会"横冲直撞"（car.log 逐条对得上）：
      · 每段起步 1.4 s 就把墙顶住（超额定 0.8 s 触发），
      · 然后【被墙卡着原地转】—— 车被顶死转不动，陀螺积不出 90°，
        每个 turn 都跑满 8 s 超时，出来接着往同一面墙撞。
    这一版三条改动：**先倒车脱离再转**、**转不动就再退**、**指令限斜率不再一上来就堵转**。

    传感器能给什么、不能给什么（构型固有，别当 bug 查）：
      · 侧向双 ToF 同侧前后错开 215 mm -> 两读数之差 / 基线 = 相对左墙偏角 = 绝对航向；
      · 后向 ToF 给纵向位置；
      · **没有前向传感器**（HC-SR04 是备用件，终稿 CAD 没有），
        前方余量只能用 场地短边 - 后向读数 - 车头长 保守反推，
        真正撞上只能靠【电机超额定】当碰撞开关 —— 这就是选材清单里微动开关的位置。
    """
    V = 0.22
    V_BACK = 0.14
    TURN_W = 1.2
    MARGIN = 0.28              # 估计车头离墙这么近就提前掉头
    SEG_MAX_M = 1.10           # 一段最多走这么远
    BACK_M = 0.16              # 每次脱离倒这么远
    STALL_TRIP = 0.4           # 超额定这么久就当撞上了
    TURN_STUCK_S = 1.2         # 转这么久没进展就是被卡住

    def __init__(self, hal):
        self.h = hal
        self.st = "calib"
        self.t0 = 0.0
        self.gbias = 0.0
        self._gs, self._gn = 0.0, 0
        self.yaw = 0.0
        self.seg = 0
        self.entered = False
        self.x0 = 0.0
        self.yaw_mark = 0.0
        self.mark_t = 0.0
        self.front_len = P.PADDLE_PIVOT[0] + P.PADDLE_BLADE_R1

    def odo(self):
        a = self.h.wheel_angles()
        return sum(a.values()) / 4.0 * P.WHEEL_R

    def wall_heading(self):
        a, b = self.h.tof("left_front"), self.h.tof("left_rear")
        if a is None or b is None:
            return None
        return math.atan2(a - b, P.TOF_BASELINE)

    def front_clear(self):
        """保守估计车头前方余量。场地短边 2.0 m 打底，宁可早转也不要撞。"""
        rear = self.h.tof("rear")
        if rear is None:
            return None
        return min(P.ARENA_X, P.ARENA_Z) - rear - self.front_len

    def tof_str(self):
        return " ".join(
            "%s=%s" % (k, "超量程" if v is None else "%.0f" % (v * 1000))
            for k, v in ((k, self.h.tof(k)) for k in ("left_front", "left_rear", "rear")))

    def go(self, st):
        self.st = st
        self.t0 = self.h.t
        self.entered = False

    def run(self):
        h, t = self.h, self.h.t
        self.yaw += (h.gyro_yaw_rate() - self.gbias) * h.dt

        if self.st == "calib":
            h.brake()
            if not self.entered:
                self.entered = True
                log(t, "静止标定陀螺零偏（材料说明：JY901S 启动 1000 ms，先等过预热）")
            if h.imu_ready():
                self._gs += h.gyro_yaw_rate()
                self._gn += 1
            if t - self.t0 > 3.0:
                self.gbias = self._gs / max(1, self._gn)
                self.yaw = 0.0
                wh = self.wall_heading()
                log(t, "零偏 %.4f deg/s | ToF %s | 墙面偏角 %s"
                    % (math.degrees(self.gbias), self.tof_str(),
                       "无" if wh is None else "%.1f deg" % math.degrees(wh)))
                self.go("run")

        elif self.st == "run":
            if not self.entered:
                self.entered = True
                self.yaw = 0.0
                self.x0 = self.odo()
                self.seg += 1
                log(t, "第 %d 段直行 %.2f m/s | ToF %s" % (self.seg, self.V, self.tof_str()))
            d = self.odo() - self.x0
            h.drive(self.V, 0.0, max(-1.0, min(1.0, -2.0 * self.yaw)))
            fc = self.front_clear()
            if h.stall_seconds() > self.STALL_TRIP:
                log(t, "撞上了（连续 %.2f s 超额定扭矩，当碰撞开关用）—— 倒车脱离"
                    % h.stall_seconds())
                self.go("backoff")
            elif fc is not None and fc < self.MARGIN:
                log(t, "后向 ToF 推出车头余量 %.0f mm < %.0f mm，提前掉头（没撞）"
                    % (fc * 1000, self.MARGIN * 1000))
                self.go("backoff")
            elif d > self.SEG_MAX_M:
                log(t, "本段已走 %.2f m，掉头" % d)
                self.go("backoff")
            elif t - self.t0 > 25.0:
                log(t, "本段跑满 25 s（可能在原地打滑），掉头")
                self.go("backoff")

        elif self.st == "backoff":
            if not self.entered:
                self.entered = True
                self.x0 = self.odo()
                log(t, "倒车 %.0f mm 脱离（被墙顶着是转不动的，上一版就死在这）"
                    % (self.BACK_M * 1000))
            h.drive(-self.V_BACK, 0.0, 0.0)
            if self.x0 - self.odo() > self.BACK_M or t - self.t0 > 3.0:
                h.brake()
                self.go("turn")

        elif self.st == "turn":
            if not self.entered:
                self.entered = True
                self.yaw = 0.0
                self.yaw_mark = 0.0
                self.mark_t = t
                log(t, "原地左转 90 度（麦轮平移与旋转不同时发）")
            h.drive(0.0, 0.0, self.TURN_W)
            if abs(self.yaw - self.yaw_mark) > math.radians(5):
                self.yaw_mark = self.yaw
                self.mark_t = t
            if self.yaw > math.pi / 2:
                h.brake()
                log(t, "转到 %.1f deg，继续" % math.degrees(self.yaw))
                self.go("run")
            elif t - self.mark_t > self.TURN_STUCK_S:
                log(t, "⚠ 转了 %.1f s 才 %.1f deg —— 判定被卡住，再退一次"
                    % (t - self.t0, math.degrees(self.yaw)))
                h.brake()
                self.go("backoff")

        return True


# ==================================================================== 底盘标定
class DriveCal:
    """按【真实额定】电机重测底盘特性。上一版世界文件给的 maxTorque 0.50 N·m
    比实物堵转还大 3 倍，'动力不是瓶颈'那个结论是在假电机上得出的。"""

    SEGS = [("直行 100%", (1, 0, 0), 3.0), ("直行 50%", (0.5, 0, 0), 3.0),
            ("横移左 100%", (0, 1, 0), 3.0), ("原地左转", (0, 0, 1), 3.0)]

    def __init__(self, hal):
        self.h = hal
        self.i = 0
        self.t0 = 0.0
        self.x0 = 0.0
        self.vmax = 0.0
        self.entered = False

    def odo(self):
        a = self.h.wheel_angles()
        return sum(a.values()) / 4.0 * P.WHEEL_R

    def run(self):
        h, t = self.h, self.h.t
        if self.i >= len(self.SEGS):
            h.brake()
            if not self.entered:
                self.entered = True
                log(t, h.report())
            return t - self.t0 < 3.0
        name, (a, b, c), dur = self.SEGS[self.i]
        if t - self.t0 > dur + 1.0:
            log(t, "%-12s 位移 %.3f m  峰值轮速 %.2f rad/s (%.0f%% 空载)"
                % (name, self.odo() - self.x0, self.vmax, 100 * self.vmax / P.MOTOR_NOLOAD_W))
            self.i += 1
            self.t0 = t
            self.x0 = self.odo()
            self.vmax = 0.0
            h.brake()
            return True
        if t - self.t0 < dur:
            h.set_wheel_duty({w: a * 1.0 + b * s2 + c * s3
                              for w, s2, s3 in (("front left", +1, -1), ("front right", -1, +1),
                                                ("rear left", -1, -1), ("rear right", +1, +1))})
            self.vmax = max(self.vmax, max(abs(v) for v in h.wheel_rates().values()))
        else:
            h.brake()
        return True


# ==================================================================== main
def main():
    robot = Robot()
    hal = CarHAL(robot, seed=int(os.environ.get("SEED", "1")))
    log(0.0, "MODE=%s  控制周期 %d ms" % (MODE, CONTROL_MS))
    log(0.0, "TUNABLES: 电机 空载%.2f rad/s 堵转%.4f 额定%.4f N·m | 舵机 堵转%.4f 额定%.4f | "
             "叶尖速上限 %.2f rad/s | 推板 %.0f mm"
        % (P.MOTOR_NOLOAD_W, P.MOTOR_STALL_NM, P.MOTOR_RATED_NM,
           P.SERVO_STALL_NM, P.SERVO_RATED_NM, P.PADDLE_W_MAX, P.PUSHER_STROKE * 1000))
    task = {"auto": Auto, "patrol": Patrol, "rig": Rig, "drivecal": DriveCal}.get(MODE)
    if task is None:
        log(0.0, "未知 MODE=%s（支持 auto / patrol / rig / drivecal）" % MODE)
        return
    task = task(hal)
    nxt = 0.0
    while hal.step():
        if hal.t >= nxt:
            nxt = hal.t + HEARTBEAT_S
            status(getattr(task, "st", MODE), hal.t)
            rates = hal.wheel_rates()
            odo = sum(hal.wheel_angles().values()) / 4 * P.WHEEL_R
            log(hal.t, "心跳 state=%-6s 里程=%7.3f m 轮速=[%s] rad/s 峰值扭矩=%.4f N·m (%.0f%%额定)"
                % (getattr(task, "st", MODE), odo,
                   " ".join("%5.2f" % rates[w] for w in ("front left", "front right",
                                                         "rear left", "rear right")),
                   hal.mon["wheel"].peak, 100 * hal.mon["wheel"].peak / P.MOTOR_RATED_NM)
                + "  超额定累计 %.1f s" % hal.mon["wheel"].over_s)
        hal.draw_hud(getattr(task, "st", MODE))
        if not task.run():
            break
    print(hal.report())
    sys.stdout.flush()


if __name__ == "__main__":
    main()
