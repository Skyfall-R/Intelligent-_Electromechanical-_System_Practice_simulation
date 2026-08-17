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

MODE = os.environ.get("MODE", "patrol")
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
    task = {"patrol": Patrol, "rig": Rig, "drivecal": DriveCal}.get(MODE)
    if task is None:
        log(0.0, "未知 MODE=%s（现在支持 patrol / rig / drivecal）" % MODE)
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
