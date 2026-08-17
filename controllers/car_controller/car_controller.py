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
    """任务流程（按你定的顺序）：
        开机自检 -> 原地扫视一圈（同时把位姿收敛 + 建物块地图）
        -> 逐个收集 -> 看不到料了就换个观察点再扫一圈
        -> 收满 / 时间过半 / 清场 -> 驶上目标区卸货

    【为什么"原地转一圈"同时解决定位和搜索】
    转一圈的过程里，三路 ToF 会依次打到不同的墙面，EKF 拿到的是【多方向约束】，
    协方差收敛得比直线走快得多；同一时间相机把 1.34 m 半径内的地面全扫一遍。
    两件事共用一个动作，比"先走弓字形再定位"省一半时间。

    【两个扫视点就能覆盖全场】(-0.65,0) 与 (+0.65,0)：
    全场任意点到最近扫视点最远 1.31 m < 相机地面远端 1.34 m（已校核）。

    【计数】相机分得清红/黄，但【分不清是不是同一个】——没有唯一标记。
    所以计数不是"数车厢里有几个"，而是【地图记账】：
    看到过的物块按世界坐标去重进地图，收走一个就标 done，收了几个 = done 的条数。
    这个数会因位姿漂移或重复检测出错，所以它只用来决定"要不要继续找"，
    "该回仓了"仍然由【时间过半】和【收满】两个不依赖计数的条件兜底
    （选材清单第六节的分工，保留）。
    """
    V_CRUISE = 0.22
    V_APPROACH = 0.10
    W_TURN = 0.8
    W_LEAD = 0.6                  # 边走边拧车头时的角速度上限（不停车转向）
    W_SCAN = 0.35                 # 扫视转速：慢到相机不糊、EKF 跟得上
    WALL_KEEP = P.WALL_KEEP
    JAM_S = 6.0
    JAM_MM = 0.030
    JAM_TOF_M = 0.020             # ToF 读数变化超过它就算车真的动了（噪声 ~5 mm）
    # 车厢容量。**上一版写 5 是我按"排成一条线"估的，错了**：
    # 储物仓净空 110(宽) x 211(长) x 67(高) mm = 23200 mm² 地板。
    # 25 mm 立方横排能放 4 个、纵向 8 排；Ø30 圆柱横排 3 个、纵向 7 排。
    # 就算乱堆不排队，10 个物块占地也只有 23200 mm² 的四成左右。
    # 所以整局 10 个【一趟装得下，不需要中途回仓卸货】。
    # 这里仍留一个数而不是写死无穷：万一实测发现堆叠会挡住推板，改这一个数就行。
    CAPACITY = 12
    DOCK_AT_S = 300.0
    MATCH_S = 600.0               # 比赛时长是【规则给的常数】，不是传感器输入，可以写死
    RESERVE_S = 70.0              # 留给"横穿全场 + 对接 + 卸料"的余量（走查实测 49+30 s）
    SENTRY_S = 45.0               # 清场后每隔这么久复查一轮
    RELOC_REJ = 0.85              # ToF 新息被打掉的比例超过它
    RELOC_S = 4.0                 # 且持续这么久 -> 判位姿发散，重新全局定位
    RELOC_STEP_C = 150            # 粗搜每个控制周期算多少个候选（摊开，别卡住主循环）
    RELOC_STEP_F = 60
    SCAN_SPOTS = ((-0.65, 0.0), (0.65, 0.0))

    def __init__(self, hal):
        self.h = hal
        self.loc = Localizer()
        self.eye = Vision(hal)
        self.intake = Intake(hal, log)
        self.st, self.t0, self.entered = "boot", 0.0, False
        self.gbias = 0.0
        self._gs = self._gn = 0
        self.map = []                 # [kind, x, z, tries, status]  status: todo/done/unreachable
        self.target = None
        self.spot = 0
        self.scan_yaw = 0.0
        self.got = 0                  # 车上现有（估计）
        self.collected = 0            # 整局累计收走（估计）
        self.unloaded = 0
        self.final_scan_done = False
        self._vfed = False
        self._pushed = False
        self._rej_s = 0.0

    # ------------------------------------------------------------ 基础
    def go(self, st):
        self.st, self.t0, self.entered = st, self.h.t, False
        # 看门狗跟着状态一起清零：上一个状态是不是在动，与下一个状态无关。
        self._jraw, self._jt = None, self.h.t
        if hasattr(self, "_jraw"):
            del self._jraw

    def step_pose(self):
        vx, vy, _ = self.h.body_velocity()
        self.loc.predict(vx, vy, self.h.gyro_yaw_rate() - self.gbias, self.h.dt)
        for k in ("left_front", "left_rear", "rear"):
            self.loc.update(k, self.h.tof(k))

    def see(self):
        if abs(self.h.gyro_yaw_rate() - self.gbias) > 0.6:
            return                      # 转太快，图像与位姿不同时刻
        det = self.eye.detect()
        if det is None:
            return
        for kind, bx, bz, npx, d in det:
            wx, wz = self.loc.to_world(bx, bz)
            if abs(wx) > P.ARENA_X / 2 - 0.03 or abs(wz) > P.ARENA_Z / 2 - 0.03:
                continue
            hit = None
            for m in self.map:
                if math.hypot(m[1] - wx, m[2] - wz) < 0.11:
                    hit = m
                    break
            if hit is None:
                self.map.append([kind, wx, wz, 0, "todo"])
                log(self.h.t, "视觉新增 %s (%.2f, %.2f) 距车 %.2f m —— 地图共 %d 个（待收 %d）"
                    % (kind, wx, wz, d, len(self.map), self.n_todo()))
            elif hit[4] == "todo":
                hit[1] = 0.7 * hit[1] + 0.3 * wx
                hit[2] = 0.7 * hit[2] + 0.3 * wz

    def n_todo(self):
        return sum(1 for m in self.map if m[4] == "todo")

    def pick(self):
        x, z, _ = self.loc.pose()
        best, bs = None, -1e9
        for m in self.map:
            if m[4] != "todo":
                continue
            if (P.ARENA_X / 2 - abs(m[1]) < 0.12) or (P.ARENA_Z / 2 - abs(m[2]) < 0.12):
                continue
            s = (3.0 if m[0] == "red" else 2.0) - 1.2 * math.hypot(m[1] - x, m[2] - z) - 2.0 * m[3]
            if s > bs:
                bs, best = s, m
        return best

    # ------------------------------------------------------------ 运动基元
    def drive_to(self, tx, tz, v, tol=0.05, face=True):
        """连续行进，**全程不停车转向**。

        麦轮是全向的：沿"车 -> 目标"那条直线【直接平移过去】，同时把车头拧正，
        速度一次都不归零。角度偏得多时 vy 分量大，看起来就是斜着过去；
        角度拧正的过程中 vy 自然退到 0，最后一段变成纯前进 —— 一条连续曲线。

        上一版是"航向误差 > 20° 就原地转、否则才走"：每接近一个物块要停一次、
        转一次、再起步一次。除了难看，**起停本身就是超额定扭矩的主要来源**
        （加限斜率之前，每次起步都把占空比打满、顶到 100% 堵转扭矩）。

        代价要说清楚：平移和旋转同时给，麦轮的各向异性摩擦会吃掉一部分合成速度。
        吃掉多少由 MODE=drivecal 的"直行0.16+转0.20"那一段量，量完再决定
        要不要把 W_LEAD 压小。现在这个 0.6 rad/s 是保守值，不是实测值。
        """
        x, z, th = self.loc.pose()
        d = math.hypot(tx - x, tz - z)
        if d < tol:
            self.h.brake()
            return "done"
        bx, bz = self.loc.to_body(tx, tz)          # 目标在车体系
        phi = math.atan2(-bz, bx)                  # 运动方向（车体 +Y = 车体 -Z）
        err = wrap_pi(math.atan2(-(tz - z), tx - x) - th)
        clear = self.loc.wall_clearance(phi)       # 【按运动方向】算余量，不是按车头
        if clear < self.WALL_KEEP:
            self.h.brake()
            return "blocked"
        sp = min(v, 0.9 * d + 0.04, max(0.03, (clear - self.WALL_KEEP) * 1.2))
        w = max(-self.W_LEAD, min(self.W_LEAD, 1.8 * err)) if face else 0.0
        self.h.drive(sp * math.cos(phi), sp * math.sin(phi), w)
        return "moving"

    # ------------------------------------------------------------ 主循环
    def run(self):
        h, t = self.h, self.h.t
        if self.st != "boot":
            self.step_pose()

        # 卡死看门狗。**判据不能用 EKF 位姿** —— 位姿本身可能是错的（车顶在墙上不动、
        # 麦轮在滑、编码器照报速度，EKF 就会"看起来一直在前进"），
        # 用它判卡死等于自己骗自己。改用三路 ToF 原始读数 + 陀螺：
        # 任何平移都至少会改变其中一路（两路侧向 + 一路后向），任何转动都会被陀螺看到。
        raw = [h.tof(k) for k in ("left_front", "left_rear", "rear")]
        gz = abs(h.gyro_yaw_rate() - self.gbias)
        if not hasattr(self, "_jraw"):
            self._jraw, self._jt = raw, t
        moved = gz > 0.15 or any(
            (a is None) != (b is None) or (a is not None and b is not None
                                           and abs(a - b) > self.JAM_TOF_M)
            for a, b in zip(raw, self._jraw))
        if moved:
            self._jraw, self._jt = raw, t
        if not moved and t - self._jt > self.JAM_S and self.st not in (
                "evade", "intake", "unload", "boot", "sentry", "plan", "relocate"):
            log(t, "三路 ToF 与陀螺 %.0f s 都没变（车真的没动），强制脱离" % self.JAM_S)
            self._jt = t
            self.go("evade")
            return True

        # ---------------- 位姿发散检测 ----------------
        # 【为什么需要这一条】矩形场地 + 两路侧向 + 一路后向，EKF 有可能收敛到
        # "镜像解"（位置关于场心点对称、航向差 180°）。一旦落进去，每一路新息都超门限
        # 被丢弃，**本来防打到物块的门限反而把 EKF 自锁在错误解上，再也拉不回来**。
        # 离线走查 SEED=3 就出过一次：定位误差 2.78 m、航向差 179.9°，地图里 13 条鬼影。
        # 这种错在实机上就是开去错误的角落卸货，必须独立检测、独立恢复。
        if self.st not in ("boot", "relocate", "intake", "unload") \
                and self.loc.reject_rate() > self.RELOC_REJ:
            self._rej_s += h.dt
            if self._rej_s > self.RELOC_S:
                self._rej_s = 0.0
                log(t, "ToF 新息连续 %.0f s 有 %.0f%% 被门限打掉 —— 位姿假设已经不成立"
                    % (self.RELOC_S, 100 * self.loc.reject_rate()))
                self.go("relocate")
                return True
        else:
            self._rej_s = 0.0

        # ---------------- ①-定位 重新全局定位 ----------------
        if self.st == "relocate":
            if not self.entered:
                self.entered = True
                self.rl_phase, self.rl_yaw, self.rl_next = "turn", 0.0, 0.0
                self.rl_samples, self.rl_i = [], 0
                self.rl_best = (1e9, None)
                log(t, "①-定位 重新全局定位：原地慢转一圈采样，再在全场网格里搜"
                       "【最能解释这一串读数】的位姿。这一步不依赖任何先验，"
                       "所以镜像解也能纠回来。")
            if self.rl_phase == "turn":
                h.drive(0.0, 0.0, self.W_SCAN)
                self.rl_yaw += (h.gyro_yaw_rate() - self.gbias) * h.dt
                if self.rl_yaw >= self.rl_next:
                    self.rl_next += math.radians(15)
                    self.rl_samples.append(
                        (self.rl_yaw, {k: h.tof(k) for k in ("left_front", "left_rear", "rear")}))
                if self.rl_yaw > 2 * math.pi or t - self.t0 > 2 * math.pi / self.W_SCAN + 12:
                    h.brake()
                    self.rl_cand = [(x, z, th)
                                    for x in _frange(-1.35, 1.351, 0.15)
                                    for z in _frange(-0.85, 0.851, 0.15)
                                    for th in _frange(0.0, 2 * math.pi - 1e-6, math.radians(15))]
                    self.rl_i, self.rl_phase = 0, "coarse"
                    log(t, "采样 %d 组，开始粗搜 %d 个候选位姿"
                        % (len(self.rl_samples), len(self.rl_cand)))
                return True
            h.brake()
            sub = self.rl_samples[::4] if self.rl_phase == "coarse" else self.rl_samples
            n = self.RELOC_STEP_C if self.rl_phase == "coarse" else self.RELOC_STEP_F
            for c in self.rl_cand[self.rl_i:self.rl_i + n]:
                e = self.loc.fit_error(c, sub)
                if e < self.rl_best[0]:
                    self.rl_best = (e, c)
            self.rl_i += n
            if self.rl_i < len(self.rl_cand):
                return True
            bx, bz, bth = self.rl_best[1]
            if self.rl_phase == "coarse":
                self.rl_cand = [(bx + dx, bz + dz, bth + dt_)
                                for dx in _frange(-0.15, 0.151, 0.03)
                                for dz in _frange(-0.15, 0.151, 0.03)
                                for dt_ in _frange(-math.radians(15), math.radians(15.1),
                                                   math.radians(3))]
                self.rl_i, self.rl_phase = 0, "fine"
                self.rl_best = (1e9, None)
                log(t, "粗搜落在 (%.2f, %.2f, %.0f°)，细搜 %d 个"
                    % (bx, bz, math.degrees(bth), len(self.rl_cand)))
                return True
            # 细搜完成：把 EKF 重置过去。注意采样是"起转时刻的位姿 + 相对转角"，
            # 转完一圈后车头回到起转方向，所以 th0 就是当前航向。
            old = self.loc.pose()
            self.loc.reset_to(bx, bz, bth)
            log(t, "重定位完成：(%.2f, %.2f, %.0f°) 残差 %.4f m²；"
                   "与原估计差 %.0f mm / %.0f°"
                % (bx, bz, math.degrees(bth), self.rl_best[0],
                   1000 * math.hypot(bx - old[0], bz - old[1]),
                   abs(math.degrees(wrap_pi(bth - old[2])))))
            # 地图是用错位姿反投影出来的，整张作废重建 —— 留着比没有更糟
            if self.map:
                log(t, "地图 %d 条全部作废（都是按错位姿反投影出来的），清空重扫" % len(self.map))
                self.map = []
            self.spot, self.final_scan_done = 0, False
            self.go("scan")
            return True

        # ---------------- 开机自检 ----------------
        if self.st == "boot":
            h.brake()
            if not self.entered:
                self.entered = True
                log(t, "①-1 开机自检：等 IMU 预热 %.0f s（材料说明给的启动时间），静止标定零偏"
                    % P.IMU_WARMUP_S)
            if h.imu_ready():
                self._gs += h.gyro_yaw_rate()
                self._gn += 1
            if t - self.t0 > 3.0:
                self.gbias = self._gs / max(1, self._gn)
                log(t, "零偏 %.4f deg/s | ToF %s | 起点位姿 (%.2f, %.2f, %.0f°) sigma=(%.0f,%.0f)mm"
                    % (math.degrees(self.gbias),
                       " ".join("%s=%s" % (k, "超量程" if h.tof(k) is None else "%.0f" % (h.tof(k) * 1000))
                                for k in ("left_front", "left_rear", "rear")),
                       *self.loc.pose()[:2], math.degrees(self.loc.pose()[2]),
                       self.loc.sigma()[0] * 1000, self.loc.sigma()[1] * 1000))
                self.go("scan")
            return True

        self.see()

        # ---------------- 原地扫视一圈 ----------------
        if self.st == "scan":
            if not self.entered:
                self.entered = True
                self.scan_yaw = 0.0
                self._s0 = self.loc.pose()[2]
                self._sig0 = self.loc.sigma()
                log(t, "①-2 / ②-1 原地扫视一圈（定位收敛 + 识别物块，一个动作两件事）（%.2f rad/s，约 %.0f s）：定位收敛 + 建物块地图"
                    % (self.W_SCAN, 2 * math.pi / self.W_SCAN))
            h.drive(0.0, 0.0, self.W_SCAN)
            self.scan_yaw += (h.gyro_yaw_rate() - self.gbias) * h.dt
            if self.scan_yaw > 2 * math.pi or t - self.t0 > 2 * math.pi / self.W_SCAN + 12:
                h.brake()
                s = self.loc.sigma()
                log(t, "扫视完成：地图 %d 个（待收 %d），位姿 sigma %.0f->%.0f mm / %.1f->%.1f°"
                    % (len(self.map), self.n_todo(), self._sig0[0] * 1000, s[0] * 1000,
                       math.degrees(self._sig0[2]), math.degrees(s[2])))
                self.go("plan")

        # ---------------- 决策 ----------------
        elif self.st == "plan":
            h.brake()
            if self.got >= self.CAPACITY:
                log(t, "车上估计已有 %d 个（容量 %d），回仓卸货" % (self.got, self.CAPACITY))
                self.go("dock")
            elif t > self.DOCK_AT_S and self.unloaded == 0 and self.got > 0:
                log(t, "比赛过半且车上有料，先回仓卸一次（不依赖计数的兜底）")
                self.go("dock")
            elif t > self.MATCH_S - self.RESERVE_S and self.got > 0:
                log(t, "只剩 %.0f s，够回仓不够再收一个了，收手回仓" % (self.MATCH_S - t))
                self.go("dock")
            else:
                tgt = self.pick()
                if tgt is not None:
                    self.target = tgt
                    log(t, "②-2 选定 %s (%.2f, %.2f)，待收 %d 个" % (tgt[0], tgt[1], tgt[2], self.n_todo()))
                    self.go("approach")
                elif self.spot < len(self.SCAN_SPOTS):
                    log(t, "③ 看不到料了，去第 %d 个观察点再扫一圈找遗漏" % (self.spot + 1))
                    self.go("goto_spot")
                elif not self.final_scan_done:
                    self.final_scan_done = True
                    log(t, "③ 收尾扫视：原地再转一圈确认有没有遗漏")
                    self.go("scan")
                elif self.got > 0:
                    log(t, "④ 清场确认，导航到目标区卸货收尾（累计收走估计 %d 个）" % self.collected)
                    self.go("dock")
                else:
                    self.go("sentry")

        elif self.st == "goto_spot":
            sp = self.SCAN_SPOTS[self.spot]
            if not self.entered:
                self.entered = True
                log(t, "前往观察点 (%.2f, %.2f)" % sp)
            r = self.drive_to(sp[0], sp[1], self.V_CRUISE, tol=0.12)
            if r in ("done", "blocked") or t - self.t0 > 40:
                self.spot += 1
                h.brake()
                self.go("scan")

        # ---------------- 接近 / 进料 ----------------
        elif self.st == "approach":
            h.servo("paddle", self.intake.park_angle(), speed=P.PADDLE_W_MAX)
            m = self.target
            x, z, _ = self.loc.pose()
            d = math.hypot(m[1] - x, m[2] - z)
            if not self.entered:
                self.entered = True
                log(t, "②-2 导航至物块前 %s：%.2f m -> 连续行进到甜点 %.3f m" % (m[0], d, P.INTAKE_DOCK_X))
            if h.stall_seconds() > 0.4:
                log(t, "接近途中顶住，脱离")
                self.go("evade")
            elif d <= P.INTAKE_DOCK_X or t - self.t0 > 25:
                h.brake()
                log(t, "到位：物块在车体 x=%.3f m" % d)
                self.go("intake")
            elif self.drive_to(m[1], m[2], self.V_APPROACH if d < 0.5 else self.V_CRUISE,
                               tol=P.INTAKE_DOCK_X) == "blocked":
                log(t, "够不着（墙距 %.0f mm），标记为 unreachable" % (self.loc.wall_clearance() * 1000))
                m[4] = "unreachable"
                self.go("plan")

        elif self.st == "intake":
            h.brake()
            if not self.entered:
                self.entered = True
                self.intake.start()
            self.intake.run()
            if self.intake.st == "verify" and not self._vfed:
                # ⚠ 这一步【只有真拿到相机帧才算数】。上一版把 _vfed 置 True 放在
                # detect() 之前，如果这一步正好没有新帧（相机 32 ms 一帧、控制 12 ms 一步，
                # 三步里有两步拿不到），vision_gone 就永远是 None，
                # intake 的 verify 会一直等下去 —— 实测整局 600 s 里有 635 s 卡在这儿一动不动。
                det = self.eye.detect()
                if det is not None:
                    self._vfed = True
                    near = [q for q in det if q[4] < 0.35]
                    self.intake.vision_gone = (len(near) == 0)
                    log(t, "视觉复核：车头 0.35 m 内 %d 个色块 -> %s"
                        % (len(near), "已收进去" if not near else "还在原地"))
            if self.intake.st != "verify":
                self._vfed = False
            if t - self.t0 > 40.0 and self.intake.busy():
                log(t, "进料 40 s 还没收尾（多半是复核帧一直没等到），强制判失败并继续")
                self.intake.vision_gone = False
                self.intake.st = "fail"
            if not self.intake.busy():
                if self.intake.done_ok:
                    self.got += 1
                    self.collected += 1
                    self.target[4] = "done"
                    dup = 0
                    for m in self.map:
                        if (m is not self.target and m[4] == "todo" and m[0] == self.target[0]
                                and math.hypot(m[1] - self.target[1],
                                               m[2] - self.target[2]) < 0.18):
                            m[4] = "done"       # 同一处的重复条目，别再跑一趟
                            dup += 1
                    log(t, "收到一个（车上 %d，累计 %d，地图待收 %d%s）"
                        % (self.got, self.collected, self.n_todo(),
                           "，顺带合并 %d 条重复" % dup if dup else ""))
                else:
                    self.target[3] += 1
                    if self.target[3] >= P.INTAKE_MAX_RETRY:
                        self.target[4] = "unreachable"
                self.go("plan")

        # ---------------- 清完场后的待命复查 ----------------
        elif self.st == "sentry":
            h.brake()
            if not self.entered:
                self.entered = True
                log(t, "场上看起来已清空、车也空了。**不提前退出**，原地待命，"
                       "每 %.0f s 重新巡视一遍两个观察点复查漏网的" % self.SENTRY_S)
            if self.n_todo() > 0:
                log(t, "待命时又看到料，恢复收集")
                self.go("plan")
            elif t - self.t0 > self.SENTRY_S:
                self.spot = 0                    # 允许再巡一轮观察点
                self.final_scan_done = False
                log(t, "复查：重新巡视观察点")
                self.go("scan")

        elif self.st == "evade":
            if not self.entered:
                self.entered = True
                self.p0 = self.loc.pose()[:2]
            moved = math.hypot(self.loc.pose()[0] - self.p0[0], self.loc.pose()[1] - self.p0[1])
            if moved < 0.14 and t - self.t0 < 3.0:
                h.drive(-0.14, 0.0, 0.0)
            elif t - self.t0 < 3.0 + math.pi / 2 / self.W_TURN + 0.6:
                h.drive(0.0, 0.0, self.W_TURN)
            else:
                h.brake()
                log(t, "脱离完成（退了 %.0f mm）" % (moved * 1000))
                self.go("plan")

        # ---------------- 卸货 ----------------
        elif self.st == "dock":
            zx = -P.ARENA_X / 2 + P.TARGET_ZONE[0] / 2
            zz = -P.ARENA_Z / 2 + P.TARGET_ZONE[1] / 2
            ax, az = zx + 0.34, zz + 0.34
            if not self.entered:
                self.entered = True
                self.docked = False
                self._pushed = False
                log(t, "④-1 回仓对准：集结点 (%.2f, %.2f) -> 斜 45° 顶进角落" % (ax, az))
            if not self.docked:
                if self.drive_to(ax, az, self.V_CRUISE, tol=0.08) in ("done", "blocked") \
                        or t - self.t0 > 40:
                    self.docked = True
                    self.t0 = t
            else:
                err = wrap_pi(math.atan2(-(zz - self.loc.pose()[1]), zx - self.loc.pose()[0])
                              - self.loc.pose()[2])
                if abs(err) > math.radians(4):
                    h.drive(0.0, 0.0, max(-self.W_TURN, min(self.W_TURN, 2.2 * err)))
                elif self.loc.wall_clearance() > 0.36 and t - self.t0 < 15:
                    h.drive(0.08, 0.0, 0.0)
                else:
                    h.brake()
                    log(t, "对接完成 (%.2f, %.2f, %.0f°) sigma=(%.0f,%.0f)mm"
                        % (*self.loc.pose()[:2], math.degrees(self.loc.pose()[2]),
                           self.loc.sigma()[0] * 1000, self.loc.sigma()[1] * 1000))
                    self.go("unload")

        elif self.st == "unload":
            h.brake()
            op = self.intake.open_angle()
            if not self.entered:
                self.entered = True
                log(t, "④-3 拨轮转到开口位（叶尖抬到 82 mm，让开出料通道）+ 铲板抬起")
            # 【为什么必须先开口】停放角 -60° 时叶尖离地只有 10.2 mm、在车前 x=0.256，
            # 物块 25~30 mm 高，推板一推正好撞在叶片上。转到 0° 抬到 81.7 mm 才推得出去。
            h.servo("paddle", op, speed=P.PADDLE_W_MAX)
            h.servo("scoop", P.SCOOP_LIFT, speed=P.SCOOP_W_MAX)
            opened = abs(h.servo_pos("paddle") - op) < math.radians(6)
            if not self._pushed and (opened or t - self.t0 > 4.0):
                self._pushed = True
                self.t0 = t
                log(t, "④-4 舱口%s，推板推出 %.0f mm"
                    % ("已全开" if opened else "未确认到位（超时，仍尝试）",
                       P.PUSHER_STROKE * 1000))
            if self._pushed:
                h.servo("pusher", P.PUSHER_STROKE, speed=P.PUSHER_V_MAX * 0.6)
                if t - self.t0 > 6:
                    # 复位：推板收回、铲板落下、拨轮回停放角（不然下一趟叶片伸在外面撞墙）
                    h.servo("pusher", 0.0, speed=P.PUSHER_V_MAX)
                    h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
                    h.servo("paddle", self.intake.park_angle(), speed=P.PADDLE_W_MAX)
                if t - self.t0 > 10:
                    self.unloaded += 1
                    log(t, "卸料完毕（第 %d 次），机构已复位，车上计数清零，继续"
                        % self.unloaded)
                    self.got = 0
                    self.go("plan")
        return True


def _frange(a, b, step):
    out, v = [], a
    while v < b:
        out.append(v)
        v += step
    return out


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
    """底盘特性标定。**"电机算法要仔细调试"这句话得先有数据，才轮到改增益。**

    测四件事，每件都对应一个明确的决策：

      1) 稳态增益  指令 v -> 实际 v。差一截说明速度环权限不够，或摩擦把它吃了。
                   决定：KP_W / KI_W 往哪调、各挡速度上限设多少。
      2) 阶跃响应  上升时间 / 超调 / 稳态误差。
                   决定：增益是欠阻尼(超调大)还是过阻尼(上升慢)。
      3) 打滑      编码器说轮子转了这么多，陀螺/ToF 说车实际只动了这么多。
                   麦轮辊子本来就在滑，这是【构型固有量、不是 bug】；
                   但它决定里程计能不能用、EKF 的过程噪声该给多大。
      4) 额定占用  每段峰值/均值扭矩占额定的百分比、超额定时长、占空比饱和比例。
                   你的硬约束是不许超额定 —— 哪一段超了就压哪一段的速度上限，
                   而不是全局降速把整车拖慢。

    【为什么每段要"去-回"各跑一次】
    只跑正向的话，3 m x 2 m 的场地里跑几段就顶到墙上，后面的数据全是撞墙数据。
    正向测量、反向原速返回，净位移约等于零，起点放哪都能测完整套。
    反向段【不计入统计】，只用来回位。

    【为什么最后一段是"直行 + 微转"】
    drive() 的注释里写着麦轮"平移和旋转不能同时给"，但 Auto 的 drive_to()
    在小角度误差时确实是同时发的（vx 加 |wz|<=0.25）。这段就是去量这个组合
    到底掉多少效率 —— 掉得多就把 drive_to 改成"先转正再走"。
    """

    HOME_XZ = (0.0, 0.0)          # 开测前先摆到场地中央
    HOME_TH = 0.0                 # 车头对着长边（3 m 方向），给 0.30 m/s 那段留够跑道
    SETUP_CAP_S = 45.0
    SETTLE = 1.0                  # 前 1 s 是限斜率爬坡段，不计入稳态统计
    WINDOW = 2.0                  # 之后 2 s 作为稳态窗口
    DUR = SETTLE + WINDOW
    SEGS = [
        ("直行 0.10", 0.10, 0.0, 0.0),
        ("直行 0.16", 0.16, 0.0, 0.0),
        ("直行 0.22", 0.22, 0.0, 0.0),
        ("直行 0.30", 0.30, 0.0, 0.0),
        ("横移 0.10", 0.0, 0.10, 0.0),
        ("横移 0.16", 0.0, 0.16, 0.0),
        ("自转 0.35", 0.0, 0.0, 0.35),
        ("自转 0.80", 0.0, 0.0, 0.80),
        ("自转 1.20", 0.0, 0.0, 1.20),
        ("直行0.16+转0.20", 0.16, 0.0, 0.20),
    ]

    def __init__(self, hal):
        self.h = hal
        self.loc = Localizer()
        self.i = 0
        self.phase = 0            # 0 = 正向（测量）  1 = 反向（回位，不测）
        self.t0 = 0.0
        self.st = "calib"
        self.entered = False
        self.rows = []
        self.gbias = 0.0
        self._gs, self._gn = 0.0, 0
        self.home = None
        self._seg_reset()

    # ------------------------------------------------------------ 每段清零
    def _seg_reset(self):
        self.enc_w = [0.0, 0.0]   # 编码器在【世界系】积分出的位移
        self.enc_yaw = 0.0        # 编码器正解积分出的转角
        self.gyro_yaw = 0.0       # 陀螺积分出的转角（与编码器无关，用来算旋转打滑）
        self.acc = [0.0, 0.0, 0.0, 0.0]      # 均值累加：bvx, bvy, gz(对地), bwz(轮速环)
        self.n = 0
        self.tq_peak = 0.0
        self.tq_sum = 0.0
        self.tq_n = 0
        self.over_s = 0.0
        self.sat_s = 0.0
        self.vpeak = 0.0
        self.rise = None
        self.armed = False        # 速度先掉到指令的一半以下，才开始算上升时间/超调
        self.tof0 = None          # 稳态窗口起点的三路 ToF 原始读数
        self.snap = None          # 稳态窗口终点的快照（ToF / EKF / 编码器积分）
        self.p_start = None
        self.t_win = None
        self.t_end = None
        self.trunc = False

    # ------------------------------------------------------------ 布场
    def _setup(self):
        """把车摆到场地中央、车头对准长边再开测。

        为什么非做不可：裁判给的起点是 (%.2f, %.2f) 朝 %.0f deg，
        沿车头到墙只有不到 0.8 m，而 0.30 m/s 那段光正向就要跑 0.83 m。
        不先布场，后面几段全是"顶着墙测出来的"，数据没法看
        （离线走查里 10 段被截断了 4 段，就是漏了这一步）。
        """
        h = self.h
        x, z, th = self.loc.x, self.loc.z, self.loc.th
        d = math.hypot(self.HOME_XZ[0] - x, self.HOME_XZ[1] - z)
        if d > 0.08 and not getattr(self, "_placed", False):
            err = wrap_pi(math.atan2(-(self.HOME_XZ[1] - z), self.HOME_XZ[0] - x) - th)
            if abs(err) > math.radians(12):
                h.drive(0.0, 0.0, max(-0.8, min(0.8, 2.0 * err)))
            else:
                h.drive(min(0.20, 0.6 * d + 0.05), 0.0, max(-0.2, min(0.2, 1.2 * err)))
            return False
        self._placed = True
        err = wrap_pi(self.HOME_TH - th)
        if abs(err) > math.radians(3):
            h.drive(0.0, 0.0, max(-0.8, min(0.8, 2.0 * err)))
            return False
        h.brake()
        return True

    # ------------------------------------------------------------ 主循环
    def run(self):
        h, t = self.h, self.h.t

        # ---- 陀螺零偏静止标定（和 Auto 用的是同一套流程）----
        if self.st == "calib":
            h.brake()
            if h.imu_ready():
                self._gs += h.gyro_yaw_rate()
                self._gn += 1
            if t > 3.0:
                self.gbias = self._gs / max(1, self._gn)
                self.st = "setup"
                self.t0 = t
                log(t, "陀螺零偏 %.4f deg/s；先把车摆到场地中央 (%.2f, %.2f) 且车头朝 +X"
                    % (math.degrees(self.gbias), *self.HOME_XZ))
            return True

        # ---- 布场：摆到中央、车头对长边 ----
        if self.st == "setup":
            bvx, bvy, _ = h.body_velocity()
            gz = h.gyro_yaw_rate() - self.gbias
            self.loc.predict(bvx, bvy, gz, h.dt)
            for k in ("left_front", "left_rear", "rear"):
                self.loc.update(k, h.tof(k))
            if self._setup() or t - self.t0 > self.SETUP_CAP_S:
                h.brake()
                self.st = "run"
                self.t0 = t
                log(t, "布场完毕：位姿 (%.2f, %.2f, %.0f deg)，车头方向余量 %.2f m。"
                       "陀螺零偏 %.4f deg/s；%d 段 x (正向 %.0f s 测量 + 反向 %.0f s 回位)"
                    % (self.loc.x, self.loc.z, math.degrees(self.loc.th),
                       self.loc.wall_clearance(),
                       math.degrees(self.gbias), len(self.SEGS), self.DUR, self.DUR))
                log(t, "%-16s %7s %7s %7s %6s %6s %6s %6s %6s"
                    % ("段", "指令", "轮速环", "对地", "环达成", "打滑", "上升", "超调", "峰扭"))
            return True

        if self.i >= len(self.SEGS):
            h.brake()
            if not self.entered:
                self.entered = True
                self.st = "done"
                self._summary()
            return True          # 测完就原地待命，**不退出**：任何模式都跑满整局，
                                 # 提前退出这条线已经踩过一次，不再踩第二次。

        name, vx, vy, wz = self.SEGS[self.i]
        sign = 1.0 if self.phase == 0 else -1.0
        el = t - self.t0

        # ---- 位姿（正向段要用 EKF 位移当平移真值的替身）----
        bvx, bvy, bwz = h.body_velocity()
        gz = h.gyro_yaw_rate() - self.gbias
        self.loc.predict(bvx, bvy, gz, h.dt)
        self.tof_now = {k: h.tof(k) for k in ("left_front", "left_rear", "rear")}
        for k, v in self.tof_now.items():
            self.loc.update(k, v)

        # 每对段的出发点：反向段要照着它回位，否则限斜率造成的正反不对称
        # 会让车每跑一对就往前净漂 100 mm 上下，跑到第七八段就贴到墙上了。
        if self.phase == 0 and self.home is None:
            self.home = (self.loc.x, self.loc.z)

        rotonly = (vx == 0 and vy == 0)
        back = math.hypot(self.loc.x - self.home[0], self.loc.z - self.home[1]) \
            if self.home else 0.0

        # ---- 正向段：撞墙前主动收（用位姿算余量，不是靠撞）----
        moving_dir = math.atan2(vy, vx) if not rotonly else 0.0
        if self.phase == 0 and not rotonly and el < self.DUR \
                and self.loc.wall_clearance(moving_dir) < P.WALL_KEEP:
            log(t, "%-16s 运动方向墙距只剩 %.0f mm，本段提前收（数据标记为截断）"
                % (name, self.loc.wall_clearance(moving_dir) * 1000))
            self.trunc = True
            h.brake()
            self.t0 = t - self.DUR - 0.5              # 直接跳到收尾
            return True

        # ---- 段结束 ----
        done = el > self.DUR + 0.6
        if self.phase == 1 and not rotonly:
            # 反向段跑到"回到出发点 60 mm 内"为止，最多再多给 4 s
            done = (back < 0.06 and el > 0.5) or el > self.DUR + 4.0
        if done:
            if self.phase == 0:
                self._finish(name, vx, vy, wz)
                self.phase = 1
            else:
                self.phase = 0
                self.i += 1
                self.home = None
            self.t0 = t
            self._seg_reset()
            h.brake()
            return True

        if el > self.DUR and not (self.phase == 1 and not rotonly):
            h.brake()
            return True

        h.drive(sign * vx, sign * vy, sign * wz)

        # ---- 采样（只在正向段）----
        if self.phase == 0:
            c, s = math.cos(self.loc.th), math.sin(self.loc.th)
            self.enc_w[0] += (bvx * c - bvy * s) * h.dt
            self.enc_w[1] += (-bvx * s - bvy * c) * h.dt
            self.enc_yaw += bwz * h.dt
            self.gyro_yaw += gz * h.dt
            tq = max(abs(v) for v in h.wheel_torques().values())
            self.tq_peak = max(self.tq_peak, tq)
            self.tq_sum += tq
            self.tq_n += 1
            if tq > P.MOTOR_RATED_NM:
                self.over_s += h.dt
            if max(abs(v) for v in h.wheel_duty().values()) > 0.995:
                self.sat_s += h.dt
            # 主分量的实际值：平移看合速度，纯自转看角速度
            v_now = abs(bwz) if (vx == 0 and vy == 0) else math.hypot(bvx, bvy)
            cmd = abs(wz) if (vx == 0 and vy == 0) else math.hypot(vx, vy)
            if not self.armed:
                # 上一段刹车后还有余速时不能开始计时，否则"上升 0.01 s、超调 172%"
                # 这种假数会混进结论里（离线走查抓到过）。
                self.armed = v_now < 0.5 * cmd
                self.t_arm = el
            else:
                self.vpeak = max(self.vpeak, v_now)
                if self.rise is None and v_now > 0.9 * cmd:
                    self.rise = el - self.t_arm      # 从真正起步那一刻算起
            if el >= self.SETTLE:
                if self.p_start is None:
                    self.p_start = (self.loc.x, self.loc.z, self.loc.th, self.enc_w[0],
                                    self.enc_w[1], self.enc_yaw, self.gyro_yaw)
                    self.t_win = t
                    self.tof0 = dict(self.tof_now)
                self.acc[0] += bvx
                self.acc[1] += bvy
                self.acc[2] += gz
                self.acc[3] += bwz
                self.n += 1
                self.t_end = t
                self.snap = (dict(self.tof_now), self.loc.x, self.loc.z,
                             self.enc_w[0], self.enc_w[1], self.enc_yaw, self.gyro_yaw)
        return True

    # ------------------------------------------------------------ 一段收尾
    def _finish(self, name, vx, vy, wz):
        rot = (vx == 0 and vy == 0)
        cmd = abs(wz) if rot else math.hypot(vx, vy)
        if not self.n or self.p_start is None or self.t_end is None or self.snap is None:
            log(self.h.t, "%-16s 稳态窗口里一个样本都没采到（多半是提前截断），本段记为无效"
                % name)
            self.rows.append(dict(name=name, cmd=cmd, loop=0.0, ground=0.0, r_loop=0.0,
                                  r_ground=0.0, slip=float("nan"), ref="-", rise=None,
                                  over=0.0, tq_peak=self.tq_peak, tq_mean=0.0,
                                  over_s=self.over_s, sat_s=self.sat_s, d_enc=0.0,
                                  d_ref=0.0, trunc=1, valid=0))
            return
        avx, avy, agz, abwz = (a / self.n for a in self.acc)
        dt_win = max(1e-3, self.t_end - self.t_win)

        # 【两个达成率必须分开看】
        #   loop   = 编码器说车走了多快 -> 速度环干得好不好，调 KP/KI 看这个
        #   ground = 陀螺/ToF 说车实际走了多快 -> 真实运动，规划用这个
        # 麦轮的辊子在滑，两者差多少就是打滑，差值【不是 bug 是构型固有量】。
        tofE, ekfx, ekfz, encx, encz, encyaw, gyroyaw = self.snap
        dir_err = float("nan")
        if rot:
            d_enc = abs(encyaw - self.p_start[5])
            d_ref = abs(gyroyaw - self.p_start[6])
            ref_name = "陀螺"
            loop, ground = abs(abwz), abs(agz)
        else:
            d_enc = math.hypot(encx - self.p_start[3], encz - self.p_start[4])
            d_ekf = math.hypot(ekfx - self.p_start[0], ekfz - self.p_start[1])
            # 【为什么不用 EKF 位移当对地真值】EKF 的预测步用的就是编码器速度，
            # 打滑时它跟着编码器一起错，只有 ToF 修正把它往回拉一点点 ——
            # 离线注入 12% 打滑，EKF 只量出 7%。所以对地位移直接用【原始 ToF 读数差】：
            #   前后运动 -> 后向 ToF（车体 -X）读数增量就是走了多远；
            #   左右横移 -> 侧向 ToF（车体 +Y 就是它们的朝向）读数减量就是走了多远。
            # 这条链路完全不经过编码器，才有资格当参照。
            key = "rear" if abs(vx) >= abs(vy) else "left_front"
            now = tofE.get(key)
            d_tof = (abs(now - self.tof0[key])
                     if (self.tof0 and self.tof0.get(key) is not None and now is not None)
                     else None)
            if abs(wz) > 0.05:
                # 走曲线时 ToF 射线自己在扫，读数差不再等于路程 —— 这条路不能用
                d_ref, ref_name = d_ekf, "EKF(带转动,偏乐观)"
            elif d_tof is None or d_tof < 0.02:
                d_ref, ref_name = d_ekf, "EKF(ToF超量程,偏乐观)"
            else:
                d_ref, ref_name = d_tof, "ToF原始"
            loop, ground = math.hypot(avx, avy), d_ref / dt_win
            # 【辊子方向对不对，看这个】指令让车往 phi 方向走，实际走的是哪个方向？
            # 麦轮的 frictionRotation 若与逆解不匹配，横移会走偏甚至反向。
            # 用 EKF 位移在【车体系】的方向和指令方向比，差 180° 就是符号反了。
            wdx, wdz = ekfx - self.p_start[0], ekfz - self.p_start[1]
            th0 = self.p_start[2]
            c0, s0 = math.cos(th0), math.sin(th0)
            bx_, bz_ = wdx * c0 - wdz * s0, wdx * s0 + wdz * c0
            dir_err = math.degrees(wrap_pi(math.atan2(-bz_, bx_) - math.atan2(vy, vx)))
        slip = 1.0 - d_ref / d_enc if d_enc > 1e-6 else float("nan")

        over = 100.0 * self.vpeak / loop - 100.0 if loop > 1e-6 else 0.0
        tq_mean = self.tq_sum / max(1, self.tq_n)
        row = dict(name=name, cmd=cmd, loop=loop, ground=ground,
                   r_loop=loop / cmd if cmd else 0.0, r_ground=ground / cmd if cmd else 0.0,
                   slip=slip, ref=ref_name, rise=self.rise, over=over,
                   tq_peak=self.tq_peak, tq_mean=tq_mean, over_s=self.over_s,
                   sat_s=self.sat_s, d_enc=d_enc, d_ref=d_ref, trunc=int(self.trunc), valid=1,
                   d_ekf=(d_ekf if not rot else float("nan")),
                   dir_err=(float("nan") if rot else dir_err))
        self.rows.append(row)
        log(self.h.t, "%-16s %7.3f %7.3f %7.3f %5.0f%% %5.0f%% %6s %5.0f%% %5.0f%%%s"
            % (name, cmd, loop, ground, 100 * row["r_loop"], 100 * slip,
               ("%.2fs" % self.rise) if self.rise else "未达标",
               over, 100 * self.tq_peak / P.MOTOR_RATED_NM,
               "  [截断]" if self.trunc else ""))

    # ------------------------------------------------------------ 全局结论
    def _summary(self):
        t = self.h.t
        log(t, "=" * 78)
        log(t, "标定汇总（指令/轮速环/对地/环达成/地达成/打滑/峰扭%额定/均扭%额定/超额定s/饱和s）")
        for r in self.rows:
            log(t, "  %-16s %6.3f %6.3f %6.3f %5.0f%% %5.0f%% %5.0f%%(%s) %5.0f%% %5.0f%% %5.2f %5.2f%s"
                % (r["name"], r["cmd"], r["loop"], r["ground"], 100 * r["r_loop"],
                   100 * r["r_ground"], 100 * r["slip"], r["ref"],
                   100 * r["tq_peak"] / P.MOTOR_RATED_NM, 100 * r["tq_mean"] / P.MOTOR_RATED_NM,
                   r["over_s"], r["sat_s"], "  [无效]" if not r["valid"] else
                   ("  [截断]" if r["trunc"] else "")))
        bads = [r for r in self.rows if r["valid"] and r.get("dir_err") == r.get("dir_err")
                and abs(r["dir_err"]) > 25]
        if bads:
            log(t, "⚠ 这几段【实际走的方向和指令方向对不上】，麦轮辊子方向（frictionRotation）"
                   "多半和逆解不匹配：%s"
                % "、".join("%s 偏 %.0f°" % (r["name"], r["dir_err"]) for r in bads))
        else:
            ok = [r for r in self.rows if r["valid"] and r.get("dir_err") == r.get("dir_err")]
            if ok:
                log(t, "辊子方向校核：直行/横移的实际方向与指令方向最大差 %.0f° —— 匹配。"
                    % max(abs(r["dir_err"]) for r in ok))
        bad = [r["name"] for r in self.rows if not r["valid"]]
        if bad:
            log(t, "⚠ 这些段没测出来，结论里不算数：%s" % "、".join(bad))
        try:
            import csv
            with open(os.path.join(RESULTS, "drivecal.csv"), "w", newline="",
                      encoding="utf-8-sig") as fp:
                w = csv.DictWriter(fp, fieldnames=list(self.rows[0].keys()))
                w.writeheader()
                w.writerows(self.rows)
            log(t, "逐段数据已写 results/drivecal.csv")
        except Exception as e:
            log(t, "写 csv 失败：%s" % e)

        # ---- 把数据翻译成"该怎么改" ----
        log(t, "-" * 78)
        ok_rows = [r for r in self.rows if r["valid"]]
        lin = [r for r in ok_rows if r["name"].startswith("直行") and "转" not in r["name"]]
        rot = [r for r in ok_rows if r["name"].startswith("自转")]
        mix = [r for r in ok_rows if "+转" in r["name"]]
        if lin:
            worst = min(lin, key=lambda r: r["r_loop"])
            if worst["r_loop"] < 0.85:
                log(t, "结论·速度环：直行最差达成率只有 %.0f%%（%s）。"
                       "稳态差这么多是【比例权限不足】，建议 KP_W %.2f -> %.2f 后重测；"
                       "若同时 sat_s>0 说明已经饱和，那就不是增益问题，是速度指令超出电机能力。"
                    % (100 * worst["r_loop"], worst["name"], CarHAL.KP_W, CarHAL.KP_W * 1.6))
            else:
                log(t, "结论·速度环：直行达成率 %.0f%%~%.0f%%，稳态没问题，增益不用动。"
                    % (100 * min(r["r_loop"] for r in lin), 100 * max(r["r_loop"] for r in lin)))
            ov = max(r["over"] for r in lin)
            if ov > 20:
                log(t, "结论·阻尼：直行超调 %.0f%% 偏大，KI_W %.2f -> %.2f 或加大限斜率时间。"
                    % (ov, CarHAL.KI_W, CarHAL.KI_W * 0.6))
            slips = [r["slip"] for r in lin if r["slip"] == r["slip"]]
            if slips:
                log(t, "结论·里程计：直行打滑 %.0f%%~%.0f%%。EKF 平移过程噪声当前按 0.35·|vx| 给，"
                       "%s。" % (100 * min(slips), 100 * max(slips),
                                "量级对得上，不用改" if max(slips) < 0.40
                                else "实测比这个大，应把 localize.py 里 q_lin 的系数提到 %.2f" % (max(slips) * 1.2)))
        if rot:
            r = max(rot, key=lambda q: q["tq_peak"])
            log(t, "结论·自转代价：最费力的一挡 %s 峰值扭矩 %.0f%% 额定、超额定 %.2f s。%s"
                % (r["name"], 100 * r["tq_peak"] / P.MOTOR_RATED_NM, r["over_s"],
                   "在额定内，扫视转速可以按 %.2f rad/s 用。" % r["cmd"] if r["tq_peak"] <= P.MOTOR_RATED_NM
                   else "超额定 —— 扫视/转向的角速度上限必须压到不超额定的那一挡。"))
            ok = [q for q in rot if q["tq_peak"] <= P.MOTOR_RATED_NM]
            log(t, "  不超额定的最高自转速度：%s"
                % ("%.2f rad/s" % max(q["cmd"] for q in ok) if ok else "没有 —— 任何转速都超，得先查摩擦或减速"))
        if mix and lin:
            base = min(lin, key=lambda r: abs(r["cmd"] - 0.16))
            log(t, "结论·平移+旋转合成：单独直行 0.16 达成 %.0f%%，加 0.20 rad/s 自转后达成 %.0f%%。%s"
                % (100 * base["r_loop"], 100 * mix[0]["r_loop"],
                   "掉得不多，drive_to 可以继续边走边修向。" if mix[0]["r_loop"] > 0.8 * base["r_loop"]
                   else "掉太多，drive_to 应改成【先转正、再直行】两段式。"))
        log(t, "=" * 78)
        log(t, self.h.report())


# ==================================================================== 开环探针
_PROBE_DUTY = 0.55                  # 单轮测试的占空比（必须在模块级，见 Probe.SEGS 的注释）


class Probe:
    """只回答一个问题：**指令让车往哪走，车实际往哪走。**

    为什么要单独做这个模式：上一轮的排查全是隔着好几层看的 —— 视觉、EKF、
    状态机、速度环、麦轮摩擦叠在一起，底下哪一层坏了都表现成"车不动"。
    这个模式把上面几层全关掉：不用相机、不用 EKF、不做布场、不闭速度环，
    直接开环发指令，真值由裁判写 results/truth.csv，事后用 analyze_probe.py 对。

    两组测试：
      A. 整车六个基本动作（前后 / 左右横移 / 左右自转）—— 看逆解方向对不对；
      B. 单轮八段（四个轮 x 正反）—— 每次只驱动一个轮，车被推的方向
         就是那个轮【高摩擦方向 n】的方向。这一条直接量出 frictionRotation
         该给多少，不用再推公式、不用再猜符号。
    """
    DUR, GAP = 2.0, 1.2
    D1 = _PROBE_DUTY
    # ⚠ 下面这个列表推导式里【只能用模块级的 _PROBE_DUTY，不能用 self/类属性 D1】。
    # 类体里的推导式有自己的作用域，看不到同一个类体里定义的名字 ——
    # 2026-08-17 我在这儿写了 D1，控制器一启动就 NameError 直接挂掉，
    # 整局 600 s 白跑。`ast.parse` 只查语法，查不出这种错，**必须真 import 一次**。
    SEGS = ([("整车 前进 vx+0.15", "drive", (0.15, 0.0, 0.0)),
             ("整车 后退 vx-0.15", "drive", (-0.15, 0.0, 0.0)),
             ("整车 左移 vy+0.15", "drive", (0.0, 0.15, 0.0)),
             ("整车 右移 vy-0.15", "drive", (0.0, -0.15, 0.0)),
             ("整车 左转 wz+0.60", "drive", (0.0, 0.0, 0.60)),
             ("整车 右转 wz-0.60", "drive", (0.0, 0.0, -0.60))]
            + [("单轮 %s %s" % (w, sg), "duty", (w, _PROBE_DUTY * (1 if sg == "正" else -1)))
               for w in ("front left", "front right", "rear left", "rear right")
               for sg in ("正", "反")])

    def __init__(self, hal):
        self.h = hal
        self.i = 0
        self.t0 = 0.0
        self.st = "calib"
        self.entered = False
        self.marks = []

    def run(self):
        h, t = self.h, self.h.t
        if self.st == "calib":
            h.brake()
            if t > 2.0:
                self.st, self.t0 = "run", t
                log(t, "开环探针开始：%d 段（每段 %.1f s + %.1f s 停）。"
                       "真值在 results/truth.csv，跑完用 python analyze_probe.py 出结论"
                    % (len(self.SEGS), self.DUR, self.GAP))
            return True
        if self.i >= len(self.SEGS):
            h.brake()
            if not self.entered:
                self.entered = True
                self.st = "done"
                self._dump()
                log(t, "探针跑完。**不退出**，原地待命到整局结束。")
            return True
        name, kind, arg = self.SEGS[self.i]
        el = t - self.t0
        if el < self.DUR:
            if not self.entered:
                self.entered = True
                self.mark_t0 = t
                log(t, "[%02d/%d] %s" % (self.i + 1, len(self.SEGS), name))
            if kind == "drive":
                h.drive(*arg)
            else:
                h.set_wheel_duty({arg[0]: arg[1]})
        elif el < self.DUR + self.GAP:
            if self.entered:
                self.entered = False
                self.marks.append((name, kind, self.mark_t0, t))
                self._dump()
            h.brake()
        else:
            self.i += 1
            self.t0 = t
            self.entered = False
        return True

    def _dump(self):
        try:
            with open(os.path.join(RESULTS, "probe_marks.csv"), "w", encoding="utf-8") as fp:
                fp.write("name,kind,t0,t1\n")
                for n, k, a, b in self.marks:
                    fp.write("%s,%s,%.3f,%.3f\n" % (n, k, a, b))
        except Exception as e:
            log(self.h.t, "写 probe_marks.csv 失败：%s" % e)


# ==================================================================== main
def main():
    robot = Robot()
    hal = CarHAL(robot, seed=int(os.environ.get("SEED", "1")))
    log(0.0, "MODE=%s  控制周期 %d ms" % (MODE, CONTROL_MS))
    log(0.0, "TUNABLES: 电机 空载%.2f rad/s 堵转%.4f 额定%.4f N·m | 舵机 堵转%.4f 额定%.4f | "
             "叶尖速上限 %.2f rad/s | 推板 %.0f mm"
        % (P.MOTOR_NOLOAD_W, P.MOTOR_STALL_NM, P.MOTOR_RATED_NM,
           P.SERVO_STALL_NM, P.SERVO_RATED_NM, P.PADDLE_W_MAX, P.PUSHER_STROKE * 1000))
    task = {"auto": Auto, "patrol": Patrol, "rig": Rig, "drivecal": DriveCal,
        "probe": Probe}.get(MODE)
    if task is None:
        log(0.0, "未知 MODE=%s（支持 auto / probe / patrol / rig / drivecal）" % MODE)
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
