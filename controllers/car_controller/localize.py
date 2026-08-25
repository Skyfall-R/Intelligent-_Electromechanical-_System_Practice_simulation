# -*- coding: utf-8 -*-
"""位姿估计：编码器 + 陀螺 做预测，三路 ToF 打墙做修正。**没有真值。**

【为什么必须是融合，不能只靠一样】
· 编码器：麦轮的驱动损失全部来自辊子打滑，而打滑时【编码器读数不变、车真的没走】。
  也就是说麦轮的里程计误差是【结构性失明】的，差速底盘那套闭环在这里不成立。
· 陀螺：JY901S 六轴算法，材料说明原文"动态存在积分累计误差"。零偏 ±0.5~1 °/s，
  哪怕标定到 0.01 °/s，10 分钟也能漂 6°。
· ToF：给绝对量，但一次只约束一个方向，而且【会看错墙】。
所以：陀螺给短期角速度、编码器给短期速度、ToF 给长期绝对修正。这就是 EKF 的分工。

【状态】p = (x, z, theta)，世界系；theta 是车头 +X 的方位角（+ = 左转/逆时针）。
【观测】每一路 ToF 打到矩形场地四面墙里的哪一面，由当前位姿估计决定；
       预测距离与实测之差就是新息。**新息超过门限就丢弃**——那多半是打在物块或车上。
"""
from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import car_params as P                                       # noqa: E402

# 传感器在车体系的位置与朝向（朝向用车体系下的单位向量表示，+X 前 +Z 右）
SENSORS = {
    "left_front": ((P.TOF["tof_left_front"]["pos"][0], P.TOF["tof_left_front"]["pos"][2]), (0.0, -1.0)),
    "left_rear": ((P.TOF["tof_left_rear"]["pos"][0], P.TOF["tof_left_rear"]["pos"][2]), (0.0, -1.0)),
    "rear": ((P.TOF["tof_rear"]["pos"][0], P.TOF["tof_rear"]["pos"][2]), (-1.0, 0.0)),
}
GATE = 0.25          # 新息门限（m）：超过就当成打在物块上，丢弃
R_TOF = 0.010 ** 2   # ToF 量测方差（10 mm）——比 VL53L1X 的标称差一档，留余量


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class Localizer:
    def __init__(self, start=None):
        x, z, th = start if start else P.START_POSE
        self.x, self.z, self.th = x, z, th
        # 协方差。起点是人放的，给 20 mm / 2° 的初始不确定度。
        self.Pm = [[0.02 ** 2, 0, 0], [0, 0.02 ** 2, 0], [0, 0, math.radians(2) ** 2]]
        self.n_acc = 0
        self.n_rej = 0
        # 【纯陀螺航向】从已知起点自由积分，不受 ToF 修正影响。
        # 它只用来【拦住 180° 翻转】，不参与状态估计本身。
        self.th_gyro = th
        self._win = []            # 最近 N 次 ToF 更新的采纳/丢弃，用来判"位姿假设还成不成立"

    # ---------------------------------------------------------------- 预测
    # 一个控制周期内，修正量最多把估计挪这么多。
    # 【为什么必须限】离线走查 SEED=3：车顶在墙上不动了，但麦轮辊子在滑、
    # 编码器照样报速度（这是麦轮里程计的结构性失明，不是 bug），EKF 于是一路盲推；
    # 协方差随之涨大，接着 ToF 的修正被放大成【一步几十毫米】，
    # 而且此时射线关联到的是【错的那面墙】—— 1.7 s 里估计位置被拽走 780 mm，
    # 最后锁死在关于场心点对称的镜像解上（矩形场地对这套传感器布置是精确对称的，
    # 也就是说光靠 ToF **在数学上就分不出真解和镜像解**）。
    # 限速把"一步跳过去"变成"慢慢挪"，错误关联来不及把估计带走就会被后续观测推翻。
    MAX_CORR_M = 0.005               # 5 mm/步 ≈ 0.4 m/s 修正速率
    MAX_CORR_RAD = math.radians(0.2)  # 0.2°/步 ≈ 17°/s

    def predict(self, vx, vy, wz, dt):
        """vx/vy 是【车体系】速度（编码器正解），wz 是陀螺角速度。"""
        c, s = math.cos(self.th), math.sin(self.th)
        # 车体 +X 在世界的方向 (c, -s)（NUE：+Z 是车右，世界 Z 轴同向）
        self.x += (vx * c - vy * s) * dt
        self.z += (-vx * s - vy * c) * dt
        self.th = wrap(self.th + wz * dt)
        self.th_gyro = wrap(self.th_gyro + wz * dt)
        # 过程噪声：麦轮打滑给平移一个偏大的噪声，陀螺零偏游走给角度
        q_lin = (0.35 * abs(vx) + 0.5 * abs(vy) + 0.02) * dt
        q_ang = (0.05 * abs(wz) + math.radians(0.3)) * dt
        for i in range(2):
            self.Pm[i][i] += q_lin ** 2
        self.Pm[2][2] += q_ang ** 2
        # 修正量限速的基准要取在【预测走完之后】。取在预测之前的话，
        # 限幅会把陀螺预测本身一起削掉：原地转 0.35 rad/s 时一步就要转 0.24°，
        # 比 0.2° 的限幅还大，于是航向被硬生生压慢，一圈下来能差出 30°。
        # （这个错我犯过一次，离线走查立刻就露出来了。）
        self._anchor = (self.x, self.z, self.th)

    # ---------------------------------------------------------------- 射线求交
    def expected(self, name, pose=None):
        """给定位姿，这一路 ToF 应当读到多少。返回 (距离, 打中哪面墙) 或 None。"""
        x, z, th = pose if pose else (self.x, self.z, self.th)
        (sx, sz), (dx, dz) = SENSORS[name]
        c, s = math.cos(th), math.sin(th)
        # 车体 -> 世界：+X_body=(c,-s)，+Z_body=(s,c)
        px = x + sx * c + sz * s
        pz = z - sx * s + sz * c
        wx = dx * c + dz * s
        wz_ = -dx * s + dz * c
        best, hit = None, None
        for axis, val in P.WALLS:
            d = wx if axis == "x" else wz_
            if abs(d) < 1e-6:
                continue
            t = ((val - px) if axis == "x" else (val - pz)) / d
            if t <= 0.02:
                continue
            qx, qz = px + wx * t, pz + wz_ * t
            eps = 1e-3
            if -P.ARENA_X / 2 - eps <= qx <= P.ARENA_X / 2 + eps and \
               -P.ARENA_Z / 2 - eps <= qz <= P.ARENA_Z / 2 + eps:
                if best is None or t < best:
                    best, hit = t, (axis, val)
        return None if best is None else (best, hit)

    # ---------------------------------------------------------------- 修正
    def update(self, name, meas):
        if meas is None:
            return False
        e = self.expected(name)
        if e is None:
            self._note(0)                      # 超量程/打不到墙，也算这一路没帮上忙
            return False
        pred = e[0]
        # 【掠射角的读数不能用】射线越接近平行于墙面，距离对航向的偏导越大：
        # 入射角 80° 时航向差 1° 就能让预测距离差几十毫米，于是
        #   ① 正确的读数被门限当成"打在物块上"丢掉；
        #   ② 错误的墙关联反而能"对得上"，把估计一路带到镜像解上。
        # 实测整局后半段就是这么锁死的（估计偏 0.8 m，sigma 却报 8 mm）。
        # 只采纳入射角 60° 以内（法向分量 > 0.5）的读数：宁可少修，不可修错。
        if self._incidence(name, e[1]) < 0.5:
            self._note(0)
            return False
        y = meas - pred
        # 【门限必须随自身不确定度放宽】2026-08-17 实测查出来的锁死机制：
        # 门限写死 0.25 m 时，一旦估计偏了 0.3 m，【真墙给的正确读数】新息也超过 0.25，
        # 被当成"打在物块上"全部丢掉 —— 于是唯一能救它的观测被自己关在门外，
        # 偏差再也回不来。实测整局后半段 z 差 0.34 m，而它自报 sigma 只有 10 mm。
        # 改成 3σ 门限（σ 由 S 给出，含位姿协方差），再兜一个 GATE 下限。
        H, d = [0.0, 0.0, 0.0], (1e-4, 1e-4, 1e-4)
        base = (self.x, self.z, self.th)
        for i in range(3):
            pp = list(base)
            pp[i] += d[i]
            ee = self.expected(name, tuple(pp))
            if ee is None or ee[1] != e[1]:
                self._note(0)
                return False                   # 扰动换了墙，这一步不修正
            H[i] = (ee[0] - pred) / d[i]
        HP = [sum(H[k] * self.Pm[k][j] for k in range(3)) for j in range(3)]
        S = sum(HP[j] * H[j] for j in range(3)) + R_TOF
        if abs(y) > max(GATE, 3.0 * math.sqrt(S)):
            self.n_rej += 1
            self._note(0)
            return False                       # 多半打在物块上，丢弃
        K = [sum(self.Pm[i][k] * H[k] for k in range(3)) / S for i in range(3)]
        self.x += K[0] * y
        self.z += K[1] * y
        self.th = wrap(self.th + K[2] * y)
        # ---- 修正量限速（见 MAX_CORR_* 的注释）----
        ax, az, ath = getattr(self, "_anchor", (self.x, self.z, self.th))
        dx, dz = self.x - ax, self.z - az
        dmag = math.hypot(dx, dz)
        clip = 1.0
        if dmag > self.MAX_CORR_M:
            clip = self.MAX_CORR_M / dmag
            self.x, self.z = ax + dx * clip, az + dz * clip
        dth = wrap(self.th - ath)
        if abs(dth) > self.MAX_CORR_RAD:
            self.th = wrap(ath + math.copysign(self.MAX_CORR_RAD, dth))
        # 【协方差只能按"真正采纳了多少"来降】——上一版这里降的是【完整】的 K·H·P，
        # 可状态其实只挪了 clip 那一小部分。等于"没听进去，却按听进去了那么自信"。
        # 后果实测过：估计偏 0.3 m 而 sigma 报 10 mm，P 一小 K 就小，
        # 再多的正确观测也推不动它 —— 卸货那一次就是这么把料推到台面外的。
        for i in range(3):
            for j in range(3):
                self.Pm[i][j] -= clip * K[i] * HP[j]
        self._clamp_heading()
        self._clamp_arena()
        self.n_acc += 1
        self._note(1)
        return True

    def _incidence(self, name, wall):
        """射线方向与该墙法向夹角的余弦（1 = 垂直打上去，0 = 擦着走）。"""
        (_, _), (dx, dz) = SENSORS[name]
        c, s = math.cos(self.th), math.sin(self.th)
        wx = dx * c + dz * s
        wz_ = -dx * s + dz * c
        return abs(wx) if wall[0] == "x" else abs(wz_)

    # ---------------------------------------------------------------- 物理约束
    # 【航向走廊 —— 专门拦镜像解】
    # 矩形场地 + 两路左向 + 一路后向，把位姿绕场心转 180° 之后，
    # 三路 ToF 读到的距离【逐一相等】—— 数学上这两个解完全无法区分。
    # 实测后果（2026-08-18 整局）：第二次卸货开到了对称的那个角，
    # BLOCK 1/3/4/6 落在 z=+0.8（应为 -0.9），x 一点不差、z 差 1600 mm，四个球全废。
    #
    # 唯一能打破对称的是【陀螺从已知起点积分出来的航向】：材料说明 JY901S
    # 动态零偏 ±0.5 °/s，标定后 10 min 量级的漂移是几度到十几度，
    # 离 180° 差着一个数量级。所以给 EKF 的航向设一条 ±25° 的走廊：
    # 走廊内 ToF 想怎么修都行，想翻到镜像解就必须先跨过这条线 —— 跨不过去。
    # 这不是"把陀螺当真值"，是拿它当【拓扑约束】，只否掉不可能的那一支。
    MAX_TH_DEV = math.radians(25)

    def _clamp_heading(self):
        d = wrap(self.th - self.th_gyro)
        if abs(d) > self.MAX_TH_DEV:
            self.th = wrap(self.th_gyro + math.copysign(self.MAX_TH_DEV, d))
            self.Pm[2][2] = max(self.Pm[2][2], math.radians(6) ** 2)

    def _clamp_arena(self):
        """估计位姿不许跑到场地外面去 —— 车在墙里是物理上不可能的事。

        实测：EKF 一度把自己估到 z=-1.088，而场地只有 z∈[-1,1]。
        这种解本该在出现的那一刻就被否掉，而不是让它继续参与后面的关联与修正。
        留出半个车身 + 一点余量作为可达边界。
        """
        mx = P.ARENA_X / 2 - P.CAR_FRONT_X
        mz = P.ARENA_Z / 2 - P.CAR_FRONT_X
        hit = False
        if not -mx <= self.x <= mx:
            self.x = max(-mx, min(mx, self.x))
            hit = True
        if not -mz <= self.z <= mz:
            self.z = max(-mz, min(mz, self.z))
            hit = True
        if hit:
            # 撞到物理边界说明这个假设本身有问题，把不确定度还回去，
            # 好让后面的观测有能力把它拉回来。
            for i in range(2):
                self.Pm[i][i] = max(self.Pm[i][i], 0.05 ** 2)

    # ---------------------------------------------------------------- 健康度
    def _note(self, ok):
        self._win.append(ok)
        if len(self._win) > 240:              # 约 1 s x 3 路
            del self._win[:-240]

    def reject_rate(self):
        """最近一段时间 ToF 新息被门限打掉的比例。

        持续接近 1 意味着【当前位姿假设解释不了任何一路观测】。
        矩形场地 + 两侧向一后向的布置，存在把位姿收敛到"镜像解"的可能：
        一旦落进去，每一路新息都超门限被丢弃，EKF 反而【再也拉不回来】——
        门限本来是防打到物块的，这时候变成了自锁。所以必须有独立的发散检测。
        """
        if len(self._win) < 60:
            return 0.0
        return 1.0 - sum(self._win) / float(len(self._win))

    def reset_to(self, x, z, th, sig_xy=0.05, sig_th=math.radians(6)):
        self.x, self.z, self.th = x, z, wrap(th)
        self.Pm = [[sig_xy ** 2, 0, 0], [0, sig_xy ** 2, 0], [0, 0, sig_th ** 2]]
        self._win = []

    def fit_error(self, pose, samples):
        """给定候选位姿和一串"(相对转角, 三路读数)"，返回残差平方和。

        samples 是原地转一圈时记的：转角来自陀螺（与位姿无关），读数是原始 ToF。
        所以这是一个【不依赖任何先验】的全局定位，跟开机时在哪没关系。
        """
        x, z, th0 = pose
        tot, n = 0.0, 0
        for dth, meas in samples:
            p = (x, z, th0 + dth)
            for name, m in meas.items():
                if m is None:
                    continue
                e = self.expected(name, p)
                if e is None:
                    tot += 1.0
                else:
                    tot += min(1.0, (e[0] - m) ** 2)
                n += 1
        return tot / max(1, n)

    # ---------------------------------------------------------------- 对外
    def pose(self):
        return (self.x, self.z, self.th)

    def sigma(self):
        return (math.sqrt(max(0.0, self.Pm[0][0])), math.sqrt(max(0.0, self.Pm[1][1])),
                math.sqrt(max(0.0, self.Pm[2][2])))

    def to_world(self, lx, lz):
        """车体系 -> 世界系。"""
        c, s = math.cos(self.th), math.sin(self.th)
        return (self.x + lx * c + lz * s, self.z - lx * s + lz * c)

    def to_body(self, wx, wz):
        c, s = math.cos(self.th), math.sin(self.th)
        dx, dz = wx - self.x, wz - self.z
        return (dx * c - dz * s, dx * s + dz * c)

    def wall_clearance(self, heading_offset=0.0):
        """沿车头方向到墙还有多远 —— 用位姿算，不是靠撞。"""
        th = self.th + heading_offset
        c, s = math.cos(th), math.sin(th)
        best = 9.9
        for axis, val in P.WALLS:
            d = c if axis == "x" else -s
            if abs(d) < 1e-6:
                continue
            t = ((val - self.x) if axis == "x" else (val - self.z)) / d
            if 0 < t < best:
                best = t
        return best
