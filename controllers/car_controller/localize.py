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

    # ---------------------------------------------------------------- 预测
    def predict(self, vx, vy, wz, dt):
        """vx/vy 是【车体系】速度（编码器正解），wz 是陀螺角速度。"""
        c, s = math.cos(self.th), math.sin(self.th)
        # 车体 +X 在世界的方向 (c, -s)（NUE：+Z 是车右，世界 Z 轴同向）
        self.x += (vx * c - vy * s) * dt
        self.z += (-vx * s - vy * c) * dt
        self.th = wrap(self.th + wz * dt)
        # 过程噪声：麦轮打滑给平移一个偏大的噪声，陀螺零偏游走给角度
        q_lin = (0.35 * abs(vx) + 0.5 * abs(vy) + 0.02) * dt
        q_ang = (0.05 * abs(wz) + math.radians(0.3)) * dt
        for i in range(2):
            self.Pm[i][i] += q_lin ** 2
        self.Pm[2][2] += q_ang ** 2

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
            return False
        pred = e[0]
        y = meas - pred
        if abs(y) > GATE:
            self.n_rej += 1
            return False                       # 多半打在物块上，丢弃
        # 数值雅可比（3 次前向差分。解析式在角落处会分段，数值的更稳）
        H, d = [0.0, 0.0, 0.0], (1e-4, 1e-4, 1e-4)
        base = (self.x, self.z, self.th)
        for i in range(3):
            pp = list(base)
            pp[i] += d[i]
            ee = self.expected(name, tuple(pp))
            if ee is None or ee[1] != e[1]:
                return False                   # 扰动换了墙，这一步不修正
            H[i] = (ee[0] - pred) / d[i]
        # S = H P H^T + R
        HP = [sum(H[k] * self.Pm[k][j] for k in range(3)) for j in range(3)]
        S = sum(HP[j] * H[j] for j in range(3)) + R_TOF
        K = [sum(self.Pm[i][k] * H[k] for k in range(3)) / S for i in range(3)]
        self.x += K[0] * y
        self.z += K[1] * y
        self.th = wrap(self.th + K[2] * y)
        for i in range(3):
            for j in range(3):
                self.Pm[i][j] -= K[i] * HP[j]
        self.n_acc += 1
        return True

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
