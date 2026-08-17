# -*- coding: utf-8 -*-
"""DriveCal 状态机离线走查。**不是物理验证**，只验证状态机会不会卡住、
会不会漂到墙上、表格算得对不对。真车/Webots 的数才是数。

假车模型：一阶惯性跟随指令（时间常数 0.13 s，与电机机电极点同量级），
平移带 12% 打滑（实际位移 = 编码器位移 x 0.88），旋转带 6%。
ToF 由【真值位姿】反算，所以 EKF 拿到的是真观测 —— 定位环是真的在跑。
"""
import math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(HERE, "fake"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "car_controller"))
sys.path.insert(0, ROOT)
import car_params as P
from localize import Localizer
import car_controller as CC

DT = 0.012
SLIP_LIN, SLIP_ROT = 0.12, 0.06
TAU = 0.13


class FakeHAL:
    KP_W = 0.35
    KI_W = 1.5

    def __init__(self):
        self.t, self.dt = 0.0, DT
        self.tx, self.tz, self.tth = P.START_POSE          # 真值位姿
        self.v = [0.0, 0.0, 0.0]                            # 实际车体速度（真）
        self.cmd = [0.0, 0.0, 0.0]
        self.truth = Localizer()                            # 只用它的 expected() 做射线
        self.peak = 0.0

    # --- 假物理 ---
    def tick(self):
        for i in range(3):
            self.v[i] += (self.cmd[i] - self.v[i]) * self.dt / TAU
        vx, vy, wz = self.v
        c, s = math.cos(self.tth), math.sin(self.tth)
        k = 1.0 - SLIP_LIN
        self.tx += (vx * c - vy * s) * k * self.dt
        self.tz += (-vx * s - vy * c) * k * self.dt
        self.tth += wz * (1.0 - SLIP_ROT) * self.dt
        self.t += self.dt

    # --- HAL 接口 ---
    def brake(self):
        self.cmd = [0.0, 0.0, 0.0]

    def drive(self, vx, vy=0.0, wz=0.0):
        self.cmd = [vx, vy, wz]

    def body_velocity(self):
        return tuple(self.v)                                # 编码器看不见打滑

    def gyro_yaw_rate(self):
        return self.v[2] * (1.0 - SLIP_ROT)                 # 陀螺看真值

    def imu_ready(self):
        return self.t > P.IMU_WARMUP_S

    def tof(self, k):
        self.truth.x, self.truth.z, self.truth.th = self.tx, self.tz, self.tth
        e = self.truth.expected(k)
        return None if e is None else e[0]

    def wheel_torques(self):
        m = 0.02 + 0.10 * abs(self.cmd[2]) + 0.12 * math.hypot(self.cmd[0], self.cmd[1])
        return {w: m for w in ("front left", "front right", "rear left", "rear right")}

    def wheel_duty(self):
        d = min(1.0, 0.3 + 2.0 * math.hypot(*self.cmd[:2]) + 0.5 * abs(self.cmd[2]))
        return {w: d for w in ("front left", "front right", "rear left", "rear right")}

    def report(self):
        return "（假 HAL，无额定统计）"


h = FakeHAL()
task = CC.DriveCal(h)
n, far = 0, 0.0
while n < 200000:
    if not task.run():
        break
    h.tick()
    n += 1
    far = max(far, math.hypot(h.tx - P.START_POSE[0], h.tz - P.START_POSE[1]))
    if h.t > 400:
        print("!! 400 s 还没跑完，状态机可能卡住：i=%d phase=%d st=%s" % (task.i, task.phase, task.st))
        break
print("--- 走查结束：仿真时长 %.1f s，跑完 %d/%d 段 ---" % (h.t, len(task.rows), len(CC.DriveCal.SEGS)))
print("离出发点最远 %.2f m（场地半宽 %.2f / 半长 %.2f）" % (far, P.ARENA_X / 2, P.ARENA_Z / 2))
print("终点真值 (%.2f, %.2f)   EKF (%.2f, %.2f)   定位误差 %.0f mm"
      % (h.tx, h.tz, task.loc.x, task.loc.z,
         1000 * math.hypot(h.tx - task.loc.x, h.tz - task.loc.z)))
print("注入打滑 平移 %.0f%% 旋转 %.0f%%，标定量出来的是：" % (100 * SLIP_LIN, 100 * SLIP_ROT))
for r in task.rows:
    print("   %-16s 环达成 %5.0f%%  打滑 %5.0f%%(%s)  截断=%d"
          % (r["name"], 100 * r["r_loop"], 100 * r["slip"], r["ref"], r.get("trunc", 0)))
