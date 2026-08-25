# -*- coding: utf-8 -*-
"""车载硬件抽象层 —— 【控制器唯一被允许接触 Webots 的地方】。

【这一层存在的理由】
1. **划死"全自主"的边界。** 上面的算法只能通过这个类拿数据。这里没有
   Supervisor、没有真值位姿、没有物块坐标。想作弊必须先改这个文件，
   改动会出现在 git diff 里，赖不掉。
2. **把电机变成真的直流电机。** 上一版世界文件给轮电机 maxTorque 0.50 N·m，
   而 JGA25-370B 在 9.5 V 下的堵转扭矩只有 0.171 —— 仿真里的电机比实物强 3 倍，
   于是得出"动力不是瓶颈、瓶颈在打滑"的结论。那个结论是假的。
   这里按 T = kt·(V·duty − ke·ω)/R 每步算出可用扭矩，
   自然满足"转得越快扭矩越小"，也自然堵转限流。
3. **额定值监视。** 每步记录电流与扭矩，超额定的时间累计下来，
   收尾打印。**超额定不是不可能，是可观测** —— 做成硬限幅只会把问题藏起来
   （上一版"限幅掩盖控制律错误"吃过一次亏）。

【控制器与算法的分工】
    算法  ->  hal.drive(vx, vy, wz)        期望车速（麦轮逆解在这里）
              hal.set_wheel_duty([...])    直接给占空比（标定用）
              hal.tof('left_front')        m 或 None（超量程/太近）
              hal.gyro_yaw_rate()          rad/s，含零偏与噪声
              hal.wheel_angles()           编码器（已量化）
              hal.camera_frame()           (w,h,bytes) 或 None
"""
from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import car_params as P                                    # noqa: E402

CONTROL_MS = 12                     # 控制周期（basicTimeStep 4 的整数倍）
TOF_MS = 24                         # 50 Hz -> 取 24 ms（2 个控制周期）
IMU_MS = 12
CAM_MS = int(os.environ.get("CAM_MS", str(P.CAM_PERIOD_MS)))   # QVGA 30 FPS（材料说明原文）

WHEELS = ("front left", "front right", "rear left", "rear right")
# 麦轮逆解。X 型排布，辊子角 45°。轮心在 (±a, ±b)，a=轴距/2、b=轮距/2。
# w_i = (vx ∓ vy ∓ (a+b)·wz)/r —— 符号表由辊子角决定，和世界文件里的
# frictionRotation 必须成套，改一个就要改另一个。
_A, _B = P.WHEELBASE / 2, P.TRACK / 2
_L = _A + _B
# (vx 系数, vy 系数, wz 系数)。vy>0 = 向左平移（车体 -Z）。
# vy 那一列的符号同样是按无滑移解校核过的：上一版写反了，vy>0 实际是往右走。
# 【符号是实测定标出来的，不是推出来的 —— 别再凭直觉改】
# 2026-08-17 用 MODE=probe + 裁判真值实测（辊子摩擦按 youBot 写法修好之后）：
#     指令 vx>0  -> 车实际【后退】271 mm
#     指令 vy>0  -> 车实际【左移】170 mm      <- 这一列本来就对
#     指令 wz>0  -> 车实际【右转】144°
# 也就是实际 = diag(-1, +1, -1) x 指令。所以把 vx 列和 wz 列取反，vy 列不动。
# 物理上说得通：铰轴是 (0,0,1)，正向转动把接触点往 +X 推，地面反作用把车往 -X 推，
# 所以"要前进就得反着转"。body_velocity() 的正解必须同步取反，否则里程计会反号。
_IK = {
    "front left":  (-1.0, -1.0, +_L),
    "front right": (-1.0, +1.0, -_L),
    "rear left":   (-1.0, +1.0, +_L),
    "rear right":  (-1.0, -1.0, -_L),
}


class _Rand:
    """自带的确定性随机源。不能用 random 模块的全局状态 —— 会被别处污染，
    导致"同一 seed 两次跑出不同结果"这种最难查的 bug。"""

    def __init__(self, seed):
        self.s = (seed * 6364136223846793005 + 1442695040888963407) & ((1 << 64) - 1)

    def u(self):
        self.s = (self.s * 6364136223846793005 + 1442695040888963407) & ((1 << 64) - 1)
        return ((self.s >> 11) & ((1 << 53) - 1)) / float(1 << 53)

    def n(self, sigma=1.0):
        u1 = max(1e-12, self.u())
        return sigma * math.sqrt(-2 * math.log(u1)) * math.cos(2 * math.pi * self.u())


class CarHAL:
    def __init__(self, robot, seed=1):
        self.robot = robot
        self.dt = CONTROL_MS / 1000.0
        self.rng = _Rand(seed)
        self.t = 0.0

        # ---- 轮电机 ----
        self.wm, self.ws = {}, {}
        for w in WHEELS:
            m = robot.getDevice("%s wheel motor" % w)
            m.setPosition(float("inf"))
            m.setVelocity(0.0)
            m.enableTorqueFeedback(CONTROL_MS)
            self.wm[w] = m
            s = robot.getDevice("%s wheel sensor" % w)
            s.enable(CONTROL_MS)
            self.ws[w] = s
        self._last_ang = {w: 0.0 for w in WHEELS}
        self._omega = {w: 0.0 for w in WHEELS}
        self._ei = {w: 0.0 for w in WHEELS}          # 每轮速度环积分项
        self._duty = {w: 0.0 for w in WHEELS}
        self._stall_s = 0.0
        self._gov = 1.0        # 热调速系数（1.0 = 不限）
        self._fold = False            # 电子熔断是否已动作
        self._jam_now = False         # 持续顶住 -> 限到额定
        self._jam_s = 0.0
        self._imp_n = 0
        self._fold_s = 0.0
        self._cmd = [0.0, 0.0, 0.0]                  # 已限斜率的车速指令 (vx, vy, wz)
        self._wt = {w: 0.0 for w in WHEELS}          # 当前的目标轮速，用于判堵转

        # ---- 舵机 ----
        self.sv, self.svs = {}, {}
        for name, dev in (("scoop", "scoop"), ("paddle", "paddle"), ("pusher", "pusher")):
            m = robot.getDevice("%s motor" % dev)
            # 旋转舵机用扭矩反馈，推板是直线电机要用力反馈 —— 不是同一个方法
            try:
                if name == "pusher":
                    m.enableForceFeedback(CONTROL_MS)
                else:
                    m.enableTorqueFeedback(CONTROL_MS)
            except Exception:
                pass
            self.sv[name] = m
            s = robot.getDevice("%s sensor" % dev)
            s.enable(CONTROL_MS)
            self.svs[name] = s

        # ---- 传感器 ----
        self.tofs = {}
        for k in ("left_front", "left_rear", "rear"):
            d = robot.getDevice("tof_%s" % k)
            d.enable(TOF_MS)
            self.tofs[k] = d
        self.gyro = robot.getDevice("gyro")
        self.gyro.enable(IMU_MS)
        self.accel = robot.getDevice("accel")
        self.accel.enable(IMU_MS)
        self.cam = robot.getDevice("openmv")
        self.cam.enable(CAM_MS)
        self._cam_next = 0.0
        try:
            self.hud = robot.getDevice("hud")
        except Exception:
            self.hud = None

        # 陀螺零偏：上电即存在（材料说明：静止零漂 ±0.5~1 °/s），且随时间游走。
        # 算法必须自己做静止标定 —— 而且要等过 IMU_WARMUP_S，材料说明给的启动时间是 1000 ms。
        self._gbias = math.radians(P.GYRO_BIAS_DPS) * (2 * self.rng.u() - 1)
        self._abias = tuple(P.ACC_BIAS_MS2 * (2 * self.rng.u() - 1) for _ in range(3))

        # ---- 上电姿态 ----
        # 拨轮零位是【叶片水平朝前】，叶尖伸到车前 82.5 mm、离地 81.7 mm。
        # 任何模式只要不主动摆它，它就一直那么伸着往墙里扎 —— 用户看到的穿模就是这个。
        # 所以上电立刻收到停放角，由 HAL 负责，不指望每个任务都记得。
        self.servo("paddle", P.PADDLE_PARK, speed=P.PADDLE_W_MAX)
        self.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
        self.servo("pusher", 0.0, speed=P.PUSHER_V_MAX)

        # ---- 额定监视 ----
        self.mon = {"wheel": _Monitor(P.MOTOR_RATED_NM, P.MOTOR_STALL_NM,
                                      P.MOTOR_RATED_A, P.MOTOR_KT, P.MOTOR_NOLOAD_A),
                    "servo": _Monitor(P.SERVO_RATED_NM, P.SERVO_STALL_NM,
                                      P.SERVO_STALL_A * P.SERVO_RATED_NM / P.SERVO_STALL_NM,
                                      P.SERVO_STALL_NM / P.SERVO_STALL_A, 0.150)}

    # ------------------------------------------------------------ 主循环
    def step(self):
        r = self.robot.step(CONTROL_MS)
        if r == -1:
            return False
        self.t += self.dt
        for w in WHEELS:                                  # 编码器差分出角速度
            a = self.ws[w].getValue()
            self._omega[w] = (a - self._last_ang[w]) / self.dt
            self._last_ang[w] = a
        # 四个轮子只按【一个时间片】记超额定时长，否则累计值会是真实值的 4 倍
        tq = max(abs(self.wm[w].getTorqueFeedback() or 0.0) for w in WHEELS)
        self.mon["wheel"].sample(tq, self.dt)
        # 【堵转 ≠ 超额定】。上一版把"扭矩超额定"直接当撞车判据，可原地转本身就要
        # 3 倍额定扭矩（麦轮各向异性摩擦下旋转很贵），于是每次一转弯就报"撞上了"，
        # 整局都在 approach->顶住->evade 里打转，一个物块都没碰到。
        # 真正的堵转是：扭矩顶到上限【而且】轮子没按指令转。
        want = max(abs(v) for v in self._wt.values()) if self._wt else 0.0
        got = max(abs(v) for v in self._omega.values())
        jammed = tq > P.MOTOR_RATED_NM and want > 1.0 and got < 0.25 * want
        # 【顶住的那一刻就限到额定，不等 1 s】把超额定时间按状态归因（实测一整局）：
        #     dock 135 s(33%)  intake 106 s(26%)  unload 61 s(15%)  其余 <10%
        # 前两名都是"车顶着东西不动"：dock 是顶台阶边，intake 是叶片扫入时往前蹭。
        # 这两种工况【本来就不需要堵转扭矩】——四轮额定推力 6.5 N（整车 0.235 g），
        # 顶住台阶、把 10 g 的物块推进铲板，余量都是几十倍。
        # 需要大扭矩的只有【起步加速】和【原地转】，那两种情况轮子是转着的。
        # 所以判据就是"指令要转、实际不转"，与扭矩无关（用扭矩判会绕回死循环）。
        # 【必须持续一小会儿才算堵转，不能一步就判】上一版写成瞬时判据，
        # 结果每一次【起步】都命中（刚发指令时 want 已经很大、got 还是 0），
        # 于是每次起步都只有额定扭矩可用，车变得很肉：
        # 实测进料复核里"往后退 60 mm"要 1.49 s（等效 0.04 m/s，而指令是 0.25）。
        # 真实电机允许【短时】堵转电流，厂家禁止的是【持续】堵转
        # （原表末尾那句"电机不允许堵转或带负载瞬间反转"说的是持续工况）。
        # 所以改成连续 0.25 s 才限流：起步的那一下给足扭矩，顶着不动才折返。
        jam_raw = want > 1.0 and got < 0.25 * want
        self._jam_s = (self._jam_s + self.dt) if jam_raw else 0.0
        self._jam_now = self._jam_s > 0.25
        self._stall_s = self._stall_s + self.dt if jammed else 0.0
        # 电子熔断：连续超额定 1 s 就把可用扭矩折返到额定，直到回落 0.5 s 才恢复。
        # 依据是你定的硬约束（超额定会烧）+ 材料说明里 L298N 单桥 2A、电源轨 2A 保险丝。
        # 上一版没有这条，实测 205 s 里有 165 s 顶在 100% 堵转 —— 真车早烧了。
        # 【2026-08-18 释放条件写错了，是个极限环】原来是"tq < 额定"就开始计时释放。
        # 可折返之后可用扭矩【本来就被压在额定】，这个条件恒真：
        #     折返 -> 0.5 s 后释放 -> 扭矩弹回堵转 -> 1 s 后又折返
        # 1.5 s 一个循环，每个循环里有 1 s 顶在堵转。实测"超额定累计"因此
        # 涨到 363.8 s / 600 s（61%）—— 而你的硬约束是【超额定会烧】。
        # 正确的判据是看【需求还在不在】，不是看扭矩降没降：
        #   want < 1.0        指令本来就不要求转（刹车/停着）
        #   got > 0.5*want    轮子真的转起来了，不是在硬顶
        #   tq < 0.75*额定    负载确实轻下来了（留 25% 余量，避免贴着阈值抖）
        # 只要三条都不成立，就说明车还在硬顶什么东西，折返【一直保持】。
        easy = (want < 1.0) or (got > 0.5 * want) or (tq < 0.75 * P.MOTOR_RATED_NM)
        if not self._fold and self._stall_s > 1.0:
            self._fold, self._fold_s = True, self.t
        elif self._fold:
            if not easy:
                self._fold_s = self.t          # 还在硬顶就把释放计时一直往后推
            elif self.t - self._fold_s > 0.5:
                self._fold = False
        for k, m in self.sv.items():
            try:
                self.mon["servo"].sample(m.getTorqueFeedback(), self.dt)
            except Exception:
                pass
        self._gbias += math.radians(P.GYRO_BIAS_WALK_DPS_S) * self.rng.n() * math.sqrt(self.dt)
        return True

    # ------------------------------------------------------------ 底盘
    def set_wheel_duty(self, duty):
        """duty: dict 或 4 元序列，∈[-1,1]，就是 L298N 的 PWM 占空比。"""
        if not isinstance(duty, dict):
            duty = dict(zip(WHEELS, duty))
        for w in WHEELS:
            d = max(-1.0, min(1.0, duty.get(w, 0.0)))
            self._duty[w] = d
            om = self._omega[w]
            # 直流电机稳态模型：i = (V·duty − ke·ω)/R，T = kt·i
            i = (P.MOTOR_V * d - P.MOTOR_KE * om) / P.MOTOR_R_OHM
            cap = (P.MOTOR_RATED_NM if (self._fold or getattr(self, "_jam_now", False))
                   else P.MOTOR_STALL_NM)
            T = max(-cap, min(cap, P.MOTOR_KT * i))
            m = self.wm[w]
            m.setAvailableTorque(abs(T))
            m.setVelocity(P.MOTOR_NOLOAD_W if T >= 0 else -P.MOTOR_NOLOAD_W)

    # 速度环增益。整定依据：单轮 duty->ω 的直流增益是 V/ke = 33.1 rad/s / 单位占空比，
    # 电气-机械极点 kt*ke/(R*J) ≈ 7.8 s^-1（J≈6.6e-4 kg·m²，τ≈0.13 s）。
    # 上一版只有 Kp=0.06，权限是 2 rad/s/单位误差 —— 实测指令 55 mm/s 只跑到 26 mm/s，
    # 就是这个弱 P 造成的（不是物理、不是电机）。
    KP_W = 0.35
    KI_W = 1.5
    A_LIN = 0.6                      # m/s²，指令端限加速度
    A_ANG = 4.0                      # rad/s²

    def drive(self, vx, vy=0.0, wz=0.0):
        """期望车速 -> 麦轮逆解 -> 每轮速度环 PI -> 占空比。
        ⚠ 上一版实测结论保留：麦轮的各向异性摩擦近似【不能同时给平移和旋转】，
        三轴同时发指令时合成运动只剩约 50%。所以平移和旋转要分开发。"""
        # 指令限斜率。上一版直接阶跃到 0.25 m/s，PI 立刻把占空比打满 ->
        # 每次起步都是 100% 堵转扭矩（实测超额定占了 3/4 的时间）。真车这样会烧。
        lim = (self.A_LIN * self.dt, self.A_LIN * self.dt, self.A_ANG * self.dt)
        tgt = (vx, vy, wz)
        for i in range(3):
            d = tgt[i] - self._cmd[i]
            self._cmd[i] += max(-lim[i], min(lim[i], d))
        vx, vy, wz = self._cmd
        # 【取证用】真正下发的三轴指令。查"车为什么一动不动"时，
        # 必须先分清是【指令就是 0】还是【指令不是 0 但轮子转不动】。
        self.last_cmd = (vx, vy, wz)
        # ---------- 【热调速：把"不许超额定"做成闭环，而不是事后统计】 ----------
        # 实测全覆盖搜索阶段（持续行驶 200+ s）热占空比稳定在 107~130%，
        # 也就是按那个工况长跑真车会超温。之前只是把它记下来，没有闭环。
        # 真实电机驱动板的做法是电流限幅；这里等效实现：绕组热负荷（I² 的 30 s 低通）
        # 超过额定就按比例压低速度指令，回落到 0.95 以下再逐步放开。
        # 压速度而不是压扭矩：扭矩是加速度的来源，压扭矩会让起步更久、反而更热；
        # 压巡航速度直接降低稳态电流，才是对的那个旋钮。
        # 【热调速必须掐"占空比"，不能掐"速度指令"】2026-08-19 实测教训：
        # 第一版把 _gov 乘在速度指令上，结果车楔住时热负荷照样冲到 291% ——
        # 因为**楔住时轮子本来就不转**，把速度指令从 0.3 压到 0.15 对
        # "指令要转、实际不转"这个状态毫无影响，PI 照样把占空比打满、
        # 照样是堵转电流。速度是"想去哪"，占空比才是"给多少电压"。
        # 真实驱动板的电流限幅限的就是占空比，这里照做：
        #   占空比上限 = _gov -> 端电压 ≤ _gov·V -> 堵转电流 ≤ _gov·V/R。
        # 这样无论转不转，发热都被真正封住了。
        th = self.mon["wheel"].thermal()
        # 下限 0.60、恢复快一点：顶靠台阶本身就是【设计动作】，需要推力。
        # 压得太狠（0.40）会让 dock 顶不上去，反而在台阶边耗更久、更热。
        # 短时过载是电机允许的，厂家禁止的是持续过载 —— 所以这里限的是
        # 30 s 窗口的热负荷，不是瞬时电流。
        if th > 1.0:
            self._gov = max(0.60, self._gov - 0.5 * self.dt)
        elif th < 0.90:
            self._gov = min(1.0, self._gov + 0.35 * self.dt)
        duty = {}
        for w in WHEELS:
            cx, cy, cw = _IK[w]
            wt = (cx * vx + cy * vy + cw * wz) / P.WHEEL_R      # 目标轮角速度
            self._wt[w] = wt
            ff = P.MOTOR_KE * wt / P.MOTOR_V                    # 空载前馈
            e = wt - self._omega[w]
            # 轮子被顶死（指令大、实际不转）时【不许再积】，否则四个轮的积分各自饱和
            # 到 ±1 互相打架 —— 用户截图里 duty=[-1,+1,-1,-1] 就是这么来的。
            jam = abs(wt) > 1.0 and abs(self._omega[w]) < 0.25 * abs(wt)
            if not jam:
                self._ei[w] += e * self.dt
            else:
                self._ei[w] *= 0.90                             # 卡住就慢慢泄掉
            d = ff + self.KP_W * e + self.KI_W * self._ei[w]
            lim = self._gov          # 热限幅：等效于驱动板的电流限幅
            if abs(d) > lim:
                self._ei[w] -= (e * self.dt if not jam else 0.0)
                d = max(-lim, min(lim, d))
            duty[w] = d
        self.set_wheel_duty(duty)

    def stall_seconds(self):
        """连续超额定扭矩的时长。用来在【真车会烧电机】之前主动松手。"""
        return self._stall_s

    def brake(self):
        self.last_cmd = (0.0, 0.0, 0.0)     # 取证：刹车也是一条"指令"
        self._cmd = [0.0, 0.0, 0.0]
        self._wt = {w: 0.0 for w in WHEELS}
        for w in WHEELS:
            self._ei[w] = 0.0
        self.set_wheel_duty([0, 0, 0, 0])

    def wheel_angles(self):
        """编码器读数（rad，已按 11 PPR 四倍频 × 减速比量化）。"""
        step = 2 * math.pi / (P.ENC_PPR_MOTOR * P.ENC_QUAD * P.MOTOR_RATIO)
        return {w: round(self._last_ang[w] / step) * step for w in WHEELS}

    def wheel_rates(self):
        return dict(self._omega)

    def wheel_torques(self):
        """每轮输出扭矩（N*m）。实车上是 L298N 电流采样 x kt 反推，不是额外传感器。"""
        return {w: abs(self.wm[w].getTorqueFeedback() or 0.0) for w in WHEELS}

    def wheel_duty(self):
        """当前 PWM 占空比。饱和(=1)意味着速度环已经没有权限了，调增益也没用。"""
        return dict(self._duty)

    def odo_m(self):
        """四轮平均角度换算出的前进里程（m）。只用来量【很短的相对位移】，
        比如"退 55 mm 回甜点"；长距离会被麦轮打滑累积误差，别拿它定位。"""
        a = self.wheel_angles()
        return sum(a.values()) / 4.0 * P.WHEEL_R

    def body_velocity(self):
        """四轮编码器 -> 车体速度 (vx, vy, wz)。麦轮正解，与 _IK 互为逆。"""
        w = self._omega
        R = P.WHEEL_R
        fl, fr, rl, rr = (w["front left"], w["front right"], w["rear left"], w["rear right"])
        # 与 _IK 严格互逆：vx 与 wz 跟着取反，vy 不动（定标见 _IK 上面的注释）
        return (-R / 4 * (fl + fr + rl + rr),
                R / 4 * (fl - fr - rl + rr),
                -R / (4 * _L) * (-fl + fr - rl + rr))

    # ------------------------------------------------------------ 机器人窗口
    # 【这不是传感器输入，是调参通道】叶片参数面板通过它下发参数、读回状态。
    # 明确一下边界：窗口只能改【叶片自己的参数】（扫多快、扫到哪、几何、刚度），
    # 不下发任何关于场地/物块/位姿的信息 —— "除传感器之外没有输入"这条约束不受影响。
    # 比赛时窗口不开，wwiReceiveText() 恒为 None，整条链路自然失效。
    def wwi_recv(self):
        try:
            return self.robot.wwiReceiveText()
        except Exception:
            return None

    def wwi_send(self, text):
        try:
            self.robot.wwiSendText(text)
        except Exception:
            pass

    # ------------------------------------------------------------ 撞击检测
    # 【加速度计是三条链路里唯一"事后"的那条，但也是唯一不会被位姿骗的】
    # EKF 会漂、相机会被光照骗，而"撞了一下"是实打实的动量突变。
    # 用它做两件事：① 立刻停车，把二次撞击的损失压掉；
    #              ② 告诉上层"这个方向真的过不去"，别再照着错误位姿往里顶。
    # 判据用【水平面内】的加速度（去掉重力那一路），并且要连续两步都超阈值 ——
    # 单步尖峰在麦轮过缝、物块被压过去的时候也会出现，不能一有尖峰就报撞车。
    IMPACT_A = 6.0                  # m/s²，水平合加速度阈值
    IMPACT_N = 2                    # 连续这么多步才算

    def impact(self):
        """返回 (是否刚撞上, 水平加速度幅值)。"""
        ax, ay, az = self.accel_xyz()
        mag = math.hypot(ax, az)
        self._imp_n = self._imp_n + 1 if mag > self.IMPACT_A else 0
        return (self._imp_n == self.IMPACT_N, mag)

    def folded(self):
        """电子熔断是否已动作（可用扭矩被折返到额定）。"""
        return self._fold

    # ------------------------------------------------------------ 舵机
    def servo(self, name, pos, speed=None):
        m = self.sv[name]
        if speed is not None:
            m.setVelocity(abs(speed))
        m.setPosition(pos)

    def servo_pos(self, name):
        return self.svs[name].getValue()

    def servo_load(self, name):
        """舵机当前负载（N·m；推板是 N）。进料闭环全靠它判"碰到没碰到、卡没卡"。"""
        try:
            v = (self.sv[name].getForceFeedback() if name == "pusher"
                 else self.sv[name].getTorqueFeedback())
            return abs(v) if v == v else 0.0          # NaN 保护
        except Exception:
            return 0.0

    def servo_duty(self, name):
        """负载占额定的比例。>1 就是真车上会烧的工况。"""
        rated = P.PUSHER_F_RATED if name == "pusher" else P.SERVO_RATED_NM
        return self.servo_load(name) / rated

    # ------------------------------------------------------------ 传感器
    def tof(self, which):
        """返回米；超量程或近于盲区返回 None（VL53L1X 会给出无效状态）。"""
        v = self.tofs[which].getValue()
        if v is None or v >= P.TOF_RANGE * 0.99 or v <= P.TOF_MIN * 1.01:
            return None
        return v

    def imu_ready(self):
        """材料说明：JY901S 启动时间 1000 ms。这之前读到的数不能用。"""
        return self.t >= P.IMU_WARMUP_S

    def gyro_yaw_rate(self):
        """rad/s。+ = 左转（绕 +Y）。含零偏、白噪声，并按 0.061 (°/s)/LSB 量化。"""
        v = self.gyro.getValues()[1] + self._gbias + math.radians(P.GYRO_NOISE_DPS) * self.rng.n()
        q = math.radians(P.GYRO_LSB_DPS)
        return round(v / q) * q

    def accel_xyz(self):
        """m/s²。含零偏（材料说明 ±20~40 mg）与量化（0.0005 g/LSB）。"""
        a = self.accel.getValues()
        q = P.ACC_LSB_G * 9.80665
        return tuple(round((a[i] + self._abias[i] + P.ACC_NOISE_MS2 * self.rng.n()) / q) * q
                     for i in range(3))

    def camera_frame(self, peek=False):
        """(width, height, bgra_bytes)；本步没有新帧则 None。

        peek=True：不消费"新帧"标记，只看当前缓冲。给【防撞测距】用 ——
        它和色块识别看的是同一帧，但不该互相抢（谁先调谁拿到，另一个就瞎了，
        这个坑在差分计数上已经踩过一次）。
        """
        if peek:
            img = self.cam.getImage()
            return None if img is None else (self.cam.getWidth(), self.cam.getHeight(), img)
        if self.t < self._cam_next:
            return None
        self._cam_next = self.t + CAM_MS / 1000.0
        img = self.cam.getImage()
        if img is None:
            return None
        return (self.cam.getWidth(), self.cam.getHeight(), img)

    # ------------------------------------------------------------ HUD
    def draw_hud(self, state=""):
        """把控制器【自己手里那份读数】画到左上角。不是上帝视角。"""
        d = self.hud
        if d is None:
            return
        d.setColor(0x101418); d.fillRectangle(0, 0, d.getWidth(), d.getHeight())
        d.setColor(0x00FF88)
        y = 4
        def line(t, col=0x00FF88):
            nonlocal y
            d.setColor(col); d.drawText(t, 4, y); y += 15
        line("t=%7.2f  state=%s" % (self.t, state), 0xFFFFFF)
        for k in ("left_front", "left_rear", "rear"):
            v = self.tof(k)
            line("ToF %-11s %s" % (k, "----- 超量程" if v is None else "%6.1f mm" % (v * 1000)),
                 0x66CCFF if v is not None else 0xFF6666)
        gz = math.degrees(self.gyro_yaw_rate())
        ax, ay, az = self.accel_xyz()
        line("gyro yaw  %7.2f deg/s%s" % (gz, "" if self.imu_ready() else "  (预热中)"),
             0xFFCC44 if self.imu_ready() else 0xFF6666)
        line("accel  %5.2f %5.2f %5.2f m/s2" % (ax, ay, az), 0xFFCC44)
        a = self.wheel_angles()
        line("odo    %7.1f mm" % (sum(a.values()) / 4 * P.WHEEL_R * 1000), 0xFFFFFF)
        line("w rad/s %s" % " ".join("%5.2f" % self._omega[w] for w in WHEELS), 0xAAAAAA)
        line("duty    %s" % " ".join("%5.2f" % self._duty[w] for w in WHEELS), 0xAAAAAA)
        m = self.mon["wheel"]
        line("扭矩 峰值 %.4f N·m = %.0f%% 额定" % (m.peak, 100 * m.peak / m.rated),
             0xFF8844 if m.peak > m.rated else 0x00FF88)
        line("超额定累计 %.1f s  堵转 %.2f s%s" % (m.over_s, self._stall_s,
             "  [熔断:扭矩已折返额定]" if self._fold else ""),
             0xFF4444 if self._fold else (0xFF8844 if self._stall_s > 0.5 else 0x00FF88))

    # ------------------------------------------------------------ 收尾
    def report(self):
        out = ["额定占用（超额定不判失败，只如实记录）:"]
        for k, m in self.mon.items():
            out.append("  %-6s 峰值 %.4f N·m (%.0f%% 额定 / %.0f%% 堵转)  "
                       "超额定累计 %.2f s  峰值电流 %.3f A (%.0f%% 额定)"
                       % (k, m.peak, 100 * m.peak / m.rated, 100 * m.peak / m.stall,
                          m.over_s, m.peak_a, 100 * m.peak_a / m.rated_a))
        return "\n".join(out)


class _Monitor:
    """电机/舵机的额定值监视。

    【2026-08-19 换指标：峰值扭矩 -> 电流有效值】
    之前一直报"峰值扭矩 272% 额定"，这个说法误导。峰值 0.132 N·m 就是**堵转扭矩
    本身**（.wbt 里 maxTorque 就设在那儿），直流电机每次带载起步都会瞬时到堵转，
    这是正常的、躲不掉的，不代表会烧。

    额定是**热限**，判据应该是**电流有效值（RMS）**：绕组发热 ∝ I²R，
    热平衡看的是 I_rms 而不是 I_peak。所以：
        · I_rms <= I_额定  -> 稳态温升在厂家允许范围内
        · I_rms  > I_额定  -> 长期跑会超温，真车会烧
    另外保留一个"热积分" J = ∫(I² - I_额定²)dt（单位 A²·s）：它正比于
    超出额定的那部分累计发热量，比"超额定秒数"更能说明问题 ——
    2.7 倍额定电流待 1 s，和 1.1 倍待 1 s，在"秒数"里是一样的，在 J 里差 47 倍。
    """

    def __init__(self, rated, stall, rated_a, kt, i0):
        self.rated, self.stall, self.rated_a, self.kt, self.i0 = rated, stall, rated_a, kt, i0
        self.peak = 0.0
        self.peak_a = 0.0
        self.over_s = 0.0
        self._i2dt = 0.0        # ∫I²dt，用来算 RMS
        self._t = 0.0
        self.heat_j = 0.0       # ∫max(0, I²-I_rated²)dt，A²·s
        self.i2_ema = 0.0       # I² 的 30 s 一阶低通，用于实时限速

    def sample(self, torque, dt):
        if torque is None:
            return
        t = abs(torque)
        a = t / self.kt + self.i0
        self.peak = max(self.peak, t)
        self.peak_a = max(self.peak_a, a)
        if t > self.rated:
            self.over_s += dt
        self._i2dt += a * a * dt
        self._t += dt
        self.heat_j += max(0.0, a * a - self.rated_a * self.rated_a) * dt
        # 一阶热模型：绕组温升 ∝ I² 经一个时间常数的低通。小直流电机的绕组热
        # 时间常数量级是几十秒，这里取 30 s。用它做实时调速，比用全局 RMS 灵敏得多
        # （全局 RMS 是从开机起的平均，超了以后要几分钟才反应得过来）。
        k = dt / (self.TAU_TH + dt)
        self.i2_ema += (a * a - self.i2_ema) * k

    TAU_TH = 30.0

    def thermal(self):
        """热负荷比 = (I_窗口有效值 / I_额定)²。>1 表示按当前工况长跑会超温。"""
        return self.i2_ema / (self.rated_a ** 2) if self.rated_a > 0 else 0.0

    def rms_a(self):
        """电流有效值（A）。<= rated_a 就是热安全的。"""
        return (self._i2dt / self._t) ** 0.5 if self._t > 0 else 0.0

    def duty(self):
        """热占空比 = (I_rms / I_额定)²。>1 表示稳态温升超厂家允许。"""
        return (self.rms_a() / self.rated_a) ** 2 if self.rated_a > 0 else 0.0
