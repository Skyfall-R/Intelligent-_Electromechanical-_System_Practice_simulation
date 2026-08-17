# -*- coding: utf-8 -*-
"""进料闭环：拨轮 + 铲板协同，全程看【舵机负载】而不是盲扫定时。

【上一版为什么不行】
拨轮是"摆到 -140°，等到位或超时，再摆回来"，重复两次。它不知道：
碰到物块没有、物块被推动了没有、有没有卡住、力有没有超额定。
物块只有 10 g，力大了打飞、力小了推不动，中间的窗口靠盲扫撞不上。

【这一版怎么判】
舵机负载 = 唯一能观测到的"机构在受力"的信号（实机上就是总线舵机回读的负载值）。
  · 负载 < TOUCH：叶片还在空气里 -> 可以快扫，省时间
  · 负载越过 TOUCH：碰到东西了 -> 记下角度（这就是物块所在的相位），降速慢推
  · 负载逼近 LIMIT（额定的 85%）：**主动退让 8°、等 0.2 s、再用一半速度试**
    —— 绝不硬顶。真车上硬顶就是堵转烧舵机，这是你定的硬约束。
  · 退让 3 次还过不去：判卡料，抬铲板换一个高度重试；再不行就放弃这一个，整局继续。

【为什么"抬铲板换高度"是有物理依据的重试，不是乱试】
铲板绕 (128.8, 2.5) 转，抬 φ 度时前坡的倾角跟着变。物块爬不上去的判据是
    θ_坡 > arctan(μ_地) − arctan(μ_铲)
换一个 φ 就换了 θ_坡，是在【改变判据本身】，不是在碰运气。
"""
from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import car_params as P                                       # noqa: E402


class Intake:
    RATE = 1.2                   # 叶片指令角速度上限 (rad/s)，碰到东西后减半
    BACK_OFF = math.radians(8)
    LIFTS = (P.SCOOP_LIFT, P.SCOOP_LIFT * 0.5, P.SCOOP_LIFT * 1.4)   # 重试时换的三个铲板角

    def __init__(self, hal, log):
        self.h = hal
        self.log = log
        self.reset()

    def reset(self):
        self.st = "idle"
        self.cmd = P.PADDLE_PARK
        self.t0 = 0.0
        self.tries = 0
        self.yield_n = 0
        self.touch_ang = None
        self.slow = False
        self.done_ok = False
        self.vision_gone = None      # 由 Auto 用相机复核后填：True=车头前已经没有色块了

    def busy(self):
        return self.st not in ("idle", "ok", "fail")

    def start(self):
        self.reset()
        self.st = "lower"
        self.t0 = self.h.t
        self.log(self.h.t, "进料开始：铲板落到 0°，拨轮从停放角 %.0f° 起扫"
                 % math.degrees(P.PADDLE_PARK))

    # ------------------------------------------------------------------
    def _move_paddle(self, target, dt):
        """把叶片指令以限定角速度推向 target，返回是否已到位。"""
        rate = self.RATE * (0.5 if self.slow else 1.0)
        step = rate * dt
        if abs(target - self.cmd) <= step:
            self.cmd = target
        else:
            self.cmd += step * (1 if target > self.cmd else -1)
        self.h.servo("paddle", self.cmd, speed=P.PADDLE_W_MAX)
        return abs(self.h.servo_pos("paddle") - target) < math.radians(3)

    def run(self):
        h, t, dt = self.h, self.h.t, self.h.dt
        load = h.servo_load("paddle")

        if self.st == "lower":
            h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
            self._move_paddle(P.PADDLE_PARK, dt)
            if abs(h.servo_pos("scoop")) < math.radians(2) or t - self.t0 > 1.5:
                self.st, self.t0 = "sweep", t
                self.slow = False
                self.touch_ang = None
                self.yield_n = 0

        elif self.st == "sweep":
            # 还没碰到就快扫；碰到就降速慢推
            if self.touch_ang is None and load > P.INTAKE_TORQUE_TOUCH:
                self.touch_ang = h.servo_pos("paddle")
                self.slow = True
                self.log(t, "叶片在 %.0f° 碰到东西（负载 %.3f N·m = %.0f%% 额定），转慢推"
                         % (math.degrees(self.touch_ang), load, 100 * load / P.SERVO_RATED_NM))
            if load > P.INTAKE_TORQUE_LIMIT:
                self.st, self.t0 = "yield", t
                self.log(t, "负载 %.3f N·m 逼近额定上限，退让 %.0f°（绝不硬顶）"
                         % (load, math.degrees(self.BACK_OFF)))
                return
            if self._move_paddle(P.INTAKE_SWEEP_LO, dt) or t - self.t0 > 6.0:
                self.st, self.t0 = "lift", t

        elif self.st == "yield":
            self._move_paddle(min(P.PADDLE_RANGE[1], self.cmd + self.BACK_OFF), dt)
            if t - self.t0 > 0.35:
                self.yield_n += 1
                self.slow = True
                if self.yield_n >= 3:
                    self.log(t, "退让 3 次仍过不去，判卡料")
                    self.st, self.t0 = "retry", t
                else:
                    self.st, self.t0 = "sweep", t

        elif self.st == "lift":
            # 抬铲板把物块送过门槛（门槛离地 21.7 mm），再补一次扫
            lift = self.LIFTS[min(self.tries, len(self.LIFTS) - 1)]
            h.servo("scoop", lift, speed=P.SCOOP_W_MAX)
            if h.servo_pos("scoop") > lift * 0.85 or t - self.t0 > 2.5:
                self.st, self.t0 = "sweep_in", t
                self.slow = True

        elif self.st == "sweep_in":
            if load > P.INTAKE_TORQUE_LIMIT:
                self.st, self.t0 = "yield", t
                return
            if self._move_paddle(P.INTAKE_SWEEP_LO, dt) or t - self.t0 > 4.0:
                self.st, self.t0 = "recover", t

        elif self.st == "recover":
            h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
            self._move_paddle(P.PADDLE_PARK, dt)
            if t - self.t0 > 1.6:
                self.st, self.t0 = "verify", t

        elif self.st == "verify":
            # 判据两条，取【与】：
            #   ① 这一轮碰到过，且扫到底时负载已落回空载（力矩链路说它被推走了）
            #   ② 相机复核：车头 0.35 m 内已经没有色块（视觉链路说它不在原地了）
            # 两条失效模式互不相关 —— 力矩会被卡料骗、视觉会被遮挡骗，一起看才可信。
            if self.vision_gone is None:
                return                      # 等 Auto 把相机复核结果填进来
            ok = (self.touch_ang is not None and load < P.INTAKE_TORQUE_TOUCH
                  and self.vision_gone)
            self.tries += 1
            if ok:
                self.done_ok = True
                self.st = "ok"
                self.log(t, "进料成功（第 %d 次尝试）" % self.tries)
            elif self.tries >= P.INTAKE_MAX_RETRY:
                self.st = "fail"
                self.log(t, "试了 %d 次仍未成功，放弃这一个，整局继续" % self.tries)
            else:
                self.log(t, "第 %d 次未成功（%s），换铲板角度 %.0f° 重试"
                         % (self.tries, "没碰到物块" if self.touch_ang is None else "物块没走掉",
                            math.degrees(self.LIFTS[min(self.tries, len(self.LIFTS) - 1)])))
                self.st, self.t0 = "lower", t
                self.slow = False
                self.touch_ang = None
                self.yield_n = 0
                self.vision_gone = None
