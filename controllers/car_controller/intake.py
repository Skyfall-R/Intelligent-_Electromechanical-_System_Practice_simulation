# -*- coding: utf-8 -*-
"""进料子流程：铲板放下 -> 拨轮转到 0° -> 连续负转一整圈。

【动作序列（用户 2026-08-16 定的，逐条对过 CAD 几何）】
    ① 铲板放到 0°（落下位），拨轮从停放角 -60° 【正转】到 0°
       —— 空载抬手，叶尖从离地 10 mm 抬到 82 mm，从物块上方越过去，落在物块【前方】
    ② 拨轮从 0° 【连续负转半圈到 -180°】：叶片自上而下扫过物块，
       把它沿铲板推过 21.7 mm 进舱门槛。叶尖终点 x=0.1321，已越过门槛 2.9 mm
    ②b 扫到一半（叶片过 -90°，物块已经被拨上铲板）时，**铲板同步向上旋转一点**。
       这是用户 2026-08-17 明确的机构意图：铲板和拨轮是【配合着工作】的，不是各干各的。
       抬铲板把斜面转陡、把物块往舱里送得更深，实测意义在于：
       上一版铲板全程不动，物块只被顶到舱口边上，叶片退回时又刮到它，
       负载从 86% 一路冲到 98% 额定、连退让三次判卡料 —— 就卡在这儿。

    ③ 拨轮【原路退回 0°】：叶片从舱口里退出来、抬到 82 mm 高，卸料通道全开。
       这一步不是可选项 —— 叶片停在 -180° 就正堵在舱口，下一个物块进不来、推板也推不出去。
       退回不会把物块扒出来：叶尖最靠里只到 x=0.1321（伸进舱 2.9 mm），
       物块已经落在 x<0.132，两者不相交；退回途中叶尖高度 81.7->53.4 mm，
       始终高过物块顶面 51.7 mm。整个行程 0°->-180°->0° 在【一圈之内】。

【上一版错在哪（这多半就是"叶片碰到了物块、物块没走掉"的真因）】
上一版把拨轮当【往复摆臂】：限位 (-165°, 0°)，扫到 -140° 再正转摆回停放角。
-140° 时叶尖在 x=0.1514，比门槛 0.1350 还靠前 16.4 mm —— 物块只是被顶到舱口边上，
**还没进去**；紧接着叶片正转回来，等于又把它扒拉出来。
八轮实验换叶片形状、换摩擦、换时序都没用，因为改的都不是这件事。

【为什么全程还要看舵机负载】
物块只有 10 g，力大了打飞、力小了推不动。舵机负载是实机上唯一能观测到
"机构在受力"的量（总线舵机回读）。判据：
  · < TOUCH(0.020 N·m)：叶片在空气里 -> 快扫省时间
  · 越过 TOUCH：碰到了 -> 记下相位，降速慢推
  · 逼近 LIMIT(额定 85%)：**退让 8°、等 0.2 s、半速再试**，绝不硬顶（硬顶就是堵转烧舵机）
  · 退让 3 次过不去：判卡料，换一个铲板抬角重试

【为什么"换铲板抬角"是有物理依据的重试，不是碰运气】
铲板绕 (128.8, 2.5) 转，抬 φ 度前坡倾角就变。物块爬不上去的判据是
    θ_坡 > arctan(μ_地) − arctan(μ_铲)
换 φ 是在【改判据本身】。注意主流程按用户的序列【铲板不抬】，抬角只在重试时用。

【行程校核】整套动作只用到 [-186°, +6°]，一圈之内，STS3032 位置模式够用。
（推板不同：推板要转 2.73 圈，那个仍然必须走电机模式 + 多圈计数。）
"""
from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import car_params as P                                       # noqa: E402

TWO_PI = 2 * math.pi


class Intake:
    RATE = 1.2                   # 叶片指令角速度上限 (rad/s)，碰到东西后减半
    BACK_OFF = math.radians(8)
    LIFTS = (0.0, P.SCOOP_LIFT * 0.5, P.SCOOP_LIFT)   # 主流程铲板不抬；重试才换角

    def __init__(self, hal, log):
        self.h = hal
        self.log = log
        self.base = 0.0          # 行程在一圈之内，不做多圈累加；保留字段免得到处改
        self.reset()

    # ---------------------------------------------------------------- 角度
    def park_angle(self):
        """搜索/接近时的停放角（叶片在相机视场之外）。"""
        return P.PADDLE_PARK

    def open_angle(self):
        """卸料通道全开的角度：叶尖水平朝前、离地 82 mm，高过 25~30 mm 的物块。"""
        return P.PADDLE_OPEN

    def reset(self):
        self.st = "idle"
        self.cmd = self.park_angle()
        self.t0 = 0.0
        self.tries = 0
        self.yield_n = 0
        self.touch_ang = None
        self.slow = False
        self.done_ok = False
        self.assist = 0.0
        self.vision_gone = None      # 由 Auto 用相机复核后填：True=车头前已经没有色块了

    def busy(self):
        return self.st not in ("idle", "ok", "fail")

    def start(self):
        keep = self.base
        self.reset()
        self.base = keep
        self.st = "ready"
        self.t0 = self.h.t
        self.log(self.h.t, "②-3 收纳：铲板放下 -> 拨轮抬到 0° -> 负转到 -180°(扫入) "
                           "-> 原路退回 0°(开口)")

    # ------------------------------------------------------------------
    def _move_paddle(self, target, dt, tol=math.radians(4)):
        """把叶片指令以限定角速度推向 target，返回是否已到位。"""
        rate = self.RATE * (0.5 if self.slow else 1.0)
        step = rate * dt
        if abs(target - self.cmd) <= step:
            self.cmd = target
        else:
            self.cmd += step * (1 if target > self.cmd else -1)
        self.h.servo("paddle", self.cmd, speed=P.PADDLE_W_MAX)
        return abs(self.h.servo_pos("paddle") - target) < tol

    def _guard(self, load, t):
        """负载保护。返回 True 表示已经切到退让状态，调用方应立刻 return。"""
        # 【先记"碰到了"，再判"超限"】——顺序反了的话，负载一步就从空载跳过额定上限时
        # touch_ang 永远是 None，后面会把明明顶住了的一轮报成"没碰到物块"。
        # 走查里重载那一组就是这么被报错的。
        if self.touch_ang is None and load > P.INTAKE_TORQUE_TOUCH:
            self.touch_ang = self.h.servo_pos("paddle")
            self.slow = True
            self.log(t, "叶片在 %.0f° 碰到物块（负载 %.3f N·m = %.0f%% 额定），转慢推"
                     % (math.degrees(self.touch_ang), load, 100 * load / P.SERVO_RATED_NM))
        if load > P.INTAKE_TORQUE_LIMIT:
            self.st, self.t0 = "yield", t
            self.log(t, "负载 %.3f N·m = %.0f%% 额定，退让 %.0f°（绝不硬顶）"
                     % (load, 100 * load / P.SERVO_RATED_NM, math.degrees(self.BACK_OFF)))
            return True
        return False

    def run(self):
        h, t, dt = self.h, self.h.t, self.h.dt
        load = h.servo_load("paddle")

        # ---------- ① 铲板放下 + 拨轮抬到 0° ----------
        if self.st == "ready":
            # ① 拨轮往前转到 0° 的同时，铲板【往下放一点】，放到位后就不动了
            lift = P.SCOOP_DOWN + self.LIFTS[min(self.tries, len(self.LIFTS) - 1)]
            h.servo("scoop", lift, speed=P.SCOOP_W_MAX)
            at_paddle = self._move_paddle(P.PADDLE_OPEN, dt)
            at_scoop = abs(h.servo_pos("scoop") - lift) < math.radians(3)
            if (at_paddle and at_scoop) or t - self.t0 > 3.0:
                self.st, self.t0 = "sweep", t
                self.slow = False
                self.touch_ang = None
                self.yield_n = 0

        # ---------- ② 负转半圈，把物块扫进舱（后半段铲板同步上抬）----------
        elif self.st == "sweep":
            if self._guard(load, t):
                return
            # 【铲板与拨轮配合】叶片过 -90° 之后，物块已经被拨上铲板，
            # 这时铲板按扫掠进度线性抬起，把物块顺着斜面往舱里送深一点。
            # 抬到 SCOOP_ASSIST（比卸货用的 SCOOP_LIFT 小），不用抬满。
            # ② 铲板保持在下放位【不动】；等叶片扫到 -90° 才向上抬一下
            ang = self.h.servo_pos("paddle")
            h.servo("scoop", P.SCOOP_ASSIST if ang < math.radians(-90) else P.SCOOP_DOWN,
                    speed=P.SCOOP_W_MAX)
            if self._move_paddle(P.PADDLE_SWEEP_IN, dt) or t - self.t0 > 8.0:
                self.log(t, "半圈扫入完成（叶尖已越过门槛 2.9 mm）")
                self.st, self.t0 = "open", t
                self.slow = False

        # ---------- ③ 原路退回 0°，把叶片从舱口退出来 ----------
        elif self.st == "open":
            if self._guard(load, t):
                return
            # 铲板【保持抬起】直到叶片退过 -140°（叶尖降到物块顶面高度的那一段），
            # 让开之后再落下。先落下再退，等于把刚送进去的物块又放回叶片的路上。
            ang = self.h.servo_pos("paddle")
            if ang < math.radians(-140):
                h.servo("scoop", P.SCOOP_ASSIST, speed=P.SCOOP_W_MAX)
            else:
                h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
            if self._move_paddle(P.PADDLE_OPEN, dt) or t - self.t0 > 6.0:
                self.st, self.t0 = "verify", t
                self.log(t, "叶片退回 0°，叶尖抬到 82 mm，卸料通道全开")

        # ---------- 负载超限：退让，绝不硬顶 ----------
        elif self.st == "yield":
            self._move_paddle(min(P.PADDLE_RANGE[1], self.cmd + self.BACK_OFF), dt)  # 正转让开
            if t - self.t0 > 0.35:
                self.yield_n += 1
                self.slow = True
                if self.yield_n >= 3:
                    self.log(t, "退让 3 次仍过不去，判卡料")
                    self.st, self.t0 = "verify", t
                else:
                    # 回到刚才那一段继续（还没到 -180° 就继续扫，否则继续开口）
                    back = "sweep" if self.cmd > P.PADDLE_SWEEP_IN + math.radians(3) else "open"
                    self.st, self.t0 = back, t

        # ---------- ④ 复核 ----------
        elif self.st == "verify":
            # 判据两条取【与】：
            #   ① 这一轮碰到过，且现在负载已落回空载（力矩链路说它被推走了）
            #   ② 相机复核：车头 0.35 m 内已经没有色块（视觉链路说它不在原地了）
            # 两条失效模式互不相关 —— 力矩会被卡料骗、视觉会被遮挡骗，一起看才可信。
            h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
            if self.vision_gone is None:
                return                      # 等 Auto 把相机复核结果填进来
            ok = (self.touch_ang is not None and load < P.INTAKE_TORQUE_TOUCH
                  and self.vision_gone)
            self.tries += 1
            if ok:
                self.done_ok = True
                self.st = "ok"
                self.log(t, "进料成功（第 %d 次尝试）" % self.tries)
            elif self.touch_ang is None:
                # 整圈扫下来一次都没碰到 = 车头前面【根本没有东西】，
                # 换铲板抬角是白搭（抬角改的是"爬不爬得上斜面"，不是"有没有东西"）。
                # 立刻收手，让上层重新接近/重新识别，省下两整圈的时间。
                self.st = "fail"
                self.log(t, "整圈扫完一次都没碰到东西 —— 物块不在这儿，不再换角度空试，"
                            "交回上层重新接近")
            elif self.tries >= P.INTAKE_MAX_RETRY:
                self.st = "fail"
                self.log(t, "试了 %d 次仍未成功，放弃这一个，整局继续" % self.tries)
            else:
                self.log(t, "第 %d 次未成功（%s），换铲板抬角 %.0f° 重试"
                         % (self.tries, "没碰到物块" if self.touch_ang is None else "物块没走掉",
                            math.degrees(self.LIFTS[min(self.tries, len(self.LIFTS) - 1)])))
                self.st, self.t0 = "ready", t
                self.slow = False
                self.touch_ang = None
                self.yield_n = 0
                self.vision_gone = None
