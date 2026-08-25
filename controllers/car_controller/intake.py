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

# 排障轨迹：TRACE=1 时把进料每一步的指令角/实际角/负载/铲板角/前蹭量都写下来。
# 不开时完全不产生开销，整局跑分不受影响。
TRACE = None
if os.environ.get("TRACE", "") == "1":
    _d = os.path.join(os.path.dirname(os.path.dirname(
        os.path.dirname(os.path.abspath(__file__)))), "results")
    if not os.path.isdir(_d):
        os.makedirs(_d)
    TRACE = open(os.path.join(_d, "intake_trace.csv"), "w", encoding="utf-8", buffering=1)
    TRACE.write("t,st,cmd_deg,pos_deg,load,scoop_deg,crept\n")


class PaddleBaseline:
    """拨轮【空载力矩基线】—— 开机时自己标一次，之后所有"碰到没碰到"都看残差。

    【为什么必须有这个】2026-08-19 抓到的最贵的一个 bug：
    一整局 8 个物块全都真进了舱（裁判真值），可控制器**一次成功都没记上**，
    每一轮都报"物块没走掉"、重试 3 次、累计数停在 0 ——
    于是车以为自己是空的，t=209 s 就进待命，白站了 190 s，最后只送达 7 个。

    根因是个很朴素的量纲问题：判据写的是 `load < INTAKE_TORQUE_TOUCH(0.02 N·m)`，
    而**叶片自重对电机轴的静力矩，在叶片水平时就有 0.025 N·m**（实测 trace），
    比门限还大。也就是说这条判据【在任何情况下都不可能成立】。
    2026-08-16 定 0.02 的时候叶片质量是 0.014 kg；一体件重写后按 TPU 真实密度
    1200 kg/m³ 算出来是 0.0298 kg，静力矩翻倍，就把门限压穿了。

    【为什么不用解析重力补偿】算得出来，但对不准：柔性叶片挂在扭簧上会下垂
    （TPU k=0.11 N·m/rad -> 静态下垂 6.6°），还会摆，实测残差 ±0.010 N·m，
    解析式误差 30%。而且**夜跑要比四种材料**：铝叶片密度 2700，静力矩是 TPU 的
    2.3 倍，任何写死的绝对门限都会在换叶片时失效 —— 那组数据就白跑了。

    【做法】开机自检那 3 s 里，铲板是空的、车不动，正好把拨轮从停放角慢扫到
    扫入角走一遍，把 load(角度) 记成一张表。之后每一轮进料都用
        残差 = 当前 load − 基线(当前角度)
    来判。这样叶片换材料、换长度、换刚度，基线自动跟着变，判据不用改。
    这也正是真机上做重力/摩擦辨识的标准做法，不是仿真取巧。
    """

    NBIN = 48                    # 角度分箱，覆盖 PADDLE_RANGE

    def __init__(self):
        self.lo = P.PADDLE_RANGE[0]
        self.hi = P.PADDLE_RANGE[1]
        self._sum = [0.0] * self.NBIN
        self._n = [0] * self.NBIN
        self.ready = False

    def _bin(self, ang):
        f = (ang - self.lo) / max(1e-9, self.hi - self.lo)
        return max(0, min(self.NBIN - 1, int(f * self.NBIN)))

    def learn(self, ang, load):
        b = self._bin(ang)
        self._sum[b] += load
        self._n[b] += 1

    def finish(self):
        """把没采到的箱用邻居插值补上，标定完成。"""
        v = [self._sum[i] / self._n[i] if self._n[i] else None for i in range(self.NBIN)]
        known = [i for i, x in enumerate(v) if x is not None]
        if not known:
            return False
        for i in range(self.NBIN):
            if v[i] is None:
                j = min(known, key=lambda k: abs(k - i))
                v[i] = v[j]
        self.base = v
        self.ready = True
        return True

    def resid(self, ang, load):
        """残差 (N·m)：当前负载减掉这个角度上的空载基线。没标定完就退化成原始值。"""
        if not self.ready:
            return load - P.INTAKE_TORQUE_TOUCH * 0.5
        return load - self.base[self._bin(ang)]


class Intake:
    # 【扫入速度】2026-08-18 实测：整局 600 s 里有 353 s（59%）车是站着不动的，
    # 全部是 intake 那 53 次、每次 6.1 s 的扫料 —— 用户看到的"莫名其妙停 5 s"就是它。
    # 扫 0°->-165° 再回来，纯转角 330°，1.2 rad/s 要 4.8 s，碰到料再减半就到 6+ s。
    # 舵机上限 PADDLE_W_MAX=1.5 rad/s，提到 1.45（留 3% 余量），
    # 碰到料后从"减半"改成"打七五折"——力量本来就有 33 倍余量（额定叶尖 1.44 N
    # vs 推动一个 10 g 物块只需 0.044 N），减半纯粹是过度保守。
    # 【叶片指令角速度：直接用叶片预设里的那个数，不再单独拍一个】
    # 上一版这里写死 1.45 rad/s，而世界文件里舵机的 maxVelocity 是 PADDLE_W_MAX。
    # 两个数各管一半：真正决定扫多快的是【小的那个】，也就是这里的 1.45 ——
    # 结果是"把 PADDLE_W_MAX 提上去也没用"，改了半天扫入时间纹丝不动。
    # 现在统一到预设的 sweep_w：面板上拖这一个滑块，仿真里就真的变快变慢。
    RATE = P.PADDLE_W_MAX        # 叶片指令角速度上限 (rad/s)，由叶片预设给
    BACK_OFF = math.radians(8)
    LIFTS = (0.0, P.SCOOP_LIFT * 0.5, P.SCOOP_LIFT)   # 主流程铲板不抬；重试才换角

    # ---------------- 扫入期间【车继续往前蹭】----------------
    # 【为什么必须蹭】2026-08-17 实测得到的最关键一条：
    # 停着不动扫，物块只是被叶片沿地面往后推，推到铲板舌尖就【顶住】——
    # 舌尖是趴在地上的薄片，可它自己不会钻到物块底下去。
    # 这就是簸箕：你不往前推，扫帚扫一天也扫不进去。
    # 所以扫入的下降段要让车以很慢的速度继续前进，把舌尖【铲到物块底下】。
    # 距离怎么定：停车时舌尖在物块后方约 16 mm，物块要落到圆弧起点(x≈0.19)
    # 还差约 45 mm，所以蹭 50 mm 封顶，多了会撞到下一个物块。
    # 【前蹭还留着，但缩到 30 mm】用户要"停下来收集"，而舌尖钻到物块底下这件事
    # 是机构上必须的（站着扫等于拿簸箕在原地空扫）。折中：
    # 前后两次计数都在【车停稳】时做，中间扫入那 0.4 s 允许蹭 30 mm ——
    # 30 mm 远小于计数半径 450 mm，不影响"少了几个"这个判据。
    CREEP_V = 0.045              # m/s
    CREEP_MAX = 0.030            # m，位移硬上限
    CREEP_UNTIL = math.radians(-105)   # 叶片转过这个角就停止前蹭（物块已上弧面）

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
        self.base = PaddleBaseline()      # 空载力矩基线（开机标定）
        self.touch_ang = None
        self.slow = False
        self.done_ok = False
        self.assist = 0.0
        self.crowded = False   # 由 Auto 按车上已收数填；True = 这一轮铲板不动
        self.vision_gone = None      # 由 Auto 用相机复核后填：True=车头前已经没有色块了
        self.crept = 0.0             # 本轮已经往前蹭了多少米
        self.low_entry = False       # True = 贴墙取料，从 -45° 起扫而不是 0°
        self._last_pos = None        # 堵转判据用：上一次"确实转动了"的角度与时刻
        self._last_t = 0.0

    # ------------------------------------------------------------------
    def creep_v(self):
        """这一步该以多快往前蹭（m/s）。Auto 在 intake 状态里照这个发车速。

        只在【扫入的下降段】蹭：叶片从 0° 压到 CREEP_UNTIL 这一段，
        正是"叶片压住物块、舌尖往物块底下钻"的窗口。
        退让(yield)时也照蹭 —— 叶片让开的同时舌尖继续钻，正好解楔。
        其余阶段一律 0：开口、抬铲板、复核都不能再动车，否则会把刚收的料带出去。
        """
        # ready 也要蹭：上层现在提前 50 mm 就把车交过来（不刹车），
        # 这一段正是"车还在走、叶片已经开始下压"的同时性窗口。
        # ============ 【back：退到甜点再重试】2026-08-20 实测定位 ============
        # 真值对比（nearest_block.csv vs 日志里"物块在车体 x=…"）说得很清楚：
        # 19 次停稳取料里有 8 次，真实物块在车体 x≈0.167~0.174 m，
        # 而地图/EKF 报的是 0.248 m —— 车其实是【一路顶着物块往前推】，
        # 直到铲板前刃把它抵住才停，所以它总是停在"前刃 + 半个物块"那个距离上。
        # 关键在于：**拨轮转轴在车体 x = 0.1909 m**。
        # 物块被推到 0.168 m 就已经【跑到转轴后面】了，
        # 叶片再扫下来只会把它往前推，不可能把它耙进舱 ——
        # 这正是日志里连着出现"扫入到位…物块没走掉"的物理原因。
        # 原来的重试只换铲板抬角（15°/30°），改的是"爬不爬得上斜面"，
        # 对"物块在转轴后面"这个几何毫无作用，所以三次必然全废。
        # 正确的动作是【把车退回去】：退 55 mm 就把 0.168 送回 0.223（甜点 0.219）。
        if self.st == "back":
            return -self.BACK_V
        if self.st not in ("ready", "sweep", "yield"):
            return 0.0
        if self.crept >= self.CREEP_MAX:
            return 0.0
        if self.h.servo_pos("paddle") <= self.CREEP_UNTIL:
            return 0.0
        return self.CREEP_V

    def busy(self):
        return self.st not in ("idle", "ok", "fail")

    BACK_V = 0.15          # m/s，松爪退开时的车速
    # 退到物块重新落进相机可报范围（近界 0.358 m）之外：
    # 卡住时物块在 x≈0.16，退 0.28 m 之后是 0.44 m，留足余量。
    BACK_M = 0.28

    # 【贴墙取料的起扫角】叶片转到 0° 时叶尖伸到 x=0.2734（车头包络之外），
    # 贴着墙停车时它会先撞墙。而叶片要扫到约 -45° 才降到物块高度（25 mm），
    # 那时叶尖只伸到 x=0.2474 —— 比车身前沿 0.2490 还靠里。
    # 所以贴墙那一次【从 -45° 起扫】，全程没有任何东西越过车身包络。
    LOW_ENTRY = math.radians(-45.0)

    def start(self, low_entry=False):
        keep = self.base
        self.reset()
        self.base = keep
        # 【从当前真实角度起算】reset() 把 cmd 设成停放角 -60°，
        # 而接近段早就把叶片预置到 0° 了。上一版一进 ready 就按 -60° 发指令，
        # 叶片先【弹回去 60°】再往下扫 —— 白跑 105°，纯浪费。
        self.cmd = self.h.servo_pos("paddle")
        self.low_entry = low_entry
        self.st = "ready"
        self.t0 = self.h.t
        self.log(self.h.t, "②-3 收纳：铲板放下 -> 拨轮抬到 0° -> 负转到 -180°(扫入) "
                           "-> 原路退回 0°(开口)")

    # ------------------------------------------------------------------
    def _move_paddle(self, target, dt, tol=math.radians(4)):
        """把叶片推向 target，返回是否已到位。

        【2026-08-18 去掉自己那一层限速】原来这里再做一次指令限斜率（RATE），
        而世界文件里舵机本身就有 maxVelocity=PADDLE_W_MAX。两层限速叠在一起，
        真正生效的是【小的那个】，于是"改一个不动另一个"就完全没效果，
        我为此查了很久。现在只留舵机那一层：指令直接给终点，速度由 maxVelocity 限。
        少了一层慢启动，扫入时间从 0.48 s 掉到接近理论值。

        self.cmd 仍然维护，但只作为"当前意图角"给 creep 判据用，不再限速。
        """
        self.cmd = target
        self.h.servo("paddle", target,
                     speed=P.PADDLE_W_MAX * (0.7 if self.slow else 1.0))
        return abs(self.h.servo_pos("paddle") - target) < tol

    def _guard(self, load, t):
        """负载保护。返回 True 表示已经切到退让状态，调用方应立刻 return。"""
        # 【先记"碰到了"，再判"超限"】——顺序反了的话，负载一步就从空载跳过额定上限时
        # touch_ang 永远是 None，后面会把明明顶住了的一轮报成"没碰到物块"。
        # 走查里重载那一组就是这么被报错的。
        # 【用残差判碰撞，不用绝对负载】绝对负载里绝大部分是叶片自重，
        # 而自重随角度、随叶片材料变，绝对门限必然误判（见 PaddleBaseline 的注释）。
        if self.touch_ang is None and self.base.resid(
                self.h.servo_pos("paddle"), load) > P.INTAKE_TOUCH_DELTA:
            self.touch_ang = self.h.servo_pos("paddle")
            self.slow = True
            self.log(t, "叶片在 %.0f° 碰到物块（负载 %.3f N·m = %.0f%% 额定），转慢推"
                     % (math.degrees(self.touch_ang), load, 100 * load / P.SERVO_RATED_NM))
        # 【判据从"扭矩超限"改成"堵转"】2026-08-17 实测发现的坑：
        # Webots 里 getTorqueFeedback() 读回来的是【位置环这一步实际输出的力矩】，
        # 它跟"跟踪误差"强相关，跟"有没有碰到东西"关系不大 ——
        # 实测叶片在【完全空载】的回程里也能读到 0.116~0.167 N·m（因为在加速追指令），
        # 于是每一轮都被误判成卡料。真车读电流其实也有同样的问题（加速电流≠堵转电流）。
        #
        # 现在世界文件里舵机的 maxTorque 直接写成【额定值】，
        # 物理上不可能超额定（用户的硬约束由仿真器强制执行，不再靠算法自觉）。
        # 于是"顶不动"的唯一表征就是【出力已经顶到上限，角度却不动】= 堵转。
        pos = self.h.servo_pos("paddle")
        if self._last_pos is None:
            self._last_pos, self._last_t = pos, t
        moved = abs(pos - self._last_pos)
        if moved > math.radians(1.5) or t - self._last_t > 1.0:
            self._last_pos, self._last_t = pos, t
        stalled = (load > P.SERVO_RATED_NM * 0.92
                   and moved < math.radians(1.5) and t - self._last_t > 0.45)
        if stalled:
            self.st, self.t0 = "yield", t
            self._last_pos = None
            self.log(t, "堵转：出力已到额定上限 %.3f N·m 而 %.2f s 只转了 %.1f°，"
                        "退让 %.0f°（绝不硬顶）"
                     % (load, t - self._last_t, math.degrees(moved),
                        math.degrees(self.BACK_OFF)))
            return True
        return False

    def run(self):
        h, t, dt = self.h, self.h.t, self.h.dt
        load = h.servo_load("paddle")
        self.crept += self.creep_v() * dt         # 记账：这一轮已经蹭了多远
        if TRACE is not None:                     # 排障用：每一步都记，事后和物块轨迹对齐
            TRACE.write("%.3f,%s,%.2f,%.2f,%.4f,%.2f,%.4f\n"
                        % (t, self.st, math.degrees(self.cmd),
                           math.degrees(h.servo_pos("paddle")), load,
                           math.degrees(h.servo_pos("scoop")), self.crept))

        # ---------- ① 铲板放下 + 拨轮抬到 0° ----------
        if self.st == "ready":
            # ① 拨轮往前转到 0° 的同时，铲板【往下放一点】，放到位后就不动了
            lift = P.SCOOP_DOWN + self.LIFTS[min(self.tries, len(self.LIFTS) - 1)]
            h.servo("scoop", lift, speed=P.SCOOP_W_MAX)
            at_paddle = self._move_paddle(
                self.LOW_ENTRY if self.low_entry else P.PADDLE_OPEN, dt)
            at_scoop = abs(h.servo_pos("scoop") - lift) < math.radians(3)
            # 【别在这儿干等】铲板和拨轮在 approach 途中就已经预置到位了，
            # 这里再等一遍等于白停 —— 放宽到 0.8 s 兜底。
            if (at_paddle and at_scoop) or t - self.t0 > 0.8:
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
            # ② 【铲板全程不动】，保持"落到位"的共心姿态 ——
            # 只有共心时叶片才能完整扫过整个铲板面、间隙处处相等。
            # 扫的过程中一旦抬铲板，圆心就离开拨轮轴，共心被破坏，反而冲突。
            h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
            # 【舱里有料时行程要浅一点】叶片扫到 -165° 时叶尖伸到 x=0.1088，
            # 而舱口前沿在 0.1163 —— 舱里前排那个物块正好挡在行程上。
            # 实测：前几轮 0 次堵转、6.8 s 收一个；舱里攒了几个之后
            # 同一个动作变成 9 次堵转、22 s 放弃（用户报的"多个物块就扫不进来"）。
            # 退到 -158°：叶尖少伸 3.3 mm，而物块后沿仍越过门槛 5.3 mm，照样进得去。
            # 根因是舱底只有 1.82° 的坡（tan=0.032 << 摩擦 0.30），
            # 物块进来就停在舱口不往后滑 —— 那一条要改 CAD，这里只能绕。
            goal_in = math.radians(-158) if self.crowded else P.PADDLE_SWEEP_IN
            if self._move_paddle(goal_in, dt) or t - self.t0 > 8.0:
                self.log(t, "扫入到位（叶尖扫完整块铲板面，物块已在铲板尾端）")
                self.st, self.t0 = "assist", t
                self.slow = False

        # ---------- ③ 拨轮到位【停稳之后】，铲板抬一下，把物块送过门槛 ----------
        # 【顺序为什么是"先抬铲板、后退叶片"】—— 实测定的，不是我随便排的。
        # 叶片停在 -152° 时物块正压在铲板尾端，离门槛还差最后 6 mm；
        # 这 6 mm 叶片够不到（轴到门槛 79.6 mm vs 叶尖 82.5 mm），只能靠铲板抬。
        # 如果反过来先退叶片，叶片会顺原路把这个还没进舱的物块【整个刮回车外】
        # ——上一版就是这样，实测负载冲到 124% 额定，物块被拖回 x=0.21。
        # 用户说的"等拨轮归位之后铲板再运动"，归位指的是【转到位停稳】，
        # 这里满足：叶片先停，铲板才动，两者从头到尾没有同时运动。
        elif self.st == "assist":
            # 舱内挤的时候不是"不抬"（不抬就永远进不去），而是【少抬一点】，
            # 只把料送过门槛、不往里硬顶，免得撞到已有的物块。
            # 【驻留从 0.35 s 收到 0.12 s】旧 CAD 里物块要从铲板尾端爬上门槛 5.2 mm，
            # 抬完得等它自己滚进去；新 CAD 门槛只比铲板尾端高 1.5 mm，
            # 铲板一抬物块立刻越过，不需要等。
            goal = P.SCOOP_ASSIST * (0.6 if self.crowded else 1.0)
            h.servo("scoop", goal, speed=P.SCOOP_W_MAX)
            if (abs(h.servo_pos("scoop") - goal) < math.radians(3) and t - self.t0 > 0.12) \
                    or t - self.t0 > 0.8:
                h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
                # 【先复核、后退叶片】—— 顺序反过来了，理由是实测打脸的：
                # 上一版为了省时间，叶片一开始回程就去采"收之后"的帧。
                # 结果每一轮都判"收进去 0 个"：那时候物块【刚被送过门槛、还在舱口】，
                # 相机照样看得见，前后一减就是 0。
                # 正确的顺序是：铲板抬完 -> 物块已经落进舱、从视野里消失 -> 这时候再数。
                # 而【退叶片】不需要谁盯着，指令发给舵机就行，
                # 剩下那 0.4 s 回程和"开去下一个目标"重叠掉，一点不耽误。
                self.st, self.t0 = "verify", t

        # ---------- ④ 叶片退回 0°：卸料通道全开，也给下一个物块让路 ----------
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
                    back = ("sweep" if self.h.servo_pos("paddle") > P.PADDLE_SWEEP_IN + math.radians(8)
                    else "assist")
                    self.st, self.t0 = back, t

        # ---------- ④ 复核 ----------
        elif self.st == "back":
            # ============ 【松爪 + 退开，然后交回上层重新看】2026-08-20 ============
            # 真值把这条挖出来了，而且它是整套系统最贵的一个缺陷：
            #   nearest_block.csv 里出现过 t=81.6→147.5（65.9 s）、
            #   t=238.9→293.6（54.7 s）、t=183.3→206.8（23.6 s）三段，
            #   最近的地面物块在【车体系】里一直保持 x≈0.15~0.30 m 不变，
            #   也就是说物块被卡在车头上，跟着车在场地里被推着走了一分多钟。
            # 用户看到的"眼前的物块怎么都不收""小车怼着到处乱窜"就是这个 ——
            # 物块确实在车正前方，可它在 VISION_SELF_LOAD_X(0.358 m) 的近界里面，
            # 相机按设计根本不上报，于是上层完全不知道自己顶着一个球在跑。
            #
            # 第一版只是"退 55 mm 再扫一遍"：实测退是真的退了（真值 67 mm），
            # 但物块跟着一起退，车体系坐标纹丝不动 —— 说明它是被机构【夹住】的，
            # 不是单纯被推着。所以退车之前必须先【松爪】：
            #   铲板抬到 SCOOP_LIFT（前刃离地 18.9 mm，不再兜住物块）
            #   拨轮抬到 PADDLE_UP（叶尖从 x=0.273 缩回 0.119，退到物块后面）
            # 退够 BACK_M 之后【不原地重扫】，而是判失败交回上层：
            # 退开 0.28 m 以后物块落在 0.43 m 左右，重新回到相机能报的范围，
            # 上层可以用一次真正的观测重新对准，而不是再赌一次同样的几何。
            self.h.servo("scoop", P.SCOOP_LIFT, speed=P.SCOOP_W_MAX)
            self.h.servo("paddle", P.PADDLE_UP, speed=P.PADDLE_W_MAX)
            self.cmd = P.PADDLE_UP
            if (abs(self.h.odo_m() - self.back0) > self.BACK_M
                    or t - self.t0 > 2.5):
                self.h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
                self.st = "fail"
                self.log(t, "已松爪并退开 %.0f mm —— 交回上层重新观测再对准"
                         % (abs(self.h.odo_m() - self.back0) * 1000))

        elif self.st == "verify":
            # 判据两条取【与】：
            #   ① 这一轮碰到过，且现在负载已落回空载（力矩链路说它被推走了）
            #   ② 相机复核：车头 0.35 m 内已经没有色块（视觉链路说它不在原地了）
            # 两条失效模式互不相关 —— 力矩会被卡料骗、视觉会被遮挡骗，一起看才可信。
            h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
            # ============ 【复核不再等相机，改成"事后自纠"】============
            # 三次实测把这条路走死了，理由是几何的，不是调参能解决的：
            #     相机地面盲区 0.2735 m，而进料甜点上物块只有 0.219 m
            #     -> **停在甜点时，目标不管收没收都看不见**
            # 想让它可见就得退开 ≥100 mm 再拍，那要多花 0.5 s，
            # 一轮进料怎么也压不到 1 s 以内。
            #
            # 换个思路：判"这一轮成没成"用【力矩链路】（碰到过 + 负载已回落），
            # 相机的作用挪到【事后】——车开走的路上 see() 每帧都在跑，
            # 如果那个物块其实还在原地，它会在 0.70 m 内被重新看到，
            # 地图条目自动从 done 复活成 todo，车会再回来收，累计数也跟着回退。
            # 也就是说：**误判不会沉默地丢球，只会晚几秒被纠正**。
            # 相机仍然在计数链路里（用户要的 OpenMV 计数），只是从"同步关卡"
            # 变成了"异步纠错"。代价说清楚：这一轮的判断可靠性低一档，
            # 靠后面的复活兜底。
            resid = self.base.resid(h.servo_pos("paddle"), load)
            ok = (self.touch_ang is not None and resid < P.INTAKE_TOUCH_DELTA)
            if self.vision_gone is False:
                ok = False                  # 相机明确说"还在原地"才推翻力矩判据
            self.tries += 1
            # 判完就把叶片指令发回 0°，舵机自己走；车这边直接交回上层去开路。
            h.servo("paddle", P.PADDLE_OPEN, speed=P.PADDLE_W_MAX)
            self.cmd = P.PADDLE_OPEN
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
                self.log(t, "第 %d 次未成功（物块没走掉）—— 多半是被顶到转轴(%.0f mm)后面"
                            "或卡在车头上了，先松爪退 %.0f mm 再重新观测"
                         % (self.tries, P.PADDLE_AXIS_X * 1000, self.BACK_M * 1000))
                # ============ 【失败重试分两级：先便宜的，再贵的】2026-08-20 ============
                # 用 rig 场景（物块排成一行、彼此隔开）把机构单独拉出来对照：
                #     8/19 那一版：进料成功 5、失败重试 13 次、进舱 5
                #     加了"松爪退开"这一版：进料成功 5、失败 3 次、进舱 5
                # 结论很清楚：**机构成功率一直是约 5/8，不是 100%**，
                # 而且两种重试策略换来的成功数完全一样 —— 一次扫入成不成，
                # 在【停车那一刻的几何】就定了，重试基本救不回来。
                # 既然救不回来，就别用贵的救：
                #     第 1 次失败 -> 原地换铲板抬角重扫（0.7 s，旧版做法）
                #     第 2 次失败 -> 才松爪退开 280 mm（2.5 s）。
                #     那个动作真正的用途是【把卡在车头上的物块放掉】，
                #     而卡住必然连着失败两次，所以放到第二级不会漏掉它。
                # pair 场景里 34 次松爪退开 x 2.5 s ≈ 85 s，占了整局 46% 的
                # intake 时间；分两级之后这一块能砍掉大半。
                if self.tries < 2:
                    self.st, self.t0 = "ready", t
                    self.slow = False
                    self.yield_n = 0
                    self.vision_gone = None
                    self.cmd = self.h.servo_pos("paddle")
                    self.crept = 0.0
                    return True
                self.st, self.t0 = "back", t
                self.back0 = self.h.odo_m()
                self.slow = False
                # ============ 【绝对不能在这里清 touch_ang】2026-08-20 ============
                # 上一版在这里写了 self.touch_ang = None，那是照抄"重扫前复位"的
                # 老写法，可 back 之后是直接 fail 交回上层的，不再重扫。
                # 而上层判"是幽灵还是真物块"用的就是这一个变量：
                #     elif self.intake.touch_ang is None: kill_ghost(...)
                # 于是【每一次"碰到了但没收进去"都被上报成"叶片整圈扫过去什么都没碰到"】,
                # 一个真物块当场被判成幽灵。
                # 用户机器上那一局的指纹就是这个：37 次"判幽灵"配 38 次"复活" ——
                # 判死（因为 touch_ang 被清了）→ 0.03 s 后相机在 0.45 m 处又看见它
                # （因为它本来就真的在那儿）→ 复活 → 再判死…… 整局 211 s 全在这个圈里。
                # 这条是我上一轮改"松爪退开"时引入的回归，不是原有缺陷。
                self.yield_n = 0
                self.vision_gone = None
