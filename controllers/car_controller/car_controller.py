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
ROOT = os.path.dirname(os.path.dirname(HERE))      # 项目根（blade_presets.json 在这儿）
RESULTS = os.path.join(ROOT, "results")
_LOG = None
# 【视觉原始测量记录】把每一帧的检测结果写成 CSV，事后和裁判的真值
# （blocks.csv + truth.csv）逐条配对，量出反投影的系统偏差。
# 反投影把色块当成【贴地】的点，可实际质心离地有半个物块高（红 12.5 / 黄 15 mm），
# 相机架在 184 mm 高俯视，射线延长到地面必然落在物块【后面】=> 系统性测远。
# 这个偏差要用实测的值去改，不能靠估。
try:
    _DETLOG = open(os.path.join(RESULTS, "det.csv"), "w", encoding="utf-8",
                   buffering=1)
    _DETLOG.write("t,kind,bx,bz,npx,d\n")
except Exception:
    _DETLOG = None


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


_EST = None
if os.environ.get("TRACE", "") == "1":
    # 【自估位姿也要落盘】卸货一个都没送达，查下来是 EKF 的 z 差了 0.34 m，
    # 而它自报 sigma 只有 10 mm —— 又错又自信。光看日志里的"对接完成 (x,z)"
    # 发现不了，必须和 truth.csv 逐点对齐。TRACE=1 时才写，不影响正式跑分。
    try:
        _EST = open(os.path.join(RESULTS, "est.csv"), "w", encoding="utf-8", buffering=1)
        _EST.write("t,state,x,z,yaw_deg,sig_xy_mm,sig_th_deg,rej\n")
    except Exception:
        _EST = None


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
        self._plan_warned = False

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
    # 【边走边拧的角速度上限】原来 0.6 rad/s 是拍的保守值。
    # 实测后果：整程位移里 19% 是横移、17% 的步子横移大于纵移 ——
    # 车斜着蟹行过去，用户看着像"漂移、不知道自己该怎么走"。
    # 根因是车头拧得太慢，vy 分量迟迟退不掉。提到 1.1 rad/s：
    # 麦轮原地转的额定能力远不止这个数（四轮额定推力 6.5 N，附着上限 55 N），
    # 拧得快 -> vy 早退掉 -> 轨迹看着是"朝着目标开过去"而不是"横着飘过去"。
    W_LEAD = 1.1
    W_SCAN = 0.35                 # 扫视转速：慢到相机不糊、EKF 跟得上
    WALL_KEEP = P.WALL_KEEP
    # 失败冷却梯度（秒）：第 1 次失败冷 20 s，第 2 次 45 s，之后 90 s。
    # 取值依据：一次"开过去 + 扫一圈 + 退回来"约 5 s，冷 20 s 相当于
    # 中间必然去处理别的目标或走一段覆盖扫描，回来时车的朝向、
    # 两个物块的相对位置都不一样了 —— 这才叫"换个条件重试"。
    # 【2026-08-20 第二次标定：20/45/90 太狠了】把"碰到了但没收进去"
    # 正确地保留成 todo（不再误判成幽灵）之后，条目的 m[3] 不会再被复活清零，
    # 冷却于是一路涨到 90 s，场上五对物块全在冷却里，车没事干 ——
    # 实测同一场景进舱数从 9 掉到 5。
    # 冷却的目的只是【别把同一个动作立刻再来一遍】，不是把目标雪藏。
    # 8 s 已经够车去处理另一个目标或走一小段覆盖扫描，回来时朝向就变了；
    # 真正负责"换个条件"的是 RETRY_OFF 那条横向错开的阶梯。
    COOL_S = (8.0, 16.0, 30.0)
    # 重试时瞄准点的横向偏移（m）。第 0 次不偏，之后左右交替错开。
    RETRY_OFF = (0.0, 0.0, 0.0, 0.0, 0.0)   # 【单变量对照：暂时关掉，验证它是不是罪魁】
    JAM_S = 6.0
    JAM_MM = 0.030
    JAM_TOF_M = 0.020             # ToF 读数变化超过它就算车真的动了（噪声 ~5 mm）
    # ============ 【进度看门狗】2026-08-20 用真值抓到的最贵一条 ============
    # 实测 SEED=1：t=261.5 车左侧两个轮子的接触点数从 2 跳到 11（压在右墙上），
    # 位姿定格在 (1.334, 0.381, -90.0°)，此后 **104 s 一动不动**
    # （route_progress.txt: stuck=103.6），四个轮速全 0.00、里程冻在 -20.146 m，
    # 而"前方净空"报的是 1.03 m —— 也就是说防撞链路根本不知道车被卡住了。
    # 用户看到的"小车后面突然发疯、怼着墙乱窜、眼前的物块也不收"就是这一段。
    #
    # 已有的那个看门狗判据是【三路 ToF + 陀螺】，它没救回来。原因是它只能证明
    # "传感器读数变了"，而 ToF 是 1% 相对噪声（读 2 m 时 σ=20 mm = 门限本身），
    # 加上贴墙时读数会在 TOF_MIN 附近进出 None，随便一帧抖动就把计时器清零。
    #
    # 这一条换一个完全不依赖传感器的判据：**状态机自己有没有往前走**。
    # 状态、子阶段、观察点序号、地图条数、已收数、位姿位移 —— 任意一项变了就算
    # 有进度。全都没变 = 这一局在原地空转，不管是因为卡在墙上还是逻辑死循环。
    # 排除掉"本来就该站着不动"的几个状态（进料 / 卸货 / 顶台阶 / 开机标定）。
    PROG_S = 12.0                 # 12 s 没有任何进度就判定空转
    PROG_MM = 0.030               # 位移超过 30 mm 也算进度
    # 车厢容量。**上一版写 5 是我按"排成一条线"估的，错了**：
    # 储物仓净空 110(宽) x 211(长) x 67(高) mm = 23200 mm² 地板。
    # 25 mm 立方横排能放 4 个、纵向 8 排；Ø30 圆柱横排 3 个、纵向 7 排。
    # 就算乱堆不排队，10 个物块占地也只有 23200 mm² 的四成左右。
    # 所以整局 10 个【一趟装得下，不需要中途回仓卸货】。
    # 这里仍留一个数而不是写死无穷：万一实测发现堆叠会挡住推板，改这一个数就行。
    CAPACITY = 10                 # 【2026-08-18】原来写 12，而整局场上就 10 个，
                                  # "装满就回仓"这一支永远触发不了，是死代码。
    DOCK_AT_S = 300.0
    MATCH_S = 600.0               # 比赛时长是【规则给的常数】，不是传感器输入，可以写死
    # 【预留时间从 70 提到 110】实测：闸口 530 s 触发 -> 开到角落 36 s -> 卸货 35 s，
    # 第二次"卸料完毕"落在 601.7 s，比 600 s 闸口晚 1.7 s —— 整仓料白推，
    # 逐块清单里那 3 个 h≈40 mm 的就是这么留在舱里的。一次完整卸货要 ~70 s，
    # 预留 70 s 正好是临界值，必须留够余量。
    RESERVE_S = 110.0              # 留给"横穿全场 + 对接 + 卸料"的余量（走查实测 49+30 s）
    SENTRY_S = 45.0               # 清场后每隔这么久复查一轮
    RELOC_REJ = 0.85              # ToF 新息被打掉的比例超过它
    RELOC_S = 4.0                 # 且持续这么久 -> 判位姿发散，重新全局定位
    RELOC_CAP_S = 25.0            # 重定位的硬时间预算
    RELOC_STEP_C = 400            # 粗搜每个控制周期算多少个候选（摊开，别卡住主循环）
    RELOC_STEP_F = 200
    # 【观察点要覆盖四个角】相机远端只有 1.281 m，而场地 3.0 x 2.0。
    # 原来只有 (-0.65,0) 和 (0.65,0) 两个点：远角 (1.386,-0.984) 离 (0.65,0)
    # 有 1.23 m，刚好压在视距边缘，Ø30 的柱子在 320x240 里只剩几个像素，
    # 实测整局都没看见它（BLOCK_9 进过舱=0）。
    # 改成四个点，每个点到自己那个角最远 0.9 m，留足余量。
    # 【观察点保持两个】试过四个点（把四个角都覆盖住），实测反而更差：
    # 多花 70 s 巡视仍然没找到卡在墙角夹缝里的那个（相机看得见也进不去），
    # 却把第二次卸货的时间挤掉了 —— 送达从 8 掉到 7。
    # 搜索覆盖不是瓶颈，卸货深度才是。
    SCAN_SPOTS = ((-0.65, 0.0), (0.65, 0.0))
    COUNT_R = 0.45                # 差分计数只数车头这个半径内的色块
    COUNT_N = 3                   # 每组取这么多帧的中位数（3 帧≈0.1 s，够压掉单帧抖动）
    # 【门槛窗口按实测的可靠视野来定，不是按"离得近"】2026-08-20
    # 第一版取 MISS_NEAR(0.418) < d < 0.55 m，只有 0.13 m 宽，
    # 而日志里大量目标是在 d≈0.31 m 才被选中的（"导航至物块前 red：0.31 m"），
    # 车根本没经过那个窗口，计数器一帧都攒不到 —— 实测门槛触发 0 次。
    # 实测检出率 0.36~0.60 m 是 99.6%、0.60~0.80 m 是 100%，
    # 所以窗口就取 [0.40, 0.80] m：够宽，而且每一帧都可信。
    GATE_LO = 0.40
    GATE_D = 0.80                 # 进料前的相机门槛：只统计车到目标 < 这个距离的帧
    # 需要连续多少帧"可靠视野内一次都没看见"才敢判这儿没东西。
    # 实测可靠视野(0.36~0.80 m)单帧检出率 ≥99.6%，12 帧全漏概率 ~1e-16。
    GATE_N = 12
    GATE_FRAMES = 10              # 至少处理过这么多帧才敢用"没看见"下结论

    # ================= 收尾 routine：贴墙绕场一圈 =================
    # 【为什么两个观察点覆盖不了】相机地面远端 1.339 m，但【可信】的远端远没那么大：
    # 25 mm 物块在 1.3 m 处只剩约 15 px，压在 BLOB_MIN_PX=12 门限上，漏检是常态。
    # 场地 3.0 x 2.0，最远的角 (±1.5, ±1.0) 到最近观察点 (±0.65, 0) 是 1.31 m ——
    # 正好落在这个"看得见但认不出"的带上。上一局 BLOCK_9 就是这么漏到收局的。
    # 加观察点不管用：试过四个点，多花 70 s 还是没找到，反而把第二次卸货挤掉了。
    #
    # 【贴墙巡一圈才是对的解法】残留物块几乎一定在墙边或角上（被车推过去的）。
    # 沿着离墙 0.45 m 的矩形走一圈，把相机到墙的距离压到 0.45 m ——
    # 这个距离上 25 mm 物块约 100 px，认得清清楚楚，1 px 只有 4.8 mm 误差，
    # 建出来的坐标直接就能用来进料，不需要再远远地建一条误差半米的幽灵。
    #
    # 【关键是车头朝外，不是朝着走的方向】麦轮是全向的，可以【横着走】：
    # 车头对着旁边那面墙、整个车沿墙平移过去，相机就像扫描仪一样把墙带刷一遍。
    # 如果照常规 face=True 朝着行进方向开，相机看的是前方走廊，
    # 旁边那条墙带只落在视场边缘，等于白跑。
    # 0.45 m 处水平视场宽 2*0.45*tan(35.4°) = 0.64 m，车走多远就刷多宽，无缝。
    #
    # 【绕开目标区那个角】目标区在 (-1.35, -0.90)，300x200。
    # 车头朝 -x 停在 (-1.05, -0.55) 时车鼻子伸到 x=-1.32，已经戳进区里了，
    # 会把送达的球顶出去（上一局日志里"又跑出目标区了"刷了十几次）。
    # 所以左边这条腿提前在 z=-0.30 收住，底边这条腿从 x=-0.70 才起步，
    # 把目标区那个角整个让出来 —— 那个角本来也不会有没收的球，全是已经送达的。
    # ================= 目标区禁入圈 =================
    # 【一次误入就是满盘皆输】实测那一局：巡场因为位姿漂移把车开到 (-1.10, -1.00)，
    # 正压在目标区上；车把已经送达的整堆料全推散到场地各处
    # （最终 BLOCK_2/4/6/9 都跑到 x≈+0.85 附近，离区 2.0 m），
    # 送达从 10/10 掉到 **0/10，score=0**。裁判日志里"又跑出目标区了"刷了 38 次。
    # 所以除了 dock / unload，任何状态都【不许】把车开进这个圈：
    #     半径 = 车鼻子 0.273 + 目标区半对角 hypot(0.15,0.10)=0.180 + 余量 0.047
    # 判据放在状态机【外面】——和收手闸口一样，不能指望每个分支自己记得。
    ZONE_C = (-P.ARENA_X / 2 + P.TARGET_ZONE[0] / 2,
              -P.ARENA_Z / 2 + P.TARGET_ZONE[1] / 2)
    ZONE_KEEP = 0.50
    LAP_STANDOFF = 0.62
    # 每条腿 = (终点 x, 终点 z, 车头朝向)。朝向按 th=atan2(-dz, dx) 的约定：
    #   +pi/2 = 车头朝 -z 墙，0 = 朝 +x 墙，-pi/2 = 朝 +z 墙，pi = 朝 -x 墙
    # 【离墙 0.62 m 是被实测顶出来的，不是拍的】0.50 m 那一版的账：
    #   墙距判据 WALL_KEEP = 车头 0.273 + 0.085 = 0.358 m，
    #   停在 0.50 m 时余量只剩 0.14 m，而 EKF 位置误差实测中位就有 0.11 m。
    #   真值轨迹显示车冲过 (+1.00) 一路开到 x=+1.334，鼻子顶死在墙上十秒。
    # 0.62 m 把余量提到 0.26 m；相机这边不亏：0.62 m 处 25 mm 物块仍有约 65 px。
    #
    # ============ 【为什么不能"贴墙横移"，这是踩出来的】 ============
    # 上一版是"车头朝墙、麦轮横移绕一圈"。想法没错，实现不行，真值对比说得很清楚：
    #     t=160.9 s   真值 (+0.539, -0.295)   EKF (-1.50, -0.37)   x 差 2.04 m
    # EKF 在 x 上整整跑飞两米，墙距判据当然报"余量 1 mm"，整圈作废。
    # 根因是【麦轮的横移里程计本来就不可信】：横移时四个轮的胶辊必须侧向滑移，
    # 编码器转速对应不上真实位移（car_hal.drive 的注释里已经量过一次：
    # 平移+旋转同时给，合成速度只剩约 50%）。
    # 平时开车 vy 只是个小分量，误差不显；"贴墙横移"却是 100% 纯横移，
    # 等于把里程计最弱的那个自由度当成唯一推算依据 —— 必飞。
    #
    # 改成【只用前进 + 原地转头看】：
    #   走：drive_to（车头朝着走的方向，纯前进，里程计最准的方向）
    #   看：到点后【原地】转到对着墙的角度，停 1.2 s 让相机拍够帧（31 fps 约 37 帧）
    # 原地转不产生平移里程，转完再走又是纯前进，EKF 全程吃的都是它最擅长的输入。
    # 代价是多花约 15 s 转头，换来这一圈【真的走得完】。
    #
    # 观察点排布：沿墙每 0.6 m 一个，而 0.62 m 处相机地面宽 2*0.62*tan35.4°=0.88 m，
    # 相邻观察点重叠 0.28 m，无缝。四个角安排【同一位置看两个方向】，
    # 转头那 90° 扫过去正好把角罩住（拐点到角 hypot(0.62,0.62)=0.877 m，在可靠距离内）。
    # 目标区那个角整个让开（左边一列只到 z=-0.20）—— 车鼻子伸进区里会把送达的球顶散，
    # 实测出现过一次，整局从 10/10 掉到 0/10。
    # ================= 收尾巡场路线：从"贴墙 12 点"改成"犁田式全覆盖" =================
    # 【为什么必须改】2026-08-19 用真值算了一张【相机地面覆盖时长图】（0.1 m 网格，
    # 统计每个格子累计落在相机地面视场内多少秒），结果很刺眼：
    #     一整局 600 s，**81% 的地砖被看的时间不足 1 s**，中位数只有 0.5 s。
    # 这一局最后漏掉的两个红块在 (-0.25,0.90) 和 (-0.35,0.91)，
    # 它们在整局里进入视场的累计时间分别只有 **0.5 s 和 1.2 s**，
    # 而且 t=176 s 之后【再也没进过视场】—— 车却在 t=209~490 之间来回巡了三轮、
    # 花掉 281 s，一个新目标都没加。
    # 所以这不是"识别阈值不够灵敏"，是**根本没看过那块地**。
    #
    # 旧路线的问题在几何上是必然的：12 个观察点全在离墙 0.62 m 的一圈上、车头朝外，
    # 相机只扫得到【墙边那一条带】，场地中间和另一侧的墙带全靠平时跑动顺带扫，
    # 而跑动路线是由物块位置决定的，覆盖是随机的。
    #
    # 【新路线】犁田式（boustrophedon）：沿 X 方向来回走 4 趟，Z 方向每趟错开 0.4 m。
    # 间距 0.4 m 的依据：相机 HFOV 70.8°，在正前方 d 处的半宽是 d·tan(35.4°)=0.711d；
    # 取可靠识别距离 0.55 m（反投影误差随 d² 增长，0.55 m 处 1 px≈8 mm），
    # 半宽 0.39 m -> 单趟可靠扫宽约 0.78 m，0.4 m 间距有一倍重叠，容得下位姿误差。
    # 【必须来回走，不能单向】相机朝正前方，往 +X 走时车身后面那一段 x 是看不到的；
    # 下一趟反向走正好把它补上，这也是犁田式相比"绕圈"的关键好处。
    # 车体原点的可达范围：WALL_KEEP=0.358 m -> x∈[-1.14,1.14], z∈[-0.64,0.64]，
    # 所以四趟取 z = -0.60/-0.20/+0.20/+0.60，两端取 x = ∓1.10。
    # 拐弯处顺便把 yaw 拧向【下一段的行进方向】，转头那一下扫的正是墙角。
    LOOK_POSES = (
        # 第 1 趟：z=-0.60，往 +X 走（看的是 -0.6 那条带 + 靠 -Z 的墙根）
        (-1.10, -0.60, 0.0),
        (+0.00, -0.60, 0.0),
        (+1.10, -0.60, 0.0),
        (+1.10, -0.60, -math.pi / 2),      # 站在角上拧头，扫 +X 墙与 -Z 墙的夹角
        # 第 2 趟：z=-0.20，往 -X 走
        (+1.10, -0.20, math.pi),
        (+0.00, -0.20, math.pi),
        (-1.10, -0.20, math.pi),
        (-1.10, -0.20, math.pi / 2),       # 拧头扫 -X 墙
        # 第 3 趟：z=+0.20，往 +X 走
        (-1.10, +0.20, 0.0),
        (+0.00, +0.20, 0.0),
        (+1.10, +0.20, 0.0),
        (+1.10, +0.20, math.pi / 2),
        # 第 4 趟：z=+0.60，往 -X 走（补 +Z 墙根 —— 这局漏的两个就在这条带上）
        (+1.10, +0.60, math.pi),
        (+0.00, +0.60, math.pi),
        (-1.10, +0.60, math.pi),
        (-1.10, +0.60, math.pi / 2),
    )
    LOOK_HOLD_S = 0.6     # 每个观察点停多久（相机 31 fps -> 约 19 帧，够了）
    LAP_BACK_OFF = 0.10   # 巡场顶住后先退开这么多米，再原地转头
    LAP_CAP_S = 110.0   # 16 个点、总路程约 11 m，0.3 m/s 巡航 + 转头，给 110 s
    # 转头速度必须低于 see() 的 0.6 rad/s 门限，否则转的那一段图像根本不入库，
    # 而拐角恰恰是靠转头那 90° 扫到的。
    W_LAP_TURN = 0.50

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
        self.bin_jam = False          # 推板位置读数判出来的"舱里还压着料"
        self.lap_done = False         # 收尾贴墙巡场跑过没有
        self.lap_leg = 0
        self._lap_at = -1e9           # 上一次巡场结束的时刻（冷却用）
        self.final_scan_done = False
        self._det = None
        self.n_before = self.n_after = 0
        self.last_delta = 0
        self._ik = "look0"
        self._n0, self._n1 = [], []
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

    # ---------------------------------------------------------------- 幽灵条目
    # 【症状】2026-08-18 那一局：场上只有 10 个物块，地图却建到 18 条；
    # 45 次进料里 25 次日志写的是"整圈扫完一次都没碰到东西"，
    # 每次 6.4 s，光空扫就烧掉约 160 s（整局 27%），还不算开过去的路程。
    # 这就是你说的"对着空气执行收集程序，后期非常非常明显"——
    # 后期真物块少了，地图里剩下的大半是幽灵，于是越到后面越明显。
    #
    # 【幽灵是怎么来的】地平面反投影的距离误差随 d² 涨（实测标定表）：
    #     0.4 m 处 1 px = 4.2 mm，1.2 m 处 1 px = 30.4 mm、俯角差 1° = 109 mm。
    # 远处瞥一眼就建条目，坐标可能偏半米；同一个物块在不同距离被测成两三个点，
    # 去重半径 0.11 m 又盖不住这个误差，于是一个真物块裂成好几条幽灵。
    #
    # 【为什么只加不减一定会失控】原来的规则只有正证据（看见就加/就改），
    # 条目【只增不减】，唯一的删除路径是"收到了"或"试满 3 次"，
    # 而试满 3 次要先空扫 3 遍 —— 用 19 s 才换来一条幽灵的死刑。
    #
    # 【负证据】补一条对称的规则：条目【本该看得见却没看见】就记一次 miss，
    # 连续够多次判幽灵。"本该看得见"必须卡死，否则会误杀真物块：
    #   ① 距离在 [0.33, 0.95] m：近端 0.2735 m 是相机地面盲区；
    #      远端【故意不用 1.30 m 的可信上限】——25 mm 物块在 1.3 m 只剩约 15 px，
    #      压在 BLOB_MIN_PX=12 门限上，漏检本来就是常态，
    #      拿"没看见"当证据会误杀。0.95 m 处约 28 px，这时候漏检才是真信息。
    #   ② 方位在水平视场内再缩 6°：视场边缘的物块只露一半，底边取不准。
    #   ③ 车没在快转（函数开头已拦）。
    # 连续 15 帧（相机 31 fps，约 0.5 s 的持续可见）才判死，中途匹配上一次就清零，
    # 所以被别的物块短暂挡住不会误删。
    #
    # 【可逆】判死只是把状态改成 ghost，不删条目：
    # 以后只要在 0.70 m 以内【真的又看见】同色物块，立刻复活成 todo。
    # 负证据降级、正证据升级，两边都可逆，不会永久丢球。
    MISS_KILL = 15
    # 【负证据的近界必须和识别闸门一致】2026-08-19 踩到的坑：
    # 加了"自载物块反投影上界 0.358 m"这条识别闸门之后，相机在 0.358 m 以内
    # **按设计就看不见任何东西**。可负证据这边还写着 CAM_GROUND_NEAR+0.06=0.334 m，
    # 于是"车开到 0.35 m 处、连续 15 帧没看到它"就成立了 —— 拿一段
    # 【结构性看不见】的距离当成"它不在那儿"的证据，把真目标误杀成幽灵。
    # 实测这一局 8 条幽灵里有 3 条是这么来的（0.34/0.35/0.35 m）。
    # 近界必须取识别闸门本身再加余量。
    MISS_NEAR = max(P.CAM_GROUND_NEAR, P.VISION_SELF_LOAD_X) + 0.06
    MISS_FAR = 0.95
    MISS_FOV = P.CAM_HFOV / 2 - math.radians(6.0)
    REVIVE_D = 0.70

    def grab(self):
        """这一控制步取一次相机帧，结果放在 self._det 供【所有】消费者共用。

        【为什么必须只取一次】Vision.detect() 内部调 camera_frame()，
        没有新帧就返回 None（相机 32 ms 一帧、控制 12 ms 一步，三步里有两步没有新帧）。
        谁先调谁拿到，后面再调的一律拿到 None。
        上一版 see()、approach、进料复核各调各的，实际是【see() 把帧全吃了】——
        实测"收之前数到 0 个色块（0 帧中位数）"，差分计数一帧都没采到，
        每一轮都判成"收进去 0 个"。所以统一到这里取一次。
        """
        self._det = self.eye.detect()
        if self._det is not None:          # 有新帧才重算前方净空，省算力
            self.eye.clear_ahead()
            if _DETLOG is not None:
                for kind, bx, bz, npx, d in self._det:
                    _DETLOG.write("%.3f,%s,%.4f,%.4f,%d,%.4f\n"
                                  % (self.h.t, kind, bx, bz, npx, d))
        return self._det

    def see(self):
        det = self._det
        if abs(self.h.gyro_yaw_rate() - self.gbias) > 0.6:
            return                      # 转太快，图像与位姿不同时刻
        if det is None:
            return
        seen = []
        for kind, bx, bz, npx, d in det:
            wx, wz = self.loc.to_world(bx, bz)
            if abs(wx) > P.ARENA_X / 2 - 0.03 or abs(wz) > P.ARENA_Z / 2 - 0.03:
                continue
            # 【目标区里的球不是待收目标，是已经拿到分的】实测 SEED=2：
            # 卸完货退出来的路上，相机看见自己刚送进去的那一堆，一口气"视觉新增"了
            # yellow(-1.35,-0.97)、yellow(-1.07,-0.97) 等好几条，
            # 然后又被负证据剔除、又被复活，来回抖 —— 更糟的是车真的会再开回去"收"，
            # 结果就是把自己送达的球又扒出来。
            # 目标区的位置是【规则给的常数】（和 600 s 一样），不是传感器输入，可以写死。
            # 留 80 mm 余量：压在边线上的球算不算送达由裁判判，但我们一律不再去碰。
            if (wx < self.ZONE_C[0] + P.TARGET_ZONE[0] / 2 + 0.08
                    and wz < self.ZONE_C[1] + P.TARGET_ZONE[1] / 2 + 0.08):
                continue
            seen.append((kind, wx, wz))
            # ============ 【同色才允许并条】2026-08-20 ============
            # 原来这里只看距离、不看颜色：0.11 m 以内的任何条目都会被当成
            # "同一个物块"，于是**一个红方块的观测会被并进旁边的黄柱条目里**，
            # 而条目的 kind 保持原样。结果那个红方块从来没有自己的地图条目，
            # 一辈子不会被选为目标 —— 用户报的"第二个物块直接被无视"的其中一条链路。
            # 颜色是这里最可靠的一维：反投影的距离误差随 d² 涨（1.25 m 处 38 mm/px），
            # 位置可以错半米，但红立方不会被测成黄圆柱（两条判据的 R/G/B 门限不重叠）。
            # 所以先按颜色过滤，再按距离并 —— 这一步不牺牲任何抗噪能力。
            # ============ 【并条半径必须比"两个物块能挨多近"还小】============
            # 2026-08-20 用户问对了地方：视觉分得开，是地图把它们并掉了。
            # 实证（同色成对场景，b5/b7 两个黄柱中心距 45 mm）：
            #   视觉在 94% 的帧里把两个分别报了出来；
            #   可 b7 整局被识别 279 帧、**一次都没被选为目标**，最后没收。
            # 因为固定半径 0.11 m 比两块间距大一倍多：两块永远只占一个条目，
            # 收掉其中一个、条目标成 done 之后，另一个的观测每帧都落进那个 done 条目，
            # 再也建不出自己的条目 —— "能识别但被忽略"就是这么来的。
            #
            # 半径该多大，由【测量误差】决定，不该拍脑袋定一个常数。
            # 实测反投影位置误差（det.csv 对真值，正确坐标约定下）：
            #     0.36~0.60 m 中位 11 mm | 0.60~1.00 m 约 20 mm | 1.00~1.34 m 约 30 mm
            # 拟合成 err ≈ 0.025·d²，取 3σ 并夹在 [30, 100] mm：
            #     0.5 m -> 30 mm   0.8 m -> 48 mm   1.2 m -> 100 mm
            # 近处 30 mm 比"两块贴着放"的中心距（红 25 / 黄 30 mm）还小一点，
            # 所以贴在一起的两块在近处一定会各自建条 —— 这正是取料决策需要的。
            # 远处放宽到 100 mm，是因为那儿的坐标本来就只有这个精度，
            # 分得太细只会把同一个物块裂成好几条。
            _rm = max(0.030, min(0.100, 0.075 * d * d))
            hit = None
            _be = 1e9
            for m in self.map:
                if m[0] != kind:
                    continue
                _e = math.hypot(m[1] - wx, m[2] - wz)
                if _e < _rm and _e < _be:
                    _be, hit = _e, m
            # 【只在车站住时才允许"新增"条目】边转边建会把一个物块摊成一串（见 scan 里的实测）。
            # 更新已有条目不受这条限制：那只是把坐标往新观测拉，不会凭空多出目标。
            if hit is None and abs(self.h.gyro_yaw_rate() - self.gbias) > 0.12:
                continue
            if hit is None:
                # 第 8 位 = 冷却截止时刻（见 pick() 里 COOL_S 那段说明）
                # 第 8 位 = 冷却截止时刻；第 9 位 = 累计取料失败次数（复活也不清零）
                # 第 10 位 = 【最后一次真的被相机看见的时刻】—— 见 pick() 里 FRESH_S
                self.map.append([kind, wx, wz, 0, "todo", 0, 0, 0.0, 0, self.h.t])
                log(self.h.t, "视觉新增 %s (%.2f, %.2f) 距车 %.2f m —— 地图共 %d 个（待收 %d）"
                    % (kind, wx, wz, d, len(self.map), self.n_todo()))
            elif hit[4] == "todo":
                hit[1] = 0.7 * hit[1] + 0.3 * wx
                hit[2] = 0.7 * hit[2] + 0.3 * wz
                hit[5] = 0
                if len(hit) > 9:
                    hit[9] = self.h.t
            elif hit[4] == "done" and hit[0] == kind and d < 0.60:
                # 【事后自纠】判成收走了，结果它还在原地 —— 力矩链路被骗了。
                # 复活成 todo 让车回来收，同时把累计数退回去，别拿一个假数去决策。
                hit[1], hit[2], hit[3], hit[4], hit[5] = wx, wz, 0, "todo", 0
                if len(hit) > 9:
                    hit[9] = self.h.t
                self.collected = max(0, self.collected - 1)
                self.got = max(0, self.got - 1)
                log(self.h.t, "⤺ 纠错：%s (%.2f, %.2f) 之前判成收走了，%.2f m 处又看见它，"
                              "复活重收（累计回退到 %d）" % (kind, wx, wz, d, self.collected))
            elif hit[4] in ("ghost", "recheck") and hit[0] == kind and d < self.REVIVE_D:
                # 【复活】近距离测量才认：0.70 m 处 1 px ≈ 13 mm，够可信。
                # 判死的那条负证据要求"在 0.95 m 内连续 15 帧看不到"，
                # 和这里的"0.70 m 内确实看到了"互斥，不会来回抖。
                was = hit[4]
                hit[1], hit[2], hit[3], hit[4], hit[5] = wx, wz, 0, "todo", 0
                if len(hit) > 9:
                    hit[9] = self.h.t
                log(self.h.t, "复活 %s (%.2f, %.2f)：在 %.2f m 处又确实看到了（之前判的是 %s）"
                    % (kind, wx, wz, d, "幽灵" if was == "ghost" else "待复查"))
        # ---------------- 负证据：本该看得见却没看见 ----------------
        for m in self.map:
            if m[4] != "todo":
                continue
            bx, bz = self.loc.to_body(m[1], m[2])
            dd = math.hypot(bx, bz)
            if not (self.MISS_NEAR < dd < self.MISS_FAR):
                continue
            if abs(math.atan2(-bz, bx)) > self.MISS_FOV:
                continue
            if any(k == m[0] and math.hypot(wx - m[1], wz - m[2]) < 0.20
                   for k, wx, wz in seen):
                m[5] = 0
                continue
            m[5] += 1
            # ============ 【核心不变量】没被叶片物理扫过的目标，不许判死 ============
            # 用户 2026-08-19 连续两次报"第二个物块不触发收取"。查下来根因每次不同
            # （0.18 m 去重、相机门槛在盲区计帧、kill_ghost 连坐…），但**同一类**：
            # 都是在【车还没伸手碰过】的情况下，靠"没看见"这种间接证据把目标判死。
            # 单目视觉有太多说不清的漏检来源（半明半暗、遮挡、阈值边界、自身遮挡），
            # 拿它做"这里没东西"的终审判决本来就不成立。
            # 代价也完全不对等：误杀一个真物块 = 永久少 2.5 分；
            # 多扫一次空气 = 0.85 s（进料已经从 6.4 s 优化到 0.85 s，这个代价很便宜）。
            # 所以立一条硬规矩：**m[3]（尝试次数）为 0 的条目，任何间接链路都不许判死**，
            # 只能降低优先级，让它排到最后去扫一次。判死只能由"叶片扫过一整圈、
            # 力矩一次都没起来"这种【物理证据】下。
            if m[5] >= self.MISS_KILL and m[3] > 0:
                m[4] = "ghost"
                log(self.h.t, "剔除幽灵 %s (%.2f, %.2f)：在 %.2f m 的可靠视野里连续 %d 帧"
                              "都没看到它，且已实扫过 %d 次（地图剩待收 %d）"
                    % (m[0], m[1], m[2], dd, self.MISS_KILL, m[3], self.n_todo()))
            elif m[5] >= self.MISS_KILL:
                m[5] = 0
                m[6] = (m[6] if len(m) > 6 else 0) + 1   # 只降优先级，仍然要去扫一次
                log(self.h.t, "存疑 %s (%.2f, %.2f)：可靠视野里没看到，但【一次都没实扫过】"
                              "—— 只降优先级，不判死（排到最后仍要去扫一次）"
                    % (m[0], m[1], m[2]))
        self.compact()

    def compact(self):
        """把同色且已经收敛到一起的条目合并掉。

        并条半径改成随距离变化之后，同一个物块在远处被裂成两三条是可能的
        （远处 100 mm 的容差挡不住 d² 级别的抖动）。但只要车走近，
        两条的坐标都会被近距离观测拉到真实位置附近，这时候就该合掉。
        阈值 30 mm = 近处并条半径，也就是"近距离测量分辨不出两个物块"的尺度。
        只合并 todo/recheck，done/ghost 保持原样（它们的语义不同，不能混）。
        """
        i = 0
        while i < len(self.map):
            a = self.map[i]
            if a[4] not in ("todo", "recheck"):
                i += 1
                continue
            j = i + 1
            while j < len(self.map):
                b = self.map[j]
                if (b[4] in ("todo", "recheck") and b[0] == a[0]
                        and math.hypot(a[1] - b[1], a[2] - b[2]) < 0.030):
                    a[1] = 0.5 * (a[1] + b[1])
                    a[2] = 0.5 * (a[2] + b[2])
                    a[3] = min(a[3], b[3])
                    if len(a) > 8 and len(b) > 8:
                        a[8] = min(a[8], b[8])
                    if a[4] == "recheck" and b[4] == "todo":
                        a[4] = "todo"
                    self.map.pop(j)
                else:
                    j += 1
            i += 1

    def kill_ghost(self, m, why):
        """判一条地图条目是幽灵，并把它周围同色的重复条目一起清掉。

        【为什么连周围一起清】幽灵是同一次坏测量裂出来的一簇，
        只杀中间那一条，下一轮 pick() 立刻挑中旁边 80 mm 处的兄弟条目，
        再空扫一次 6.4 s。半径取 0.12 m：比去重半径 0.11 m 稍大，
        又远小于两个真物块可能的最近间距（摆放规则保证 ≥ 0.15 m）。
        判死不是删除 —— 以后在 0.70 m 内真看见了会自动复活。
        """
        # 【不再连坐】原来会把 0.12 m 以内所有同色 todo 一起判死，理由是"幽灵是一簇"。
        # 但注释里那句"摆放规则保证两个真物块 ≥ 0.15 m"是错的 —— 裁判是随机布场，
        # 两个同色物块相距 0.12 m 完全可能。这和 0.18 m 去重是同一个错误：
        # 拿一个间接判断去连累旁边【可能是真的】的条目。
        # 现在只判死当前这一条，而且这一条是被叶片实扫过、力矩一次都没起来才判的。
        m[4] = "ghost"
        m[5] = 0
        # 【判死的同时压一段冷却】判死本身拦不住任何东西：实测紧接着 0.03 s
        # 就会被 see() 的"0.45 m 处又确实看到了"复活，然后立刻又被选中。
        # 冷却是唯一真正能改变下一步行为的量。
        m[3] += 1
        if len(m) > 7:
            m[7] = self.h.t + self.COOL_S[min(m[3] - 1, len(self.COOL_S) - 1)]
        n = 0
        log(self.h.t, "判幽灵 %s (%.2f, %.2f)：%s%s —— 不再往那儿跑（待收 %d）"
            % (m[0], m[1], m[2], why,
               "，顺带清掉 %d 条同簇重复" % n if n else "", self.n_todo()))

    def n_todo(self):
        return sum(1 for m in self.map if m[4] == "todo")

    @staticmethod
    def wall_gap(mx, mz):
        """物块中心离最近那面墙有多远（m）。"""
        return min(P.ARENA_X / 2 - abs(mx), P.ARENA_Z / 2 - abs(mz))

    def wall_dock(self, m):
        """贴墙目标的专用停车距离：车体原点到【物块】的距离。

        【几何推导，别当魔法数】设车正对着墙、离墙 D（车体原点到墙面）：
            车身(底盘+铲板)最前点 0.2490 -> D ≥ 0.2490 + 0.006 = 0.2550
            叶片扫到 -45° 时叶尖 x = 0.1909 + 0.0825·cos45° = 0.2474 < 0.2490 ✓ 不越界
        物块中心离墙 g（红方块 14.5 mm、黄柱 17 mm），于是
            物块到车体原点 = D - g = 0.2550 - g
        对红方块是 0.2405、对黄柱是 0.2380 —— 都比正常甜点 0.2187 远，
        也就是说【车停得比平时更靠外，靠叶片多伸出去的那一截够到它】。
        叶尖 -45° 时到 0.2474，物块远侧面在 0.2550-g+半身：
            红 0.2405+0.0125 = 0.2530，叶尖差 5.6 mm 够到远侧面，
            但已经压在物块 footprint(0.2280~0.2530) 里 76% 深度，扫回来足够把它带走。
        """
        g = self.wall_gap(m[1], m[2])
        return max(P.INTAKE_DOCK_X, 0.2550 - g)

    # ============ 【硬规矩：能被选为目标的，必须是"此刻看得见"的】============
    # 2026-08-20 用户与组员定的架构：识别到一个 -> 收 -> 再找下一个 -> 开过去收。
    # 也就是【感知做决策，记忆只当线索】。
    # 支撑数据（同色成对场景一整局 218 s，28 次停稳取料逐次对真值）：
    #     成功 4 次；碰到但没收进 13 次（机械卡料）；
    #     "整圈扫完没碰到" 23 次 —— 其中 **12 次车前真的空无一物**。
    # 那 12 次全部是"照着地图里一个已经不存在的坐标开过去、扫一圈空气、判幽灵"，
    # 占全部取料动作的 43%，一分不产。地图条目 72 条 / 真实物块 10 个，
    # 纠错动作 114 次 / 成功 4 次 —— 维护记忆的开销是产出的 28 倍。
    #
    # 新规矩：
    #   · 有【此刻可见】的目标时，只在它们里面选，选最近的（颜色只做近距离平手时的加权）；
    #   · 一个可见的都没有时，才允许挑一条陈旧条目，但那只是【过去看看】的路标：
    #     走进 0.40~0.80 m 的可靠视野还认不出来，就直接放弃，**不开过去扫那一圈**。
    # 为什么不干脆把地图删掉：相机远端 1.34 m，场地 3.0x2.0 m，
    # 站在任何一点只看得到约三分之一。终局剩最后一两个球时没有记忆只能瞎转，
    # 而那恰恰是最贵的时候。所以是"记忆降级成线索"，不是"扔掉记忆"。
    FRESH_S = 0.6                 # 多久以内被看见过算"此刻可见"（相机 31 fps）

    def pick(self):
        x, z, _ = self.loc.pose()
        # 先按"此刻可见"分层：只要有可见的，就绝不去挑看不见的
        t_now = self.h.t
        vis = [m for m in self.map
               if m[4] == "todo" and len(m) > 9 and t_now - m[9] < self.FRESH_S
               and (m[7] if len(m) > 7 else 0.0) <= t_now
               and self.wall_gap(m[1], m[2]) >= 0.005]
        if vis:
            best, bs = None, -1e9
            for m in vis:
                s_ = ((3.0 if m[0] == "red" else 2.0)
                      - 4.0 * math.hypot(m[1] - x, m[2] - z)
                      - 2.0 * m[3] - 0.8 * (m[6] if len(m) > 6 else 0))
                if s_ > bs:
                    bs, best = s_, m
            self.probe = False
            return best
        self.probe = True         # 下面挑出来的只是"过去看看"，不是"确定要收"
        best, bs = None, -1e9
        for m in self.map:
            if m[4] != "todo":
                continue
            # 【贴墙的不再一律跳过】上一版直接把离墙 <0.12 m 的全丢掉，
            # 等于主动放弃极端局里一半的球。现在改成"能不能够到"的几何判据：
            # 车正对墙停在 0.255 m 处、叶片从 -45° 起扫，能够到离墙 ≥0 的物块，
            # 只有【物块中心比车身前沿还靠墙且车停不进去】才真的够不着。
            if self.wall_gap(m[1], m[2]) < 0.005:
                continue
            # ============ 【失败冷却：打断"判死->复活->再扫"的死循环】============
            # 2026-08-20 用户机器上跑 SEED=1 的真值，把这一条钉死了：
            # 整局 211 s，38 次停稳取料只成功 1 次，日志里 37 次"判幽灵"配 38 次"复活"，
            # 每次判死之后 0.03 s 就被相机复活（因为物块**真的**在那儿，
            # 0.45 m 处看得清清楚楚），于是同一个目标被反复选中、反复空扫，
            # 一整局就在这个圈里，in_bin 停在 1。
            # 真正的物理原因是【扫掠区里同时有两个物块】：38 次里有 36 次
            # （95%）铲板扫掠范围内并排躺着 b3 黄柱和 b6 红方块，间距只有约 47 mm，
            # 唯一成功的那次扫掠区里只有 1 个。两个挨着的物块互相顶住，
            # 谁都进不去 —— 这不是地图问题也不是视觉问题，是机械卡料。
            # 复活机制本身没错（那儿确实有料），错在【复活立刻就能再被选中】：
            # 同样的位置、同样的姿态、同样的动作，物理上必然同样失败。
            # 所以给每个条目加一个【冷却期】：失败过就先去干别的，过一阵再回来。
            # 冷却期内条目仍然留在地图里、仍然可以被观测更新，只是不许当目标。
            # 代价是最多晚 COOL_S 秒收到它；收益是把 195 s 的死循环换成一次重试。
            if (m[7] if len(m) > 7 else 0.0) > self.h.t:
                continue
            # 评分：颜色权重 − 距离 − 已试次数 − 存疑次数。
            # 存疑（可靠视野里没看到但从没实扫过）只扣分、不排除 ——
            # 保证每个条目最终都会被叶片物理验证一次，不会"没碰过就被判死"。
            # ============ 【就近优先】2026-08-20 用户明确要求 ============
            # 旧权重：颜色 3.0/2.0，距离系数 1.2。解一下就知道它有多离谱：
            # 红胜出的条件是 3.0−1.2·d_red > 2.0−1.2·d_yel，即 d_red − d_yel < 0.83 m
            # —— **一个红方块可以比黄柱远 0.83 m 还被优先选中**。
            # 按巡航 0.22 m/s 算，多跑 0.83 m 来回就是 7~8 s，只为多 1 分；
            # 而且路上多半会把别的物块顶歪，代价还不止那 7 s。
            # 距离系数提到 4.0：红只在【比黄近 0.25 m 以内】时才靠颜色胜出，
            # 也就是"差不多远就先拿分高的，明显更近就先拿近的"。
            s = ((3.0 if m[0] == "red" else 2.0)
                 - 4.0 * math.hypot(m[1] - x, m[2] - z)
                 - 2.0 * m[3]
                 - 0.8 * (m[6] if len(m) > 6 else 0))
            if s > bs:
                bs, best = s, m
        return best

    # ------------------------------------------------------------ 运动基元
    # ================================================================ 防撞
    # 三条链路，失效模式互不相关，所以取最保守的那一个：
    #   EKF 位姿   —— 会漂、会锁到镜像解（实测在 x 上跑飞过 2 m）
    #   相机       —— 直接看"地面到哪儿为止"，不依赖位姿；但依赖光照阈值
    #   加速度计   —— 只能事后，但撞了就一定测得到，不会被骗
    # 用法：限速用前两者取小，撞击兜底用第三者。
    # 【不做"彻底防撞"，只做"不许狠狠撞上去"】—— 用户 2026-08-18 定的口径。
    # 上一版是"净空不够就把速度压到 0"，后果实测很难看：
    # 回仓时车往角落开，净空一低于 0.318 m 速度就被压成 0，车【原地冻住】，
    # 一直等到 dock 的 26 s 超时才动 —— 单是这一段就静止了 31.6 s。
    # 整局有 43% 的时间车完全不动，这是最大的一块。
    #
    # 改成【限制撞击速度】而不是【禁止接触】：速度下限永远是 V_TOUCH，绝不归零。
    # 能量账：2.81 kg 整车
    #     0.22 m/s（巡航）-> 68 mJ    0.07 m/s（V_TOUCH）-> 6.9 mJ
    # 差一个数量级。0.07 m/s 撞上去是"蹭一下"，不是"撞一下"，
    # 而且车永远不会因为防撞而卡死。
    STOP_M = 0.030                # 车头到障碍留这么多余量（只用来算减速曲线）
    V_TOUCH = 0.07                # 允许的最大接触速度 —— 也是速度下限，绝不归零

    def clearance(self, phi):
        """车体系方向 phi 上的前方净空（m，从车体原点算）。取 EKF 与相机的小者。

        【2026-08-19 改成方向感知】原来这里拿的是 eye.last_ahead[0]，
        那是"中间一半列里 g[0] 的最小值"，本质上是【一个和方向无关的标量】，
        却被当成任意方向 phi 的净空用。实测后果：收尾巡场 12 个观察点
        全部报"墙距不足"，车根本走不到站位上就退回来 —— 因为相机的 ±17.7°
        视场边缘打到了【侧墙】，侧墙上的点前向分量只有 0.40 m，
        而正前方那面墙其实还有 0.62 m。
        现在改成 clear_along(phi)：只有落在【沿 phi 方向、车宽走廊内】的点才算数。
        相机看不到挡路的点时返回 None，退回只信 EKF —— 这一路本来就是兜底，
        不是主判据。
        """
        ek = self.loc.wall_clearance(phi)
        cam = self.eye.clear_along(phi)
        return ek if cam is None else min(ek, cam)

    def safe_v(self, phi, v, allow_zone=False):
        """按前方净空整形速度：越近越慢，到 CAR_FRONT_X+STOP_M 就停。

        【为什么不是"到了就刹车"而是连续限速】刹车是离散的，一定会冲过头；
        而且卸货本来就要顶到台阶边，硬停会停在 20 mm 之外。
        连续限速 v ≤ k·(净空 − 停车线) 的好处是：远处不影响速度，
        近处自然收敛到 0，顶上去的最后一段是"蹭"过去的，不是"撞"上去的。
        allow_zone=True 时把目标区台面从障碍里剔掉（那是要顶上去的东西）。
        """
        c = self.clearance(phi)
        if allow_zone:
            zd = self.eye.last_ahead[1]
            if zd is not None and abs(zd - c) < 0.05:
                c = self.loc.wall_clearance(phi)     # 挡在前面的是台面，不是墙
        margin = c - P.CAR_FRONT_X - self.STOP_M
        # 远处不限速；近处线性收敛到 V_TOUCH；**下限就是 V_TOUCH，不归零**。
        return max(self.V_TOUCH, min(v, 2.0 * max(0.0, margin)))

    def crash_guard(self, t):
        """撞击兜底。返回 True 表示这一步已经接管，调用方立刻 return。"""
        hit, mag = self.h.impact()
        if hit:
            self._crash_t, self._crash_n = t, getattr(self, "_crash_n", 0) + 1
            log(t, "‼ 撞击：水平加速度 %.1f m/s²（阈值 %.1f）——立刻停车后退，"
                   "本局第 %d 次" % (mag, self.h.IMPACT_A, self._crash_n))
        if t - getattr(self, "_crash_t", -9e9) < 0.6:
            # 撞完先退，别让电机继续顶着（厂家原话："电机不允许堵转"）
            self.h.drive(-0.12, 0.0, 0.0)
            return True
        return False

    def drive_to(self, tx, tz, v, tol=0.05, face=True, keep=None):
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
        # 【硬否决只能用几何链路，相机只许整形速度】2026-08-19 实测：
        # 日志里出现"够不着（墙距 2173 mm），标记为 unreachable" —— 车离任何墙
        # 都有 2.17 m，却把目标判死。原因是 clearance() 取的是 EKF 与相机的小者，
        # 相机在走廊里看到一个"非地面点"（可能是半明半暗没被颜色判据认出的物块、
        # 也可能是斜着看到的墙脚线），就把整条路否掉了。
        # 一整局 14 次 unreachable 基本都是这么来的：目标被大批判死 -> pick() 返回
        # 空 -> 车跑去巡场，从已经写死的物块旁边开过去也不收。
        # 单目亮度分割**没有资格**下"此路不通"的结论：它分不清阴影、反光、
        # 半明半暗的物块。墙的位置是几何事实（EKF + ToF 射线求交），那才配做硬否决。
        # 相机的作用降级为 safe_v 里的连续限速 —— 看到东西就慢下来，但不拦路。
        ek = self.loc.wall_clearance(phi)
        wk = self.WALL_KEEP if keep is None else keep
        if ek < wk:
            self.h.brake()
            return "blocked"
        clear = ek
        sp = min(v, 0.9 * d + 0.04,
                 self.safe_v(phi, v) if keep is None
                 else max(self.V_TOUCH, min(v, 1.5 * (clear - wk))))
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
                # dock 自己带"顶住 / 没进展 / 22 s"三重收尾判据（见 dock 分支），
                # 而顶台阶的时候车【本来就应该不动】——
                # 让看门狗在这儿插手，只会把唯一一次卸货机会打断。
                "evade", "intake", "unload", "boot", "sentry", "plan",
                "relocate", "dock"):
            log(t, "三路 ToF 与陀螺 %.0f s 都没变（车真的没动），强制脱离" % self.JAM_S)
            self._jt = t
            self.go("evade")
            return True

        # ---------------- 进度看门狗（不依赖任何传感器）----------------
        # 见类常量 PROG_S 处的实测记录：ToF 看门狗在贴墙时会被自身噪声反复清零，
        # 车卡了 104 s 它一次都没响。这一条改看"状态机有没有往前走"。
        _q = self.loc.pose()
        _sig = (self.st, getattr(self, "_lap_ph", None), getattr(self, "lap_leg", None),
                getattr(self, "spot", None), len(self.map), self.got, self.collected,
                self.unloaded, sum(1 for m in self.map if m[4] == "todo"))
        if not hasattr(self, "_prog_sig"):
            self._prog_sig, self._prog_p, self._prog_t = _sig, _q[:2], t
        if (_sig != self._prog_sig
                or math.hypot(_q[0] - self._prog_p[0],
                              _q[1] - self._prog_p[1]) > self.PROG_MM):
            self._prog_sig, self._prog_p, self._prog_t = _sig, _q[:2], t
        elif (t - self._prog_t > self.PROG_S
                and self.st not in ("intake", "unload", "dock", "boot", "calib")):
            log(t, "⏱ %.0f s 内状态机毫无进度（state=%s 位姿 %.3f,%.3f 未动）"
                   "—— 判定空转，强制脱困" % (self.PROG_S, self.st, _q[0], _q[1]))
            self._prog_t = t
            self._stuck_n = getattr(self, "_stuck_n", 0) + 1
            self.go("evade")
            return True

        # ---------------- 全局收手闸口（不在 plan 里也要生效）----------------
        # 【为什么必须放在状态机外面】"只剩 70 s 就回仓"原来只写在 plan 分支里，
        # 而 plan 只在每次进料收尾时才路过一次：一次进料最长 40 s、失败还要重试 3 次，
        # 卡在 intake / approach / sentry / evade 里，整局都轮不到判这一条。
        # 结果就是车上装着一堆料、闸口到了一次都没卸 —— 直接 0 分。
        # 时间到了就【不管在哪个状态】抢过来回仓；dock / unload 自己不打断自己。
        # 【为什么不能只看 got】卸货完会把 got 清零，可推板一程推不干净：
        # 实测 8 个进舱只推出 5 个，剩 3 个还压在舱里，而 got 已经是 0，
        # 于是闸口永远不触发，那 3 个就一直被带着跑到收局。
        # 只要这一局收过料、且还没卸够两次，闸口到点就再回去卸一次 —— 只赚不亏。
        # 【车上还有料就必须再卸一次】写死"只卸一次"的代价实测很清楚：
        # 那一局 10/10 全进舱，卸完之后又收了 3 个，闸口不让再去，
        # 这 3 个就一直压在舱里到收局（最终位置 h=33~40 mm 就是舱内高度），
        # 送达卡在 7/10。判据改成【车上估计还有料】，而不是"卸过没有"。
        # 【got 清零不代表舱是空的】实测：10 个全进舱，一程推板只推出 7 个，
        # 剩 3 个最终位置 h=33~40 mm（就是舱内高度）。而代码卸完就 got=0，
        # 于是闸口再也不触发，那 3 个一直带到收局，送达卡在 7/10。
        # 车上没有料位传感器，判不出"还剩几个"，那就【无条件再去卸一次】：
        # 多跑一趟 70 s，最坏是白跑，最好是多 3 个球。
        if ((self.got > 0 or self.unloaded < 2) and self.unloaded < 4
                and t > self.MATCH_S - self.RESERVE_S
                and self.st not in ("dock", "unload", "boot")):
            log(t, "⏰ 全局收手：只剩 %.0f s，从 %s 强制切回仓（车上 %d 个）"
                % (self.MATCH_S - t, self.st, self.got))
            self.intake.reset()
            self.go("dock")
            return True

        # ---------------- 目标区禁入（状态机外的硬保护）----------------
        # 【只在卸过货之后才生效】开局车就停在目标区旁边（起点离区心 429 mm），
        # 区里本来空空如也，这时候把车赶走纯属添乱——开局那一圈原地扫视会被打断。
        if (self.unloaded > 0 and self.st not in ("dock", "unload", "boot")
                and t > getattr(self, "_zone_t", -1e9)):
            zx, zz, _ = self.loc.pose()
            dz = math.hypot(zx - self.ZONE_C[0], zz - self.ZONE_C[1])
            if dz < self.ZONE_KEEP:
                # 【这条保护必须能超时放手】2026-08-19 抓到的最后一个死循环：
                # 它挂在状态机【之前】，命中就 return，整个状态机根本执行不到。
                # 第二次卸完货车正好停在禁入圈里，而"朝场心退"这一招在那儿退不动
                # （车刚下台阶、姿态斜着），于是从 t=526 s 一直 return 到收局 —— 74 s
                # 状态卡在 plan 一动不动，日志里连状态机的诊断都打不出来。
                # 判据本身没错（已送达的料被车推散过一次，整局 0 分），
                # 但**任何挂在状态机之前的硬保护都必须有超时**，否则它就是个死锁。
                if not getattr(self, "_zone_out", False):
                    self._zone_out, self._zone_t = True, t
                    self._zone_p = self.loc.pose()[:2]
                    log(t, "⛔ 车在 %s 状态下压到目标区 %.0f mm 以内，先退出去再说"
                           "（已送达的料被车推散过一次，整局 0 分）" % (self.st, dz * 1000))
                moved = math.hypot(self.loc.pose()[0] - self._zone_p[0],
                                   self.loc.pose()[1] - self._zone_p[1])
                if t - self._zone_t > 6.0 and moved < 0.05:
                    # 退不动就放手：车已经停着不动了，本来也推不散料堆；
                    # 继续拦着只会把剩下的比赛时间全耗光。
                    self._zone_out = False
                    self._zone_t = t + 15.0          # 15 s 内不再触发，给状态机机会
                    log(t, "⚠ 禁入圈里退了 %.1f s 只挪动 %.0f mm —— 放手交回状态机，"
                           "避免死锁（车已停住，推散风险很低）" % (t - self._zone_t + 15.0, moved * 1000))
                else:
                    cx, cz = self.loc.to_body(0.0, 0.0)     # 朝场心退
                    ph = math.atan2(-cz, cx)
                    h.drive(0.16 * math.cos(ph), 0.16 * math.sin(ph), 0.0)
                    return True
            elif getattr(self, "_zone_out", False) and dz > self.ZONE_KEEP + 0.10:
                self._zone_out = False
                log(t, "已退出目标区禁入圈（%.0f mm），恢复 %s" % (dz * 1000, self.st))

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
                # 【不再跳到全场网格搜索】2026-08-17 实测：那条路自己就是故障源，
                # 一进去定位误差从 0.17 m 炸到 2.0 m（它会"搜"到一个更自洽的错解，
                # 然后把状态硬置过去，等于用一次豪赌换掉一个还在慢慢收敛的估计）。
                # 现在改成【只把不确定度放回去】：位姿不动，但协方差涨大，
                # 于是后续 ToF 的增益变大、门限（3σ）变宽，让常规 EKF 自己爬回来。
                # 这一招是有实测支撑的：加了诚实协方差之后，
                # 实测出现过 319 mm -> 101 mm 的自愈，旧版从来没有过。
                log(t, "ToF 新息连续 %.0f s 有 %.0f%% 被打掉 —— 位姿假设存疑，"
                       "把不确定度放回去让常规修正拉回来（不做全场重定位）"
                    % (self.RELOC_S, 100 * self.loc.reject_rate()))
                self.loc.reset_to(*self.loc.pose(), sig_xy=0.12,
                                  sig_th=math.radians(8))
                # 【必须 return True】主循环是 `if not task.run(): break` ——
                # run() 的返回值是"控制器要不要继续跑"，不是"这一步处理完没有"。
                # 我上一版在这儿写了 return False，于是位姿一存疑就【把控制器关掉】：
                # 实测 t=107.15 s 触发一次，车原地定死到整局结束，
                # 日志里只留一句 "controller exited successfully" —— 看着像正常收尾，
                # 实际整局报废。用户报的"小车莫名其妙卡住"就是这个。
                return True
        else:
            self._rej_s = 0.0

        # ---------------- ①-定位 重新全局定位 ----------------
        if self.st == "relocate":
            # 【硬预算】这一段是为了防"镜像解"写的，但实测它自己成了故障源：
            # 三局都停在 t≈174 s 进入这里之后没有下文 —— 全场网格搜索把进程拖死了。
            # 保护措施不能比它要防的事故更危险。超时就放弃重定位、沿用原位姿继续跑，
            # 位姿偏一点是可以靠后续 ToF 慢慢拉回来的，整局卡死是不可恢复的。
            if t - self.t0 > self.RELOC_CAP_S:
                log(t, "重定位超过 %.0f s 预算，放弃，沿用原位姿继续（宁可位姿偏，不可整局卡死）"
                    % self.RELOC_CAP_S)
                self.loc.reset_to(*self.loc.pose(), sig_xy=0.15, sig_th=math.radians(20))
                self.go("plan")
                return True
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
                log(t, "①-1 开机自检：等 IMU 预热 %.0f s（材料说明给的启动时间），"
                       "静止标定陀螺零偏 + 拨轮空载力矩基线"
                    % P.IMU_WARMUP_S)
            if h.imu_ready():
                self._gs += h.gyro_yaw_rate()
                self._gn += 1
            # ---------- 【拨轮空载力矩基线标定】----------
            # 开机这 3 s 里铲板一定是空的、车一定不动，是唯一能拿到"干净空载"的时刻。
            # 让拨轮从停放角慢慢扫到扫入角，把 load(角度) 记成表。
            # 之后所有"碰到没碰到 / 走掉没走掉"都看【残差】，不看绝对负载 ——
            # 绝对负载里绝大部分是叶片自重，换个叶片材料就全变了（夜跑要比四种材料）。
            # 速度取 PADDLE_W_MAX 的 1/4：慢扫才是准静态，动态惯量项才可忽略。
            _el = t - self.t0
            if _el < 0.8:
                # 先把叶片抬到扫入起点 0°（进料每一轮都从这儿开始）
                h.servo("paddle", P.PADDLE_OPEN, speed=P.PADDLE_W_MAX)
            elif _el < 2.8:
                # 0° -> -165°，正好是进料扫入的整段行程，慢扫（1/4 速）保证准静态
                _f = (_el - 0.8) / 2.0
                h.servo("paddle", P.PADDLE_OPEN + _f * (P.PADDLE_SWEEP_IN - P.PADDLE_OPEN),
                        speed=P.PADDLE_W_MAX * 0.25)
                self.intake.base.learn(h.servo_pos("paddle"), h.servo_load("paddle"))
            else:
                h.servo("paddle", self.intake.park_angle(), speed=P.PADDLE_W_MAX)
            h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
            if _el > 3.2:
                if self.intake.base.finish():
                    _b = self.intake.base.base
                    log(t, "拨轮空载基线标定完成：%d 个角度箱，力矩 %.4f ~ %.4f N·m"
                           "（叶片自重；碰撞判据用【残差 > %.3f N·m】，与叶片材料无关）"
                        % (len(_b), min(_b), max(_b), P.INTAKE_TOUCH_DELTA))
                else:
                    log(t, "⚠ 拨轮基线没标上，退回绝对门限 —— 换叶片材料时判据会不准")
                self.gbias = self._gs / max(1, self._gn)
                log(t, "零偏 %.4f deg/s | ToF %s | 起点位姿 (%.2f, %.2f, %.0f°) sigma=(%.0f,%.0f)mm"
                    % (math.degrees(self.gbias),
                       " ".join("%s=%s" % (k, "超量程" if h.tof(k) is None else "%.0f" % (h.tof(k) * 1000))
                                for k in ("left_front", "left_rear", "rear")),
                       *self.loc.pose()[:2], math.degrees(self.loc.pose()[2]),
                       self.loc.sigma()[0] * 1000, self.loc.sigma()[1] * 1000))
                self.go("scan")
            return True

        self.grab()
        self.see()
        # 【dock / unload / intake 不挂撞击兜底】那三个状态里"顶住"是【设计动作】：
        # dock 要把车楔进目标区角落、unload 要顶着台阶推料、intake 要用舌尖蹭到物块底下。
        # 挂上去的后果实测很清楚：车一碰台阶就被判"撞击"退开 1.2 s，再上去再退，
        # 26 s 超时都没顶进去，最后停在离墙 345 mm、落点【不在】目标区。
        # 撞击兜底要防的是【导航途中撞墙】，不是防这三个动作。
        if self.st not in ("boot", "dock", "unload", "intake") and self.crash_guard(t):
            return True

        # ---------------- 原地扫视一圈 ----------------
        if self.st == "scan":
            if not self.entered:
                self.entered = True
                self.scan_yaw = 0.0
                self._s0 = self.loc.pose()[2]
                self._sig0 = self.loc.sigma()
                log(t, "①-2 / ②-1 原地扫视一圈（定位收敛 + 识别物块，一个动作两件事）（%.2f rad/s，约 %.0f s）：定位收敛 + 建物块地图"
                    % (self.W_SCAN, 2 * math.pi / self.W_SCAN))
            # ============ 【转-停-看，不再边转边建图】2026-08-20 ============
            # 实测证据（同色成对场景，t=26.4~27.2 的 0.75 s 里）：
            #     视觉新增 yellow (0.18,-0.00) / (0.18,-0.12) / (0.18,-0.17)
            #                    / (0.18,-0.21) / (0.17,-0.24) / (0.20,-0.26)
            # 六条新条目，x 几乎不动、z 一路滑 0.26 m —— 这是【同一个物块】
            # 在车旋转过程中被反复"新增"出来的一条弧。
            # 同一次扫视结束时 sigma 报的是 0.3°->6.0°：转的时候航向本身就不准，
            # 而反投影是先在车体系算、再用航向转到世界系的，
            # 航向差 6° 在 0.6 m 处就是 63 mm，加上帧与位姿的时间不同步，
            # 一个物块就摊成了一串。这正是"地图 72 条 / 真实 10 个"的来源。
            # 提高并条半径只是把症状盖住（而且会把真的两个并掉，
            # 用户那一局 b7 被吞就是这么来的），所以要治源头：
            # **只在车站住的时候采帧建图**。
            # 转 30° -> 停 0.30 s（≈9 帧）-> 再转，一圈 12 站。
            # 总时长和原来连续转一圈相当，但每一帧都是静止时拍的。
            _seg = math.radians(30.0)
            if not hasattr(self, "_sc_ph"):
                self._sc_ph, self._sc_t, self._sc_a = "turn", t, 0.0
            if self._sc_ph == "turn":
                h.drive(0.0, 0.0, self.W_SCAN)
                self._sc_a += abs(h.gyro_yaw_rate() - self.gbias) * h.dt
                if self._sc_a >= _seg:
                    self._sc_a = 0.0
                    self._sc_ph, self._sc_t = "stare", t
                    h.brake()
            else:
                h.brake()
                if t - self._sc_t > 0.30:
                    self._sc_ph, self._sc_t = "turn", t
            self.scan_yaw += abs(h.gyro_yaw_rate() - self.gbias) * h.dt
            if self.scan_yaw > 2 * math.pi or t - self.t0 > 2 * math.pi / self.W_SCAN + 24:
                for _a in ("_sc_ph", "_sc_t", "_sc_a"):
                    if hasattr(self, _a):
                        delattr(self, _a)
                h.brake()
                s = self.loc.sigma()
                log(t, "扫视完成：地图 %d 个（待收 %d），位姿 sigma %.0f->%.0f mm / %.1f->%.1f°"
                    % (len(self.map), self.n_todo(), self._sig0[0] * 1000, s[0] * 1000,
                       math.degrees(self._sig0[2]), math.degrees(s[2])))
                self.go("plan")

        # ---------------- 决策 ----------------
        elif self.st == "plan":
            h.brake()
            # 【诊断】plan 本该是"一步就走"的决策点，停留超过 2 s 一定是逻辑漏了分支。
            # 实测出现过 plan 里干站 74 s，这里把所有分支条件打出来定位。
            if t - self.t0 > 2.0 and not getattr(self, "_plan_warned", False):
                self._plan_warned = True
                log(t, "⚠ plan 停留 %.1f s：got=%d cap=%d unloaded=%d lap_done=%s "
                       "lap_leg=%d spot=%d/%d pick=%s n_todo=%d map=%d "
                       "gate_lap=%s(t<%.0f) gate_dock=%s"
                    % (t - self.t0, self.got, self.CAPACITY, self.unloaded,
                       self.lap_done, self.lap_leg, self.spot, len(self.SCAN_SPOTS),
                       self.pick() is not None, self.n_todo(), len(self.map),
                       (not self.lap_done and t < self.MATCH_S - (
                           self.RESERVE_S + 45 if self.got > 0 else 20)),
                       self.MATCH_S - (self.RESERVE_S + 45 if self.got > 0 else 20),
                       self.got > 0 or (self.collected > 0 and self.unloaded == 0)))
            if self.got >= self.CAPACITY:
                log(t, "车上估计已有 %d 个（容量 %d），回仓卸货" % (self.got, self.CAPACITY))
                self.go("dock")
            elif self.got > 0 and self.n_todo() == 0 and self.lap_done:
                # 【收完就去卸，不要等时钟】2026-08-19 实测：t=187 s 场上 10 个
                # 已经全进舱了，可控制器自己只记到 7（一次扫入偶尔会带进两个，
                # 力矩链路只记一次），于是"收满 10 个"这条永远不成立，
                # 车又被 DOCK_AT_S=300 s 的闸门拦着，白白多巡了 113 s 才去卸。
                # 真正该看的不是计数，而是**还有没有可收的目标**：
                # 地图里 todo 清零、且刚跑完一整圈覆盖扫描都没发现新的，
                # 就说明该收的都收了 —— 车上有料就没有理由再带着它到处跑。
                log(t, "已跑完整圈覆盖扫描且无可收目标，车上估计 %d 个，回仓卸货"
                    % self.got)
                self.go("dock")
            elif (t > self.DOCK_AT_S and self.unloaded == 0
                    and self.got > 0 and self.n_todo() == 0):
                # 【用户 2026-08-19 定的口径：收满 10 个才卸货】
                # 原来这里是"比赛过半就先卸一次"的兜底，会在还有料没收时把车叫回去，
                # 打断收集节奏。现在只有在【场上已经没有可收的目标】时才提前卸。
                log(t, "过半且地图已无可收目标，先回仓卸一次（不依赖计数的兜底）")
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
                # 【回仓预留时间只在"车上有料"时才需要】2026-08-19 实测：
                # t=526 s 第二次卸完、舱已清空、场上还剩 1 个，可这条闸门
                # （600−110−45=445 s 之后不许再巡场）把搜索全掐死了，
                # 剩下 74 s 全在 plan↔sentry 之间站着不动。
                # 舱是空的就没有"来不及卸"的风险，预留 20 s 够回一趟就行。
                elif not self.lap_done and t < self.MATCH_S - (
                        self.RESERVE_S + 45 if self.got > 0 else 20):
                    # 【收尾巡场排在原地扫视前面】原地转一圈只是把两个观察点又看一遍，
                    # 找不到的还是找不到（上一局末尾两次收尾扫视都是"地图 18 个 待收 2"，
                    # 一个新的都没加）。贴墙巡一圈才是真正换了个观察距离。
                    # 时间闸口：巡一圈约 40 s，必须留够 RESERVE_S 的回仓时间再加 45 s 余量，
                    # 否则宁可不巡直接回去卸 —— 卸货深度比搜索覆盖值钱（实测过）。
                    # 【接着上次的点走，不从头来】巡场途中挑到料会中途退出去收，
                    # 收完回来如果从第 1 个观察点重来，远端那几个点整局都轮不到。
                    # lap_leg 只在【走完一圈】或 sentry 重新武装时才清零。
                    log(t, "③ 收尾 routine：贴墙绕场一圈（离墙 %.2f m、车头朝外），"
                           "把整条墙带和四个角按 0.45 m 的近距离重扫一遍"
                        % self.LAP_STANDOFF)
                    self.go("edge_lap")
                elif False:
                    # 【收尾原地扫视已删除】2026-08-19 实测：原地转一圈站的还是同一个
                    # 位置、看的还是同一个距离，上一局末尾连做三次（t=514/537/556，
                    # 共 37 s）"地图 12 个 待收 0"一个新条目都没加。
                    # 覆盖时长图给出的结论是"没看过那块地"，而原地转圈**换不了位置**，
                    # 加不出新覆盖。这 37 s 全部让给犁田式扫描。
                    pass
                elif self.got > 0 or (self.collected > 0 and self.unloaded == 0):
                    # 【允许卸两次 —— 试过只卸一次，更差】
                    # 机构上确实一仓装得下（用户 2026-08-18），但【落点】上分两次更稳：
                    # 一次推完是一大堆摊开，边上那两个正好压在目标区边线上
                    # （实测 SEED=1 送达 9 -> 7，BLOCK_3 差 20 mm、BLOCK_6 差 8 mm）。
                    # 分两次每堆都小，落点更集中。代价是第二次可能被第一堆挡住
                    # （SEED=2 出现过），所以 dock 的顶进判据必须够鲁棒。
                    log(t, "④ 清场确认，导航到目标区卸货收尾（累计收走估计 %d 个）"
                        % self.collected)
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

        # ---------------- 收尾 routine：贴墙一圈（走 - 停 - 看）----------------
        elif self.st == "edge_lap":
            if not self.entered:
                self.entered = True
                self._lap_n0 = len(self.map)
                self._lap_t = t
                self._lap_ph = "go"
                h.servo("paddle", self.intake.park_angle(), speed=P.PADDLE_W_MAX)
                h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
                log(t, "④-0 收尾巡场：%d 个观察点，离墙 %.2f m，每点原地转头停 %.1f s"
                    % (len(self.LOOK_POSES), self.LAP_STANDOFF, self.LOOK_HOLD_S))
            if self.pick() is not None:
                # 【看见就去收，不必跑完整圈】地图是边走边建的，
                # 眼前有能去的料还坚持巡完一圈是白走路。
                h.brake()
                log(t, "巡场途中挑到能去的料，先去收（进度 %d/%d 个观察点）"
                    % (self.lap_leg, len(self.LOOK_POSES)))
                self.go("plan")
            elif (self.lap_leg >= len(self.LOOK_POSES)
                    or t - self.t0 > self.LAP_CAP_S):
                h.brake()
                self.lap_done = True
                self._lap_at = t
                full = self.lap_leg >= len(self.LOOK_POSES)
                log(t, "④-0 巡场结束（%s，用时 %.0f s，走到第 %d/%d 点），"
                       "新发现 %d 条，当前待收 %d"
                    % ("走完一圈" if full else "超预算收手", t - self.t0, self.lap_leg,
                       len(self.LOOK_POSES), len(self.map) - self._lap_n0, self.n_todo()))
                if full:
                    self.lap_leg = 0          # 走完整圈才清零，下次从头再来
                self.go("plan")
            else:
                # 相位偏移：第 2 轮起把整条扫描线平移半个趟距，扫新格子
                tx, tz, yaw = self.LOOK_POSES[self.lap_leg]
                tz = max(-0.64, min(0.64, tz + 0.20 * getattr(self, "lap_phase", 0)))
                if self._lap_ph == "go":
                    r = self.drive_to(tx, tz, self.V_CRUISE, tol=0.10)
                    jam = h.stall_seconds() > 0.5
                    if (r == "done" or r == "blocked" or jam
                            or t - self._lap_t > 22):
                        if r != "done":
                            log(t, "第 %d 点没完全走到（%s），%s"
                                % (self.lap_leg + 1,
                                   "顶住了" if jam
                                   else "墙距不足" if r == "blocked" else "超时",
                                   "先退开再转头" if (jam or r == "blocked")
                                   else "就地转头看"))
                        # ---------- 【顶住了要先退开，不能原地拧】 ----------
                        # 实测这一局最贵的两段静止就出在这儿：120.8~133.2 s（12.4 s）
                        # 和 133.5~140.4 s（6.9 s），日志是"第 6/7/8/9 点没完全走到
                        # （顶住了），就地转头看" 连着四次，同时 ToF 新息 100% 被打掉
                        # —— EKF 已经飘了，车其实正压在墙上。
                        # 压在墙上还原地拧是最糟的组合：麦轮原地回转本来就要约 3 倍
                        # 额定扭矩，再叠一个墙面法向的正压力，四个轮全在打滑发热，
                        # 车一动不动干耗十几秒（这也正是"超额定累计"涨得最快的一段）。
                        # 物理上正确的顺序是【先卸掉接触力再动】：沿车头反方向退
                        # BACK_OFF，这是纯滚动、最省力的一个方向，退开之后墙面
                        # 正压力归零，再拧就是空载回转。
                        # 也顺带回应"不要彻底防撞、但别狠狠撞上去"：撞是允许的，
                        # 撞上了要马上松开，而不是继续顶着。
                        self._lap_ph, self._lap_t = (
                            "back" if (jam or r == "blocked") else "aim"), t
                elif self._lap_ph == "back":
                    # 退开一小段。判据用真·位移（EKF 相对量在这么短的距离上够用），
                    # 或 0.9 s 超时兜底 —— 退不动就别再耗，直接去转头。
                    if not hasattr(self, "_lap_bp") or self._lap_bt != self._lap_t:
                        self._lap_bp, self._lap_bt = self.loc.pose()[:2], self._lap_t
                    q = self.loc.pose()
                    if (math.hypot(q[0] - self._lap_bp[0], q[1] - self._lap_bp[1])
                            > self.LAP_BACK_OFF or t - self._lap_t > 0.9):
                        h.brake()
                        self._lap_ph, self._lap_t = "aim", t
                    else:
                        h.drive(-self.V_APPROACH, 0.0, 0.0)
                elif self._lap_ph == "aim":
                    # 【原地】转到对着墙的角度：不产生平移里程，EKF 不受影响
                    err = wrap_pi(yaw - self.loc.pose()[2])
                    if abs(err) < math.radians(8) or t - self._lap_t > 6.0:
                        h.brake()
                        self._lap_ph, self._lap_t = "hold", t
                    else:
                        h.drive(0.0, 0.0, max(-self.W_LAP_TURN,
                                              min(self.W_LAP_TURN, 1.2 * err)))
                else:                                   # hold：站定拍够帧
                    h.brake()
                    if t - self._lap_t > self.LOOK_HOLD_S:
                        self.lap_leg += 1
                        self._lap_ph, self._lap_t = "go", t

        # ---------------- 接近 / 进料 ----------------
        elif self.st == "approach":
            # 【机构预备提前到接近段】原来是车停稳了才开始下放铲板、转拨轮，
            # 白白卡顿一两秒。这两个动作在路上就能做完：
            # 拨轮转到 0° 时叶尖在车前 297 mm，而物块停在 226 mm，中间还差 71 mm，
            # 接近途中不会先撞到物块，所以提前转是安全的。
            h.servo("paddle", P.PADDLE_OPEN, speed=P.PADDLE_W_MAX)
            h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)
            m = self.target
            near_wall = self.wall_gap(m[1], m[2]) < 0.09
            dock_x = self.wall_dock(m) if near_wall else P.INTAKE_DOCK_X
            if m[4] != "todo":
                # 【路上被判死就当场掉头】see() 的负证据是每一帧都在跑的：
                # 车往目标开的这几秒里，如果相机在可靠距离上连续 15 帧都没看到它，
                # 条目已经被标成 ghost 了。这时候【再开过去扫一遍完全是白扫】。
                # 实测这一局有 3 次：102.97 s 负证据判死 red(-0.38,0.33)，
                # 车照旧开过去，112.52 s 叶片空扫一圈再判一次死 —— 白花 9.6 s。
                log(t, "目标在路上已被判 %s，不去了，重新选" % m[4])
                h.brake()
                self.go("plan")
                return True
            x, z, _ = self.loc.pose()
            d = math.hypot(m[1] - x, m[2] - z)
            if not self.entered:
                self.entered = True
                self._ap_fr = self._ap_hit = 0    # 近距离相机门槛的两个计数器
                # 【这一趟是"确定要收"还是"过去看看"】由 pick() 定：
                # pick 只在没有任何可见目标时才会挑陈旧条目，那种叫 probe。
                self._ap_probe = bool(getattr(self, "probe", False))
                self._ap_ok = not self._ap_probe   # 已确认可以动手（probe 需要现场确认）
                self._ap_bk = 0.0
                self._n0 = []                     # 差分计数的"收之前"样本（接近段就开始攒）
                log(t, "②-2 导航至物块前 %s：%.2f m -> 连续行进到甜点 %.3f m" % (m[0], d, P.INTAKE_DOCK_X))
            # ---------- 【边接近边重测目标】视觉伺服，不是开向一个死坐标 ----------
            # 【为什么必须重测】地平面反投影的距离误差随 d² 增长（实测标定）：
            #     0.4 m 处 1 px = 4.2 mm、俯角差 1° = 16 mm
            #     1.2 m 处 1 px = 30.4 mm、俯角差 1° = 109 mm
            # 也就是说【第一次远距离测到的坐标本来就不准】，实测出现过真实
            # (1.386,-0.984) 被测成 (0.85,-0.83)、偏 0.5 m 的情况：车开过去扑空，
            # 整圈扫完碰不到东西，判"物块不在这儿"放弃 —— 那两个"非常不应该漏"的
            # 就是这么漏的。
            # 正确做法是闭环：越走越近、精度按 d² 变好，就用新测的覆盖旧的。
            # 只接受【同色 + 离当前目标 0.30 m 以内】的观测，避免把旁边那个认成目标。
            det = self._det
            if det is not None:
                # 【只统计"看得见的那一段"的帧】2026-08-19 又栽在同一类问题上：
                # 识别的几何近界是 0.358 m（自载物块闸门），也就是 0.358 m 以内
                # **按设计什么都看不见**。可这里原来只要 d < GATE_D(0.55) 就计帧，
                # 于是目标一旦是在近处被选中的（实测有一次选中时 d 只有 0.35 m），
                # 车从头到尾都在盲区里数帧，数满 31 帧"一次没看见"，
                # 把一个真物块判成幽灵 —— 用户看到的就是"眼前的料不收"。
                # 负证据只能由【可靠视野内】的帧来提供，和 MISS_NEAR 同一口径。
                if self.GATE_LO < d < self.GATE_D:
                    self._ap_fr += 1              # 可靠视野内处理过的帧数
                # 【"收之前"的计数挪到接近段最后一截】原来是停稳之后再单独拍 5 帧，
                # 白白多花 0.16 s。车在最后 120 mm 已经减速到 0.05 m/s 上下，
                # 这几帧和停稳那一帧的视角差不到 10 mm，对"车头 0.45 m 内有几个色块"
                # 这个判据完全没有影响。
                # 【必须在相机看得见的环带里采】—— 这是实测打脸的第二处：
                # 相机地面盲区 0.2735 m，而进料甜点上物块只有 0.219 m，
                # **停稳那一刻目标本身是看不见的**。上一版在最后 120 mm 采前计数，
                # 采到的全是盲区帧，前计数里根本没有目标那一个，
                # 于是"前 1 后 1 -> 收进去 0"，每一轮都这样。
                # 改成只在 [甜点+60mm, 甜点+220mm] = [0.28, 0.44] m 这段采，
                # 目标在这一段是看得见的。
                if P.INTAKE_DOCK_X + 0.06 < d < P.INTAKE_DOCK_X + 0.22:
                    self._n0.append(len([q for q in det if q[4] < self.COUNT_R]))
                    if len(self._n0) > self.COUNT_N:
                        self._n0.pop(0)
                best = None
                for kind, bx, bz, npx, dd in det:
                    if kind != m[0]:
                        continue
                    wx, wz = self.loc.to_world(bx, bz)
                    e = math.hypot(wx - m[1], wz - m[2])
                    if e < 0.30 and (best is None or dd < best[0]):
                        best = (dd, wx, wz)
                if best is not None:
                    # 【"看见了"要按测量精度算，不能给 0.30 m 那么宽】
                    # 这里的 best 是"离目标 0.30 m 以内的同色色块"，0.30 m 是给
                    # 视觉伺服更新坐标用的容差。但拿它当"这个目标确实存在"的证据
                    # 就太松了：场上另一个同色物块只要在 0.3 m 内，
                    # 幽灵目标也会被记成"看见了"，门槛于是永远不触发（实测 0 次）。
                    # 存在性判据按实测位置误差来：0.36~0.80 m 处误差 ≤30 mm，
                    # 取 0.15 m（5 倍余量）已经很宽松，但足以把旁边那个排除掉。
                    if best[0] < self.GATE_D and math.hypot(
                            best[1] - m[1], best[2] - m[2]) < 0.15:
                        self._ap_hit += 1         # 其中真看到同色色块的帧数
                    if best[0] < d:
                        # 只在"这一帧比上次更近"时更新 —— 更近 = 更准
                        m[1], m[2] = best[1], best[2]
                        d = math.hypot(m[1] - x, m[2] - z)
            # 【目标已经在车底下/贴着车头 -> 先退开再收】实测最费时间的一类空转：
            # 物块被推到 x=0.10 m（甜点是 0.219），叶片在那个距离上根本够不到它，
            # 于是"扫一遍失败 -> 换铲板角度重试 -> 3 次 -> 放弃 -> 又选中它"，
            # 一轮 3.8 s、连着好几轮，日志里 74~90 s 全在这个圈里。
            # 叶片能干活的最近距离 ≈ 甜点 - 前蹭行程；比这还近就必须先倒出来。
            if d < dock_x - 0.055:
                if not getattr(self, "_ap_back", False):
                    self._ap_back = True
                    log(t, "目标离车只有 %.3f m（甜点 %.3f），叶片够不到 —— 先退开再收"
                        % (d, dock_x))
                bx, bz = self.loc.to_body(m[1], m[2])
                ph = math.atan2(-bz, bx)
                h.drive(-0.18 * math.cos(ph), -0.18 * math.sin(ph), 0.0)
                return True
            self._ap_back = False
            # 【确认闩锁】走近的过程中只要 see() 用新观测刷新过这条目，就算确认。
            # 一旦确认就锁住 —— 再往前走目标会进 0.395 m 的几何盲区、
            # 时间戳自然不再更新，那时候不能反过来把确认撤销。
            if (not self._ap_ok) and len(m) > 9 and t - m[9] < self.FRESH_S:
                self._ap_ok = True
                log(t, "②-2b 现场确认到 %s（%.2f m），可以动手" % (m[0], d))

            # ============ 【重试时横向错开，让几何真的变一次】============
            # 真值证据（用户机器 SEED=1）：38 次取料里 36 次铲板扫掠区内并排躺着
            # 两个物块（b3 黄柱 + b6 红方块，横向间距约 47 mm），两个互相顶住，
            # 谁都进不去；唯一成功的那一次扫掠区里只有一个。
            # 原来的重试只改铲板抬角、或者直着退再直着进 —— 车头、物块、
            # 铲板三者的相对位置一模一样，物理上必然重复同一个结果。
            # 麦轮底盘可以精确横移，所以重试时把【瞄准点】沿垂直于接近方向
            # 平移一小段：并排的两个里只有一个还留在铲板中线附近，
            # 另一个被叶片侧缘往外推开，下一轮就只剩一个了。
            # 幅度取 ±75 / ±110 mm：比两块的间距(≈47 mm)大、比铲板半宽(80 mm)小，
            # 保证目标本身仍在扫掠范围内。
            _nf = m[8] if len(m) > 8 else m[3]
            _off = self.RETRY_OFF[_nf % len(self.RETRY_OFF)]
            ax_, az_ = m[1], m[2]
            # ============ 【"顺着两块连线进去"已撤销 —— 想法对，实现不对】========
            # 思路本身没问题：并排两块时从连线方向进，近的落在甜点、
            # 远的落到叶片够不着的 0.25 m 外，就能一次只收一个。
            # 但站位点在【目标的另一侧】，而 drive_to 是直线过去的 ——
            # 车为了到站位点，直接从目标身上碾过去，把物块顶到 0.16 m
            # （拨轮轴 0.1909 m 的后面），叶片彻底够不着。
            # 实测：整局 318 s，一次成功进料都没有，全是"整圈扫完没碰到东西"。
            # 要做对必须有【绕行】：先走到目标外侧的弧上，再转头进。
            # 那是导航层的改动，不能顺手塞在接近段里，所以先撤掉。
            # 邻块信息仍然有用，留给下面的 RETRY_OFF 做横向错开。
            if _off:
                _bx, _bz = self.loc.to_body(m[1], m[2])
                _ph = math.atan2(-_bz, _bx)          # 车体系里目标的方位
                # 世界系里"垂直于接近方向"的单位向量
                _th = self.loc.pose()[2] + _ph
                ax_ = ax_ + _off * math.sin(_th)
                az_ = az_ + _off * math.cos(_th)

            if h.stall_seconds() > 0.4:
                # 【同一个目标顶住三次就别再去了】极端局（物块摆在两轮之间）暴露的：
                # 车压着物块，接近 -> 顶住 -> 脱离 -> 再接近，90~210 s 一直在这个圈里空转，
                # 一个都没收到。顶住说明【车和物块之间有东西过不去】，
                # 而 evade 只是退开，退开之后再直着开过来还是同一个几何 —— 必然复现。
                # 三次之后判够不着，交给收尾巡场从别的方向再看一次（那时角度变了，可能就能收）。
                m[3] += 1
                if m[3] >= 3:
                    m[4] = "recheck"
                    log(t, "同一个目标顶住 %d 次，判够不着（换个方向再看时会自动复活）" % m[3])
                    h.brake()
                    self.go("plan")
                    return True
                log(t, "接近途中顶住，脱离（第 %d 次）" % m[3])
                self.go("evade")
            elif self._ap_probe and (not self._ap_ok) and self._ap_fr >= self.GATE_N:
                # ========== 【进料前的相机门槛：重新启用，2026-08-20】==========
                # 2026-08-19 我把它停用了，理由是"它是'没碰过就判死'的最大来源"。
                # 当时那个理由成立，是因为我不知道相机到底有多可靠 —— 只能靠猜。
                # 现在量出来了（det.csv 对裁判真值，用正确的坐标约定）：
                #     0.36~0.60 m 检出率 99.6% | 0.60~0.80 m 100% | 0.80~1.00 m 100%
                # 也就是说在【可靠视野里连着十几帧一次都没看见】这件事，
                # 概率上已经不是"漏检"，而是"那儿真的没有"。
                # 判据因此可以从"猜"变成"算"：单帧漏检率 p ≲ 0.05，
                # 连续 GATE_N=12 帧全漏的概率 ≲ 0.05¹² ≈ 2e-16，可以忽略。
                #
                # 【为什么值得重新启用】同一局的计数：因为地图坐标和现实对不上
                # 而产生的动作 114 次，真正成功进料只有 4 次。其中"整圈扫完
                # 一次都没碰到东西"就有 23 次 —— 每一次都是【开过去 + 扫一圈 + 
                # 判幽灵 + 有时还复活】。这道门槛把这 23 次里的绝大部分挡在开过去之前。
                # 这也正是组员那个思路的核心：**只对"现在真看得见"的目标动手**，
                # 地图只当"那边好像有东西，过去看看"的线索，不当可以闭眼取料的坐标。
                self.kill_ghost(m, "开到 %.2f m 内、可靠视野里连续 %d 帧都没有同色色块"
                                % (self.GATE_D, self._ap_fr))
                h.brake()
                self.go("plan")
            elif (self._ap_probe and not self._ap_ok and d < self.GATE_LO
                    and t - self.t0 < 6.0):
                # 【离得太近反而看不见 -> 先退到可靠视野里】
                # 实测很多目标是在 d≈0.31 m 才被选中的，而相机的几何近界是
                # 0.395 m（图像最底一行对应 0.217 m，但 0.358 m 以内被自身抑制挡掉），
                # 也就是【这个距离上它本来就不可能被看见】，
                # 在这儿数"连续多少帧没看见"毫无意义。
                # 所以先退到 GATE_LO+0.06 之外，让它重新进入可信的观测区间。
                # 6 s 超时兜底：退不动就按老路走，别为了确认把整局耗掉。
                if self._ap_bk == 0.0:
                    self._ap_bk = t
                    log(t, "②-2c 目标只有 %.2f m、在相机盲区里，先退到 %.2f m 外再确认"
                        % (d, self.GATE_LO + 0.06))
                bx_, bz_ = self.loc.to_body(m[1], m[2])
                ph_ = math.atan2(-bz_, bx_)
                h.drive(-0.16 * math.cos(ph_), -0.16 * math.sin(ph_), 0.0)
            elif (d <= dock_x + Intake.CREEP_MAX and self._ap_ok) or t - self.t0 > 25:
                # 【改回"停稳再收"】用户 2026-08-18（换 12V 舵机之后）：
                # "每个物块的收集只需要 0.3 秒，因此每个物块都可以停下来再收集，
                #  收集完了再往前走，这样就能计数了"。
                #
                # 上一版之所以"不刹车提前 50 mm 交接"，是因为那时候一轮进料要 6.4 s
                # （叶尖限速 1.5 rad/s，扫 165° 单程就 1.92 s），
                # 中间那一停在整局里出现 50 多次，看着就是卡顿。
                # 换成 12V 舵机 + 限速提到 6.0 rad/s 之后单程只要 0.48 s，
                # 一轮进料约 1.6 s —— 停一下已经不影响观感了。
                #
                # 停稳换来的东西比"顺滑"值钱得多：**相机可以做前后差分计数**。
                # 车不动 -> 前后两组帧的视角完全一致 -> "少了几个色块"就是"收了几个"。
                # 这正是 OpenMV 在实机上能做的事，也是整局唯一不依赖地图记账的计数源。
                h.brake()
                self._wall_pick = near_wall
                log(t, "到位，停稳后收（物块在车体 x=%.3f m%s）"
                    % (d, "；贴墙取料：停远一点 + 从 -45° 起扫" if near_wall else ""))
                self.go("intake")
            elif self.drive_to(ax_, az_, self.V_APPROACH if d < 0.5 else self.V_CRUISE,
                               tol=dock_x,
                               keep=0.255 if near_wall else None) == "blocked":
                # 【一次走不通不等于永远够不着】上一版一个 blocked 就判死，
                # 一整局 14 条目标被这么写掉，车于是从眼前的物块旁边开过去也不收。
                # 路被挡住可能只是当下这条直线不通（有别的物块、位姿一时飘了），
                # 换个位置再来往往就通了。连续三次才判死，且判成 recheck 而不是
                # unreachable —— recheck 在收尾巡场里会自动复活。
                m[3] += 1
                if m[3] >= 3:
                    m[4] = "recheck"
                    log(t, "第 %d 次走不通（墙距 %.0f mm），暂挂起，换个方向再看时会自动复活"
                        % (m[3], self.loc.wall_clearance() * 1000))
                else:
                    log(t, "这条路走不通（第 %d 次，墙距 %.0f mm），换个目标先收，稍后再来"
                        % (m[3], self.loc.wall_clearance() * 1000))
                self.go("plan")

        elif self.st == "intake":
            # ================= 停车收集 + 相机前后差分计数 =================
            # 【为什么要差分，不用"看不见就算收走了"】上一版的复核是
            # "车头 0.35 m 内还有没有色块"，这是个【绝对】判据，两个毛病：
            #   ① 两个物块挨在一起时，收走一个还剩一个，绝对判据判"没收走"——
            #      实测那一局 10 个全进舱，控制器只认下 7 个。
            #   ② 它要求视野里必须【清空】，所以只能在物块很少的时候可信。
            # 差分判据只问"少了几个"：before 和 after 都在【车停稳、位姿完全一致】
            # 的条件下拍，视角相同，数量差就是收进去的个数。
            # 这也正是 OpenMV 在实机上做得到的事（它数的是色块个数，不是位置）。
            #
            # 每组取 COUNT_N 帧的【中位数】而不是单帧：单帧会被反光/遮挡抖成 ±1。
            if not self.entered:
                self.entered = True
                self.intake.crowded = (self.got >= 3)   # 舱内有料就收浅行程 + 少抬铲板
                self._ik = "look0"
                self._n1 = []
                self._vfed = False
                self._vt0 = t

            if self._ik == "look0":
                h.brake()
                det = self._det
                if det is not None and len(self._n0) < self.COUNT_N:
                    self._n0.append(len([q for q in det if q[4] < self.COUNT_R]))
                # 接近段一般已经攒够了，这里通常一步就过；攒不够才补拍，最多等 0.8 s
                if len(self._n0) >= self.COUNT_N or t - self.t0 > 0.8:
                    self.n_before = _median(self._n0)
                    log(t, "②-3a 收之前车头 %.2f m 内 %d 个色块（%d 帧中位数，接近段采）"
                        % (self.COUNT_R, self.n_before, len(self._n0)))
                    self._ik = "run"
                    self.intake.start(low_entry=getattr(self, "_wall_pick", False))
                    self._t_ik = t
                return True

            # ---- 底盘指令【整段只发一次】----
            # 【踩过的坑】上一版在这里先按 creep 发一次（多半是 brake），
            # 后面复核段再发一次 h.drive(-0.25)。而 brake() 会把 drive() 的
            # 限斜率状态 _cmd 清零 —— 于是每一步都是"清零 -> 只加一个增量 0.0072 m/s"，
            # 指令速度永远爬不起来。实测：命令退 0.25 m/s，0.84 s 只退了 5.9 mm。
            # 所以整个 intake 分支必须【最后统一发一次】底盘指令。
            self.intake.run()
            drive_cmd = None
            cv = self.intake.creep_v()
            if cv != 0.0:
                # >0：叶片下压段，舌尖要钻到物块底下
                # <0：back 段，退回甜点（物块被顶到拨轮轴后面时唯一有用的动作）
                drive_cmd = (cv, 0.0, 0.0)

            # 【后计数：能采到就采，采不到不等】见 intake.verify 里那段说明——
            # 停在甜点时目标落在相机盲区，这里采到的只是"附近还有没有别的色块"，
            # 只有在它明确变多/没变少时才用来推翻力矩判据。
            if self.intake.st == "verify" and not self._vfed:
                det = self._det
                if det is not None:
                    self._n1.append(len([w for w in det if w[4] < self.COUNT_R]))
                if len(self._n1) >= 2 or t - self._vt0 > 0.25:
                    self._vfed = True
                    self.n_after = _median(self._n1) if self._n1 else self.n_before
                    self.last_delta = max(0, self.n_before - self.n_after)
                    # 只有"一个都没少、而且视野里确实还有同色的"才敢说没收走
                    self.intake.vision_gone = None if self.last_delta > 0 else False
                    if self.n_before == 0 and self.n_after == 0:
                        self.intake.vision_gone = None   # 两边都看不见 -> 无信息
            if self.intake.st != "verify":
                self._vfed = False
                self._vt0 = t
                self._n1 = []
            if t - self.t0 > 15.0 and self.intake.busy():
                # 【超时从 40 s 收到 15 s】12V 舵机 + 限速 6 rad/s 之后，
                # 一轮正常进料约 1.6 s；还在跑 15 s 说明确实卡住了，不用再等。
                log(t, "进料 15 s 还没收尾，强制判失败并继续")
                self.intake.vision_gone = False
                self.intake.st = "fail"
            if drive_cmd is None:
                h.brake()
            else:
                h.drive(*drive_cmd)

            if not self.intake.busy():
                if self.intake.done_ok:
                    n = max(1, getattr(self, "last_delta", 1))
                    self.target[5] = 0
                    self.got += n
                    self.collected += n
                    self.target[4] = "done"
                    # ============ 【去掉"顺带把附近同色条目也记成已收"】============
                    # 2026-08-19 用户实测报的现象：第一个圆柱正常收，第二个圆柱进了
                    # 收集区却不启动收集程序，车直接开过去。根因就在这段：
                    # 收完一个之后，把 0.18 m 以内所有同色 todo 条目一并标成 done。
                    #
                    # 0.18 m 是【物块直径的 6 倍】—— 红立方 25 mm、黄柱 Ø30 mm，
                    # 两个真物块挨着放中心距只有 25~30 mm，随机布场里同色两块落在
                    # 0.18 m 内太常见了。于是收掉第一个，第二个**一次都没被碰过**
                    # 就被判成"已收"，车从它旁边开过去也不看它。
                    #
                    # 这条本来是想省掉"跑去一个重复条目扑空"的几秒钟，但代价完全不对等：
                    #   误删一个真物块 = 永久少 2.5 分；
                    #   多留一个重复条目 = 车跑过去、扫一圈空、负证据判 ghost，约 2 s。
                    # 所以直接不做传播，重复条目交给负证据机制自己清 —— 那条链路
                    # 判的是"到了跟前看不见"，不会误伤真的在那儿的物块。
                    # ============ 【扫过之后，邻近条目的坐标一律作废】============
                    # 2026-08-20 用真值定位到的根因（前面三次全猜错了）：
                    # 空扫那一刻，车前【地面上】其实什么都没有 —— 最近的地面物块
                    # 在侧向 0.52 m 外。车没有"忽略眼前的料"，而是**开到了一个
                    # 已经不存在的坐标**。
                    # 因为拨轮扫入时叶尖走一个半径 ~0.09 m 的大弧、铲板还要往前蹭，
                    # **收第一个物块的动作会把旁边的第二个撞开**，地图却还记着老位置。
                    # 车按老坐标开过去、扫空、判幽灵；被撞开的那个躺在没人管的地方。
                    # 用户看到的"第一个正常收、第二个被忽略"就是这么来的。
                    #
                    # 正确处置是【坐标作废、条目留着】：标成 recheck，
                    # 逼它必须被重新观测到才能再次成为目标 —— 重新观测拿到的是新位置。
                    # 半径 0.25 m = 叶尖扫掠 0.09 + 铲板前蹭 0.05 + 物块被推开的距离。
                    # 比"两个真物块的最小间距"大是【故意的】：这里不删条目，
                    # 只要求它重报一次位置，代价是几帧；而记着错坐标的代价是一整次空跑。
                    # ============ 【2026-08-20 撤销：邻近条目一律不动】============
                    # 上一版在这里把 0.25 m 内的同类条目全标成 recheck，理由是
                    # "扫入动作可能把旁边那个撞歪，坐标不能再信"。这条被真值否掉了：
                    # 实测 SEED=1 的地图快照显示，#1 yellow(-0.447,-0.521) 和
                    # #3 yellow(0.328,-0.525) 被这条改成 recheck 之后，
                    # 在 t=180 / 240 / 300 / 360 四次快照里【一直是 recheck】，
                    # 从来没有被"重新观测"复活过 —— 因为复活要求在 0.70 m 内
                    # 再次看见，而车早就开到场地另一头去了。
                    # 也就是说这条名义上"只是让它重报一次位置"，实际效果等同于删除。
                    # 两边代价仍然不对等（误删真物块 = 永久少 2.5 分；
                    # 记着错坐标 = 一次 0.85 s 的空扫），所以按代价小的那边来：
                    # 什么都不做，让"叶片扫过一整圈没碰到东西"这条**物理**证据
                    # 去清理错坐标。
                    log(t, "收到 %d 个（车上 %d，累计 %d，地图待收 %d）——"
                           "本轮进料 %.2f s"
                        % (n, self.got, self.collected, self.n_todo(),
                           t - getattr(self, "_t_ik", t)))
                    self.go("plan")
                elif self.intake.touch_ang is None:
                    # 【空扫一次就够判了，不必试满 3 次】叶片整圈扫过去，
                    # 舵机负载全程没有超过接触门限 —— 这条弧线扫过的地面上没有东西。
                    # 原来要 INTAKE_MAX_RETRY(3) 轮才肯放弃，等于用 19 s 换一条幽灵的死刑；
                    # 实测那一局 25 次空扫，没有一次是"试了 3 次"，
                    # 说明重试从来没救回过任何一个球，纯是浪费。
                    # 判死可逆：以后在 0.70 m 内真看见了会自动复活。
                    self.kill_ghost(self.target, "叶片整圈扫过去负载一次都没起来")
                    self.go("plan")
                else:
                    # ============ 【碰到了但没收进去 -> 逼它重新观测】============
                    # 这是真物块（力矩链路碰到了），所以【绝不能判幽灵】——
                    # 上一版把它误报成幽灵是我引入的回归，已经改掉。
                    # 但只把它留在 todo 也不对：实测同一场景进舱数 9 -> 5。
                    # 复盘出来的原因很实在：误判成幽灵的那一版，条目被相机复活时
                    # 会【整条换成新观测的坐标、并把尝试次数清零】，
                    # 也就是每一轮都拿到一个新鲜的、近距离的、更准的位置再去试；
                    # 而留在 todo 的条目走的是 0.7/0.3 加权更新，坐标被旧值拖住。
                    # 起作用的从来不是"幽灵"这个标签，是【强制重新观测】。
                    # 所以这里如实标成 recheck（待复查）：语义正确，
                    # 而且复用同一条"看见了就用新坐标复活"的链路。
                    # 失败次数记在第 9 位，复活不清零，冷却与横向错开都按它排。
                    m_ = self.target
                    m_[3] += 1
                    if len(m_) > 8:
                        m_[8] += 1
                        k_ = min(m_[8] - 1, len(self.COOL_S) - 1)
                        m_[7] = t + self.COOL_S[k_]
                    m_[4] = "recheck"
                    log(t, "%s (%.2f, %.2f) 第 %d 次没收进去 —— 标为待复查、冷却 %.0f s，"
                           "必须重新看见拿到新坐标才再去"
                        % (m_[0], m_[1], m_[2], m_[8] if len(m_) > 8 else m_[3],
                           self.COOL_S[min((m_[8] if len(m_) > 8 else m_[3]) - 1,
                                           len(self.COOL_S) - 1)]))
                    self.go("plan")

        # ---------------- 清完场后的待命复查 ----------------
        elif self.st == "sentry":
            # 【永不干站】2026-08-19 实测：整局 600 s 里 sentry 站了 84 s（98% 不动），
            # 而场上还剩 1 个没收。站着是最差的选择：场上要么真没料（那就该回去
            # 把舱里可能残留的再推一次），要么有料只是没看见（那就该换个位置再找）。
            # 两条都比站着强，所以这里不再有"待命"这个动作，只有两条出路。
            if self.pick() is not None:
                log(t, "待命时又挑到能去的料，恢复收集")
                self.go("plan")
                return True
            if t < self.MATCH_S - (self.RESERVE_S if self.got > 0 else 20):
                # 【换相位再扫一遍，不是原样重复】覆盖时长图说明问题不在"看得不够久"，
                # 而在"没看过那块地"。原样重跑同一条犁田路线，扫的还是同一批格子。
                # 每重开一轮就把四条扫描线整体平移半个趟距（0.2 m），
                # 两轮下来等效趟距 0.2 m，覆盖率翻一倍。
                self.lap_phase = (getattr(self, "lap_phase", 0) + 1) % 2
                self.lap_done = False
                self.lap_leg = 0
                log(t, "待命 -> 立刻换相位再扫一轮（扫描线平移 %.2f m），还剩 %.0f s"
                    % (0.20 * self.lap_phase, self.MATCH_S - t))
                self.go("edge_lap")
            else:
                # 时间只够回仓了：舱里哪怕只是【可能】还有残留，也值得再推一次
                log(t, "剩余 %.0f s 不够再搜一轮，回目标区把舱内可能的残留再推一次"
                    % (self.MATCH_S - t))
                self.go("dock")

        elif self.st == "evade":
            # 【脱困要有阶梯，不能一招用到底】2026-08-19 实测最贵的一段：
            # 车楔住后卡死看门狗每 6 s 强制进一次 evade，而 evade 每次都做同一个
            # 动作（后退 + 左转）—— 同一个几何、同一个动作，必然同样失败。
            # 结果 t=331~467 s 共 136 s 全在 evade↔plan 之间空转，位移 0 mm，
            # 热负荷冲到 291%。
            # 改成四级阶梯，每失败一次换一招（麦轮的横移正是为这种场合准备的）：
            #   0 后退   1 右横移   2 左横移   3 原地整圈回转
            if not self.entered:
                self.entered = True
                self.p0 = self.loc.pose()[:2]
                self._ev_n = getattr(self, "_ev_n", -1) + 1
                if t - getattr(self, "_ev_t", -1e9) > 20.0:
                    self._ev_n = 0                 # 隔得久说明是新情况，从头来
                self._ev_t = t
            moved = math.hypot(self.loc.pose()[0] - self.p0[0], self.loc.pose()[1] - self.p0[1])
            k = self._ev_n % 5
            el = t - self.t0
            if moved < 0.14 and el < (4.0 if k == 4 else 2.5):
                if k == 0:
                    h.drive(-0.16, 0.0, 0.0)
                elif k == 1:
                    h.drive(-0.06, -0.16, 0.0)
                elif k == 2:
                    h.drive(-0.06, +0.16, 0.0)
                elif k == 3:
                    h.drive(0.0, 0.0, self.W_TURN)
                else:
                    # 【第五招：朝场心走】前四招都是相对车体的固定动作，
                    # 车楔在墙上的时候它们可能全都指向墙。场心是**唯一**
                    # 无论卡在哪面墙、哪个角都一定空着的方向，
                    # 用真实位姿算出来往那儿开 4 s，几何上必然离开接触点。
                    _cx, _cz = self.loc.to_body(0.0, 0.0)
                    _ph = math.atan2(-_cz, _cx)
                    h.drive(0.20 * math.cos(_ph), 0.20 * math.sin(_ph), 0.0)
            elif el < 2.5 + math.pi / 2 / self.W_TURN + 0.5:
                h.drive(0.0, 0.0, self.W_TURN)
            else:
                h.brake()
                log(t, "脱离完成（第 %d 招：%s，退了 %.0f mm）"
                    % (self._ev_n + 1,
                       ("后退", "右横移", "左横移", "原地回转", "朝场心走")[k], moved * 1000))
                # 【连着脱不开就别在原地折腾了，换个地方】实测 plan↔evade 会互踢：
                # 卡死看门狗每 6 s 强制进一次 evade，evade 退不动就回 plan，
                # plan 立刻又挑同一个目标、又卡在同一个几何上。
                # 一整局 evade 112 s + plan 74 s 全是这个空转（都是站着不动）。
                # 四招都用完还退不动，说明"这个位置 + 这个目标"这一对根本走不通：
                # 把当前目标标成够不着（收尾巡场会从别的方向复活它），
                # 并直接去跑覆盖扫描 —— 那条路线会把车带到场地另一头，几何彻底变了。
                if self._ev_n >= 4 and moved < 0.05:
                    if self.target is not None:
                        self.target[4] = "recheck"
                    self._ev_n = -1
                    self.lap_done = False
                    self.lap_leg = 0
                    log(t, "四招都脱不开 —— 判这个位置走不通，标记目标待复查，直接去跑覆盖扫描换地方")
                    self.go("edge_lap")
                else:
                    self.go("plan")

        # ---------------- 卸货 ----------------
        # ---------------- 回仓：顶到目标区台阶边 ----------------
        elif self.st == "dock":
            # 【瞄准点就用区中心】试过往角里压 1/4 个区，实测【完全没用】：
            # 车最终位姿一模一样 (-1.227,-0.727,128°) —— 因为它根本不是被瞄准点
            # 截停的，而是被 dock 的 22 s 超时/顶住判据截停的，瞄准点再深也走不到。
            # 送达反而从 8 掉到 6。真正的瓶颈是【第二次卸货来不及】，见 RESERVE_S。
            zx = -P.ARENA_X / 2 + P.TARGET_ZONE[0] / 2
            zz = -P.ARENA_Z / 2 + P.TARGET_ZONE[1] / 2
            ax, az = zx + 0.34, zz + 0.34
            if not self.entered:
                self.entered = True
                self.docked = False
                self._dk_raw, self._dk_t = None, t
                self._dk_stuck_t = t
                # 台阶边是要拿车头去顶的，铲板先抬起来 —— 别拿 0.2 mm 的前刃去犁台阶
                # 【上台阶的姿态，用户 2026-08-18 定】铲板抬起 + 拨轮翻上去。
                # 铲板抬 30° 时碰撞体最低点离地 18.9 mm（实测：+9° 就有 5.7 mm，
                # 台面才 4 mm，所以完全上得去 —— 之前判定"车开不上台面"是错的，
                # 那是把铲板当成不可动件算的）。
                # 拨轮必须用 0°（叶尖水平、离地 85 mm），不能用停放角 -60°：
                # -60° 时叶尖只有 10 mm 高、还伸在车头前 x=0.256，正好撞台阶。
                h.servo("scoop", P.SCOOP_LIFT, speed=P.SCOOP_W_MAX)
                h.servo("paddle", self.intake.open_angle(), speed=P.PADDLE_W_MAX)
                log(t, "④-1 回仓：集结点 (%.2f, %.2f) -> 斜 45° 顶到目标区台阶边" % (ax, az))
            if not self.docked:
                if self.drive_to(ax, az, self.V_CRUISE, tol=0.08) in ("done", "blocked") \
                        or t - self.t0 > 40:
                    h.brake()
                    self.docked = True
                    self.t0 = t
                    self._dk_raw, self._dk_t = None, t
                    log(t, "到集结点附近 (%.2f, %.2f)，开始对准并顶进" % self.loc.pose()[:2])
            else:
                px, pz, pth = self.loc.pose()
                err = wrap_pi(math.atan2(-(zz - pz), zx - px) - pth)
                # 【转向和前顶不能互斥】原来是两支：|err|>4° 就纯转、否则纯走。
                # 车在 4° 门限附近来回摆，每摆一次就把"有没有前进"的计时清零，
                # 26 s 全耗在原地转上 —— 实测 SEED=2 第二次对接停在墙距 552 mm
                # （SEED=1 那次 320 mm），差 230 mm，整仓料落在区外，只送到 4/10。
                # 改成【边走边纠】：差得多就只转，进了 25° 就一边前进一边修。
                if abs(err) > math.radians(25):
                    h.drive(0.0, 0.0, max(-self.W_TURN, min(self.W_TURN, 2.2 * err)))
                    self._dk_raw, self._dk_t = None, t      # 转向段不计"有没有前进"
                else:
                    # 【顶到底的判据必须是"或"，只写一条就是在等一个不会来的条件】
                    # 上一版只有 wall_clearance() > CAR_FRONT_X + 0.025 这一条，
                    # 也就是【要求车原点顶到离墙 298 mm】。但目标区是【高出地面 4 mm
                    # 的台面】（下次开工先看.md），而铲板碰撞体最低点只有 0.2~5 mm
                    # （CAD 终稿冲突 C3），车【物理上开不上台面】，会在台阶边就被顶住
                    # —— 离墙还剩 ~100 mm。判据永远不满足 -> 一直 0.08 m/s 顶着 ->
                    # 6 s 后被卡死看门狗拽去 evade -> 回 plan 又满足回仓条件 ->
                    # dock/evade 死循环，整局一次都卸不出去。这就是 0 分的成因之一。
                    # 改成"到位 / 顶住 / 没进展 / 超时"四取一。
                    # 【进展判据用 ToF 原始读数，不用 EKF】：顶住台阶时轮子在滑、
                    # 编码器照报速度，EKF 会以为自己还在前进（这个坑本工程踩过）。
                    raw = [h.tof(k) for k in ("left_front", "left_rear", "rear")]
                    if self._dk_raw is None or any(
                            (a is None) != (b is None)
                            or (a is not None and b is not None and abs(a - b) > 0.015)
                            for a, b in zip(raw, self._dk_raw)):
                        self._dk_raw, self._dk_t = raw, t
                    jam = t - self._dk_t > 3.0    # 顶台阶时 ToF 本来就不变，别急着判没进展
                    # 【楔死的直接信号：轮子转不动】2026-08-19 实测最贵的一段：
                    # t=285~303 s 车楔在台阶上 18 s，四轮里只有 FL 在 5.58 rad/s 空转，
                    # 另外三个恒为 0，热占空比从 108% 一路爬到 130%。
                    # 上面那个基于 ToF 的 jam 判据没救回来，因为空转轮的振动让 ToF
                    # 抖动超过 15 mm 门限，把"没进展"计时器一直清零。
                    # 轮速是更直接的证据：**发了前进指令、四个轮里至少三个几乎不转**，
                    # 这在物理上只能是楔住（正常行驶时四轮都在转，打滑也会转）。
                    _wr = list(h.wheel_rates().values())
                    _stuck = sum(1 for w in _wr if abs(w) < 0.30) >= 3
                    if not _stuck:
                        self._dk_stuck_t = t
                    wedged = t - getattr(self, "_dk_stuck_t", t) > 1.2
                    # 【爬台阶要允许多顶一会儿】目标区是 4 mm 的台面，
                    # 0.5 s 的堵转门限在【刚碰到台阶那一下】就会触发，车停在
                    # 离判据还差 47 mm 的地方（实测每局都停在同一个位姿
                    # (-1.227,-0.727,128°)，墙距 345 mm vs 需要 298 mm）。
                    # 后果是料堆压在目标区【内侧边线】上：实测 BLOCK_3 差 10 mm、
                    # BLOCK_6 差 18 mm 没进区 —— 就差这最后几厘米。
                    # 放宽到 1.6 s，让它把台阶顶上去。
                    reach = self.loc.wall_clearance()
                    # 【堵转只有在"已经贴近角落"时才算到底】—— 极端局暴露的一个真回归。
                    # 症状：车在墙距 640 mm 处报"顶住（超额定 3.0 s）"就地卸货，
                    # 落点 (-1.108, -0.687) 根本不在目标区，那一局 6 个进舱 **0 个送达**。
                    # 根因有两层：
                    #   ① 极端局地上有别的物块，车顶到的是【料】不是【角】；
                    #   ② 我刚把"轮子堵转就限到额定扭矩"加进 HAL（为了满足"不许超额定"），
                    #      推力上限从堵转 0.171 降到额定 0.054 N·m，车顶开一个物块的
                    #      本事跟着降了一大截 —— 于是随便碰到什么都会"堵转"。
                    # 修法不是把扭矩放回去（那违反硬约束），而是【加距离前提】：
                    # 离墙还有 0.45 m 以上就堵转，说明挡路的不是角落，是障碍物 ——
                    # 那就不该判到底，该退开绕一下再来。
                    stall = h.stall_seconds() > 3.0 and reach < 0.45
                    # 【余量从 25 mm 收到 5 mm】实测那一局 10 个全进舱、8 个送达，
                    # 没进的两个是【摞在料堆顶上、压在目标区内边线】：
                    # BLOCK_6 只差 0.5 mm、BLOCK_3 差 65 mm。
                    # 车再往角里顶 20 mm，整堆落点就跟着深 20 mm，够把它们盖进去。
                    # 楔住且已经贴近角落 = 就是顶到底了，别再耗
                    # 楔住只有在【真的贴近角落】时才算到底。放宽到 0.45 m 会
                    # 提前收手：实测一次在墙距 349 mm 就判到底，落点 (−1.352,−0.800)
                    # **掉出目标区**。0.06 m 余量是台阶本身的厚度量级。
                    # 余量从 0.06 收到 0.025：实测最后一次对接停在墙距 311 mm，
                    # 而车头是 273 mm —— 少顶进去 38 mm，整堆料就跟着浅 38 mm，
                    # 结果 3 个物块落在区边线外 10~20 mm（区的 x 边界是 −1.200，
                    # 它们停在 −1.18~−1.19）。楔死本来就说明前面是硬东西，
                    # 余量给到台阶厚度量级即可。
                    hit = reach <= P.CAR_FRONT_X + 0.005 or (wedged and reach < P.CAR_FRONT_X + 0.025)
                    # 远处顶住 = 路上有障碍，退开一点换个方向再顶（最多 3 次）
                    # 【落点已经够好就别再绕了】2026-08-20 实测：车在墙距
                    # 349~375 mm 处顶住，被判成"挡路的是障碍物"，退开重来 ——
                    # 一连三次，t=268~316 s 白白烧掉 48 s，一个球都没送出去。
                    # 可这三次的位姿其实都够用：同一批位姿在上一局算出来的
                    # 预计落点是 (-1.342,-0.837)，稳稳在目标区里面。
                    # 所以这里先把落点算一遍：**落点已经在区里就直接认，去卸货**；
                    # 只有落点确实不在区里才值得退开重来。绕路本身不产生分数。
                    _px, _pz, _pth = self.loc.pose()
                    _dx = _px + 0.16 * math.cos(_pth)
                    _dz = _pz - 0.16 * math.sin(_pth)
                    _zr = (zx - P.TARGET_ZONE[0] / 2, zx + P.TARGET_ZONE[0] / 2,
                           zz - P.TARGET_ZONE[1] / 2, zz + P.TARGET_ZONE[1] / 2)
                    _inz = (_zr[0] + 0.022 <= _dx <= _zr[1] - 0.022
                            and _zr[2] + 0.022 <= _dz <= _zr[3] - 0.022)
                    if ((h.stall_seconds() > 3.0 or wedged) and reach >= P.CAR_FRONT_X + 0.025
                            and not _inz and getattr(self, "_dk_evade", 0) < 2):
                        self._dk_evade = getattr(self, "_dk_evade", 0) + 1
                        log(t, "④-2 在墙距 %.0f mm 处顶住 —— 挡路的不是角落是障碍物，"
                               "退开绕一下（第 %d 次）" % (reach * 1000, self._dk_evade))
                        self._dk_t = t
                        self._dk_raw = None
                        self.go("evade")
                        return True
                    if not (jam or stall or hit) and t - self.t0 < 26:
                        # 0.08 m/s 爬不动 4 mm 台阶（麦轮辊子直接打滑）。
                        # 提到 0.16 m/s：靠一点动量把前轮顶上台面。
                        # 同时带一个航向修正项，别让车斜着顶进角落。
                        # 【顶到底就要顶到底】实测卸货成绩在 0~9 之间大幅波动，
                        # 唯一变量就是车最终停在哪：停在 (-1.227,-0.727) 就送达 9，
                        # 停在 (-1.11,-0.685) 或 (-0.95,-0.727) 就 0~4。
                        # 差别在于有没有真的楔进角落 —— 楔进去了两面墙当漏斗，
                        # 没楔进去料堆就摊在区外。所以速度提到 0.20 m/s、
                        # 堵转门限放到 3 s，让它把台阶和料堆都顶过去。
                        # 超额定时长如实记在日志里（用户 2026-08-17 定：不硬卡，只记录）。
                        h.drive(0.20, 0.0,
                                max(-self.W_TURN, min(self.W_TURN, 1.6 * err)))
                    else:
                        h.brake()
                        why = ("顶住（超额定 %.1f s）" % h.stall_seconds() if stall else
                               "没进展 %.1f s" % (t - self._dk_t) if jam else
                               "墙距到位" if hit else "顶进超时 26 s")
                        # 【落点预报做成信息项，不做拦截】：推板推到头时物块中心大约在
                        # 车体 x = 0.13~0.19，按当前位姿折算到世界坐标，看它落不落进区。
                        # 不满足也照卸 —— 拦下来只会更没分，但日志必须说清楚。
                        dx = px + 0.16 * math.cos(pth)
                        dz = pz - 0.16 * math.sin(pth)
                        zr = (zx - P.TARGET_ZONE[0] / 2, zx + P.TARGET_ZONE[0] / 2,
                              zz - P.TARGET_ZONE[1] / 2, zz + P.TARGET_ZONE[1] / 2)
                        inz = (zr[0] + 0.022 <= dx <= zr[1] - 0.022
                               and zr[2] + 0.022 <= dz <= zr[3] - 0.022)
                        log(t, "④-2 到底（%s）位姿 (%.3f, %.3f, %.0f°) 墙距 %.0f mm；"
                               "预计落点 (%.3f, %.3f) %s目标区"
                            % (why, px, pz, math.degrees(pth), reach * 1000,
                               dx, dz, "在" if inz else "**不在**"))
                        # 【落点不在区里就不许卸】2026-08-19 实测最贵的一次丢分：
                        # t=531 s 第二次对接，车自己算出"预计落点 (−1.074, −0.950)
                        # **不在**目标区"，然后照样把 4 个物块推了出去 —— 那一局
                        # captured 10/10，delivered 只有 6。
                        # 这个判据本来就算出来了，只是没人用它做决策。
                        # 落点不对说明车顶错了地方（那次是顶在 −Z 墙上而不是墙角，
                        # 航向 155°、离区心还差 0.32 m），正确处置是**退开重新对接**，
                        # 而不是就地卸货。最多重试 3 次，实在不行才认了 ——
                        # 卸在区外至少还留在场上，下一轮巡场有机会重新收。
                        if not inz and getattr(self, "_dk_retry", 0) < 3:
                            self._dk_retry = getattr(self, "_dk_retry", 0) + 1
                            log(t, "④-2b 落点不在目标区，退开重新对接（第 %d 次）"
                                % self._dk_retry)
                            self.docked = False
                            self._dk_evade = 0
                            self._dk_raw, self._dk_t = None, t
                            self._dk_stuck_t = t
                            self.t0 = t
                            h.drive(-0.18, 0.0, 0.0)
                            return True
                        self._dk_retry = 0
                        self.go("unload")

        # ---------------- 卸货：推出来 + 把料堆扒进区里 ----------------
        elif self.st == "unload":
            # 【推出去 ≠ 送达】目标区高出地面 4 mm，车开不上台面（C3），
            # 只能停在台阶边往里推。推板推到头时物块中心才到车体 x≈0.13~0.19，
            # 而铲板前刃就在 x≈0.18 —— 料正好落在【台阶边缘上】。
            # 判据是外接盒【整体】进区，压在边上一律不算（实测 9 个进舱只认 1 个）。
            # 所以推完还要补一手【拨轮贴地扒料】：叶尖从 -165° 正转回 0° 的这段回程，
            # 离地 2.7~14 mm、x 从 0.150 走到 0.232，是一次贴地前推，
            # 能把料堆再往区里送 50~80 mm，够外接盒判据要的那 22 mm 余量。
            # 【去程会把料往回扒】（0° -> -165° 叶尖是往回走的），
            # 所以去程之前先倒车 120 mm，让叶片扫的是空地，再顶回来扒。
            op = self.intake.open_angle()
            if not self.entered:
                self.entered = True
                self._ul, self._ul_t = "open", t
                self._ul_p = self.loc.pose()[:2]
                log(t, "④-3 卸货开始：抬铲板 + 拨轮转到开口位（叶尖抬到 82 mm 让开通道）")
            el = t - self._ul_t

            def _nxt(ph, msg=None):
                self._ul, self._ul_t = ph, t
                self._ul_p = self.loc.pose()[:2]
                if msg:
                    log(t, msg)

            def _moved():
                q = self.loc.pose()
                return math.hypot(q[0] - self._ul_p[0], q[1] - self._ul_p[1])

            def _push_done(el):
                """推程什么时候算完：【到头】或【顶住不动】，不再干等固定 5 s。

                原来三程各写死 el > 5.0 s。可推板满行程 214 mm、限速 0.153 m/s，
                空载 1.4 s 就走完了（实测收板正是 1.3 s）—— 每程有 3.5 s 是
                "推到头了站着不动"。实测这一局：177.1 推出、182.1 才进下一相，
                中间 5 s 全是站着；一轮卸货三程白等 10 s，一局三轮就是 30 s。

                换成物理判据：
                  · 走到 97% 行程 -> 舱推空了，收工；
                  · 位置 0.5 s 内前进不到 1 mm -> 被物块顶住了。静推只会越推越楔
                    （见下面 suck 的注释：实测九程都没把门口那个挤过去），
                    继续顶没有任何信息增益，该收回来再推一程 —— 那才是解楔的动作；
                  · 5.0 s 硬上限保留做兜底。
                0.5 s 这个窗口有依据：舵机位置环带宽远高于它（额定转速下 214 mm
                只要 1.4 s），力也在几十毫秒内就顶到限幅；而"被顶住"是持续状态，
                不会在 0.5 s 内自己好。el > 0.5 是起步保护，免得刚发指令还没动
                就被判成顶住。
                """
                pos = h.servo_pos("pusher")
                if pos >= P.PUSHER_STROKE * 0.97:
                    return True
                if getattr(self, "_pu_ph", None) != self._ul:
                    self._pu_p, self._pu_t, self._pu_ph = pos, t, self._ul
                elif pos - self._pu_p > 0.001:
                    self._pu_p, self._pu_t = pos, t
                elif t - self._pu_t > 0.5 and el > 0.5:
                    return True
                return el > 5.0

            def _seat(el):
                """推料时车就停在台阶边不动。

                上一版这里要先往前顶 1.2 s 把位置找回来，是因为"抖车解楔"会让车
                一轮轮往后挪。抖车撤掉之后车根本不动，这一手也就不需要了，
                留个空壳保持调用点不变（真要再加冲击时改这一处就行）。"""
                h.brake()

            # 【铲板在推料阶段是"抖"的，不是抬着不动】——这是这一版最关键的改动。
            # 量出来的门口几何：舱底门槛上沿 h=27.9 mm，而铲板尾端上沿在 h=33.1 mm
            # （抬 30° 时；不抬反而更高，35.9 mm，因为铲板是绕 SCOOP_PIVOT 跷跷板，
            #   前刃抬起来尾端就沉下去）。
            # 也就是说物块出门要先【爬一道 5.2 mm 的坎】，μ≈0.30，推板又只能推到
            # 离门槛还差 7.5 mm 的地方 —— 静推常常就顶在这道坎上不动了。
            # 把铲板在 0°<->30° 之间来回抖，这道坎就在 35.9<->33.1 mm 之间上下 2.8 mm，
            # 相当于用铲板本身把物块【一点点抬过门槛】，正是你早先注意到的
            # "铲板的有些小动作能够帮助拨轮把物块拨进去"，反过来用在出料上。
            # 半周期 0.6 s：铲板 30° 走完只要 0.26 s（SCOOP_W_MAX=2.0 rad/s），来得及走到位。
            # 抖动不会撞推板：推板终点 0.1076，铲板尾端 0°时 0.1112、30°时 0.1091，全程让开。
            # 【铲板抖动和抖车都撤掉了 —— 它们治的那个病，新 CAD 已经治好了】
            # 那两条是为了把物块挤过门口 5.2 mm 的坎才加的：铲板 0°<->30° 来回摆、
            # 收板时退 60 mm 再全速顶回台阶用整车质量给冲击。代价也很实在：
            # 抖车让车一轮轮往后挪，整堆料落在区外 23~105 mm（送达 9/10 -> 2/10），
            # 又得再补一条"每程推料前顶回台阶边"去救。
            # 新 CAD 的坎是 -0.17 mm（往下掉），这一串补丁全部失去理由，直接删干净。
            _PUSHING = ("push", "push2", "push3")
            if self._ul in ("open", "push", "suck", "push2", "suck2", "push3",
                            "back", "blade", "fwd", "rake", "up"):
                h.servo("scoop", P.SCOOP_UNLOAD, speed=P.SCOOP_W_MAX)

            if self._ul == "open":
                h.brake()
                # 【叶片必须先竖起来】用户 2026-08-18："卸货的时候拨轮应该翻上去，
                # 这样就不会挡到了"。0° 时叶尖离地 85.2 mm 看着够高，但推出来的料是
                # 【堆在台阶边】的，允许叠放之后堆高能到 27.9+30+30 = 88 mm，正好顶住叶片，
                # 把后面的料堵在舱口。竖到 +90° 之后叶片整条都在 x≈0.191 的竖线上，
                # 通道彻底让开。（0°~+120° 全程无干涉，核算见 car_params.PADDLE_RANGE 注释。）
                h.servo("paddle", P.PADDLE_UP, speed=P.PADDLE_W_MAX)
                if abs(h.servo_pos("paddle") - P.PADDLE_UP) < math.radians(8) or el > 4.0:
                    _nxt("push", "④-4 拨轮已竖到 +90°%s，推板推出 %.0f mm（铲板同时开始抖）"
                         % ("" if el <= 4.0 else "（超时未确认到位，仍推）",
                            P.PUSHER_STROKE * 1000))
            elif self._ul == "push":
                # ---------- 【推程结束判据：到头 or 顶住，别再干等】 ----------
                # 原来三程各写死 el > 5.0 s。可推板满行程 214 mm 在 0.153 m/s 下
                # 只要 1.4 s（实测收板正是 1.3 s），也就是每程有 3.5 s 是【推到头了
                # 站着不动】。一轮卸货三程 = 白等 10 s，一局三轮 = 30 s。
                # 换成物理判据：
                #   · 走到 97% 行程 -> 舱推空了，结束；
                #   · 位置 0.35 s 内不再前进（<1 mm）-> 被物块顶住了，静推没用，
                #     该收回来再推一程（那才是解楔的动作），结束；
                #   · 5.0 s 硬上限保留做兜底。
                # 0.35 s 这个窗口是有依据的：舵机位置环带宽远高于它，
                # 而"被顶住"是持续状态，不会 0.35 s 内自己好。
                _seat(el)
                # 【推板改成全速】原来 0.6 倍速是怕冲击，实测反过来：
                # 慢推等于静推，物块顶在那道 5.2 mm 的坎上就不动了；
                # 全速 0.116 m/s 给物块一点动量，正好把它送过坎。
                # 而且一程从 6 s 缩到 5 s，三程省 3 s。
                h.servo("pusher", P.PUSHER_STROKE, speed=P.PUSHER_V_MAX)
                if _push_done(el):
                    _nxt("suck", "④-5a 第一程推到头（板到 %.0f mm），收回再推"
                         % (h.servo_pos("pusher") * 1000))
            elif self._ul in ("suck", "suck2"):
                # 【一程推不干净】实测：8 个进舱只推出去 5 个，剩 3 个最终位置
                # h=40 mm（就是舱内高度），车带着它们又跑了，整局再没回来卸。
                # 原因是物块会互相架住 / 骑到推板上，一程扫不掉。
                # 收回再推一程，让架住的塌下来重新排好。
                #
                # 【收板的同时抖车】—— 这一条是冲着"卡死在门口的那一个"来的。
                # 实测症状很稳定：推板每程都停在 183~185 / 209 mm，差 24~26 mm，
                # 也就是【板面和铲板尾端之间正好夹着一个物块】，
                # 连续三轮卸货、九程推拉都没能把它挤过门口那道 5.2 mm 的坎。
                # 纯靠推板是解不开的：它只能沿一个方向加静力，越推越楔。
                # 要解楔得给【冲击】。车本身就是最大的那个质量：
                # 先退 60 mm，再全速顶回台阶边，撞停那一下的减速度峰值
                # 远大于推板能给的静力，正好把楔住的物块震松。
                # 代价：每程多 3 s，一轮卸货多 6 s。相比"一个球带到收局"，划算。
                h.brake()
                h.servo("pusher", 0.0, speed=P.PUSHER_V_MAX)
                if h.servo_pos("pusher") < 0.02 or el > 2.5:
                    _nxt("push2" if self._ul == "suck" else "push3",
                         "④-5%s 推板已收回，推第%s程"
                         % ("b" if self._ul == "suck" else "d",
                            "二" if self._ul == "suck" else "三"))
            elif self._ul == "push2":
                _seat(el)
                h.servo("pusher", P.PUSHER_STROKE, speed=P.PUSHER_V_MAX)
                if _push_done(el):
                    _nxt("suck2", "④-5c 第二程推到头（板到 %.0f mm），再收再推一程"
                         % (h.servo_pos("pusher") * 1000))
            elif self._ul == "push3":
                _seat(el)
                h.servo("pusher", P.PUSHER_STROKE, speed=P.PUSHER_V_MAX)
                if _push_done(el):
                    # ---------- 【舱里还有没有料，用推板位置读数判】 ----------
                    # 车上没有料位传感器，但推板【自己就是一个探针】：
                    # 舱空的时候位置环一定走满行程；有物块卡在门口时，
                    # 推板会被顶在半路（限幅扭矩推不动），位置读数就差一截。
                    # 这一条直接解掉上一局最贵的那个失败：549 s 卸完第二次，
                    # got 被清零 -> 车判"自己是空的" -> 进 sentry 干站 23 s 到收局，
                    # 而 BLOCK_9 一直压在舱里（最终 h=40 mm，就是舱内高度）。
                    # 门限 12 mm：舵机位置环的稳态误差远小于它，而最小的物块也有 25 mm。
                    short = P.PUSHER_STROKE - h.servo_pos("pusher")
                    self.bin_jam = short > 0.012
                    _nxt("back", "④-5e 第三程到位：推板走到 %.0f/%.0f mm -> 判舱内%s；"
                                 "收板并后退 120 mm 给拨轮让位"
                         % (h.servo_pos("pusher") * 1000, P.PUSHER_STROKE * 1000,
                            "还有料（差 %.0f mm 没走完）" % (short * 1000)
                            if self.bin_jam else "已清空"))
            elif self._ul == "back":
                h.servo("pusher", 0.0, speed=P.PUSHER_V_MAX)
                mv = _moved()
                if mv < 0.12 and el < 5.0:
                    h.drive(-0.10, 0.0, 0.0)
                else:
                    h.brake()
                    _nxt("up", "已退 %.0f mm，拨轮举到完全打开位，准备退出目标区"
                         % (mv * 1000))
            # ============ 【删掉"拨轮扒料"整段】用户 2026-08-19 定 ============
            # 原来推完料之后还有一串动作：车后退 -> 拨轮转到 -165° -> 车再前进 ->
            # 拨轮贴地正转回 0°"把料堆往区里扒" -> 再竖起来 -> 退出。
            # 用户的口径是：**不要用拨轮试图拨出，拨轮应该一直保持在完全打开位，
            # 直到小车退出目标区域**。
            # 这个改动同时消掉了一个已知的丢分模式：叶尖贴地正转的那一段是【往回、
            # 往下】走的，正好从刚推进区里的料堆上刮过去，会把已经送达的物块勾出来
            # ——日志里 BLOCK_5 / BLOCK_7 反复"送达 / 又跑出目标区"就是这么来的。
            # 少了 back/blade/fwd/rake 四步，一轮卸货还省掉约 8 s。
            elif self._ul == "up":
                # 【退出之前先把叶片往上收，不能往下收】用户 2026-08-18：
                # "拨轮在小车下来之后再翻下来"。原因是几何的：
                # 叶片从 0° 往【下】走向停放角 -60° 时，叶尖是【往回、往下】走的
                # （x 从 0.273 缩到 0.232、离地从 85 mm 降到 10 mm），
                # 正好从刚扒进区里的那堆料上刮过去，会勾出来一两个
                # ——上一局 BLOCK_5/BLOCK_9 反复"送达/又跑出目标区"就是这么来的。
                # 往【上】走到完全打开位 +150° 则是抬离，叶尖离地升到 126 mm 且缩到相机后面，
                # 既不可能勾到料，也不挡视野。这个角度一直保持到车完全退出目标区。
                h.brake()
                h.servo("paddle", P.PADDLE_UP, speed=P.PADDLE_W_MAX)
                if abs(h.servo_pos("paddle") - P.PADDLE_UP) < math.radians(10) or el > 3.0:
                    _nxt("leave", "拨轮已抬离料堆，退出目标区")
            elif self._ul == "leave":
                # 【退出去的时候铲板必须还抬着】上一版在这里就把铲板放回 0°，
                # 前刃落到离地 1 mm，车再往后退 —— 等于拿铲板在料堆上倒着耙一道。
                # 实测 SEED=2：323.58 s"物块 7 又跑出目标区了"就发生在这一步，
                # 那个球最后滚到 (+1.42, -0.97)，整整跨了 2.6 m 的对角。
                # 铲板要等车完全退出台阶、进 park 之后再落。
                h.servo("pusher", 0.0, speed=P.PUSHER_V_MAX)
                h.servo("scoop", P.SCOOP_UNLOAD, speed=P.SCOOP_W_MAX)
                h.servo("paddle", P.PADDLE_UP, speed=P.PADDLE_W_MAX)
                mv = _moved()
                if mv < 0.18 and el < 6.0:
                    # 【慢慢退】0.12 -> 0.07 m/s。铲板盖不过物块（见 car_params.SCOOP_CLEAR
                    # 那段的抬角表），退的时候一定会蹭到；蹭到不可怕，**把料弹飞才可怕**。
                    # 慢退是把"弹飞"变成"轻推"：料最多被推出去几厘米，还在区里或区边上，
                    # 而不是像实测那样被甩到 2.6 m 外的对角。
                    h.drive(-0.07, 0.0, 0.0)
                else:
                    h.brake()
                    _nxt("park", "已退出 %.0f mm（车已下台阶），现在才把拨轮翻下来" % (mv * 1000))
            else:
                h.brake()
                h.servo("scoop", 0.0, speed=P.SCOOP_W_MAX)   # 车已离开料堆，现在才放铲板
                h.servo("paddle", self.intake.park_angle(), speed=P.PADDLE_W_MAX)
                if el > 2.5:
                    self.unloaded += 1
                    # 【got 不再无条件清零】推板位置读数说舱里还有料，就留 1 个在账上，
                    # 让收手闸口和 plan 还会再回来卸一次。这一条是上一局丢掉 BLOCK_9 的解药。
                    self.got = 1 if getattr(self, "bin_jam", False) else 0
                    log(t, "卸料完毕（第 %d 次），机构已复位，%s，继续"
                        % (self.unloaded,
                           "但推板读数说舱里还压着料 —— 车上计数保留 1，稍后再回来卸一次"
                           if self.got else "舱已推空，车上计数清零"))
                    self.go("plan")

        return True


def _frange(a, b, step):
    out, v = [], a
    while v < b:
        out.append(v)
        v += step
    return out


def _median(v):
    if not v:
        return 0
    q = sorted(v)
    return q[len(q) // 2]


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
class BladePanel:
    """Webots 机器人窗口（叶片参数面板）的控制器侧。

    【分两类，别混】
      热改（本局立即生效）：扫入角速度、扫入终点角 —— 它们只是控制器里的两个数，
                            改完下一轮进料就用新值。
      冷改（必须重启）：叶尖半径、厚度、扭簧刚度、摩擦 —— 这些都被写进世界文件了
                        （HingeJoint 的 springConstant、Box 的尺寸、ContactProperties），
                        Webots 运行中改不了。面板能做的是把值写回 blade_presets.json，
                        提示用户重新 build_world + 重启。**不假装能热改**。

    这条通道只下发叶片自己的参数，不下发场地/物块/位姿的任何信息，
    所以"除传感器之外没有输入"那条硬约束不受影响；比赛时窗口不开，链路自然失效。
    """

    def __init__(self, hal, task):
        self.h, self.task = hal, task
        self._t = 0.0

    def _push_presets(self):
        try:
            with open(os.path.join(ROOT, "blade_presets.json"), encoding="utf-8") as f:
                self.h.wwi_send("presets " + f.read())
        except Exception as e:
            self.h.wwi_send("读不到 blade_presets.json：%s" % e)

    def poll(self):
        m = self.h.wwi_recv()
        while m:
            try:
                self._handle(m)
            except Exception as e:
                self.h.wwi_send("面板指令出错：%s" % e)
            m = self.h.wwi_recv()
        # 每 0.5 s 回一次状态
        if self.h.t - self._t > 0.5:
            self._t = self.h.t
            import json as _j
            self.h.wwi_send("status " + _j.dumps({
                "预设": P.BLADE_NAME,
                "状态": getattr(self.task, "st", MODE),
                "比赛时间": "%.1f s" % self.h.t,
                "车上": getattr(self.task, "got", 0),
                "累计收走": getattr(self.task, "collected", 0),
                "卸货次数": getattr(self.task, "unloaded", 0),
                "扫入角速度": "%.1f rad/s" % Intake.RATE,
                "扫入终点": "%.0f°" % math.degrees(P.PADDLE_SWEEP_IN),
                "一收一回": "%.2f s" % (2 * abs(P.PADDLE_SWEEP_IN) / max(0.1, Intake.RATE)),
            }, ensure_ascii=False))

    def _handle(self, m):
        import json as _j
        if m == "hello":
            self._push_presets()
        elif m.startswith("live "):
            d = _j.loads(m[5:])
            if "sweep_w" in d:
                Intake.RATE = float(d["sweep_w"])
                self.task.intake.RATE = float(d["sweep_w"])
            if "sweep_in_deg" in d:
                P.PADDLE_SWEEP_IN = math.radians(float(d["sweep_in_deg"]))
            log(self.h.t, "【面板】热改生效：扫入角速度 %.1f rad/s，终点 %.0f°"
                % (Intake.RATE, math.degrees(P.PADDLE_SWEEP_IN)))
            self.h.wwi_send("热改已生效")
        elif m.startswith("use "):
            nm = m[4:].strip()
            try:
                with open(os.path.join(ROOT, "blade_presets.json"), encoding="utf-8") as f:
                    db = _j.load(f)
                pr = db["presets"][nm]
            except Exception as e:
                self.h.wwi_send("切预设失败：%s" % e)
                return
            Intake.RATE = float(pr.get("sweep_w", Intake.RATE))
            self.task.intake.RATE = Intake.RATE
            P.PADDLE_SWEEP_IN = math.radians(float(pr.get("sweep_in_deg", -165.0)))
            log(self.h.t, "【面板】切到预设 %s：热改项已生效；"
                          "几何/刚度要重新 build_world + 重启才生效" % nm)
            self.h.wwi_send("已切到 " + nm + "（冷改项需重启）")
        elif m.startswith("save "):
            with open(os.path.join(ROOT, "blade_presets.json"), "w", encoding="utf-8") as f:
                f.write(_j.dumps(_j.loads(m[5:]), ensure_ascii=False, indent=2))
            log(self.h.t, "【面板】已写回 blade_presets.json —— "
                          "记得 python build_world.py 之后重启仿真")
            self.h.wwi_send("已写回 blade_presets.json，请重新 build_world 并重启")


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
    panel = BladePanel(hal, task)
    nxt = 0.0
    while hal.step():
        panel.poll()
        if hal.t >= nxt:
            nxt = hal.t + HEARTBEAT_S
            status(getattr(task, "st", MODE), hal.t)
            if _EST is not None and getattr(task, "loc", None) is not None:
                p, sg = task.loc.pose(), task.loc.sigma()
                _EST.write("%.2f,%s,%.4f,%.4f,%.2f,%.1f,%.2f,%.3f\n"
                           % (hal.t, getattr(task, "st", MODE), p[0], p[1],
                              math.degrees(p[2]), 1000 * math.hypot(sg[0], sg[1]),
                              math.degrees(sg[2]), task.loc.reject_rate()))
            rates = hal.wheel_rates()
            odo = sum(hal.wheel_angles().values()) / 4 * P.WHEEL_R
            _ah = getattr(getattr(task, "eye", None), "last_ahead", (None, None))
            if getattr(task, "eye", None) is not None:
                task.eye.dump_frame()          # CAMDUMP=1 才真的写盘
            log(hal.t, "前方净空 相机=%s 台面=%s" %
                ("--" if _ah[0] is None else "%.3f m" % _ah[0],
                 "--" if _ah[1] is None else "%.3f m" % _ah[1]))
            # 【指标换成电流有效值】峰值扭矩恒等于堵转扭矩（限幅值），报了没信息量；
            # 额定是热限，看 I_rms 和热占空比 (I_rms/I_额定)² 才对。
            _mw = hal.mon["wheel"]
            # ---- 【地图快照】每次心跳打一行汇总，每 60 s 打全表 ----
            # 用户连续三次报"眼前的物块被忽略"，而我每次靠读代码猜根因、每次都猜错。
            # 这里改成把【地图的真实内容】直接打出来，和裁判的真值一对就知道
            # 某个物块到底是"没进地图""进了但被判死""进了但优先级排后面"。
            _mp = getattr(task, "map", [])
            if _mp and int(hal.t) % 60 < 1 and int(hal.t) != getattr(task, "_dmp", -1):
                task._dmp = int(hal.t)
                log(hal.t, "── 地图快照（%d 条）──" % len(_mp))
                for _i, _m in enumerate(_mp):
                    log(hal.t, "   #%-2d %-6s (%6.3f,%6.3f) 试=%d 状态=%-11s 未见帧=%d"
                        % (_i, _m[0], _m[1], _m[2], _m[3], _m[4], _m[5]))
            log(hal.t, "心跳 state=%-6s 里程=%7.3f m 轮速=[%s] rad/s "
                       "I_rms=%.3f A (额定 %.3f A，热负荷 %.0f%%) 超额定累计 %.1f s"
                % (getattr(task, "st", MODE), odo,
                   " ".join("%5.2f" % rates[w] for w in ("front left", "front right",
                                                         "rear left", "rear right")),
                   _mw.rms_a(), P.MOTOR_RATED_A, 100 * _mw.thermal(), _mw.over_s)
                + ("  热调速 %.0f%%" % (100 * hal._gov) if hal._gov < 0.99 else "")
                # 【卡死现场取证】2026-08-20：实测 t=262 起车在 edge_lap 里
                # 四个轮速全 0.00、里程一动不动、净空却有 1.03 m，整整 104 s。
                # 轮速全 0 说明【指令本身就是 0】，不是被墙顶住打滑。
                # 所以必须把"谁在发这个 0"打出来：子阶段 + 观察点序号 +
                # 真正下发的三轴指令 + 看门狗那三路 ToF。靠读代码猜已经错过三次了。
                + ("  ph=%s leg=%s cmd=[%s] tof=[%s]"
                   % (getattr(task, "_lap_ph", "-"), getattr(task, "lap_leg", "-"),
                      " ".join("%+.3f" % q for q in getattr(hal, "last_cmd", (0, 0, 0))),
                      " ".join("--" if v is None else "%.3f" % v
                               for v in (hal.tof("left_front"), hal.tof("left_rear"),
                                         hal.tof("rear"))))))
        hal.draw_hud(getattr(task, "st", MODE))
        if not task.run():
            # 【别再静悄悄地死】run() 返回假值 = 控制器主动收工。
            # 出过一次事故：位姿存疑分支误写 return False，t=107 s 就退出，
            # 日志只留 "controller exited successfully"，看着像跑完了，
            # 实际车定死到整局结束。现在退出前必须把状态和时刻打出来。
            log(hal.t, "‼ 控制器主动退出于 state=%s —— 若非 done/sentry，这是 bug"
                % getattr(task, "st", MODE))
            break
    print(hal.report())
    sys.stdout.flush()


if __name__ == "__main__":
    main()
