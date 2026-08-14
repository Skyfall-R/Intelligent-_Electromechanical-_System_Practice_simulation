"""Webots 四轮物理执行器：路线来自 platform2d，车体只由轮电机驱动。"""

from __future__ import annotations

import csv
import math
import os
from pathlib import Path
import sys

from controller import Supervisor

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT))

from platform2d import (  # noqa: E402
    PlatformConfig,
    generate_scenario,
    load_algorithm_plugins,
    run_episode,
)


PROBE_WINDOW_S = float(os.environ.get("PROBE_WINDOW_S", "40"))
TIME_STEP = 12          # 控制周期，必须是世界 basicTimeStep(4 ms) 的整数倍
# params.h 的 CRUISE_MM_S = 200，之前控制器却限到 0.18，白丢 10%。
# ===========================================================================
# 麦克纳姆底盘驱动特性 —— 全部来自 drivecal 实测，没有一个是估的。
# 复现命令： .\run_headless.ps1 -Mode drivecal
#
#   前进  0.15→98%  0.30→96%  0.45→94%  0.60→92%     线性衰减，不饱和
#   横移  0.12→98%  0.25→96%  0.40→62%              【硬饱和在 0.248 m/s】
#   偏航  0.30→99%  0.60→92%  0.90→91%  1.30→90%     线性衰减，不饱和
#   斜45  0.20+0.20 → 前 94% 横 94%
#   走+转 (0.25,0,0.40) → 前 94% 横 98% 转 93%
#   三轴  (0.15,0.15,0.30) → 前 91% 横 96% 转 98%
#
# 【上一轮我给出的"平移+旋转同时只剩 50%、是模型固有边界"是错的】，
# 两个原因叠在一起：(1) 标定时车累计前进 1.75 m 顶死在东墙上，后面所有段
# 都是被卡住状态下测的；(2) 圆弧期望位移公式里 vx / vy 项符号写反，
# 把 +186 mm 对 +190 mm（98%）打印成对 −190 mm（−98%）。
# 我据此在控制器里禁掉了合成运动 —— 等于自己砍掉了麦轮最主要的能力。
# ===========================================================================
MAX_LINEAR_SPEED = float(os.environ.get("MAX_LIN", "0.50"))
# 偏航到 1.30 rad/s 仍有 90% 效率、无饱和迹象。差速时代那条"指令越大转得越慢"
# （0.55→78%、1.20→25%）在麦轮上完全不成立：滑移转向的偏航力矩要靠四个轮子
# 纵向摩擦硬拧，超过附着极限就只是原地打滑；麦轮的偏航是四个轮的辊子分量
# 正交合成出来的，不跟纵向附着抢余量。取 1.20，比原来的 0.60 翻一倍。
MAX_ANGULAR_SPEED = float(os.environ.get("MAX_ANG", "1.20"))
# 麦克纳姆参数
MECANUM_L = 0.210          # 半轴距 + 半轮距 = 0.055 + 0.155
WHEEL_MAX_RAD_S = 28.0     # 与世界文件里轮电机 maxVelocity 一致
# 【横移的硬上限】。这是麦轮最重要的一条设计约束，实测出来的：
#   令 0.40 → 实际 0.248；令 0.55 → 实际还是 0.248；令 0.75 → 仍是 0.248。
#   三次的位移都是 496.0 mm，里程计都是 0.25 —— 超发一点用都没有。
# 物理上说得通：横移时四个轮的驱动力方向两两相反，只有辊子分量的合力在推车，
# 有效牵引只有前进的一半左右。留 5% 余量取 0.235。
MECANUM_STRAFE_CAP = float(os.environ.get("STRAFE_CAP", "0.235"))
MAX_STRAFE_SPEED = MECANUM_STRAFE_CAP
# 【一旦有横移分量，总速度的上限】。实测扫描（见 command_velocity 里的表）
# 显示斜向平移在 0.25 以上就开始按不同比例砍两个分量，运动方向随之偏 7~21°，
# 越走越歪。0.25 以内方向偏差 <1°。这是全向模式的工作速度。
HOLONOMIC_SPEED_CAP = float(os.environ.get("HOLO_CAP", "0.25"))
# 切换半径：离目标点还有多远时从"转车头直行"切到"全向平移"。
# 直行 0.50 比全向 0.25 快一倍，所以长腿一定要用直行；
# 但末端 0.35 m 内改用全向，可以在不动车头的前提下把横向误差修掉，
# 这正是差速底盘做不到、要靠"退回去重新对准"的地方。
HOLONOMIC_SWITCH_RADIUS = 0.35
# 场地与车体尺寸，供边界保护用。围挡内表面 x=±1.5、z=±1.0（世界文件里
# 墙心 ±1.525/±1.025、厚 0.05）。车体 379 x 340 mm。
ARENA_HALF_X, ARENA_HALF_Z = 1.50, 1.00
VEHICLE_HALF_LEN, VEHICLE_HALF_WID = 0.190, 0.170
BOUNDARY_MARGIN = 0.015
# 前馈增益：把实测的 92~96% 补成 100%。取工作区间中段的效率倒数。
# 这不是"调参"，是把标定曲线的静态增益反过来乘掉。
# 【前馈必须随速度变，不能用一个常数】。这一条是被实验打脸打出来的：
# 我先按"取工作区间中段的效率倒数"写了 FF=1.06 的常数增益，结果整局跑崩 ——
# 进料从 3/3 掉到 0/3，物块每次都卡在离收纳线 5 mm 的地方。
# A/B 对照（pickup_probe，同一个物块同一个姿态）：
#   常数 FF 1.06 + PI(1.4,2.2)   -> 失败，缺 4.3 mm，车空跑了 970 mm
#   常数 FF 1.06，无 PI          -> 失败，缺 4.8 mm
#   FF 1.0 + PI(1.4,2.2)         -> 失败，缺 5.7 mm
#   全关                          -> 成功，过线 30.8 mm
#   FF 1.06 + PI(0.6,0.5)        -> 成功，过线 73.4 mm（最好）
# 原因：进料爬行速度是 0.020 m/s，而实测在这个速度下【本来就没有损失】
#（死区试验：令 0.008 实测 0.008，100%）。乘个 1.06 等于把机构精心调过的
# 爬行速度平白加快 6%，物块被顶过了咬合窗口。
# 效率曲线本身就是【随速度线性衰减】的，前馈照着它反过来做即可：
#   前进 eff = 1 − 0.14·v   (0.15→98% 0.30→96% 0.45→94% 0.60→92%)
#   横移 eff = 1 − 0.16·v   (0.12→98% 0.25→96%)
#   偏航 eff = 1 − 0.09·|w| (0.30→99% 0.60→92% 0.90→91% 1.30→90%)
# 这样 v→0 时前馈自动退化成 1.0，爬行段完全不受干扰。
FF_LINEAR_SLOPE = float(os.environ.get("FF_LIN_K", "0.14"))
FF_STRAFE_SLOPE = float(os.environ.get("FF_STR_K", "0.16"))
FF_ANGULAR_SLOPE = float(os.environ.get("FF_ANG_K", "0.09"))
# 偏航闭环。测量用【机载陀螺】，drivecal 里逐行核对过陀螺读数与 Supervisor
# 真值完全一致（0.298/0.298、0.551/0.551、0.820/0.820、1.169/1.169）。
# 用陀螺而不是用上帝视角是有意的：最终去掉 Supervisor 时这条回路可以原样保留。
# wz 指令为 0 时它就是【航向保持】—— 平移中被物块顶一下也能自己拧回来，
# 这是差速底盘做不到的（差速要转就必须走）。
# 偏航 PI 取【软增益】。KP=1.4/KI=2.2 在纯底盘标定里表现最好（偏航 100%），
# 但一放进整局就把进料弄砸了：爬行进料时前铲和拨轮在物块上产生反作用力矩，
# 硬增益会拿轮子去顶回来，等于在物块底下反复搓，物块被蹭出咬合位。
# KP=0.6/KI=0.5 既守得住航向，又不会在接触工况下和机构较劲。
YAW_KP = float(os.environ.get("YAW_KP", "0.6"))
YAW_KI = float(os.environ.get("YAW_KI", "0.5"))
YAW_I_CLAMP = 0.25
WHEEL_RADIUS = 0.0325
TRACK_WIDTH = 0.310
SETTLE_TIME = 1.00
# 5.0 rad/s^2 只有 0.16 m/s^2，从静止加到 0.2 m/s 要 1.2 秒 —— 这是"有气无力"
# 观感的另一半来源，而且它不是物理限制，是我在控制器里加的软限幅。
# 30 rad/s^2 ≈ 1 m/s^2，对 3.6 kg 车、4×0.5 N·m 电机来说仍然很温和。
MAX_WHEEL_ACCEL = 60.0

# 进料闭环参数。物块要被【前铲】刮上 12.5 mm 的斜坡进仓，
# 拨轮柔性拨片负责在前铲推进期间把物块往车里带、不让它被推着跑。
# 接近速度。上一版这里是 0.030 m/s，从 0.38 爬到 0.24 要 4.7 s，
# 再以 0.010 从 0.24 爬到 0.15 又要 9 s —— 每个物块光靠近就 14 秒，
# 这就是"小车接近物块时特别慢"的全部原因，跟电机、跟物理都没关系。
# 叶片在接近阶段是停在【前水平位】的（离地 54.5 mm），物块从下面自由通过，
# 根本没有必须爬行的理由。
INTAKE_CREEP_FAR = 0.220    # m/s，物块还在扫掠圆外，正常速度接近
# 阈值由 check_intake_geometry.py 的啮合前界反推：
# 叶片啮合前界 0.2118（红块）/0.2151（黄柱），加上物块最近点半径
# （25 mm 立方最坏姿态是菱形对角 17.7 mm；黄柱 15 mm）。
INTAKE_ENGAGE_FORWARD = 0.240   # m，开始进入啮合区（啮合前界 0.2118 + 物块最近点 17.7 mm）
INTAKE_INSIDE_FORWARD = 0.110   # m，物块已被前铲刮上斜坡
INTAKE_CREEP_ENGAGE = 0.050 # m/s，进入扫掠圆前的减速段
# 开扇距离。第一版我拿"物块半宽 12.5 mm"算，错了 —— 25 mm 方块可以 45° 斜着，
# 最前点是中心 +17.7 mm。叶尖降到红块顶面高度的那条线是 X=0.1778，
# 扣掉 17.7 mm 半对角和 8 mm 拨片挠曲余量 = 0.152，取 0.150。
# 【时序才是关键】。物块被前铲台阶顶住的位置是 forward=0.1481（台阶 0.130 + 半对角 17.7）。
# 如果等它到了那儿再开始扫，物块已经被车顶死在台阶上，叶片再往下压就是纯楔死 ——
# 实测舵机堵在 -5.91 rad（差 1.94 rad 没转到位）整整 6 秒，靠卡料退让才脱困。
# 正确做法是【物块还自由地趴在地上时就让叶片扫下来】，叶片往后带、前铲同时往前楔，
# 两个动作一起才把它铲起来。
# 叶尖降到红块顶面高度在 x=0.1778，物块最前点 = forward+17.7，
# 所以 forward=0.160 时叶片才刚够着。提前到 0.170 触发，留出叶片下落的时间。
INTAKE_SWEEP_START = float(os.environ.get("SWEEP_START_MM", "158")) / 1000.0  # 物块稳定坐上连续坡面后，再由柔性指从前侧带入
INTAKE_ARM_START = INTAKE_SWEEP_START
# 物块一旦坐上前铲斜坡，车必须【完全停住】。
# 单叶拨轮每转只有约 8% 的时间在接触物块，两次拨之间车如果还在往前顶，
# 就把刚扒上去的一点又推回来（实测红块在 0.114 处来回磨、进不了仓）。
# 停住之后靠"叶片一次次扒"棘轮式上坡 —— 物块在 12.8° 坡上是自锁的
# （tan12.8°=0.23 < 物块-前铲摩擦 0.30），扒上去一点就停在那一点不会滑回来。
# 【进料时车不能停】。上一版一检测到叶片啮合就把车停住，这是最要命的一条：
# 物块进仓靠的是【前铲在车体推进下楔到物块底下】，叶片只负责把物块挡住、
# 不让它往前溜。车一停，楔入力就没了，剩下叶片一个人在那儿刨，
# 刨进去 4 mm 回程又推出来 4 mm，净值为零 —— 实测就是这样。
INTAKE_CREEP_NEAR = 0.020
# 啮合检测：叶片一旦顶住物块，舵机就转不动。此时车必须停——
# 四个轮子能提供约 62 N 牵引力，而舵机在 48 mm 半径上只有约 5 N，
# 车只要还在往前顶，叶片一定被拖停，物块就被整台车推着走（实测反复出现）。
# 具体判据见 roller_engaged()，用的是舵机位置反馈，不需要额外传感器。
# 但"叶片碰到物块"不等于"叶片咬住物块"。物块顶棱先被叶尖擦到时，接触法线几乎垂直向下，
# 只会把物块压向地面、产生零向后分力。这一阶段必须靠车体继续慢速前顶，把物块送到
# 叶片能咬住侧面的深度（实测约再进 12 mm）。所以真正的停车判据是
# 【物块相对车体在往里走】，不是【叶片碰到了】。
INTAKE_DRAWN_IN_SPEED = 0.002   # m/s，物块相对车体向仓内移动超过这个速度就停车
INTAKE_CREEP_GRAZE = 0.006      # m/s，擦碰阶段的持续送料速度
# 卡料退让。叶片有可能把物块顶到轮毂正下方，这时叶尖正好从物块中部竖直插下去，
# 接触法线纯向下、拨轮彻底堵转（实测 30 mm 黄柱必现，编码器冻死不动）。
# 此时继续前顶只会越卡越死，必须后退让叶片转过去再来 —— 真车上也是这么处理卡料的。
# 堵转判据见 SERVO_BLOCKED_RAD 和 roller_stalled()。
INTAKE_BACKOFF_SPEED = -0.025   # m/s，退让速度
INTAKE_BACKOFF_S = 0.7          # s，退让时长
INTAKE_MAX_RETRY = 0            # 单次不可逆扫入途中不倒车；堵转应明确失败而不是拖着物块抽搐
# 进料闭环只在物块进到这个距离之后才接管；之前只是按规划点赶路。
# 少了这个闩，intake_approach 事件刚开始时物块还在 0.4 m 外就会被"丢失窗口"判死。
INTAKE_TRACK_START = 0.38
INTAKE_RECOVER_MIN = -0.02   # 低于此值说明物块跑到车身下方/后方，判丢失
INTAKE_RECOVER_MAX = 0.42
INTAKE_RECOVER_LATERAL = 0.16
# 推土机检测。进料时如果车走了这么远物块还没进仓，说明它是被【推着走】而不是
# 被扒进来 —— 继续等只是让车拖着物块满场跑（实测放宽超时后车推着物块走了 0.73 m）。
# 早点报错，并且报出"推了多远"，比等超时有用得多。
# 计距离要从【物块进入啮合区】开始，不能从进料闭环接管就开始 ——
# 正常靠近本来就要从 0.38 走到 0.21，那 170 mm 是应该走的。
# 推土机判据。旧版是"车走了 180 mm 物块还没进仓就报错"，但现在进料【本来就要】
# 靠车体持续推进把前铲楔进去，走 180 mm 是正常的，判据本身把正常工况判死了。
# 换成真正的失效特征：【物块高度一直没涨】= 前铲根本没楔进去，才是推土机。
# 【推土上限】。原来 350 mm 偏宽，我一度收到 120 mm，结果把【正常进料】也掐了：
# 一次正常进料，物块从 forward=0.27 被楔到 0.13，车本身要推进约 170 mm，
# 120 mm 时第一个物块就报 bulldozed（实测 t=17 就挂）。
# 这个数不能凭"看着紧一点更安全"来定 —— 它有物理下界。取 250 mm：
# 高于正常行程 170 mm 有余量，又比 350 mm 少推 100 mm 的无效行程。
# （收纳段那 600 mm 漂移是另一回事，已经用"无进展就停 + 位移上限 80 mm"根治。）
INTAKE_BULLDOZE_LIMIT = float(os.environ.get("BULLDOZE_LIMIT", "0.25"))
INTAKE_LIFT_MIN = 0.0015        # m，进入扫掠圈后物块至少要被抬起 1.5 mm
# 30 s：单项探针实测红块从接触到完全入舱要 25 s，12 s 会把本来能成的一局判死
# —— 上一局 target_0 就是被这条保护误杀的（"程序半途中止"的直接原因）。
INTAKE_LIFT_DEADLINE_S = 30.0


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def wrap_rad(value: float) -> float:
    return (value + math.pi) % (2.0 * math.pi) - math.pi


def target_node_text(ident: int, x: float, z: float, kind: str) -> str:
    if kind == "red":
        visual = "Shape { appearance PBRAppearance { baseColor 0.82 0.08 0.08 roughness 0.75 } geometry Box { size 0.025 0.025 0.025 } }"
        collision = "Box { size 0.025 0.025 0.025 }"
        y = 0.0125
    else:
        # Cylinder 固有轴沿 Z；课程圆柱物块应竖直，因此几何和碰撞体都转到 Y 轴。
        visual = "Pose { rotation 1 0 0 1.5708 children [ Shape { appearance PBRAppearance { baseColor 0.95 0.72 0.05 roughness 0.75 } geometry Cylinder { height 0.03 radius 0.015 subdivision 20 } } ] }"
        collision = "Pose { rotation 1 0 0 1.5708 children [ Shape { geometry Cylinder { height 0.03 radius 0.015 subdivision 20 } } ] }"
        y = 0.015
    return f'''DEF TARGET_{ident:02d} Solid {{
      name "target {ident:02d}"
      translation {x:.6f} {y:.6f} {z:.6f}
      contactMaterial "target"
      children [ {visual} ]
      boundingObject {collision}
      physics Physics {{ density -1 mass 0.01 }}
    }}'''


robot = Supervisor()


def _crash_hook(exc_type, exc, tb):
    """控制器崩了要能在日志里看见。

    默认情况下 Python 的 traceback 走 stderr，Webots 立刻收摊，
    管道里的内容全丢 —— 日志上看到的只有一行 "Terminating."，
    看起来像"仿真自己停了"。实测被这个骗过一次，白查了四轮。
    """
    import traceback
    print("PYTHON_CRASH " + "".join(
        traceback.format_exception(exc_type, exc, tb)), flush=True)
    try:
        for _ in range(25):
            if robot.step(TIME_STEP) == -1:
                break
    except Exception:
        pass


sys.excepthook = _crash_hook
# 批量无头试验时用环境变量 ROUTE_ARGS 覆盖世界文件里的 controllerArgs，
# 这样换算法、换 seed、换体检项目都不必反复改 .wbt。
_env_args = os.environ.get("ROUTE_ARGS", "").strip()
args = _env_args.split() if _env_args else sys.argv[1:]
algorithm = args[0] if len(args) > 0 else "sweep_then_2opt"
seed = int(args[1]) if len(args) > 1 else 0
target_count = int(args[2]) if len(args) > 2 else 10
capacity = int(args[3]) if len(args) > 3 else 999
if capacity <= 0:
    capacity = 999
# 单舵机刚性直连：进料后保持 180°，到卸料时才 180°->0°。
# 更大容量必须先增加真实单向离合或止回机构，因此物理层固定为单件往返。
row_pitch = float(args[4]) if len(args) > 4 else 0.8
run_mode = args[5] if len(args) > 5 else "route"

load_algorithm_plugins(PROJECT / "algorithms")
cfg = PlatformConfig(capacity=capacity, row_pitch_m=row_pitch)
targets = generate_scenario(seed, target_count, cfg)
targets_by_id = {target.ident: target for target in targets}
planned = run_episode(algorithm, seed, target_count, cfg)

root_children = robot.getRoot().getField("children")
# 单项体检只关心一个物块的接触过程，撒满 10 个场景物块会在靠近途中撞上别的目标。
PROBE_MODES = {"probe", "pickup_probe", "pickup_probe_yellow",
               "rear_probe", "side_probe", "unload_probe", "strafe_probe",
               "drivecal", "precision"}
if run_mode not in PROBE_MODES:
    for target in targets:
        root_children.importMFNodeFromString(
            -1, target_node_text(target.ident, target.x, target.y, target.kind)
        )
target_nodes = {
    target.ident: robot.getFromDef(f"TARGET_{target.ident:02d}") for target in targets
    if robot.getFromDef(f"TARGET_{target.ident:02d}") is not None
}

self_node = robot.getSelf()
left_motors = [
    robot.getDevice("front left wheel motor"),
    robot.getDevice("rear left wheel motor"),
]
right_motors = [
    robot.getDevice("front right wheel motor"),
    robot.getDevice("rear right wheel motor"),
]
wheel_sensors = [
    robot.getDevice("front left wheel sensor"),
    robot.getDevice("rear left wheel sensor"),
    robot.getDevice("front right wheel sensor"),
    robot.getDevice("rear right wheel sensor"),
]
for motor in left_motors + right_motors:
    motor.setPosition(float("inf"))
    motor.setVelocity(0.0)
for sensor in wheel_sensors:
    sensor.enable(TIME_STEP)
# ---- 机载惯性单元。这是麦轮闭环唯一可信的机载信号，理由见世界文件里的注释：
#      麦轮的驱动损失全部是辊子打滑，而打滑时轮编码器照常转、车没走，
#      所以【编码器里程计对麦轮的主要误差是结构性失明的】。陀螺仪不受打滑影响。
imu_gyro = robot.getDevice("imu gyro")
imu_accel = robot.getDevice("imu accel")
imu_attitude = robot.getDevice("imu attitude")
for _dev in (imu_gyro, imu_accel, imu_attitude):
    if _dev is not None:
        _dev.enable(TIME_STEP)


def gyro_yaw_rate() -> float:
    """车体偏航角速度 (rad/s)，正 = 逆时针，与 command_velocity 的 wz 同号。

    Webots 世界 Y 轴竖直向上，绕 Y 的角速度是 gyro 的第 2 个分量。
    heading = atan2(R[6], R[0])，绕 +Y 转正角会让 heading 减小，所以取负号。
    符号在 drivecal 里对着 Supervisor 真值验过。
    """
    if imu_gyro is None:
        return 0.0
    return -imu_gyro.getValues()[1]


def wheel_rates() -> list:
    """四个轮的角速度 (rad/s)，顺序 左前/左后/右前/右后，与逆解一致。"""
    global _wheel_prev, _wheel_prev_t
    now = robot.getTime()
    vals = [s.getValue() for s in wheel_sensors]
    dt = now - _wheel_prev_t
    if dt <= 0 or _wheel_prev is None:
        _wheel_prev, _wheel_prev_t = vals, now
        return [0.0, 0.0, 0.0, 0.0]
    rates = [(v - p) / dt for v, p in zip(vals, _wheel_prev)]
    _wheel_prev, _wheel_prev_t = vals, now
    return rates


_wheel_prev = None
_wheel_prev_t = 0.0


def odom_body_velocity() -> tuple:
    """轮式里程计正解：四个轮速 -> (前进, 横移, 偏航)。

    是 command_velocity 那组逆解的解析逆：
        vx = -R(w0+w1+w2+w3)/4
        vy =  R(w0-w1-w2+w3)/4
        wz = -R(w2+w3-w0-w1)/(4L)
    【这个值系统性偏大】—— 打滑的那部分轮子照转，里程计看不见。
    保留它不是为了定位，是为了和真值相减【测出打滑率】，这是麦轮的关键指标。
    """
    w0, w1, w2, w3 = wheel_rates()
    r = WHEEL_RADIUS
    return (-r * (w0 + w1 + w2 + w3) / 4.0,
            r * (w0 - w1 - w2 + w3) / 4.0,
            -r * (w2 + w3 - w0 - w1) / (4.0 * MECANUM_L))
wheel_nodes = [
    robot.getFromDef("FRONT_RIGHT_WHEEL"),
    robot.getFromDef("REAR_RIGHT_WHEEL"),
    robot.getFromDef("FRONT_LEFT_WHEEL"),
    robot.getFromDef("REAR_LEFT_WHEEL"),
]
capture_zone_node = robot.getFromDef("CAPTURE_ZONE_VISUAL")

# ==================== 拨轮 = 舵机，0~180° 往复 ====================
# 之前我把它建成【连续旋转电机】，是错的。实机是舵机，只在 0~180° 内做位置控制，
# 进货流程是"下扇一次 → 归位一次"的摆动循环（用户手绘图2）。
# 连续旋转有两个后果：一是叶片每转一圈就拍物块一下（实测把 10 g 物块拍飞），
# 二是"归位"这个动作在连续旋转里根本不存在 —— 而归位正是这套机构的关键：
# 归位时叶片从物块【上方】抬起，不会把刚扒进来的物块又带出去。
#
# 角度约定（铰链轴 +Z，零位叶片朝下，正角度把叶尖转向车头）：
#   φ=+π/2  叶片朝前水平，叶尖 (0.1870, 0.0220)，离地 54.5 mm —— 归位/待命
#   φ= 0    叶片朝下，叶尖 (0.1350, -0.0300)，离地 2.5 mm     —— 行驶闸门
#   φ=−π/2  叶片朝后水平，叶尖 (0.0830, 0.0220)，已伸进仓口 8.5 mm —— 扒料终点
# 整段行程正好 180°，中点朝下，这才是这台舵机该走的那 180°。
#
# 【第一版我把行程定成"正上(+π) → 正下(0)"，只扫了前半圈。】
# 结果叶片在最低点就停住，从没进过仓口，物块只是被车顶着走 ——
# 实测 pickup_probe 跑 11.5 s，物块世界位移 4 mm，roller 全程自由转速 ±6。
# 有用的那半圈是【从最低点往后到仓口】，而我恰好把它切掉了。
#
# 回程（−π/2 → +π/2）会不会把物块又带出来？不会，这是几何保证的：
# 去程叶尖顶的是物块【前脸】，脱开时叶尖抬到物块顶面高度、x=0.0841，
# 此时物块前脸在 0.0841，后脸已经退到 0.0591；回程叶尖最深只到 0.0824，
# 够不到 0.0591 的后脸。—— 但这条只在【一次去程走完全程】时成立，
# 中途脱开的话回程确实会把物块推出去，所以要靠多摆几个循环。
# ---- 时间闸口（两层，都会打印原因）----
EPISODE_BUDGET_S = float(os.environ.get("EPISODE_BUDGET_S", "1500"))
INTAKE_EVENT_TIMEOUT_S = float(os.environ.get("INTAKE_EVENT_TIMEOUT_S", "180"))

SERVO_HOME_RAD = math.pi / 2.0     # 相位：叶片朝前水平（让料位）
SERVO_GATE_RAD = 0.0               # 叶片朝下（行驶闸门）
SERVO_DOWN_RAD = -math.pi / 2.0    # 扒料终点（你们的 -180°）
# 【一个物块 = 一次进货行程】。不再反复摆。
# 几何自检的 C15 保证了单行程够用：接触从 x=0.1778 开始、到 x=0.0742 才脱开，
# 而收纳线在 0.1325 —— 一次行程有 58 mm 富余。反复摆是上一版几何不够时的补丁。
SERVO_SWEEP_W = 0.6
SERVO_RETURN_W = 1.0      # rad/s，归位速度；初始让料与工作回程均保持平顺
# 行程时间给足。上一版只留 0.25 s 富余，稍微被拖慢一点就被判成"卡住"，
# 这就是你看到的"叶片转不完 180°"里的一部分 —— 是误报，不是真卡。
SERVO_STEP_S = math.pi / SERVO_SWEEP_W + 2.20  # 到 180°后多保持 1 s，让缓坡再楔入约 20 mm
SERVO_BACK_S = math.pi / SERVO_RETURN_W + 0.40
SERVO_SETTLE_S = 0.50     # 判定"到底转到位没有"之前，再等这么久
SERVO_BLOCKED_RAD = 0.35  # 落后目标这么多角度才算真没转到位
INTAKE_MAX_STROKES = 1    # 硬约束：一个物块只允许一次 0°->180° 进货行程
STOW_GATE_LINE = 0.1475
STOW_TIMEOUT_S = 30.0
# 行程 200 mm 时推板前脸只到 x=0.034，而物块收好后停在 x≈0.094 —— 差 57 mm，
# 推板【根本碰不到它们】。你们数值表自己标了这条："车厢最前面约 65 mm 内的
# 物块推不出去"。实测三个物块只推出去一个，另外两个原地不动、被车倒车时捎走。
# 【推板只在货舱内走，一步都不出去】。
# 245 mm 时推板前脸到 x=0.083，正好停在仓口（车厢前沿 0.0915）内侧。
# 300 mm 那版前脸到 0.134，虽然还在车体前界 0.190 之内，但已经越出货舱、
# 伸到前铲/取料口那一段去了 —— 看着就是"推板跑到外面"。这版彻底不越界。
# 物块被顶到仓口后靠【车后退、斜坡从物块底下抽走】离开车体，不靠推板伸出去扫。
# 【必须与世界文件里 LinearMotor 的 maxPosition / SliderJoint 的 maxStop 一致】。
# 这里之前是 0.380，而世界文件是 0.245，于是每一步都打印
#   "too big requested position: 0.38 > 0.245"
# 更要命的是卸料的卡阻判据写成 plate < PUSHER_STROKE * 0.9 = 0.342，
# 而推板物理上永远到不了 0.342 —— 【判据恒为真】，每次卸料都被判成卡阻中止。
# 整局 delivered=0/3 就是这么来的，和麦轮、和推板本身都没关系。
PUSHER_STROKE = 0.292
intake_motor = robot.getDevice("intake roller motor")
intake_sensor = robot.getDevice("intake roller sensor")
intake_roller_node = robot.getFromDef("INTAKE_ROLLER")
intake_material_field = intake_roller_node.getField("contactMaterial")
intake_sensor.enable(TIME_STEP)

# 【真往复】：0° -> -180° -> 0°，不过顶。舵机结构不允许转到上面去。
# 相位约定（叶片零位朝下）：
#   +π/2  叶片朝前水平（你们的 0°）   —— 归位/让料位，叶尖离地 44.5 mm
#    0    叶片朝下（你们的 -90°）      —— 行驶闸门，叶尖离地 4.5 mm
#   −π/2  叶片朝后水平（你们的 -180°）—— 扒料终点，已伸进仓口
# 回程原路返回，靠几何保证带不出物块：去程把物块前脸送到 x=0.111
# （＝叶片最深可及点），物块后脸退到 0.086，回程叶片够不着，差 25~30 mm。
_servo_target = SERVO_GATE_RAD
_servo_phase = "hold"
_servo_next_t = 0.0
_servo_strokes = 0
_servo_blocked = 0
# armed 阶段的硬超时。正常情况靠编码器"真的到位"来放行，这个只是兜底。
_servo_arm_deadline = 0.0


def servo_set(target: float) -> None:
    global _servo_phase, _servo_target
    _servo_phase = "hold"
    returning = target == SERVO_HOME_RAD and intake_sensor.getValue() < -0.5
    intake_material_field.setSFString("collector-return" if returning else "collector")
    if abs(target - _servo_target) > 1e-6:
        _servo_target = target
        intake_motor.setVelocity(SERVO_RETURN_W)
        intake_motor.setPosition(target)


def servo_gate() -> None:
    """闸门落下：叶尖离地 4.5 mm，行驶时挡住取料口。"""
    servo_set(SERVO_GATE_RAD)


def servo_clear() -> None:
    """归位（你们的 0°）：叶片前水平，物块进得来、推板也推得出去。"""
    servo_set(SERVO_HOME_RAD)


def servo_intake_cycle(now: float) -> None:
    """一次进货：确认位于外部 0°，随后只做一次 0° -> 180°扫入并保持。"""
    global _servo_phase, _servo_next_t, _servo_target, _servo_strokes, _servo_blocked
    if _servo_phase == "hold":
        _servo_target = SERVO_HOME_RAD
        intake_motor.setVelocity(SERVO_RETURN_W)
        intake_motor.setPosition(_servo_target)
        _servo_phase = "armed"
        # 接近物块时 servo_clear() 已一直把拨片保持在外部 0°。旧代码仍无条件
        # 等待完整回程 3.54 s，期间车体继续贴着斜置方块蠕动，把 3 mm 横差
        # 蹭成了 22 mm，随后拨片从侧面扫空。编码器已到位时只需短暂停稳；
        # 只有实际不在归位角时才等待完整回程。
        already_home = abs(intake_sensor.getValue() - SERVO_HOME_RAD) <= 0.06
        _servo_next_t = now + (0.15 if already_home else SERVO_BACK_S)
        globals()["_servo_arm_deadline"] = now + SERVO_BACK_S + 1.5
    elif _servo_phase == "armed":
        # 状态切换的首帧传感器值可能仍是上一个物理步；armed 期间持续读编码器，
        # 一旦确认已在外部 0°，就不再傻等理论完整回程时间。
        # 【二分用的开关】SERVO_ARM_TOL=99 等效于"不检查到位、计时到了就起扫"，
        # 也就是 08-13 那一版的行为。今天我把它改成必须真的到位（0.03），
        # 实测起扫角从 1.47 变成 1.571 —— 差 0.10 rad。
        # 以 SERVO_SWEEP_W=0.6 rad/s 算，这是 167 ms 的时序平移；
        # 车在 0.05 m/s 爬行下就是 8 mm 的接近量差。而黄柱的 gap 正好差了 11 mm。
        # 量级对得上，必须验。
        at_home = (abs(intake_sensor.getValue() - SERVO_HOME_RAD)
                   <= float(os.environ.get("SERVO_ARM_TOL", "0.03")))
        if at_home:
            _servo_next_t = min(_servo_next_t, now + 0.12)
        # 【必须真的到位才起扫】。原来这里只看计时器，计时到了就下扫。
        # 实测起扫瞬间编码器还在 1.47，离归位角 1.57 差 0.10 rad ——
        # 叶尖少走约 4 mm，整个 180° 行程就短了这一截，
        # 物块最后停在离收纳线 4.9 mm 的地方（整局里 target 3 / 5 都是 4.9~5.1 mm，
        # 重复性极好，说明是确定性的几何缺口，不是随机卡料）。
        # 为什么之前没暴露：单项探针里叶片一直停在归位角，没有"从闸门位抬起来"
        # 这一段；只有整局才会先 servo_gate() 落闸、再抬起，抬不到位就起扫。
        # 硬超时兜底，避免舵机真堵住时永远等在这里。
        if (at_home and now >= _servo_next_t) or now >= _servo_arm_deadline:
            intake_material_field.setSFString("collector")
            _servo_target = SERVO_DOWN_RAD
            intake_motor.setVelocity(SERVO_SWEEP_W)
            intake_motor.setPosition(_servo_target)
            _servo_phase = "sweeping"
            _servo_next_t = now + SERVO_STEP_S
            _servo_strokes += 1
            # 把起扫瞬间的编码器值打出来。角度换算成你们的约定：
            # 我们的 +π/2 = 你们的 0°（叶片前水平），我们的 −π/2 = 你们的 −180°。
            # 行程必须是完整的 0° → −180°；起扫时若不在 0°，这一扫就短了一截。
            _a = intake_sensor.getValue()
            print(f"SWEEP_START t={now:.2f} 编码器={_a:+.3f}rad "
                  f"(你们的 {math.degrees(_a - SERVO_HOME_RAD):+.1f}°) "
                  f"本次行程 {math.degrees(_a - SERVO_DOWN_RAD):.1f}°"
                  f"{'  ← 没抬到位' if abs(_a - SERVO_HOME_RAD) > 0.05 else ''}",
                  flush=True)
    elif _servo_phase == "sweeping" and now >= _servo_next_t:
        if abs(intake_sensor.getValue() - _servo_target) > SERVO_BLOCKED_RAD:
            _servo_blocked += 1
        else:
            _servo_blocked = 0
        # 进料动作到 180°即结束并保持；180°->0°属于卸料动作，不能在收集后立刻反扫。
        _servo_phase = "done"


def reset_servo() -> None:
    global _servo_phase, _servo_next_t, _servo_strokes, _servo_blocked, _servo_trigger
    _servo_phase = "hold"
    _servo_next_t = 0.0
    _servo_strokes = 0
    _servo_blocked = 0
    _servo_trigger = False
    servo_clear()


# 开局就在外部 0°待命位。旧版从内部 -90°中间位起步，接近物块后再
# 抬到待命位，等于在正式0→180°之前多做了一次会撞料的“预扫”。
servo_clear()
# 推板已改为真实 SliderJoint + LinearMotor，不再直接写 translation 瞬移。
pusher_motor = robot.getDevice("storage pusher motor")
pusher_sensor = robot.getDevice("storage pusher sensor")
pusher_sensor.enable(TIME_STEP)
pusher_motor.setPosition(0.0)

# 仓底板顶面的世界高度（车体原点在 y=0.0325，仓底板顶面在局部 -0.0245）。
# 物块"完整入仓"必须真的被抬到这个高度上，而不是还趴在地面、也不是刚被推上目标区台面。
BIN_FLOOR_WORLD_Y = 0.0325 - 0.020      # 0.0125（数值表：底板上表面离地 12.5 mm）
DEPOT_STEP = 0.004                      # 目标区台面高于地面 4 mm


def target_half_extent(node, kind: str, heading: float) -> float:
    """物块在车体坐标系里的实际半宽（前后/左右同值）。

    原来一律按外接圆半径 17.7 mm 算，等于假定 25 mm 方块永远是 45° 菱形姿态。
    实测红块贴着仓壁坐好之后是摆正的，真实半宽只有 12.5 mm，
    用外接圆会把已经完整入仓的物块判成"没进来"（差 2.6 mm）。
    """
    if kind == "yellow":
        return 0.015                      # 圆柱与姿态无关
    r = node.getOrientation()
    yaw = math.atan2(r[6], r[0]) - heading
    return 0.0125 * (abs(math.cos(yaw)) + abs(math.sin(yaw)))


# ---- 收集判据 ----
# 前端两根支架（X 0.100~0.190、内壁 ±45 mm）和它们后面的车厢构成一个口袋。
# 物块只要整体进了这个口袋、并且已经被前铲抬离地面，就随车走了 —— 车可以开走。
# 【之前我要求物块必须整体退进车厢、坐到仓底板上，这是错的。】
# 单叶拨轮把物块扒过前铲之后就够不着了，物块本来就该停在支架之间，
# 靠后续物块和车体加速度慢慢推深，不是每一个都要当场推到仓底。
# 按错判据看到的现象是"物块停在 0.114 不动、进料超时中止"，
# 而那个位置其实早就在口袋里了。
POCKET_FRONT = 0.190       # 支架前端（局部 X）
POCKET_REAR = -0.183       # 车厢尾板内侧
POCKET_HALF_WIDTH = 0.070  # 支架内壁 / 车厢内宽的一半
# 但"在口袋里"不等于"可以走了"。开走之前还要把叶片放下来当闸门，
# 而叶片放下时占据 X 0.1325~0.1375，物块前脸必须先退到这条线后面，
# 否则闸门直接压在物块上（真车上就是舵机堵转烧机）。
# 所以判到 captured 之后再多摆几个循环把物块往里棘轮，这一段叫"收纳"。
STOW_GATE_LINE = 0.1475    # 叶片下落时的最前缘
# 收纳超时。实测红块从接触到完全入舱要 25 s，给 30 s。
# 5.0 是最早的值，错得离谱 —— 舵机一个完整摆动循环是
#   归位 0.99 + 下扇 2.34 + 归位 0.99 + 停顿 0.15 ≈ 4.5 s，
# 5 秒里只摆得出【一次】，物块根本棘轮不进去。
# 单项探针里之所以成功，是因为它在 captured 之前就已经在连续摆了，
# 进入收纳段时正好接着摆，等于白捡了好几次行程。
# 整局里 reset_servo() 会把相位清成 hold，收纳段是从零开始的 —— 这个差别
# 让"探针过、整局不过"，我一开始误判成机构问题。给足 3 个循环。
STOW_TIMEOUT_S = 30.0
# 收纳段的送料速度不另设 —— 直接走 intake_creep() 那套分段策略。


def lifted_off_ground(kind: str, world_y: float) -> bool:
    """物块是否已经被前铲/仓底板抬离地面。

    在地面上时红块中心 0.0125、黄柱 0.0150；被抬起 2 mm 以上才算进了机构，
    否则只是"从支架之间路过"。
    """
    half = 0.015 if kind == "yellow" else 0.0125
    return world_y > half + 0.002


# 目标区边界（与世界文件里 TARGET_ZONE 的 0.30 x 0.20 一致）。
ZONE_X_MIN, ZONE_X_MAX = -1.50, -1.20
ZONE_Z_MIN, ZONE_Z_MAX = -1.00, -0.80

# discover 是感知元数据，不是一个应被车体逐点经过的运动事件。
# 【麦轮：丢掉纯转向事件】。规划器是按差速底盘生成的 —— 每条腿都是
# "先转到朝着目标 -> 再直行"。麦轮不需要转：车头保持不动，直接朝任意方向平移。
# 实测这些 turn 占整局 20.6%（17 次、55.2 s），全部省掉。
# turn_to_intake / turn_to_dock 保留 —— 进料要用车头的前铲，卸货要对准工位，
# 这两处车头朝向是有物理意义的（而且只有 3 次、共 3.1 s）。
events = [event for event in planned.events
          if event.kind not in ("discover", "turn")]
event_index = 1
reached_since: float | None = None
event_started = robot.getTime() + SETTLE_TIME
captured: set[int] = set()
stow_timeouts: list[int] = []
_stow_since: float | None = None
_stow_best_tf: float | None = None      # 收纳段里物块到过的最靠内位置
_stow_gain_t: float = 0.0               # 最近一次"真的往里走了"的时刻
_stow_anchor: tuple = (0.0, 0.0)        # 收纳段起点，用来卡总位移
# 收纳段允许再往前走的总位移上限。
# 动力学甩料每次前冲约 0.42 m/s × 0.10 s ≈ 21 mm，最多 4 次 = 84 mm，
# 再加上缓收的余量，放到 140 mm。仍然远小于原来那 600 mm 的失控漂移。
INTAKE_STOW_ADVANCE_MAX = float(os.environ.get("STOW_ADV_MAX", "0.140"))
# 收纳段"无进展就停"的判据时长。设成很大 = 等效关掉这条判据。
# 【为什么要能关】：这两条（位移上限 + 无进展就停）是今天为了治
# "600 mm 漂移撞墙"加的，而黄柱恰好是昨天靠那 30 s / 600 mm 的慢磨
# 才磨进去的（08-13 的日志里黄柱反复 passed=1，gap 做到 −5.1 mm）。
# 治漂移的同时把这个副作用一起切掉了 —— 必须能一键还原来验证因果。
INTAKE_STOW_STALL_S = float(os.environ.get("STOW_STALL_S", "1.5"))
delivered: set[int] = set()
released: set[int] = set()
onboard: set[int] = set()
# 仓内不再有"槽位"概念：物块落在哪儿由接触物理决定，不由控制器指定。
runtime_violations: list[str] = []
# 被放弃的物块（单个失败不再终止整局，见 abandon_target）
abandoned: list[str] = []
actual_distance = 0.0
last_position = self_node.getPosition()
next_status_time = 2.0
# 麦轮：四个轮速独立，不能再用左右两个变量
commanded_wheel_speeds = [0.0, 0.0, 0.0, 0.0]
_yaw_integral = 0.0
# 闭环开关。drivecal 标定"物理本身给多少"时必须关掉，否则量到的是控制器
# 补偿后的结果，标定就自证清白了。整局跑和所有探针都开。
# 环境变量 DRIVE_OPEN_LOOP=1 可以整局关掉，用来做 A/B 对照 ——
# 改了底盘之后进料变差时，必须能一条命令区分"是底盘的锅还是机构的锅"。
_drive_closed_loop = os.environ.get("DRIVE_OPEN_LOOP", "") != "1"
# 边界保护开关。drivecal 标定要把车摆到指定位置做恒速段，自己管边界，
# 让保护介入会把标定段的速度削掉，量出来的效率就不是物理效率了。
_boundary_guard_on = os.environ.get("BOUNDARY_OFF", "") != "1"
# 【每次开跑先把生效的可调量打出来】。这是本项目最贵的一课：
# set_scoop_lip.py 因为正则写死宽度静默失效过一整轮，四个不同前缘跑出
# 字节完全相同的结果；LinearMotor 改了 maxPosition 没改 maxStop，三次运行
# 也是一模一样。二分实验最怕的就是"我以为改了、其实没改"，
# 那会把"这一项没被测到"误读成"这一项无关"。
print("TUNABLES "
      f"lin={MAX_LINEAR_SPEED:.3f} ang={MAX_ANGULAR_SPEED:.3f} "
      f"strafe_cap={MECANUM_STRAFE_CAP:.3f} holo_cap={HOLONOMIC_SPEED_CAP:.3f} "
      f"bulldoze={INTAKE_BULLDOZE_LIMIT:.3f} "
      f"boundary={'on' if _boundary_guard_on else 'OFF'} "
      f"closed_loop={'on' if _drive_closed_loop else 'OFF'} "
      f"intake_yaw={os.environ.get('INTAKE_YAW_GAIN', '1.5')} "
      f"arm_tol={os.environ.get('SERVO_ARM_TOL', '0.03')} "
      # INTAKE_DYN_MODE 在文件更靠后才定义（1168 行），这里不能引用 ——
      # 第一版直接写了它，开跑就 NameError 崩掉。直接读环境变量，不依赖定义顺序。
      f"stow_adv={INTAKE_STOW_ADVANCE_MAX:.3f} "
      f"dyn={os.environ.get('INTAKE_DYN', 'off')}", flush=True)


_roller_angle_prev = 0.0
_roller_speed = 0.0


def update_roller_speed() -> float:
    """用拨轮编码器差分出转速，作为"叶片是否顶住物块"的判据。"""
    global _roller_angle_prev, _roller_speed
    angle = intake_sensor.getValue()
    if angle != angle:  # NaN：传感器还没出第一帧
        return _roller_speed
    _roller_speed = (angle - _roller_angle_prev) / (TIME_STEP / 1000.0)
    _roller_angle_prev = angle
    return _roller_speed


def roller_engaged() -> bool:
    """叶片正在下扇行程中被物块拖慢 = 真的顶上了。

    扒料行程的自由角速度是 SERVO_SWEEP_W；掉到一半以下、
    并且离终点还有一段，说明有东西挡着。
    真车上这一判据就是舵机的电流或反馈电位器，不需要额外传感器。
    """
    if _servo_phase != "sweeping":
        return False
    return (abs(intake_sensor.getValue() - _servo_target) > 0.15
            and abs(_roller_speed) < 0.5 * SERVO_SWEEP_W)


def roller_stalled() -> bool:
    """真卡料：行程走完还差 0.35 rad 以上没转到位，且连续两次都这样。"""
    return _servo_blocked >= 2


_backoff_until = 0.0
_live_stall_since: float | None = None
intake_retries = 0
_intake_start_pos: tuple[float, float] | None = None


_intake_forward_prev: float | None = None
_intake_drawn_in = 0.0
# 进料闭环是否已接管。没有这个闩，intake_approach 事件刚开始时物块还在 0.4 m 外，
# 就会被"丢失窗口"判据直接判死（实测 target_3_lost_during_intake local=(0.415,0.011)）。
_intake_tracking = False
_sweep_since: float | None = None
_sweep_gate_reached = False
_sweep_aligned_since: float | None = None
_intake_pose_recover = False
_aim_done = False


def reset_intake_tracking() -> None:
    global _intake_tracking, _intake_forward_prev, _intake_drawn_in, _sweep_since
    global _sweep_gate_reached, _sweep_aligned_since, _intake_pose_recover
    global _backoff_until, _live_stall_since, intake_retries, _intake_start_pos
    _intake_tracking = False
    _sweep_since = None
    _sweep_gate_reached = False
    _sweep_aligned_since = None
    _intake_pose_recover = False
    globals()['_aim_done'] = False
    _intake_forward_prev = None
    _intake_drawn_in = 0.0
    _backoff_until = 0.0
    _live_stall_since = None
    intake_retries = 0
    _intake_start_pos = None


def update_intake_progress(forward: float) -> float:
    """物块相对车体向仓内移动的速度。>0 表示拨轮真的在把它往里扒。"""
    global _intake_forward_prev, _intake_drawn_in
    if _intake_forward_prev is None:
        _intake_forward_prev = forward
        return 0.0
    raw = (_intake_forward_prev - forward) / (TIME_STEP / 1000.0)
    _intake_forward_prev = forward
    # 车体自身前进也会让 forward 变小，要扣掉
    velocity = self_node.getVelocity()
    _, _, hd = current_pose()
    own = math.cos(hd) * velocity[0] + math.sin(hd) * velocity[2]
    # 平滑要重一些：接触是断续的，raw 会在 ±0.1 m/s 之间跳，
    # 太快的滤波会让"停车/送料"来回切换，反而把物块抖出去。
    _intake_drawn_in = 0.9 * _intake_drawn_in + 0.1 * (raw - own)
    return _intake_drawn_in


# 【扒料时不能转向】。这是 10 物块整局在 t=92 s 挂掉的直接原因：
# 物块横向偏了 9~19 mm，车一边往前顶一边转向修正（航向 8 秒里从 160° 转到 173°），
# 等于把物块横着蹭过前铲刃口 —— 它永远骑不上斜坡，被推着走了 350 mm。
# 正确的是【先对中，再进料】：远处用大增益把横向误差压下去，
# 进入扒料区之后转向指令归零；如果到了扒料区横向还差得多，就退回去重新对。
INTAKE_AIM_FAR = 0.30        # m，在这个距离上停下来瞄准
INTAKE_AIM_TOL = 0.003       # m，瞄准精度（原来 8 mm 太松）
INTAKE_ALIGN_TOL = 0.003     # 麦轮能横移，对中精度从 8 mm 收到 3 mm
INTAKE_STRAFE_GAIN = 3.0     # 横移对中增益：横向差 10 mm -> 30 mm/s 横移
INTAKE_SWEEP_ALIGN_TOL = 0.032  # m；100 mm入口对30 mm黄柱/35 mm斜置红块均保留约15 mm总余量
INTAKE_SWEEP_HEADING_TOL = math.radians(4.0)  # 斜入超过4°会让圆柱同时楔住导槽和拨片
INTAKE_ALIGN_BACK = 0.32     # m，需要重新对中时真正退回接触前的瞄准区
INTAKE_ALIGN_GAIN = float(os.environ.get("INTAKE_ALIGN_GAIN", "4.0"))


def intake_drive(forward: float, lateral: float, kind: str = "red",
                 target_height: float = 0.0,
                 approach_heading_error: float = 0.0) -> tuple[float, float, float]:
    """麦克纳姆版进料控制。返回 (前进, 偏航, 横移)。

    【为什么麦轮把这件事变简单了】
    差速底盘横向对不准时，唯一的办法是"退回去 -> 转个角度 -> 再进"。
    实测这个过程对圆柱是【发散】的：横向误差 8.0 -> 8.1 -> 8.5 -> 10.6，越修越偏，
    因为每一次进退都在蹭物块。之前十个机构方案卡在黄柱 2/4，根因就在这里。

    麦轮可以【车头朝向不变、整车平移】过去对中：物块完全不受扰动，
    对中和进料两件事彻底解耦。所以这一版把偏航只留给"跟随规划航向"，
    横向误差全部交给横移。

    三段：
      远段  forward > 0.24   —— 正常速度接近 + 全力横移对中
      中段  0.158 < f <= 0.24 —— 减速，横移继续收，收到 ±3 mm 才允许进扒料区
      扒料段 f <= 0.158       —— 横移只留 ±20 mm/s 微调，避免蹭动已贴上前铲的物块
    """
    now = robot.getTime()
    strafe = clamp(INTAKE_STRAFE_GAIN * lateral, -MAX_STRAFE_SPEED, MAX_STRAFE_SPEED)
    # 【符号】：heading_error = wrap(规划航向 − 当前航向)，要收敛必须【正号】。
    # 这里原来写的是 -1.5 * ...，是【正反馈】：航向差 3.4° -> 往反方向拧 ->
    # 差变大 -> 拧得更狠。整段进料期间车头一路飘了 56°、车走出去 0.6 m，
    # 而进料逻辑只看物块在车体系里的位置，那个数几乎不变，所以完全察觉不到。
    # 这个错误在偏航上限还是 0.60 的时候被限幅盖住了一半，我把上限提到 1.20、
    # 又加了陀螺闭环之后，错误指令被【更忠实地执行】，一次就把整局跑崩。
    # 教训：提高执行精度会把原本被限幅掩盖的控制律错误直接暴露出来。
    yaw = clamp(float(os.environ.get("INTAKE_YAW_GAIN", "1.5")) * approach_heading_error, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED)
    if forward > INTAKE_ENGAGE_FORWARD:
        servo_clear()
        return INTAKE_CREEP_FAR, yaw, strafe
    if forward > INTAKE_SWEEP_START:
        servo_clear()
        # 【边走边横移，不停车】。上一版在这里做"横向没收进 ±3 mm 就原地横移"，
        # 结果进料时间从 52.6 s 涨到 81.2 s —— 车在门口反复横移，白等。
        # DRIVE_CAL 的数据其实已经给了答案：【斜向平移（vx 和 vy 同时）准确度
        # 92~99%】，只有掺进旋转才掉到 50%。所以对中完全可以在前进的同时完成，
        # 不需要停。只在横差特别大（>12 mm，来料严重偏）时才减速多给横移时间。
        speed = INTAKE_CREEP_ENGAGE
        if abs(lateral) > 0.012:
            speed *= 0.4
        return speed, yaw, strafe
    # 扒料段
    if _sweep_since is None:
        globals()["_sweep_since"] = now
    servo_intake_cycle(now)
    return intake_creep(forward), 0.0, clamp(strafe, -0.02, 0.02)


def intake_creep(forward: float, sweep_start: float = INTAKE_SWEEP_START) -> float:
    """进料送料速度 + 驱动舵机摆动。只在锁定目标、进料闭环接管之后调用。"""
    global _backoff_until, _live_stall_since, intake_retries, _servo_blocked
    now = robot.getTime()

    # 【什么时候才能开始扇】——这一条是实测出来的，不能早扇。
    # 叶尖下降到物块顶面高度的那个 x 是 0.1714（红块）/0.1740（黄柱）。
    # 物块前脸必须已经退到这条线【后面】，叶片才会落在它前面、往里带；
    # 否则叶片正好砸在物块的后上棱上，把它往前顶。
    # 实测：早扇时物块被推着以 0.01 m/s 往前跑，和车的接近速度打平，
    # 局部距离 13 秒都卡在 0.18 不动，世界位移 55 mm 全是被推出去的。
    global _sweep_since
    if _sweep_since is None and forward > sweep_start:
        servo_clear()        # 还远：叶片停在前水平位，物块从下面自由通过
    else:
        if _sweep_since is None:
            _sweep_since = now
        servo_intake_cycle(now)

    # 先更新目标相对车体的入仓速度，它是区分“正在拔入”与“整车推土”
    # 的关键观测量。
    drawn_in_speed = update_intake_progress(forward)

    # --- 卡料退让 ---
    # 卡料退让：真卡住（连续两次行程都没转到位）才退，误报不退。
    if now < _backoff_until:
        _live_stall_since = None
        return INTAKE_BACKOFF_SPEED
    # 实时堵转：叶片在行程中明显掉速，且目标没有相对车体向仓内移动。
    # 旧逻辑只在整段行程超时后计数，却要求连续两次；在单行程硬约束下
    # 这个分支永远不可达。现在车体只短暂后退，舵机仍保持同一条 0->180 deg
    # 的单向命令，既解除接触自锁，也没有偷加第二次扫入。
    live_stalled = roller_engaged() and drawn_in_speed < INTAKE_DRAWN_IN_SPEED
    if live_stalled:
        if _live_stall_since is None:
            _live_stall_since = now
        elif now - _live_stall_since >= 0.45 and intake_retries < INTAKE_MAX_RETRY:
            intake_retries += 1
            _live_stall_since = None
            _backoff_until = now + INTAKE_BACKOFF_S
            print(f"INTAKE_JAM_BACKOFF retry={intake_retries} t={now:.2f} "
                  f"forward={forward:.4f} servo={intake_sensor.getValue():.3f}", flush=True)
            return INTAKE_BACKOFF_SPEED
    else:
        _live_stall_since = None
    # 【堵转时改成前冲，而不是停车】——这是这一版的核心改动。
    # 旧逻辑：叶片顶住物块转不动 → 车停下来等柔性指后折越过。
    # 换成【实心刚性叶片】之后这条不成立了：刚性板没有后折这回事，
    # 实测舵机从 1.05 rad 掉到 0.11 就卡死，甚至倒回去，行程根本走不完。
    # 车停着等，等到天荒地老也过不去。
    #
    # 动力学解法：车以加速度 a 前冲，物块在车体系里受到向后的惯性力 ma，
    # 方向正好指向货舱 —— 相当于给物块一个"自己往里钻"的力，
    # 而不是靠舵机硬把它推过去（舵机在 52 mm 半径上只有 6.7 N，推不动）。
    # 需要 a > g(sinθ+μcosθ)/(cosθ−μsinθ) = 4.63 m/s²；
    # 原来的软限幅 MAX_WHEEL_ACCEL=60 rad/s² 只有 1.95 m/s²，连一半都不到。
    # 关键是【加速猛、减速缓】：减速时惯性力反向会把物块推回车头，
    # 所以回程用很低的加速度限幅，让反向惯性力小于静摩擦。
    # 【重点嫌疑】这个阈值今天被我从 0.45 改成了 0.30 —— 叶片顶住物块之后，
    # 车比昨天早 150 ms 停下来。而 08-13 黄柱正是靠"车再顶一会儿"把楔入量
    # 攒够才进去的（那天 stowed_at=9.58s、车只走 116 mm）。早停等于把这点切掉。
    # 做成可调，交给 bisect_yellow.ps1 验证。
    _stall_wait = float(os.environ.get("STALL_WAIT_S", "0.30"))
    if live_stalled and _live_stall_since is not None and now - _live_stall_since >= _stall_wait:
        if INTAKE_DYN_MODE != "off":
            sx, _sy, sacc, busy = intake_dynamic_shot(now)
            if busy:
                globals()["_shot_accel_now"] = sacc
                return sx
        return 0.0
    if roller_stalled() and intake_retries < INTAKE_MAX_RETRY:
        intake_retries += 1
        _servo_blocked = 0
        _backoff_until = now + INTAKE_BACKOFF_S
        print(f"INTAKE_JAM_BACKOFF retry={intake_retries} t={now:.2f} forward={forward:.4f}",
              flush=True)
        return INTAKE_BACKOFF_SPEED

    if forward > INTAKE_ENGAGE_FORWARD:
        return INTAKE_CREEP_FAR
    if forward > sweep_start:
        return INTAKE_CREEP_ENGAGE      # 叶片归位让路，车把物块送进扫掠圆
    if _servo_phase == "sweeping":
        # 低速同步送料：车体让楔坡进入物块底部，并迫使三片被动指绕各自
        # 扭簧铰链后折。刚性整板需要停车解楔；柔性分段指爪恰好相反，停车
        # 会让它永远停在初始顶棱接触点。
        # 完全停车时接触反力会把车体向后推，前铲反而失去楔入量。
        return INTAKE_CREEP_NEAR
    # 【扒料半圈期间车必须停】。四个轮子能出 31 N，舵机在 52 mm 半径上只有 6.7 N ——
    # 车只要还在往前顶，就把物块死死压在叶片上，舵机根本转不动。
    # 实测：编码器停在 -6.27 rad 纹丝不动，指令一路加到 -11.00 也不动，
    # 退让重试 4 次全耗光。这就是你看到的"拨轮被物块卡住、转不完 180°"。
    # 正确的是两个动作【交替】：叶片扒的时候车停住，叶片空回的时候车往前顶一点，
    # 让前铲楔到物块底下，下一次扒才有东西可扒。
    return INTAKE_CREEP_NEAR


# ============ 扭矩反馈：把"动力不足"这个感觉变成一个数 ============
# Webots 的 Motor 可以回读【实际输出扭矩】。用它算利用率 = 实际/额定。
# 如果轮子长期贴着 100%，那是真的动力不足；如果只有百分之几，
# 那"有气无力"就是我在控制器里限速限出来的，跟电机没关系。
_TORQUE_MOTORS = [
    ("轮-左前", left_motors[0], 0.50), ("轮-左后", left_motors[1], 0.50),
    ("轮-右前", right_motors[0], 0.50), ("轮-右后", right_motors[1], 0.50),
]
for _n, _m, _lim in _TORQUE_MOTORS:
    _m.enableTorqueFeedback(TIME_STEP)
intake_motor.enableTorqueFeedback(TIME_STEP)
_torque_peak = {n: 0.0 for n, _, _ in _TORQUE_MOTORS}
_torque_peak["拨轮舵机"] = 0.0
_torque_sum = dict(_torque_peak)
_torque_n = 0
_speed_peak = 0.0
# 拨轮扭矩的【占空分布】。只看峰值会被接触尖峰误导：ODE 一个时间步的
# 冲击峰值和"这个舵机能不能干这活"是两回事，要看在各个扭矩以上待了多久。
_SERVO_BINS = [0.010, 0.020, 0.040, 0.060, 0.080, 0.100, 0.120, 0.157,
               0.200, 0.250, 0.300, 0.400, 0.500, 0.700, 1.000]
_servo_hist = [0] * len(_SERVO_BINS)
_servo_work = 0.0        # J，拨轮机械功
_servo_power_peak = 0.0  # W


def sample_torque() -> None:
    """每个控制步采一次实际扭矩。开销可以忽略，值得一直开着。"""
    global _torque_n, _speed_peak
    _torque_n += 1
    for name, motor, _lim in _TORQUE_MOTORS:
        t = abs(motor.getTorqueFeedback())
        _torque_peak[name] = max(_torque_peak[name], t)
        _torque_sum[name] += t
    t = abs(intake_motor.getTorqueFeedback())
    _torque_peak["拨轮舵机"] = max(_torque_peak["拨轮舵机"], t)
    _torque_sum["拨轮舵机"] += t
    global _servo_work, _servo_power_peak
    for i, lo in enumerate(_SERVO_BINS):
        if t >= lo:
            _servo_hist[i] += 1
    power = t * abs(_roller_speed)
    _servo_work += power * (TIME_STEP / 1000.0)
    _servo_power_peak = max(_servo_power_peak, power)
    v = self_node.getVelocity()
    _speed_peak = max(_speed_peak, math.hypot(v[0], v[2]))


def torque_report() -> str:
    if _torque_n == 0:
        return "TORQUE_REPORT 没有采样"
    limits = {n: lim for n, _, lim in _TORQUE_MOTORS}
    # 与 world 中 intake_motor.maxTorque=0.47 N*m 保持一致；旧的 0.157 会把
    # 正常 0.328 N*m 峰值误报成 209% 过载。
    limits["拨轮舵机"] = float(os.environ.get("SERVO_RATED_NM", "0.942"))
    parts = []
    for name in _torque_peak:
        lim = limits[name]
        parts.append(f"{name} 峰值{_torque_peak[name]:.3f}({_torque_peak[name] / lim * 100:.0f}%)"
                     f"/均值{_torque_sum[name] / _torque_n:.3f}")
    dt = TIME_STEP / 1000.0
    hist = "  ".join(f">{lo * 1000:.0f}mN·m:{n * dt:.2f}s"
                     for lo, n in zip(_SERVO_BINS, _servo_hist) if n)
    return ("TORQUE_REPORT 额定：轮 0.50 N·m x4；"
            f"整车最高车速 {_speed_peak:.3f} m/s\n  " + "  ".join(parts)
            + f"\n  拨轮扭矩占空（累计时长）：{hist}"
            + f"\n  拨轮机械功 {_servo_work:.3f} J，峰值机械功率 {_servo_power_peak:.3f} W，"
            f"总时长 {_torque_n * dt:.1f} s")


def contact_report(node) -> str:
    """物块身上到底有几个接触点、打在什么高度。

    "叶片有没有真的碰到物块"这件事不能靠舵机转速判断 ——
    舵机在 48 mm 半径上能出 5.2 N，而推动一个 10 g 物块只要 0.04 N，
    也就是说【负载再大舵机也不会掉速】，转速判据永远读不到接触。
    只能直接问物理引擎要接触点。
    """
    try:
        points = node.getContactPoints(False)
    except Exception:                       # 老版本 API 不支持就静默跳过
        return "contacts=?"
    if not points:
        return "contacts=0"
    x, z, hd = current_pose()
    items = []
    for cp in points[:4]:
        px, py, pz = cp.point
        dx, dz = px - x, pz - z
        fwd = math.cos(hd) * dx + math.sin(hd) * dz
        items.append(f"({fwd:+.3f},{py:.3f})")
    return f"contacts={len(points)} " + "".join(items)


def current_pose() -> tuple[float, float, float]:
    position = self_node.getPosition()
    orientation = self_node.getOrientation()
    # 第一列是局部 X 轴在世界坐标中的方向。
    heading = math.atan2(orientation[6], orientation[0])
    return position[0], position[2], heading


def upright_cosine() -> float:
    # R[4] 是局部 Y 轴与世界 Y 轴的点积；1 表示底盘完全水平。
    return self_node.getOrientation()[4]


def command_velocity(linear: float, angular: float, strafe: float = 0.0,
                     accel: float | None = None) -> None:
    """麦克纳姆逆运动学：三个自由度 -> 四个轮速。不写车体 translation/rotation/velocity。

    麦轮 X 型排布（左前/右后辊子 +45°，右前/左后 -45°）的逆解：
        ω_FL = ( vx − vy − (lx+ly)·ωz ) / R
        ω_FR = ( vx + vy + (lx+ly)·ωz ) / R
        ω_RL = ( vx + vy − (lx+ly)·ωz ) / R
        ω_RR = ( vx − vy + (lx+ly)·ωz ) / R
    其中 vx 前进、vy 向左横移、ωz 逆时针，lx+ly = 半轴距+半轮距 = 0.210 m。

    【为什么值得改】：原来是差速滑移转向，横向对不准只能"退回去转个角度再进"，
    而实测这个过程对圆柱是发散的（横向误差 8.0 -> 8.1 -> 8.5 -> 10.6，越修越偏）。
    麦轮可以【直接横移对中】，车头朝向不变、物块不被蹭 —— 这才是对症的。

    符号沿用原来的实测标定：正轮速对应车体局部 -X，所以 vx 项取反。
    """
    global commanded_wheel_speeds, _yaw_integral
    vx = clamp(linear, -MAX_LINEAR_SPEED, MAX_LINEAR_SPEED)
    vy = strafe
    wz = clamp(angular, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED)

    # ---- 0) 场地边界：放在最前面，所有指令都要过这一关 ----
    if _boundary_guard_on:
        vx, vy, wz = boundary_guard(vx, vy, wz)

    # ---- 1) 【平移能力包络】：实测扫出来的，不是猜的形状 ----
    # 我先按摩擦椭圆猜了一版，被数据否掉了。drivecal 6b 的实测表（开环）：
    #            vy=0.06        0.12        0.18        0.24
    #   vx=0.10   97% -0.3°   96% +0.2°   95% +0.6°   84% +3.7°
    #   vx=0.20   95% -0.6°   94% -0.7°   93% -0.2°   79% +1.3°
    #   vx=0.30   79% -8.4°   71% -9.0°   66% -6.9°   63% -3.6°
    #   vx=0.40   79% -8.5°   64%-16.7°   57%-15.9°   52%-12.8°
    #   vx=0.50   80% -6.8°   69%-13.5°   57%-19.8°   48%-21.3°
    # 而【纯前进】0.45→94%、0.60→92%，【纯横移】0.248 是硬顶。
    #
    # 读出来的规律很反直觉但很清楚：只要 vy 不为零，总速度就必须压到 0.25 以下；
    # 而 vy 一旦为零，vx 可以一直开到 0.50 以上都不掉。中间没有过渡带 ——
    # vx=0.30 配 vy=0.06（才 11°的斜角）就已经掉到 79%、方向偏 8.4°。
    #
    # 机理（我的判断，非实测直接证明）：Webots 没有麦轮节点，辊子是用
    # 各向异性摩擦"假装"的。四个轮速相等时（纯前进/纯横移）没有内耗；
    # 一旦四个轮速不等，快轮想推的方向和慢轮想推的方向不一致，
    # 而假辊子沿轴仍有 μ=0.05 的残余摩擦，没法像真辊子那样"滚开"，
    # 于是几个轮子隔着地面互相顶。真麦轮也有这个损失，但不会这么陡。
    #
    # 【这条约束直接决定了控制策略】，见下面 move 段：
    # 远距离用"转车头 + 高速直行"（0.50，94%），
    # 近距离才用全向平移（≤0.25，93~95%）。这不是退让，是分工。
    if abs(vy) > 0.015:
        v = math.hypot(vx, vy)
        if v > HOLONOMIC_SPEED_CAP:
            k = HOLONOMIC_SPEED_CAP / v
            vx, vy = vx * k, vy * k
    if abs(vy) > MECANUM_STRAFE_CAP:
        k = MECANUM_STRAFE_CAP / abs(vy)
        vx, vy = vx * k, vy * k

    # ---- 2) 偏航闭环（机载陀螺）----
    # wz 指令为 0 时这就是【航向保持】：平移途中被撞、被物块顶、
    # 四轮受力不均导致的偏航漂移，都会被拧回来。差速底盘做不到 ——
    # 它要产生偏航力矩就必须让两侧轮速不等，会连带改变前进速度。
    if _drive_closed_loop:
        err = wz - gyro_yaw_rate()
        _yaw_integral = clamp(_yaw_integral + err * (TIME_STEP / 1000.0) * YAW_KI,
                              -YAW_I_CLAMP, YAW_I_CLAMP)
        # 前馈随速度线性放大（见常量处的实测效率曲线）。v→0 时退化为 1.0，
        # 爬行进料段完全不受干扰 —— 这是上一版整局跑崩的直接原因。
        wz_cmd = wz * (1.0 + FF_ANGULAR_SLOPE * abs(wz)) + YAW_KP * err + _yaw_integral
        vx_cmd = vx * (1.0 + FF_LINEAR_SLOPE * abs(vx))
        vy_cmd = vy * (1.0 + FF_STRAFE_SLOPE * abs(vy))
    else:
        wz_cmd, vx_cmd, vy_cmd = wz, vx, vy

    # ---- 3) 轮速上限：三项之和超限时整体缩放 ----
    # 不能只砍某一项，否则四个轮里总有一个先饱和，合成方向就歪了。
    demand = abs(vx_cmd) + abs(vy_cmd) + MECANUM_L * abs(wz_cmd)
    limit = WHEEL_MAX_RAD_S * WHEEL_RADIUS
    if demand > limit:
        k = limit / demand
        vx_cmd, vy_cmd, wz_cmd = vx_cmd * k, vy_cmd * k, wz_cmd * k

    # 【wz 符号实测标定过】：发 wz=+0.60（期望左转）实际转了 -93.0°，整体反向。
    lw = -MECANUM_L * wz_cmd
    # 【vy 符号实测标定过】：发 +0.15 时车体实际向右走了 499 mm，这里整体取反。
    targets = [
        (-vx_cmd + vy_cmd - lw) / WHEEL_RADIUS,   # 左前
        (-vx_cmd - vy_cmd - lw) / WHEEL_RADIUS,   # 左后
        (-vx_cmd - vy_cmd + lw) / WHEEL_RADIUS,   # 右前
        (-vx_cmd + vy_cmd + lw) / WHEEL_RADIUS,   # 右后
    ]
    max_delta = (accel if accel is not None else MAX_WHEEL_ACCEL) * TIME_STEP / 1000.0
    motors = [left_motors[0], left_motors[1], right_motors[0], right_motors[1]]
    for i, (motor, tgt) in enumerate(zip(motors, targets)):
        commanded_wheel_speeds[i] += clamp(tgt - commanded_wheel_speeds[i],
                                           -max_delta, max_delta)
        motor.setVelocity(commanded_wheel_speeds[i])


# ===== 动力学进货：靠整车加速度把物块甩进仓 =====
# 【原理】车以加速度 a 前冲时，物块在车体系里受到向后的惯性力 ma，
# 方向正好指向货舱。物块沿 8.58° 斜面往里滑的条件：
#     ma·cosθ > mg·sinθ + μ·(mg·cosθ + ma·sinθ)
#   → a > g·(sinθ + μcosθ)/(cosθ − μsinθ) = 4.63 m/s²   （μ=0.30）
# 而我原来的软限幅 MAX_WHEEL_ACCEL=60 rad/s² 只有 1.95 m/s² ——
# 【连需要的一半都不到】，所以这条路以前根本没机会生效。
# 电机极限是 4×0.50 N·m / 0.0325 m / 3.5 kg = 17.6 m/s²，余量很足。
#
# 时序要点：加速要【猛】，减速要【缓】。
# 减速时惯性力反向，会把物块往车头方向推回去；所以回程用很低的加速度限幅，
# 让惯性力小于静摩擦，物块留在原地不被带出来。这是这套动作能净进料的关键。
INTAKE_SHOT_ACCEL = float(os.environ.get("SHOT_ACCEL", "260"))   # rad/s² → 8.45 m/s²
INTAKE_SHOT_EASE_ACCEL = 25.0        # 回程限幅 → 0.81 m/s²，低于静摩擦阈值
# 【顶速要低、时间要短、次数要多】。第一版设了 0.42 m/s × 0.10 s，
# 结果一次前冲就把收纳段 141 mm 的位移预算用光（实测 0.5 s 就触发位移超限），
# 总共只甩了一次，gap 反而从 5.0 变成 10.8 mm。
# 原因：惯性力【只在正在加速的那一段存在】。以 8.45 m/s² 冲到 0.42 m/s
# 只要 50 ms，之后是匀速滑行 —— 没有惯性力，纯粹在浪费位移预算。
# 改成 0.25 m/s：加速段 30 ms（走 3.8 mm）+ 短滑行，每次约 9 mm，
# 甩 8 次也才 72 mm，还在预算内，而有效冲量次数是原来的 8 倍。
# 【第二次调也没调对，记下来】：0.25 m/s 仍然一路冲到位移超限（0.8 s 用掉 140 mm）。
# 漏算的是【减速段的位移】：回程加速度我故意压到 0.81 m/s²（为了让反向惯性力
# 小于静摩擦、不把物块推回车头），那么从 v 停下来要走 v²/(2×0.81)。
# v=0.25 时就是 39 mm，一个循环光减速就吃掉这么多，而且 EASE_S=0.22 s
# 根本不够停（需要 0.31 s），下一次前冲从非零速度起步 —— 净效果是一路加速前冲。
# 峰值速度必须压下来：v=0.12 时减速位移只有 8.9 mm，一个循环约 11 mm，
# 甩 8 次 88 mm，在 140 mm 预算内。
# 冲量够不够看的是【加速度】8.45 m/s²（需要 4.63），不是峰值速度。
INTAKE_SHOT_SPEED = 0.12
INTAKE_SHOT_PUSH_S = 0.03            # 加速段 0.12/8.45 = 14 ms，留一倍余量
INTAKE_SHOT_EASE_S = 0.20            # 停稳需要 0.12/0.81 = 148 ms
INTAKE_SHOT_MAX = 8                  # 甩几次
# 侧向抖动：麦轮能在车头不动的前提下原地左右平移。
# 作用机理不是惯性力，是让接触点持续微滑 —— 动摩擦小于静摩擦，等效降低阻力。
INTAKE_DITHER_SPEED = 0.06
INTAKE_DITHER_HZ = 6.0
# off / surge / dither / both。整局 A/B 实测（3 物块，柔性拨片）：
#   off     success=1  91.1 s  卡料 1 次  收纳段前进 103 mm / 5.1 s
#   surge   success=1  88.6 s  卡料 2 次  收纳段前进 140 mm / 3.0 s
#   dither  3/3 送达但有放弃  109.5 s  卡料 1 次  收纳段前进【4 mm / 30 s】
# 三者的 gap 都是 5.0~5.6 mm —— 动力学没能解决那 5 mm。
# 默认取 off（最稳）。dither 的价值不在进料，在【几乎不产生位移】，
# 将来需要"原地等待而不漂移"时它是最好的选择。
INTAKE_DYN_MODE = os.environ.get("INTAKE_DYN", "off")
_shot_n = 0
_shot_t0 = None
# 当前这一步该用哪个加速度限幅；由 intake_creep 在堵转时写入，
# 调用方（command_velocity）读走。写成全局是为了不改 intake_drive 的返回签名。
_shot_accel_now = None


def intake_dynamic_shot(now: float) -> tuple:
    """收纳段的动力学动作。返回 (前进, 横移, 加速度限幅, 是否还在做)。"""
    global _shot_n, _shot_t0
    if INTAKE_DYN_MODE == "off":
        return 0.0, 0.0, None, False
    dither = 0.0
    if INTAKE_DYN_MODE in ("dither", "both"):
        dither = INTAKE_DITHER_SPEED * math.sin(2 * math.pi * INTAKE_DITHER_HZ * now)
    if INTAKE_DYN_MODE == "dither":
        return 0.0, dither, None, True
    if _shot_t0 is None:
        _shot_t0 = now
    phase = now - _shot_t0
    if phase < INTAKE_SHOT_PUSH_S:
        # 前冲：高加速度限幅，惯性力把物块往仓里带
        return INTAKE_SHOT_SPEED, dither, INTAKE_SHOT_ACCEL, True
    if phase < INTAKE_SHOT_PUSH_S + INTAKE_SHOT_EASE_S:
        # 缓收：低加速度限幅，反向惯性力压在静摩擦以下，物块不被带出来
        return 0.0, dither, INTAKE_SHOT_EASE_ACCEL, True
    _shot_t0 = now
    _shot_n += 1
    return 0.0, dither, INTAKE_SHOT_EASE_ACCEL, _shot_n < INTAKE_SHOT_MAX


def reset_intake_shot() -> None:
    global _shot_n, _shot_t0
    _shot_n, _shot_t0 = 0, None


def boundary_guard(vx: float, vy: float, wz: float) -> tuple:
    """场地边界硬保护：任何指令都不允许把车推出围挡。

    【为什么必须有这一层】：整局里车真的会一路爬到墙上顶死。
    收纳段等物块越过闸门线时，控制器每一步都发一个 20 mm/s 的前爬指令，
    等 30 秒超时 —— 物块卡在铲子上跟着车走，判据永远不满足，
    于是这 30 秒车实打实爬了 600 mm，从场地中间一直顶到墙上。
    上层任何一个"等条件满足"的循环写漏了位置上限，都会变成这个样子。
    所以边界保护不该放在某个分支里，要放在【所有指令的必经之路上】。

    做法：把车体矩形按当前航向投影出世界系半包络，预测 0.30 s 后的位置，
    超界就把那个世界分量【限速】（不是硬置零），于是靠近墙时是平滑减速，
    不会出现"贴着墙抽搐"。限完再变换回车体系。
    """
    x, z, h = current_pose()
    c, s = math.cos(h), math.sin(h)
    # 世界系速度
    wx_v = c * vx - s * vy
    wz_v = s * vx + c * vy
    # 该朝向下车体矩形的世界系半包络
    ex = abs(c) * VEHICLE_HALF_LEN + abs(s) * VEHICLE_HALF_WID
    ez = abs(s) * VEHICLE_HALF_LEN + abs(c) * VEHICLE_HALF_WID
    T = 0.30
    for axis, (pos, ext, lim) in enumerate(
            ((x, ex, ARENA_HALF_X), (z, ez, ARENA_HALF_Z))):
        room_pos = (lim - BOUNDARY_MARGIN - ext - pos) / T   # 还能以多快往 + 走
        room_neg = (-lim + BOUNDARY_MARGIN + ext - pos) / T  # 往 − 的下限
        if axis == 0:
            wx_v = min(max(wx_v, min(room_neg, 0.0)), max(room_pos, 0.0))
        else:
            wz_v = min(max(wz_v, min(room_neg, 0.0)), max(room_pos, 0.0))
    return c * wx_v + s * wz_v, -s * wx_v + c * wz_v, wz


def drive_about_point(px: float, py: float, wz: float) -> None:
    """绕【车体系上任意一点 P】回转 —— 麦轮独有，差速底盘做不到。

    差速底盘的瞬心只能落在后轴延长线上；麦轮的瞬心可以是平面上任意一点，
    因为它有三个独立自由度。用途是实在的：
      * 车头前铲已经贴住物块了，要调整进料角度 —— 绕【前铲刃口】转，
        物块不会被车头扫飞（绕车心转的话车头会画 190 mm 半径的弧）
      * 卸货工位对不正 —— 绕【推板出口】转，出口位置不动只改朝向

    P 在车体系 (px 前, py 左)。刚体上 P 点速度为零 =>
        v_车心 = -ω × r_P  =>  vx = +ω·py, vy = -ω·px
    """
    command_velocity(wz * py, wz, -wz * px)


def hold_heading(target_heading: float, vx: float = 0.0, vy: float = 0.0,
                 gain: float = 3.0) -> float:
    """朝任意方向平移，同时把车头【锁】在给定航向上。返回航向误差(rad)。

    这是麦轮相对差速最有价值的一条：平移方向和车头朝向解耦。
    对本车尤其重要 —— 前铲、拨轮、摄像头全在车头，车头朝向有工艺含义，
    不该被"往哪走"绑架。
    """
    _, _, heading = current_pose()
    err = wrap_rad(target_heading - heading)
    command_velocity(vx, clamp(gain * err, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED), vy)
    return err


def capture_zone_local_position() -> tuple[float, float, float]:
    """把绿色框世界坐标反变换到车体局部坐标，用于检查是否独立抖动。"""
    robot_position = self_node.getPosition()
    green_position = capture_zone_node.getPosition()
    rotation = self_node.getOrientation()
    delta = [green_position[i] - robot_position[i] for i in range(3)]
    # 局部坐标 = R^T * 世界坐标差。
    return tuple(
        sum(rotation[row * 3 + col] * delta[row] for row in range(3))
        for col in range(3)
    )


def relative_to_robot(node) -> tuple[float, float]:
    """返回节点中心在车体局部平面中的前向、横向坐标。"""
    x, z, heading = current_pose()
    p = node.getPosition()
    dx, dz = p[0] - x, p[2] - z
    c, s = math.cos(heading), math.sin(heading)
    return c * dx + s * dz, -s * dx + c * dz


# ---------------------------------------------------------------------------
# 这里原来有三个函数：apply_flexible_blade_force / apply_storage_restraint /
# apply_zone_restraint。它们分别用凭空施加的力做了三件事：
#   1. 把物块"吸"进仓（含 0.13 N 向上的托举力，替代缺失的进料斜坡）；
#   2. 用 PD 弹簧把仓内物块钉在四个固定槽位上（而且槽位局部 y=-0.0175 比仓底板顶面
#      低约 10 mm，弹簧一直把物块往板里压，这本身就是抖动的来源）；
#   3. 用 PD 弹簧把卸出的物块摆进目标区的 5x2 网格。
# 三者都被删除：现在进料靠斜坡+三叶拨轮的真实接触，仓内靠真实仓壁，卸料靠真实推板。
# 副作用是"物块之间会互相碰撞、会挤、会排不整齐"——这正是需要的物理行为。
# ---------------------------------------------------------------------------


def run_physics_probe() -> None:
    """短周期可重复物理验收：静置、直行、制动和转向。"""
    samples = []
    actuator_snapshots = []
    start_pose = None
    while robot.step(TIME_STEP) != -1:
        t = robot.getTime()
        position = self_node.getPosition()
        x, z, heading = current_pose()
        # Robot 原点不在四轮几何中心：前/后轮轴局部 x 分别为 0.0211/-0.0889，
        # 轮组中心在 -0.0339。原地转向时车体原点理应绕此点画圆，不能把
        # 这段正常轨迹误判为底盘横向漂移。
        wheel_center_x = x + math.cos(heading) * -0.0339
        wheel_center_z = z + math.sin(heading) * -0.0339
        if start_pose is None:
            start_pose = (x, z, heading)
        if t < 2.0:
            command_velocity(0.0, 0.0)
            phase = "static"
        elif t < 6.0:
            command_velocity(0.08, 0.0)
            phase = "forward"
        elif t < 8.0:
            command_velocity(0.0, 0.0)
            phase = "brake"
        elif t < 14.0:
            command_velocity(0.0, -0.20)
            phase = "turn"
        elif t < 20.0:
            # 满舵原地转：用来标定 platform2d 的 turn_rate_deg_s。
            # 二维规划器默认 75 deg/s，而实测远达不到，导致所有路线时间预测都偏乐观。
            command_velocity(0.0, -MAX_ANGULAR_SPEED)
            phase = "maxturn"
        else:
            command_velocity(0.0, 0.0)
            break
        samples.append(
            (
                t, phase, x, position[1], z, heading, upright_cosine(),
                capture_zone_local_position(),
                [sensor.getValue() for sensor in wheel_sensors],
                wheel_center_x, wheel_center_z,
            )
        )
        if 5.0 <= t < 5.0 + TIME_STEP / 1000.0:
            actuator_snapshots.append({
                "motor_targets": [motor.getVelocity() for motor in left_motors + right_motors],
                "wheel_angular_velocity": [node.getVelocity()[3:] for node in wheel_nodes],
            })

    phases = {name: [s for s in samples if s[1] == name]
              for name in ("static", "forward", "brake", "turn", "maxturn")}
    all_heights = [s[3] for s in samples]
    green_errors = [
        math.sqrt(sum((value - expected) ** 2 for value, expected in zip(s[7], (0.078, -0.0175, 0.0))))
        for s in samples
    ]
    forward_end = phases["forward"][-1]
    turn_start = phases["turn"][0]
    turn_end = phases["turn"][-1]
    turn_origin_arc = math.hypot(turn_end[2] - turn_start[2], turn_end[4] - turn_start[4])
    turn_center_drift = math.hypot(turn_end[9] - turn_start[9],
                                   turn_end[10] - turn_start[10])
    c0, s0 = math.cos(start_pose[2]), math.sin(start_pose[2])
    dx, dz = forward_end[2] - start_pose[0], forward_end[4] - start_pose[1]
    forward_distance = c0 * dx + s0 * dz
    lateral_drift = -s0 * dx + c0 * dz
    wheel_delta = [phases["forward"][-1][8][i] - phases["forward"][0][8][i]
                   for i in range(4)]
    left_mismatch = abs(wheel_delta[0] - wheel_delta[1])
    right_mismatch = abs(wheel_delta[2] - wheel_delta[3])
    turn_delta = wrap_rad(turn_end[5] - turn_start[5])
    # 满舵段取中间 4 s（跳过 1 s 加速段），算稳态偏航角速度
    mt = phases["maxturn"]
    mt_a, mt_b = mt[len(mt) // 6], mt[-1]
    max_yaw_rate_deg_s = abs(math.degrees(wrap_rad(mt_b[5] - mt_a[5])) / (mt_b[0] - mt_a[0]))
    metrics = {
        "height_peak_to_peak_m": max(all_heights) - min(all_heights),
        "minimum_upright_cos": min(s[6] for s in samples),
        "green_relative_error_max_m": max(green_errors),
        "forward_distance_m": forward_distance,
        "lateral_drift_m": lateral_drift,
        "left_wheel_angle_mismatch_rad": left_mismatch,
        "right_wheel_angle_mismatch_rad": right_mismatch,
        "turn_delta_deg": math.degrees(turn_delta),
        "turn_center_drift_m": turn_center_drift,
        "turn_robot_origin_arc_m": turn_origin_arc,
        "commanded_max_yaw_deg_s": math.degrees(MAX_ANGULAR_SPEED),
        "measured_max_yaw_deg_s": max_yaw_rate_deg_s,
        "platform2d_assumed_turn_rate_deg_s": cfg.turn_rate_deg_s,
    }
    for name, phase_samples in phases.items():
        heights = [s[3] for s in phase_samples]
        metrics[f"{name}_height_peak_to_peak_m"] = max(heights) - min(heights)
        metrics[f"{name}_minimum_upright_cos"] = min(s[6] for s in phase_samples)
    for index, name in enumerate(("front_left", "rear_left", "front_right", "rear_right")):
        metrics[f"forward_{name}_angle_delta_rad"] = wheel_delta[index]
    passed = (
        metrics["height_peak_to_peak_m"] < 0.006
        and metrics["minimum_upright_cos"] > math.cos(math.radians(5.0))
        and metrics["green_relative_error_max_m"] < 1e-5
        and metrics["forward_distance_m"] > 0.20
        and abs(metrics["lateral_drift_m"]) < 0.025
        and metrics["left_wheel_angle_mismatch_rad"] < 0.4
        and metrics["right_wheel_angle_mismatch_rad"] < 0.4
        and metrics["turn_delta_deg"] < -15.0
        and metrics["turn_center_drift_m"] < 0.025
    )
    report = "\n".join(
        [f"passed={int(passed)}"]
        + [f"{key}={value:.9f}" for key, value in metrics.items()]
    ) + "\n"
    print("PHYSICS_PROBE " + report.replace("\n", " "), flush=True)
    print(f"PHYSICS_ACTUATORS {actuator_snapshots}", flush=True)
    output = os.environ.get("PHYSICS_PROBE_OUTPUT", "").strip()
    if output:
        try:
            Path(output).write_text(report, encoding="utf-8")
        except OSError as exc:
            print(f"PHYSICS_PROBE_WRITE_FAILED {exc}", flush=True)
    # 给 Webots 控制器管道留出刷新输出的仿真步，再请求退出。
    command_velocity(0.0, 0.0)
    for _ in range(25):
        if robot.step(TIME_STEP) == -1:
            return
    robot.simulationQuit(0 if passed else 1)


if run_mode == "probe":
    run_physics_probe()
    raise SystemExit


def run_precision_probe() -> None:
    """末端精定位能力实测：麦轮到底能不能"精细调控"。

    这不是跑个速度看看，是把【闭环走到指定位姿并停住】的残差量出来。
    整套工况按实际会用到的场景选：
      1) 小位移平移（5 / 10 / 20 / 50 mm），四个方向 —— 对中物块用的
      2) 小角度转向（1° / 2° / 5° / 15°）—— 对准工位用的
      3) 平移中锁航向 —— 麦轮相对差速最核心的一条
      4) 绕进料口回转 —— 车头贴住物块转身，差速做不到
      5) 连续微动重复性 —— 同一个 10 mm 指令做 8 次，看散布

    收敛判据用的是【和整局同一套控制律】，不是为探针另写一份，
    否则测出来的数好看但不代表整局能做到。
    """
    trans_field = self_node.getField("translation")
    rot_field = self_node.getField("rotation")

    def place(px, pz, h):
        trans_field.setSFVec3f([px, 0.0325, pz])
        rot_field.setSFRotation([0.0, 1.0, 0.0, -h])
        self_node.resetPhysics()
        for i in range(4):
            commanded_wheel_speeds[i] = 0.0
        globals()["_yaw_integral"] = 0.0
        for _ in range(int(0.3 / (TIME_STEP / 1000.0))):
            command_velocity(0.0, 0.0, 0.0)
            robot.step(TIME_STEP)

    def goto(tx, tz, th, tol_mm=2.0, tol_deg=0.5, budget=6.0):
        """全向精定位：三自由度同时闭环走到 (tx,tz,th) 并停稳。"""
        t0 = robot.getTime()
        settle = 0
        while robot.getTime() - t0 < budget and robot.step(TIME_STEP) != -1:
            x, z, h = current_pose()
            dx, dz = tx - x, tz - z
            dist = math.hypot(dx, dz)
            herr = wrap_rad(th - h)
            if dist * 1000 < tol_mm and abs(math.degrees(herr)) < tol_deg:
                settle += 1
                command_velocity(0.0, 0.0, 0.0)
                if settle > 12:
                    break
                continue
            settle = 0
            bearing = wrap_rad(math.atan2(dz, dx) - h)
            # 末端用比例控制 + 死区补偿。实测死区 8 mm/s，所以最小指令
            # 不能低于它，否则控制器在那儿发一个"发了等于没发"的指令干等。
            # 【死区补偿】：实测最小可动指令是 8 mm/s（令 0.008 实测 0.008，100%）。
            # 比它小的修正指令等于没发，控制器会在那儿干等到超时。
            # 所以剩余误差还没进判据时，速度不许低于 9 mm/s。
            v = clamp(2.2 * dist, 0.0, HOLONOMIC_SPEED_CAP)
            v = max(v, 0.009) if dist * 1000 > tol_mm else 0.0
            command_velocity(v * math.cos(bearing),
                             clamp(3.0 * herr, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED),
                             v * math.sin(bearing))
        for _ in range(20):
            command_velocity(0.0, 0.0, 0.0)
            robot.step(TIME_STEP)
        x, z, h = current_pose()
        return (math.hypot(tx - x, tz - z) * 1000.0,
                math.degrees(wrap_rad(th - h)),
                robot.getTime() - t0)

    print("==== 1) 小位移平移（车头锁定不动）====", flush=True)
    print("     这一列是麦轮的核心能力：差速底盘要平移 10 mm 必须"
          "转个角度走过去再转回来。", flush=True)
    for d_mm in (5, 10, 20, 50):
        for name, ux, uz in (("前", 1, 0), ("后", -1, 0), ("左", 0, 1), ("右", 0, -1)):
            place(0.0, 0.0, 0.0)
            d = d_mm / 1000.0
            err, herr, t = goto(ux * d, uz * d, 0.0)
            print(f"PREC 平移{d_mm:3d}mm {name}  残差 {err:5.2f} mm，"
                  f"航向漂 {herr:+5.2f}°，用时 {t:4.2f} s", flush=True)

    print("==== 2) 小角度转向（车心不动）====", flush=True)
    for deg in (1, 2, 5, 15):
        place(0.0, 0.0, 0.0)
        err, herr, t = goto(0.0, 0.0, math.radians(deg))
        print(f"PREC 转向{deg:3d}°     车心漂 {err:5.2f} mm，"
              f"角度残差 {herr:+5.2f}°，用时 {t:4.2f} s", flush=True)

    print("==== 3) 平移中锁航向：斜着走 200 mm，车头必须一动不动 ====", flush=True)
    place(0.0, 0.0, 0.0)
    err, herr, t = goto(0.141, 0.141, 0.0)
    print(f"PREC 斜走200mm  残差 {err:5.2f} mm，航向漂 {herr:+5.2f}°，"
          f"用时 {t:4.2f} s", flush=True)

    print("==== 4) 绕进料口回转（差速底盘做不到）====", flush=True)
    for deg in (15, 30):
        place(0.0, 0.0, 0.0)
        px, py = 0.19, 0.0          # 进料口在车体系 (0.19, 0)
        th = math.radians(deg)
        # 让 P 点世界坐标不动：新车心 = P − R(θ)·(px,py)
        pw = (0.0 + px, 0.0)
        tx = pw[0] - (math.cos(th) * px - math.sin(th) * py)
        tz = pw[1] - (math.sin(th) * px + math.cos(th) * py)
        err, herr, t = goto(tx, tz, th)
        x, z, h = current_pose()
        drift = math.hypot(x + math.cos(h) * px - pw[0],
                           z + math.sin(h) * px - pw[1]) * 1000.0
        print(f"PREC 绕口转{deg:3d}°  进料口漂移 {drift:5.2f} mm，"
              f"角度残差 {herr:+5.2f}°，用时 {t:4.2f} s", flush=True)

    print("==== 5) 精度极限：把判据一档档收紧，看到哪一档收不住 ====", flush=True)
    print("     前面几节残差都是 1.9 mm / 0.49°，正好卡在判据上 —— 那是"
          "【收敛到判据就停了】，不是能力到头。真正的极限要这样扫。", flush=True)
    for tol, tdeg in ((2.0, 0.50), (1.0, 0.20), (0.5, 0.10), (0.2, 0.05), (0.1, 0.02)):
        place(0.0, 0.0, 0.0)
        e1, h1, t1 = goto(0.0, 0.030, 0.0, tol_mm=tol, tol_deg=tdeg, budget=10.0)
        place(0.0, 0.0, 0.0)
        e2, h2, t2 = goto(0.0, 0.0, math.radians(10.0), tol_mm=tol, tol_deg=tdeg,
                          budget=10.0)
        print(f"PREC 判据{tol:4.1f}mm/{tdeg:4.2f}°  "
              f"横移30mm→残差{e1:5.2f}mm 用时{t1:5.2f}s   "
              f"转10°→残差{h2:+6.3f}° 用时{t2:5.2f}s"
              f"{'   ← 收不住(用满预算)' if max(t1, t2) > 9.5 else ''}", flush=True)

    print("==== 6) 重复性：同一个 10 mm 左移做 8 次 ====", flush=True)
    errs = []
    for _ in range(8):
        place(0.0, 0.0, 0.0)
        err, _h, _t = goto(0.0, 0.010, 0.0)
        errs.append(err)
    mean = sum(errs) / len(errs)
    spread = max(errs) - min(errs)
    print(f"PREC 重复性    残差均值 {mean:.2f} mm，极差 {spread:.2f} mm，"
          f"逐次 {['%.2f' % e for e in errs]}", flush=True)

    command_velocity(0.0, 0.0, 0.0)
    for _ in range(25):
        if robot.step(TIME_STEP) == -1:
            return
    robot.simulationQuit(0)


def run_drive_cal() -> None:
    """麦轮底盘【完整特性辨识】。目的不是"看看能不能动"，是把控制器需要的
    每一个数都量出来，不留一个凭经验估的。

    要回答的问题，以及为什么每个都必须问：

    1) 效率随指令大小怎么变？
       上一轮标定只在单一速度下测，得到"纯平移 84~97%、合成运动 50%"。
       但 50% 这个数【本身不能指导设计】—— 它可能是结构性的（模型就这样，
       只能回避），也可能是需求相关的（超了附着极限才掉，减速或补偿就能救）。
       两者的对策完全相反。所以要扫速度。

    2) 打滑率是多少？
       轮编码器正解出来的速度减去真值 = 打滑。这是麦轮区别于差速底盘的核心：
       差速底盘打滑是异常，麦轮打滑是【工作原理的一部分】（辊子必须沿轴滑）。
       量出来才知道编码器里程计能不能用、误差有多大。

    3) 陀螺仪读数对不对？
       如果对，偏航就能用机载信号闭环，不依赖上帝视角，最终去掉 Supervisor
       时这条控制回路可以原样保留。

    4) 死区在哪？
       指令小到什么程度车就不动了。末端精定位全靠这个数——低于死区的修正指令
       等于没发，控制器会在那儿干等到超时。

    5) 停车滑行多远？
       麦轮沿辊子轴几乎没有阻力，停车靠的是垂直辊子轴那个方向的摩擦。
       横移的滑行距离可能和前进差很多，这直接决定末端减速点。

    6) 绕任意点回转对不对？
       这是麦轮独有的机动（车头贴住物块转身），逆解要验。
    """
    R = WHEEL_RADIUS
    trans_field = self_node.getField("translation")
    rot_field = self_node.getField("rotation")
    # 标定要量的是【物理能给多少】，不是【我自己在软件里限了多少】。
    # 上一版就栽在这儿：测"左转 0.90"时被 MAX_ANGULAR_SPEED=0.60 悄悄砍掉，
    # 0.90 和 0.60 打印出一模一样的数（0.551 / 63.2° / 里程计 0.59），
    # 我却把它读成"偏航效率 61%，高速掉性能"。标定期间把软限幅全放开。
    global MAX_ANGULAR_SPEED, MAX_STRAFE_SPEED, MAX_LINEAR_SPEED
    global MECANUM_STRAFE_CAP, _drive_closed_loop, _yaw_integral
    global HOLONOMIC_SPEED_CAP, _boundary_guard_on
    MAX_ANGULAR_SPEED, MAX_STRAFE_SPEED, MAX_LINEAR_SPEED = 3.0, 1.0, 1.0
    MECANUM_STRAFE_CAP = 1.0
    HOLONOMIC_SPEED_CAP = 10.0
    # 标定自己管边界（每段前 reset_pose 到场地中间），让保护介入会把恒速段
    # 的速度削掉，量出来就不是物理效率了。
    _boundary_guard_on = False
    # 【标定期间必须关闭闭环】，否则量到的是"控制器补偿之后"的结果，
    # 标定就成了自证清白，用它算出来的前馈增益也就没有意义了。
    _drive_closed_loop = False

    def reset_pose(heading: float) -> None:
        """每段测量前把车放回场地中间，并按本段的运动方向摆好车头。

        【这一步是必须的，不是保险措施】。第一版没有它，结果是：三段前进
        累计走了 1.75 m，车顶死在东墙上，之后所有段都是在"被墙卡住"的状态下
        测的 —— 横移测出 0~24%、偏航死区测不出来、被动侧推只有 2.1 mm。
        这些数看上去像"麦轮模型有严重缺陷"，其实全是撞墙。
        场地 3.0 x 2.0 m，墙在 x=±1.5 / z=±1.0，起点取 (-0.7, 0)。

        车头朝向按【本段净位移方向】反算，让位移始终沿世界 +x 走，
        这是场地最长的一维（2.2 m 净空），不会再撞墙。
        """
        trans_field.setSFVec3f([-0.7, 0.0325, 0.0])
        # heading = atan2(R[6], R[0])，绕 +Y 转 -heading 得到该 heading
        rot_field.setSFRotation([0.0, 1.0, 0.0, -heading])
        self_node.resetPhysics()
        for _ in range(3):
            commanded_wheel_speeds[_] = 0.0
        commanded_wheel_speeds[3] = 0.0
        for _ in range(int(0.3 / (TIME_STEP / 1000.0))):
            command_velocity(0.0, 0.0, 0.0)
            robot.step(TIME_STEP)

    def measure(vx, vy, wz, label, dur=2.0, tag="CAL"):
        """发一组恒定指令，返回 (实测前进, 横移, 偏航) 的等效恒速。

        注意 dhd 不能直接除以 dur 当偏航率用于比较位移 —— 车在转的同时
        位移是圆弧，所以位移比较必须用圆弧几何算期望值。
        """
        reset_pose(-math.atan2(vy, vx) if (abs(vx) + abs(vy)) > 1e-6 else 0.0)
        x0, z0, hd0 = current_pose()
        t0 = robot.getTime()
        gyro_sum, odo_sum, n = 0.0, [0.0, 0.0, 0.0], 0
        t_end = t0 + dur
        while robot.getTime() < t_end and robot.step(TIME_STEP) != -1:
            command_velocity(vx, wz, vy)
            gyro_sum += gyro_yaw_rate()
            o = odom_body_velocity()
            for i in range(3):
                odo_sum[i] += o[i]
            n += 1
        x, z, hd = current_pose()
        t = robot.getTime() - t0
        dx, dz = x - x0, z - z0
        fwd = math.cos(hd0) * dx + math.sin(hd0) * dz
        lat = -math.sin(hd0) * dx + math.cos(hd0) * dz
        dhd = wrap_rad(hd - hd0)
        n = max(n, 1)
        gyro = gyro_sum / n
        odo = [v / n for v in odo_sum]
        # 期望位移：车在转弯时走的是圆弧，位移不等于 v*t。
        # 在【初始车体系】里积分恒定车体速度 (vx, vy) 配偏航率 wz：
        #   前 = ∫[vx·cos(wz τ) − vy·sin(wz τ)]dτ = [vx·sin(wzT) − vy·(1−cos(wzT))]/wz
        #   横 = ∫[vx·sin(wz τ) + vy·cos(wz τ)]dτ = [vx·(1−cos(wzT)) + vy·sin(wzT)]/wz
        # 【上一版这两行的 vx / vy 项符号写反了】，后果极严重：纯 vx+wz 的横向
        # 期望值算成了负号，实测 +186 对期望 −190 被打成 −98%，我据此写下
        # "麦轮平移+旋转同时只剩 50%、是模型固有边界"并让控制器全程回避合成运动。
        # 真实值是 91~98%。一个符号错误直接砍掉了麦轮最主要的能力。
        if abs(wz) > 1e-6:
            s, c = math.sin(wz * t), 1.0 - math.cos(wz * t)
            ef = (vx * s - vy * c) / wz
            el = (vx * c + vy * s) / wz
        else:
            ef, el = vx * t, vy * t
        eh = wz * t

        def pct(a, b):
            return f"{a / b * 100:5.0f}%" if abs(b) > 1e-6 else "   --"
        # 方向偏差：实测位移方向 vs 期望位移方向。包络钳位只该让车【变慢】，
        # 不该让它【跑偏】—— 所以钳位的验收指标是这一列，不是百分比。
        dir_txt = ""
        if math.hypot(ef, el) > 1e-4 and math.hypot(fwd, lat) > 1e-4:
            dir_txt = (f" | 方向偏"
                       f"{math.degrees(wrap_rad(math.atan2(lat, fwd) - math.atan2(el, ef))):+5.1f}°")
        print(f"{tag} {label:14s} 令({vx:+.2f},{vy:+.2f},{wz:+.2f})"
              f" 前{fwd * 1000:+7.1f}/{ef * 1000:+7.1f}{pct(fwd, ef)}"
              f" 横{lat * 1000:+7.1f}/{el * 1000:+7.1f}{pct(lat, el)}"
              f" 转{math.degrees(dhd):+6.1f}/{math.degrees(eh):+6.1f}{pct(dhd, eh)}"
              f" | 陀螺{gyro:+.3f} 真值{dhd / t:+.3f}"
              f" | 里程计({odo[0]:+.2f},{odo[1]:+.2f},{odo[2]:+.2f}){dir_txt}",
              flush=True)
        command_velocity(0.0, 0.0, 0.0)
        for _ in range(20):
            robot.step(TIME_STEP)
        eff = (fwd / ef if abs(ef) > 1e-6 else float("nan"),
               lat / el if abs(el) > 1e-6 else float("nan"),
               dhd / eh if abs(eh) > 1e-6 else float("nan"))
        return eff, (fwd, lat, dhd), (odo[0], odo[1], odo[2]), t

    print("==== 1) 效率-速度曲线：效率是结构性的还是需求相关的？ ====", flush=True)
    print("     列含义：实测/期望 百分比。期望值按圆弧几何算，不是简单的 v*t。", flush=True)
    for v in (0.15, 0.30, 0.45):
        measure(v, 0, 0, f"前进{v:.2f}")
    for v in (0.12, 0.25, 0.40):
        measure(0, v, 0, f"左移{v:.2f}")
    for w in (0.30, 0.60, 0.90, 1.30):
        measure(0, 0, w, f"左转{w:.2f}")
    print("     饱和恢复试验：指令超发，实际能不能补回来？", flush=True)
    print("     （若能，说明损失是【指令-实际】的静态增益，前馈就能吃掉；"
          "若不能，说明到了附着极限，只能降速）", flush=True)
    measure(0, 0.55, 0, "左移超发0.55")
    measure(0, 0.75, 0, "左移超发0.75")
    measure(0.60, 0, 0, "前进超发0.60")

    print("==== 2) 合成运动：同一方向比例，三档需求 ====", flush=True)
    print("     若效率随需求下降 -> 附着受限，减速/补偿可救；"
          "若三档都一样低 -> 模型结构性缺陷，只能回避。", flush=True)
    for k in (0.4, 0.7, 1.0):
        measure(0.25 * k, 0, 0.40 * k, f"走+转 x{k:.1f}")
    for k in (0.4, 0.7, 1.0):
        measure(0.15 * k, 0.15 * k, 0.30 * k, f"三轴 x{k:.1f}")
    print("     斜向平移（只有两个轮受力，是麦轮最吃力的纯平移工况）", flush=True)
    measure(0.20, 0.20, 0, "斜前左45")
    measure(0.20, -0.20, 0, "斜前右45")

    print("==== 3) 死区：指令小到多少车就不动了 ====", flush=True)
    print("     末端精定位的分辨率就是这个数：比它小的修正指令等于没发。", flush=True)
    for axis, name in ((0, "前进"), (1, "横移"), (2, "偏航")):
        found = None
        for lvl in (0.008, 0.012, 0.018, 0.026, 0.038, 0.055, 0.080):
            cmd = [0.0, 0.0, 0.0]
            want = lvl * 5.0 if axis == 2 else lvl   # 偏航用 rad/s，量级不同
            cmd[axis] = want
            reset_pose(0.0 if axis != 1 else -math.pi / 2)
            x0, z0, hd0 = current_pose()
            t_end = robot.getTime() + 1.2
            while robot.getTime() < t_end and robot.step(TIME_STEP) != -1:
                command_velocity(cmd[0], cmd[2], cmd[1])
            x, z, hd = current_pose()
            t = 1.2
            command_velocity(0.0, 0.0, 0.0)
            for _ in range(15):
                robot.step(TIME_STEP)
            got = (abs(wrap_rad(hd - hd0)) if axis == 2
                   else math.hypot(x - x0, z - z0)) / t
            if got > 0.40 * abs(want):
                found = want
                print(f"CAL 死区-{name}  指令 {found:.3f} 起动"
                      f"（实测 {got:.3f}，达到指令的 {got / abs(want) * 100:.0f}%）",
                      flush=True)
                break
        if found is None:
            print(f"CAL 死区-{name}  扫到上限仍未有效起动（阈值偏高，需查）",
                  flush=True)

    print("==== 4) 停车滑行：指令归零后还走多远 ====", flush=True)
    for vx, vy, wz, name in ((0.35, 0, 0, "前进0.35"),
                             (0, 0.30, 0, "横移0.30"),
                             (0, 0, 0.60, "偏航0.60")):
        reset_pose(-math.atan2(vy, vx) if (abs(vx) + abs(vy)) > 1e-6 else 0.0)
        t_end = robot.getTime() + 1.5
        while robot.getTime() < t_end and robot.step(TIME_STEP) != -1:
            command_velocity(vx, wz, vy)
        x0, z0, hd0 = current_pose()
        for _ in range(int(1.2 / (TIME_STEP / 1000.0))):
            command_velocity(0.0, 0.0, 0.0)
            robot.step(TIME_STEP)
        x, z, hd = current_pose()
        print(f"CAL 滑行-{name}  位移 {math.hypot(x - x0, z - z0) * 1000:6.1f} mm，"
              f"转过 {math.degrees(abs(wrap_rad(hd - hd0))):5.2f}°"
              f"（末端减速点就按这个数留）", flush=True)

    print("==== 5) 绕任意点回转（麦轮独有：车头贴住物块转身）====", flush=True)
    for px, py, name in ((0.19, 0.0, "绕进料口"), (0.0, 0.16, "绕左侧点")):
        wz = 0.45
        # 绕车体系上一点 P 回转：车心速度 = -ω × r，其中 r 是 P 相对车心
        vx_c, vy_c = wz * py, -wz * px
        reset_pose(0.0)
        x0, z0, hd0 = current_pose()
        px_w0 = x0 + math.cos(hd0) * px - math.sin(hd0) * py
        pz_w0 = z0 + math.sin(hd0) * px + math.cos(hd0) * py
        t_end = robot.getTime() + 2.0
        while robot.getTime() < t_end and robot.step(TIME_STEP) != -1:
            command_velocity(vx_c, wz, vy_c)
        command_velocity(0.0, 0.0, 0.0)
        for _ in range(20):
            robot.step(TIME_STEP)
        x, z, hd = current_pose()
        px_w = x + math.cos(hd) * px - math.sin(hd) * py
        pz_w = z + math.sin(hd) * px + math.cos(hd) * py
        print(f"CAL 回转-{name} 转过 {math.degrees(wrap_rad(hd - hd0)):+6.1f}°，"
              f"回转中心漂移 {math.hypot(px_w - px_w0, pz_w - pz_w0) * 1000:5.1f} mm"
              f"（漂移越小说明逆解越准；这是差速底盘做不到的动作）", flush=True)

    print("==== 6) 闭环开启后的复测：前馈+陀螺闭环到底补回了多少 ====", flush=True)
    _drive_closed_loop = True
    MAX_ANGULAR_SPEED, MAX_STRAFE_SPEED, MAX_LINEAR_SPEED = 1.20, 0.235, 0.50
    MECANUM_STRAFE_CAP = 0.235
    _yaw_integral = 0.0
    for a in ((0.45, 0, 0, "闭环 前进0.45"), (0, 0.22, 0, "闭环 左移0.22"),
              (0, 0, 0.90, "闭环 左转0.90"), (0.25, 0, 0.40, "闭环 走+转"),
              (0.15, 0.15, 0.30, "闭环 三轴"), (0.20, 0.20, 0, "闭环 斜前左45")):
        _yaw_integral = 0.0
        measure(*a)
    print("==== 6b) 平移能力包络实测扫描（开环，量的是物理本身）====", flush=True)
    _drive_closed_loop = False
    MAX_LINEAR_SPEED, MECANUM_STRAFE_CAP, MAX_ANGULAR_SPEED = 1.0, 1.0, 3.0
    print("     不猜形状，直接扫。每格打印 达成率(实测速度/指令速度) 和 方向偏差。", flush=True)
    print("     判据是【方向偏差】：饱和只该让车变慢，一旦方向偏了就说明"
          "两个分量按不同比例被砍，指令方向已经不作数了。", flush=True)
    print(f"     {'':>6s}" + "".join(f"{vy:>16.2f}" for vy in
                                     (0.06, 0.12, 0.18, 0.24)), flush=True)
    for vx in (0.10, 0.20, 0.30, 0.40, 0.50):
        cells = []
        for vy in (0.06, 0.12, 0.18, 0.24):
            _yaw_integral = 0.0
            reset_pose(-math.atan2(vy, vx))
            x0, z0, hd0 = current_pose()
            t0 = robot.getTime()
            t_end = t0 + 1.5
            while robot.getTime() < t_end and robot.step(TIME_STEP) != -1:
                command_velocity(vx, 0.0, vy)
            x, z, hd = current_pose()
            t = robot.getTime() - t0
            dx, dz = x - x0, z - z0
            f = math.cos(hd0) * dx + math.sin(hd0) * dz
            l = -math.sin(hd0) * dx + math.cos(hd0) * dz
            command_velocity(0.0, 0.0, 0.0)
            for _ in range(15):
                robot.step(TIME_STEP)
            got = math.hypot(f, l) / t
            want = math.hypot(vx, vy)
            derr = math.degrees(wrap_rad(math.atan2(l, f) - math.atan2(vy, vx)))
            cells.append(f"{got / want * 100:6.0f}%{derr:+6.1f}°")
        print(f"CAL 扫描 vx={vx:.2f}" + "  ".join(cells), flush=True)

    print("==== 7) 被动侧滑 / 四轮着地（模型体检）====", flush=True)
    _drive_closed_loop = False
    reset_pose(0.0)
    x0, z0, hd0 = current_pose()
    for _ in range(int(0.5 / (TIME_STEP / 1000.0))):
        command_velocity(0.0, 0.0, 0.0)
        self_node.addForce([0, 0, 8.0], False)
        robot.step(TIME_STEP)
    x, z, hd = current_pose()
    print(f"CAL 被动侧推 四轮锁死 + 侧向 8 N × 0.5 s -> "
          f"{math.hypot(x - x0, z - z0) * 1000:.1f} mm"
          f"（真麦轮沿辊子轴阻力很小，纹丝不动说明各向异性没生效）", flush=True)
    zs = [n.getPosition()[1] for n in wheel_nodes if n is not None]
    print(f"CAL 轮心高度 极差 {max(zs) - min(zs) if zs else 0:.5f} m"
          f"（刚性四轮是超静定的，极差过大说明有轮子悬空）", flush=True)
    command_velocity(0.0, 0.0, 0.0)
    for _ in range(25):
        if robot.step(TIME_STEP) == -1:
            return
    robot.simulationQuit(0)


def run_strafe_probe() -> None:
    """麦克纳姆底盘全面标定。这不是"跑一下看看"，是逐条验证物理是否成立。

    麦轮在 Webots 里没有原生节点，只能用【各向异性摩擦 + frictionRotation】近似。
    近似对不对，必须逐项量：
      1) 三个基本自由度的方向和效率
      2) 【合成运动】—— 斜 45° 走、边走边转。这是最容易暴露符号/耦合错误的，
         纯前进纯横移都对、合成起来错的情况很常见
      3) 【被动侧滑】—— 真麦轮不驱动时沿辊子轴几乎无阻力，是它的固有缺点
         （斜坡驻车会溜、被撞会横移）。如果仿真里推不动，说明各向异性没生效
      4) 【超静定】—— 四轮刚性底盘在不平地面上会有轮子悬空，实机麦轮要靠悬挂
    """
    def seg(vx, vy, wz, label, dur=3.0):
        x0, z0, hd0 = current_pose()
        t_end = robot.getTime() + dur
        while robot.getTime() < t_end and robot.step(TIME_STEP) != -1:
            command_velocity(vx, wz, vy)
        x, z, hd = current_pose()
        dx, dz = x - x0, z - z0
        fwd = math.cos(hd0) * dx + math.sin(hd0) * dz
        lat = -math.sin(hd0) * dx + math.cos(hd0) * dz
        dhd = math.degrees(wrap_rad(hd - hd0))
        want_f, want_l, want_h = vx * dur, vy * dur, math.degrees(wz) * dur
        print(f"DRIVE_CAL {label:12s} 令({vx:+.2f},{vy:+.2f},{wz:+.2f}) "
              f"实测 前{fwd*1000:+7.1f} 横{lat*1000:+7.1f} 转{dhd:+6.1f}° | "
              f"期望 前{want_f*1000:+7.1f} 横{want_l*1000:+7.1f} 转{want_h:+6.1f}°",
              flush=True)
        command_velocity(0.0, 0.0, 0.0)
        for _ in range(25):
            robot.step(TIME_STEP)
    print("---- 1) 三个基本自由度 ----", flush=True)
    seg(0.30, 0, 0, "前进"); seg(-0.30, 0, 0, "后退")
    seg(0, 0.20, 0, "左移");  seg(0, -0.20, 0, "右移")
    seg(0, 0, 0.60, "左转");  seg(0, 0, -0.60, "右转")
    print("---- 2) 合成运动（最容易暴露耦合错误）----", flush=True)
    seg(0.20, 0.20, 0, "斜前左45")
    seg(0.20, -0.20, 0, "斜前右45")
    seg(0.25, 0, 0.40, "边走边左转")
    seg(0.15, 0.15, 0.30, "三轴同时")
    print("---- 3) 被动侧滑（不驱动，看外力能不能推动）----", flush=True)
    x0, z0, hd0 = current_pose()
    for _ in range(int(0.5 / (TIME_STEP / 1000.0))):
        command_velocity(0.0, 0.0, 0.0)
        self_node.addForce([0, 0, 8.0], False)   # 沿世界 Z 推 8 N，约 0.22 倍车重
        robot.step(TIME_STEP)
    x, z, hd = current_pose()
    print(f"DRIVE_CAL 被动侧推   四轮锁死 + 侧向 8 N 持续 0.5 s -> "
          f"位移 {math.hypot(x-x0, z-z0)*1000:.1f} mm"
          f"（真麦轮沿辊子轴阻力很小，应该推得动；纹丝不动说明各向异性没生效）",
          flush=True)
    print("---- 4) 四轮着地状态 ----", flush=True)
    zs = [n.getPosition()[1] for n in wheel_nodes if n is not None]
    print(f"DRIVE_CAL 轮心高度  {['%.4f' % v for v in zs]}  "
          f"极差 {max(zs)-min(zs) if zs else 0:.5f} m"
          f"（刚性四轮底盘是超静定的，极差过大说明有轮子悬空）", flush=True)
    command_velocity(0.0, 0.0, 0.0)
    for _ in range(25):
        if robot.step(TIME_STEP) == -1:
            return
    robot.simulationQuit(0)


def run_pickup_probe() -> None:
    """验证物块先被真实拨动，随后完整进入前端入口才被收集。"""
    x, z, heading = current_pose()
    # 诊断开关：DIAG=farblock 把物块放到 0.60 m 外，用来判断"冻结是否与物块
    # 落在收集机构附近有关"。
    initial_forward = 0.60 if os.environ.get("DIAG") == "farblock" else 0.245
    # 【探针要能摆出不同初始姿态】。原来每次都放在正前方、姿态固定，
    # 单跑一次的成败根本说明不了问题 —— 实机上物块的横向偏移和朝向是随机的。
    # 用环境变量注入横向偏移（mm）和绕竖轴的偏航角（度），配合 run_intake_doe.py
    # 就能跑成"每个方案 × 多个姿态"的对比实验。
    lateral0 = float(os.environ.get("PROBE_LATERAL_MM", "0")) / 1000.0
    yaw0 = math.radians(float(os.environ.get("PROBE_YAW_DEG", "0")))
    target_x = x + math.cos(heading) * initial_forward - math.sin(heading) * lateral0
    target_z = z + math.sin(heading) * initial_forward + math.cos(heading) * lateral0
    probe_kind = "yellow" if run_mode == "pickup_probe_yellow" else "red"
    root_children.importMFNodeFromString(
        -1, target_node_text(99, target_x, target_z, probe_kind)
    )
    _n0 = robot.getFromDef("TARGET_99")
    if abs(yaw0) > 1e-6 and _n0 is not None:
        _n0.getField("rotation").setSFRotation([0.0, 1.0, 0.0, heading + yaw0])
    node = robot.getFromDef("TARGET_99")
    initial_position = node.getPosition()
    max_physical_displacement = 0.0
    entered_at = None
    stowed_at = None
    min_servo_angle = float("inf")
    max_servo_angle = float("-inf")
    min_flex_angle = float("inf")
    max_flex_angle = float("-inf")
    return_started_at = None
    next_probe_log = 0.0
    while robot.step(TIME_STEP) != -1:
        now = robot.getTime()
        update_roller_speed()
        sample_torque()
        servo_angle = intake_sensor.getValue()
        if servo_angle == servo_angle:
            min_servo_angle = min(min_servo_angle, servo_angle)
            max_servo_angle = max(max_servo_angle, servo_angle)
        p = node.getPosition()
        max_physical_displacement = max(
            max_physical_displacement,
            math.hypot(p[0] - initial_position[0], p[2] - initial_position[2]),
        )
        forward, lateral = relative_to_robot(node)
        if now >= next_probe_log:
            # 进度文件跟着 0.5 s 的 trace 一起写。之前放在每个控制步（83 Hz）写，
            # Windows 上被实时扫描拖住，控制器阻塞、Webots 干等，仿真时钟直接不走。
            try:
                (PROJECT / "results" / "route_progress.txt").write_text(
                    f"mode={run_mode} t={now:.2f}s\n"
                    f"target_local=({forward:.4f},{lateral:.4f}) y={p[1]:.4f}\n"
                    f"roller_w={_roller_speed:.2f} retries={intake_retries}\n",
                    encoding="utf-8")
            except OSError:
                pass
            rv = self_node.getVelocity()
            tv = node.getVelocity()
            print(f"PICKUP_TRACE t={now:.2f} local=({forward:.4f},{lateral:.4f}) y={p[1]:.4f} "
                  f"roller_rad={intake_sensor.getValue():.2f} "
                  f"robot_v={math.hypot(rv[0], rv[2]):.4f} "
                  f"target_v={math.hypot(tv[0], tv[2]):.4f} "
                  f"w={_roller_speed:.2f} ph={_servo_phase}/{_servo_target:.2f}/{_servo_strokes} "
                  f"{contact_report(node)}", flush=True)
            next_probe_log += 0.25
        radius = target_half_extent(node, probe_kind, current_pose()[2])
        fully_inside = (
            POCKET_REAR + radius <= forward <= POCKET_FRONT - radius
            and abs(lateral) + radius <= POCKET_HALF_WIDTH
            and lifted_off_ground(probe_kind, p[1])
        )
        if now < 1.0:
            command_velocity(0.0, 0.0)
        elif return_started_at is not None:
            command_velocity(float(os.environ.get("PROBE_RETURN_SPEED", "0.0")), 0.0)
        elif now < PROBE_WINDOW_S:
            # 【必须和整局走同一条控制路径】。原来这里直接调 intake_creep，
            # 绕过了 intake_drive 里的对中和退回重对 —— 结果探针里 INTAKE_REALIGN
            # 从来不触发，物块被一路推到横向 -40 mm。用这种探针比方案是不公平的：
            # 它测的是"没有对中的机构"，而整局里是有对中的。
            _c, _y, _s = intake_drive(forward, lateral, probe_kind, p[1], 0.0)
            command_velocity(_c, _y, _s)
        else:
            command_velocity(0.0, 0.0)
        # 【进了口袋】就记一笔，但不能就此收工 —— 之前一到这里就 break，
        # 结果两种前铲高度都"通过"，看不出差别。真正要比的是【最后收到多深】：
        # 物块前脸必须退到闸门线 STOW_GATE_LINE 后面，叶片才落得下来当闸门。
        if fully_inside and entered_at is None:
            entered_at = now
        if stowed_at is None and entered_at is not None and forward + radius <= STOW_GATE_LINE:
            stowed_at = now
        # 进货定义为 0°->180°并保持；180°->0°属于卸货动作，不能在进货探针里强制反扫。
        if stowed_at is not None and _servo_phase == "done" and return_started_at is None:
            return_started_at = now
        if return_started_at is not None:
            servo_at_down = abs(intake_sensor.getValue() - SERVO_DOWN_RAD) <= 0.06
            if servo_at_down and now - return_started_at >= 1.0:
                break
            if now - return_started_at >= SERVO_BACK_S + 4.0:
                break
        if abs(lateral) > 0.20 or forward < -0.20 or forward > 0.45:
            break
        # 一旦已经入仓，就由上面的舵机到位/超时条件接管。不能再让旧的
        # PROBE_WINDOW 截止条件提前结束，否则重载圆柱会在编码器尚未到 180°时
        # 被误判失败。
        if return_started_at is None and now >= PROBE_WINDOW_S + 1.0:
            break
    command_velocity(0.0, 0.0)
    final_height = node.getPosition()[1]
    final_forward, final_lateral = relative_to_robot(node)
    final_radius = target_half_extent(node, probe_kind, current_pose()[2])
    final_stowed = (
        POCKET_REAR + final_radius <= final_forward <= POCKET_FRONT - final_radius
        and abs(final_lateral) + final_radius <= POCKET_HALF_WIDTH
        and final_forward + final_radius <= STOW_GATE_LINE
        and lifted_off_ground(probe_kind, final_height)
    )
    passed = (
        entered_at is not None
        and stowed_at is not None
        and final_stowed
        and return_started_at is not None
        and abs(intake_sensor.getValue() - SERVO_DOWN_RAD) <= 0.06
        # 一个物块只能用一次 0°->180° 进货行程，不能靠反复摆动碰运气。
        and _servo_strokes == 1
        # 世界模型把外部 0°/180° 映射成 +pi/2/-pi/2；这个区间正好是下半平面。
        and min_servo_angle >= SERVO_DOWN_RAD - 0.06
        and min_servo_angle <= SERVO_DOWN_RAD + 0.06
        and max_servo_angle <= SERVO_HOME_RAD + 0.06
        and max_physical_displacement > 0.003
        # 物块必须真的被抬离地面，而不是仍然趴在地上被"算作"收集。
        and lifted_off_ground(probe_kind, final_height)
    )
    radius = target_half_extent(node, probe_kind, current_pose()[2])
    print(
        "PICKUP_PROBE "
        f"passed={int(passed)} entered_at_s={entered_at} "
        f"stowed_at_s={stowed_at} stow_gap_mm={(final_forward + radius - STOW_GATE_LINE) * 1000:.1f} "
        f"strokes={_servo_strokes} servo_range_rad=({min_servo_angle:.3f},{max_servo_angle:.3f}) "
        f"physical_displacement_m={max_physical_displacement:.6f} final_height_m={final_height:.6f} "
        f"final_local=({final_forward:.6f},{final_lateral:.6f}) ",
        flush=True,
    )
    print(torque_report(), flush=True)
    if passed:
        p = node.getPosition()
        node.getField("translation").setSFVec3f([p[0], -0.20, p[2]])
        node.resetPhysics()
    for _ in range(25):
        if robot.step(TIME_STEP) == -1:
            return
    robot.simulationQuit(0 if passed else 1)


if run_mode == "precision":
    run_precision_probe()
    raise SystemExit
if run_mode == "drivecal":
    run_drive_cal()
    raise SystemExit
if run_mode == "strafe_probe":
    run_strafe_probe()
if run_mode in ("pickup_probe", "pickup_probe_yellow"):
    run_pickup_probe()
    raise SystemExit


def run_rear_contact_probe() -> None:
    """验证车尾只能物理推动目标，不能越过或触发收集。"""
    x, z, heading = current_pose()
    initial_forward = -0.245
    target_x = x + math.cos(heading) * initial_forward
    target_z = z + math.sin(heading) * initial_forward
    root_children.importMFNodeFromString(
        -1, target_node_text(98, target_x, target_z, "red")
    )
    node = robot.getFromDef("TARGET_98")
    initial_target = node.getPosition()
    initial_robot = self_node.getPosition()
    max_target_displacement = 0.0
    crossed_under_body = False
    min_target_height = initial_target[1]
    while robot.step(TIME_STEP) != -1:
        now = robot.getTime()
        p = node.getPosition()
        forward, lateral = relative_to_robot(node)
        max_target_displacement = max(
            max_target_displacement,
            math.hypot(p[0] - initial_target[0], p[2] - initial_target[2]),
        )
        min_target_height = min(min_target_height, p[1])
        if -0.19 < forward < 0.10 and abs(lateral) < 0.11:
            crossed_under_body = True
        if now < 1.0:
            command_velocity(0.0, 0.0)
        elif now < 6.0:
            command_velocity(-0.045, 0.0)
        else:
            command_velocity(0.0, 0.0)
            break
    robot_motion = math.hypot(
        self_node.getPosition()[0] - initial_robot[0],
        self_node.getPosition()[2] - initial_robot[2],
    )
    passed = (
        max_target_displacement > 0.003
        and robot_motion > 0.05
        and not crossed_under_body
        and min_target_height > 0.008
    )
    print(
        "REAR_CONTACT_PROBE "
        f"passed={int(passed)} target_displacement_m={max_target_displacement:.6f} "
        f"robot_motion_m={robot_motion:.6f} crossed_under_body={int(crossed_under_body)} "
        f"minimum_target_height_m={min_target_height:.6f} "
        f"final_local=({forward:.6f},{lateral:.6f})",
        flush=True,
    )
    print(torque_report(), flush=True)
    for _ in range(25):
        if robot.step(TIME_STEP) == -1:
            return
    robot.simulationQuit(0 if passed else 1)


if run_mode == "rear_probe":
    run_rear_contact_probe()
    raise SystemExit


def run_side_contact_probe() -> None:
    """验证侧板擦碰会推动目标，但不会让目标穿过车身或被收集。"""
    x, z, heading = current_pose()
    # 横向 100 mm 明显在 90 mm 入口之外，但仍落在 220 mm 车厢前角的碰撞范围内。
    forward0, lateral0 = 0.220, 0.100
    target_x = x + math.cos(heading) * forward0 - math.sin(heading) * lateral0
    target_z = z + math.sin(heading) * forward0 + math.cos(heading) * lateral0
    root_children.importMFNodeFromString(
        -1, target_node_text(97, target_x, target_z, "red")
    )
    node = robot.getFromDef("TARGET_97")
    initial_target = node.getPosition()
    max_target_displacement = 0.0
    penetrated_body = False
    while robot.step(TIME_STEP) != -1:
        now = robot.getTime()
        p = node.getPosition()
        forward, lateral = relative_to_robot(node)
        max_target_displacement = max(
            max_target_displacement,
            math.hypot(p[0] - initial_target[0], p[2] - initial_target[2]),
        )
        if -0.19 < forward < 0.095 and abs(lateral) < 0.11:
            penetrated_body = True
        if now < 1.0:
            command_velocity(0.0, 0.0)
        elif now < 5.0:
            command_velocity(0.045, 0.0)
        else:
            command_velocity(0.0, 0.0)
            break
    passed = max_target_displacement > 0.003 and not penetrated_body
    print(
        "SIDE_CONTACT_PROBE "
        f"passed={int(passed)} target_displacement_m={max_target_displacement:.6f} "
        f"penetrated_body={int(penetrated_body)} "
        f"final_local=({forward:.6f},{lateral:.6f})",
        flush=True,
    )
    print(torque_report(), flush=True)
    for _ in range(25):
        if robot.step(TIME_STEP) == -1:
            return
    robot.simulationQuit(0 if passed else 1)


if run_mode == "side_probe":
    run_side_contact_probe()
    raise SystemExit


def run_unload_probe() -> None:
    """仓内放三个实体物块，验证推板真实推出，且物块之间会互相碰撞挤压。

    故意把两个物块并排放在同一深度：如果推板是真实刚体，它们会互相干涉、
    先后错开出仓；如果还是旧的瞬移推板，就会同时被弹开。
    """
    x, z, heading = current_pose()
    c, s = math.cos(heading), math.sin(heading)
    probe_nodes = []
    layout = ((95, -0.12, 0.000, "red"), (96, -0.06, -0.022, "red"), (94, -0.06, 0.022, "yellow"))
    for ident, local_x, lateral, kind in layout:
        px = x + c * local_x - s * lateral
        pz = z + s * local_x + c * lateral
        root_children.importMFNodeFromString(-1, target_node_text(ident, px, pz, kind))
        probe_nodes.append(robot.getFromDef(f"TARGET_{ident}"))
    initial = [relative_to_robot(node)[0] for node in probe_nodes]
    max_speed = 0.0
    contact_seen = False
    servo_clear()   # 卸料：叶片必须抬起让开车头，否则推板把物块顶在叶片上
    while robot.step(TIME_STEP) != -1:
        now = robot.getTime()
        command_velocity(0.0, 0.0)
        if now >= 1.0:
            pusher_motor.setPosition(PUSHER_STROKE)
        for node in probe_nodes:
            v = node.getVelocity()[:3]
            max_speed = max(max_speed, math.hypot(v[0], v[2]))
        # 两个并排物块的间距变化说明它们真的互相顶到了。
        gap = math.dist(probe_nodes[1].getPosition(), probe_nodes[2].getPosition())
        if abs(gap - 0.044) > 0.004:
            contact_seen = True
        if now >= 13.0:
            break
    current = [relative_to_robot(node)[0] for node in probe_nodes]
    progress = [value - start for value, start in zip(current, initial)]
    plate = pusher_sensor.getValue()
    # 这个体检判的是【物理是否真实】，不是【卸料是否顺利】。
    # 真实接触下物块本来就会互相挤、会排队、会卡住；强行要求"三个都整齐推出"
    # 等于在鼓励回到力场那一套。所以判据只有三条：推板真的动了、物块真的被推动了、
    # 没有出现非物理的高速抛射（旧的瞬移推板会到几 m/s）。
    # 卡料与否单独报告，交给机构设计判断。
    passed = plate > 0.05 and min(progress) > 0.05 and max_speed < 1.5
    laterals = [abs(relative_to_robot(n)[1]) for n in probe_nodes]
    jammed = plate < PUSHER_STROKE * 0.9 and max(laterals) > 0.025
    layout_txt = " | ".join(
        f"{ident}:({relative_to_robot(n)[0]:+.4f},{relative_to_robot(n)[1]:+.4f},y={n.getPosition()[1]:.4f})"
        for (ident, *_), n in zip(layout, probe_nodes)
    )
    print(
        f"UNLOAD_PROBE passed={int(passed)} plate_m={plate:.4f} progress_m={progress} "
        f"max_target_speed={max_speed:.3f} mutual_contact={int(contact_seen)} jammed={int(jammed)}",
        flush=True,
    )
    print(f"UNLOAD_LAYOUT {layout_txt}", flush=True)
    # 必须再走几个仿真步，Webots 才会把控制器 stdout 管道刷出来；
    # 少了这一段，整条 UNLOAD_PROBE 结果行会被直接丢掉（排查过一轮才发现）。
    for _ in range(25):
        if robot.step(TIME_STEP) == -1:
            return
    robot.simulationQuit(0 if passed else 1)


if run_mode == "unload_probe":
    run_unload_probe()
    raise SystemExit


def scan_capture_zone(x: float, z: float, heading: float) -> None:
    """物块整体越过拨轮后的光电线才计数；物块仍作为实体留在仓内。"""
    c, s = math.cos(heading), math.sin(heading)
    for ident in sorted(set(target_nodes) - captured):
        node = target_nodes[ident]
        p = node.getPosition()
        dx, dz = p[0] - x, p[2] - z
        forward = c * dx + s * dz
        lateral = -s * dx + c * dz
        radius = target_half_extent(node, targets_by_id[ident].kind, heading)
        inside = (
            POCKET_REAR + radius <= forward <= POCKET_FRONT - radius
            and abs(lateral) + radius <= POCKET_HALF_WIDTH
            and lifted_off_ground(targets_by_id[ident].kind, p[1])
        )
        if not inside:
            continue
        captured.add(ident)
        onboard.add(ident)
        print(f"PHYSICAL_PICKUP target={ident} retained_in_storage y={p[1]:.4f}", flush=True)


def update_unload_actuator(event_kind: str) -> None:
    """卸料：拨轮反转让开出口，线性电机推板真实推出；控制器只统计，不施力。

    原实现除了瞬移推板，还给每个物块加了一个指向 5x2 网格槽位的 PD 弹簧，
    等于用看不见的手把物块摆整齐。删掉之后物块会互相顶、会翻滚、会堆在一起——
    这才是真实卸料的样子，也才有资格用来评价"卸料是否成功"。
    """
    if event_kind in ("unload", "depot_exit"):
        # 【退出时推板要保持伸出】。推板行程 200 mm 够不到车厢最前面 65 mm
        # （你们数值表自己标了这一条），所以卸货结束时还有物块留在取料口。
        # 车一倒车就把它们捎走了 —— 实测三块里有两块被拖出目标区 280 mm。
        # 让推板在 depot_exit 期间保持伸出当挡块，车从物块底下退出去，物块留在原地。
        # 这是纯控制时序，不用改机构。
        released.update(onboard)
        pusher_motor.setPosition(PUSHER_STROKE)
        for ident in sorted(onboard):
            if ident in delivered:
                continue
            p = target_nodes[ident].getPosition()
            radius = 0.015 if targets_by_id[ident].kind == "yellow" else 0.0125 * math.sqrt(2.0)
            if (ZONE_X_MIN + radius <= p[0] <= ZONE_X_MAX - radius
                    and ZONE_Z_MIN + radius <= p[2] <= ZONE_Z_MAX - radius):
                delivered.add(ident)
                print(f"PHYSICAL_DELIVERY target={ident} entirely_inside_zone", flush=True)
    elif event_kind == "finish":
        pusher_motor.setPosition(0.0)
    else:
        pusher_motor.setPosition(0.0)


def abandon_target(reason: str) -> None:
    """【单个物块失败不再杀整局】—— 记一笔、放弃这一个、跳到下一个继续跑。

    这一条是被反复要求了很多次的：硬闸口是 600 s。
    但之前每一个机构层面的失败（卡在取料口、推土、抬不起来）都直接调 fail()，
    而 fail() 会 simulationQuit —— 于是整局在 32 秒就结束了，
    600 s 的预算根本没机会生效。日志里看到的"跑一会儿就停"全是这个，
    不是时间闸口设小了，是我在第一个机构故障处就把仿真掐了。

    正确的语义：
      * 单个物块收不进去 = 这一次尝试失败，放弃它，去下一个。整局继续。
      * 只有【车翻了 / 车飞了 / 600 s 预算用完】才是整局失败。
    副产品是一个有用的自恢复：取料口被堵住时，车会把剩下的目标跑完、
    然后去卸货 —— 推板会把堵在口上的那个一起推出去，回来就通了。

    实现：把当前物块的整条事件链（intake_approach → pickup → pickup_retreat）
    一次跳过，从 pickup_retreat 之后接着走。
    """
    global event_index, event_started, _intake_tracking, _sweep_since, _stow_since
    command_velocity(0.0, 0.0)
    runtime_violations.append(reason)
    abandoned.append(reason)
    print(f"TARGET_ABANDONED t={robot.getTime():.2f} {reason} "
          f"(放弃这一个，整局继续；已放弃 {len(abandoned)} 个)", flush=True)
    # 【跳多少要看是哪一类失败】。
    # 进料链上的失败（intake_approach / pickup / turn_to_intake）= 这个物块不要了，
    # 整条链一起跳过，找到下一个 pickup_retreat 从它之后接着走。
    # 但【赶路事件超时】不是"这个物块不行"，是车卡住了 —— 这时只该跳过这一个
    # 事件继续走。第一版没区分，一个 move 超时就把整条目标链吞掉，
    # 结果连着两个 move 各等 45 s，整局白跑 90 s。
    cur = events[event_index].kind if event_index < len(events) else "end"
    if cur in ("intake_approach", "pickup", "turn_to_intake"):
        idx = event_index
        while idx < len(events) and events[idx].kind != "pickup_retreat":
            idx += 1
        event_index = min(idx + 1, len(events))
    else:
        event_index = min(event_index + 1, len(events))
    event_started = robot.getTime()
    _intake_tracking = False
    _sweep_since = None
    _stow_since = None
    reset_servo()
    for _ in range(int(0.4 / (TIME_STEP / 1000.0))):
        command_velocity(0.0, 0.0)
        robot.step(TIME_STEP)


def fail(reason: str) -> None:
    """整局失败。只有【车翻了 / 车飞了 / 600 s 预算用完】才走这里。"""
    command_velocity(0.0, 0.0)
    runtime_violations.append(reason)
    x, z, heading = current_pose()
    event_kind = events[event_index].kind if event_index < len(events) else "end"
    report = (
        f"algorithm={algorithm}\nseed={seed}\ntime={robot.getTime():.6f}\n"
        f"event_index={event_index}\n"
        f"event={event_kind}\nposition=({x:.6f},{z:.6f})\n"
        f"height={self_node.getPosition()[1]:.6f}\n"
        f"upright_cos={upright_cosine():.6f}\n"
        f"heading_deg={math.degrees(heading):.3f}\n"
        f"captured={len(captured)}/{target_count}\nreason={reason}\n"
    )
    print(f"PHYSICS_FAILURE t={robot.getTime():.6f} {reason} "
          f"y={self_node.getPosition()[1]:.6f} "
          f"upright={upright_cosine():.6f}", flush=True)
    try:
        failure_name = f"webots_physics_failure_{int(robot.getTime() * 1000):09d}.txt"
        (PROJECT / "results" / failure_name).write_text(
            report, encoding="utf-8"
        )
    except OSError as exc:
        print(f"PHYSICS_REPORT_WRITE_FAILED {exc}")
    print(torque_report(), flush=True)
    # 【这里以前直接 simulationQuit，是个坑】：Webots 把控制器 stdout 走管道给
    # 父进程，立刻退出的话最后几行还在缓冲区里就没了。日志看起来就是
    # "跑到一半突然 Terminating，什么原因都没有" —— 我自己被这个骗过一次。
    # finish() 早就留了 25 步刷新，fail() 一直漏了。
    for _ in range(25):
        if robot.step(TIME_STEP) == -1:
            return
    robot.simulationQuit(1)


def finish() -> None:
    global next_status_time
    command_velocity(0.0, 0.0)
    zone_x_min, zone_x_max = -1.50, -1.20
    zone_z_min, zone_z_max = -1.00, -0.80
    inside_zone: set[int] = set()
    for ident, node in target_nodes.items():
        p = node.getPosition()
        radius = 0.015 if targets_by_id[ident].kind == "yellow" else 0.0125 * math.sqrt(2.0)
        ok = (zone_x_min + radius - 0.004 <= p[0] <= zone_x_max - radius + 0.004
              and zone_z_min + radius - 0.004 <= p[2] <= zone_z_max - radius + 0.004)
        if ok:
            inside_zone.add(ident)
        # 【结算时逐个打印】。之前只在卸料瞬间打 UNLOAD_POSITION，
        # 结果出现"卸料时三个坐标都在区内、结算却只算 2 个"的情况，
        # 完全看不出是谁、差在哪个方向 —— 退场时前铲从物块底下抽出来会带走一点。
        dx_out = max(zone_x_min + radius - 0.004 - p[0], p[0] - (zone_x_max - radius + 0.004))
        dz_out = max(zone_z_min + radius - 0.004 - p[2], p[2] - (zone_z_max - radius + 0.004))
        print(f"ZONE_CHECK target={ident} kind={targets_by_id[ident].kind} "
              f"final=({p[0]:.4f},{p[1]:.4f},{p[2]:.4f}) "
              f"{'在区内' if ok else '出区'} 越界 x={dx_out * 1000:+.1f}mm "
              f"z={dz_out * 1000:+.1f}mm", flush=True)
    success = (
        len(captured) == target_count
        and len(inside_zone) == target_count
        and not runtime_violations
    )
    out_file = PROJECT / "webots_physics_runs_v2.csv"
    new_file = not out_file.exists()
    try:
        with out_file.open("a", newline="", encoding="utf-8-sig") as handle:
            writer = csv.writer(handle)
            if new_file:
                writer.writerow(
                    [
                        "algorithm", "seed", "targets", "capacity", "row_pitch_m",
                        "captured", "delivered", "success", "physics_time_s", "actual_distance_m",
                        "planned_time_s", "planned_distance_m", "violations",
                    ]
                )
            writer.writerow(
                [
                    algorithm, seed, target_count, capacity, row_pitch,
                    len(captured), len(delivered), int(success), f"{robot.getTime():.3f}",
                    f"{actual_distance:.3f}", f"{planned.time_s:.3f}",
                    f"{planned.distance_m:.3f}", ";".join(runtime_violations),
                ]
            )
    except OSError as exc:
        print(f"PHYSICS_RESULT_WRITE_FAILED {exc}", flush=True)
    print(
        f"PHYSICS_RESULT captured={len(captured)}/{target_count} delivered={len(delivered)}/{target_count} "
        f"inside_zone={len(inside_zone)}/{target_count} "
        f"stow_timeout={len(stow_timeouts)} "
        f"success={int(success)} distance={actual_distance:.2f}m time={robot.getTime():.1f}s",
        flush=True,
    )
    print(torque_report(), flush=True)
    # 没进区的物块，报告它差多少 —— 差 2 cm 和差 30 cm 是完全不同的问题。
    for ident, node in sorted(target_nodes.items()):
        if ident in inside_zone:
            continue
        p = node.getPosition()
        dx = max(zone_x_min - p[0], 0.0, p[0] - zone_x_max)
        dz = max(zone_z_min - p[2], 0.0, p[2] - zone_z_max)
        print(f"MISS target={ident} world=({p[0]:.4f},{p[1]:.4f},{p[2]:.4f}) "
              f"gap_x={dx*1000:.1f}mm gap_z={dz*1000:.1f}mm", flush=True)
    # 让 stdout/CSV 有足够仿真步完成刷新，再请求退出。
    # 只留 1 步不够：实测整局跑完后 PHYSICS_RESULT 那一行会被管道丢掉，
    # 只有 CSV 里留下了记录，日志里什么都看不到。
    next_status_time = float("inf")
    for _ in range(25):
        if robot.step(TIME_STEP) == -1:
            return
    robot.simulationQuit(0 if success else 1)


while robot.step(TIME_STEP) != -1:
    now = robot.getTime()
    position = self_node.getPosition()
    actual_distance += math.hypot(
        position[0] - last_position[0], position[2] - last_position[2]
    )
    last_position = position
    x, z, heading = current_pose()

    if now >= next_status_time:
        intake_detail = ""
        if event_index < len(events) and events[event_index].kind == "intake_approach":
            following = events[event_index + 1] if event_index + 1 < len(events) else None
            if following is not None and following.kind == "pickup":
                probe_target = target_nodes[following.target_id]
                local_forward, local_lateral = relative_to_robot(probe_target)
                target_velocity = probe_target.getVelocity()
                intake_detail = (
                    f" intake_target={following.target_id} "
                    f"local=({local_forward:.4f},{local_lateral:.4f}) "
                    f"target_v=({target_velocity[0]:.3f},{target_velocity[2]:.3f}) "
                    f"servo={intake_sensor.getValue():.2f}/{_servo_phase}/{_servo_strokes} "
                    f"{contact_report(probe_target)}"
                )
        navigation_detail = ""
        if 0 < event_index < len(events):
            status_event = events[event_index]
            status_previous = events[event_index - 1]
            status_distance = math.hypot(
                status_event.position[0] - x,
                status_event.position[1] - z,
            )
            status_heading_error = wrap_rad(math.radians(status_event.heading_deg) - heading)
            navigation_detail = (
                f" goal=({status_event.position[0]:.4f},{status_event.position[1]:.4f},"
                f"{status_event.heading_deg:.1f}deg) rem={status_distance:.4f} "
                f"herr={math.degrees(status_heading_error):.1f} "
                f"cmd_w=({','.join(f'{v:.1f}' for v in commanded_wheel_speeds)})"
            )
        print(
            f"PHYSICS_STATUS t={now:.2f} x={x:.4f} y={position[1]:.4f} "
            f"z={z:.4f} heading={math.degrees(heading):.2f} "
            f"upright={upright_cosine():.5f} pusher={pusher_sensor.getValue():.3f} event={event_index} "
            f"kind={(events[event_index].kind if event_index < len(events) else 'end')}"
            f"{intake_detail}{navigation_detail}",
            flush=True,
        )
        next_status_time += 2.0
        # 同步写一份实时进度到文件。Webots 的 stdout 要等整局跑完才落盘
        # （中文路径下没法让 cmd 边跑边重定向），长跑时看不到进度很被动。
        try:
            (PROJECT / "route_heartbeat.txt").write_text(
                f"t={now:.1f}s  event={event_index}/{len(events)} kind="
                f"{(events[event_index].kind if event_index < len(events) else 'end')}\n"
                f"captured={len(captured)}/{target_count} delivered={len(delivered)}/{target_count}\n"
                f"pos=({x:.3f},{z:.3f}) heading={math.degrees(heading):.1f}\n"
                f"algorithm={algorithm} seed={seed}\n",
                encoding="utf-8")
        except OSError:
            pass

    if upright_cosine() < math.cos(math.radians(15.0)):
        fail(f"robot_tipped_upright_cos={upright_cosine():.4f}")
        break
    if not 0.015 <= position[1] <= 0.090:
        fail(f"robot_height_out_of_range_y={position[1]:.4f}")
        break

    if now < SETTLE_TIME:
        command_velocity(0.0, 0.0)
        continue

    update_roller_speed()
    sample_torque()
    _kind_now = events[event_index].kind if event_index < len(events) else "end"
    # 舵机三个用途，在这里分派；摆动循环本身由 intake_creep() 逐步推进。
    #   进货（intake_approach/pickup）-> 摆动，这里不动
    #   卸货 -> 叶片抬起让路，否则推板把物块顶在叶片上
    #   其余（行驶、转向、去目标区）-> 闸门落下，挡住取料口
    # 最后这一条是针对实测最主要的丢件方式：收完一个去下一个的路上，
    # 物块从敞开的车头滚出来（三个跑掉两个）。
    if _kind_now in ("unload", "depot_exit"):
        # depot_exit 也要保持叶片抬起。上一版退出时闸门落回 2.5 mm，
        # 正好刮在刚卸下的物块上，把三个都从目标区里拖出来 200 mm
        # （实测卸货落点 z=-0.75，退出后跑到 z=-0.53）。
        servo_clear()
    elif _kind_now not in ("intake_approach", "pickup"):
        servo_gate()
    # 只观测，不施力：仓内约束、卸料导向、进料牵引三处力场已全部删除。
    scan_capture_zone(x, z, heading)

    if event_index >= len(events):
        finish()
        break

    previous = events[event_index - 1]
    event = events[event_index]
    update_unload_actuator(event.kind)
    target_x, target_z = event.position
    dx, dz = target_x - x, target_z - z
    distance = math.hypot(dx, dz)
    target_heading = math.radians(event.heading_deg)
    heading_error = wrap_rad(target_heading - heading)
    planned_heading_delta = wrap_rad(
        math.radians(event.heading_deg - previous.heading_deg)
    )
    # 精确 180° 位于 +pi/-pi 分支切口；固定采用规划事件本身的转向符号，
    # 避免姿态测量的微小噪声令左右轮命令来回翻转。
    if (
        abs(planned_heading_delta) > math.radians(179.0)
        and abs(heading_error) > math.radians(170.0)
    ):
        heading_error = math.copysign(abs(heading_error), planned_heading_delta)
    planned_translation = math.hypot(
        event.position[0] - previous.position[0],
        event.position[1] - previous.position[1],
    )
    planned_turn = abs(planned_heading_delta)
    intake_target_id = None
    if event.kind == "intake_approach" and event_index + 1 < len(events):
        candidate = events[event_index + 1]
        if candidate.kind == "pickup":
            intake_target_id = candidate.target_id

    reached = False
    if planned_translation > 1e-5:
        forward_x, forward_z = math.cos(target_heading), math.sin(target_heading)
        signed_remaining = dx * forward_x + dz * forward_z
        direction = 1.0 if signed_remaining >= 0.0 else -1.0
        bearing = math.atan2(dz, dx)
        desired_heading = bearing if direction > 0 else wrap_rad(bearing + math.pi)
        steer_error = wrap_rad(desired_heading - heading)
        if intake_target_id is not None and intake_target_id in captured:
            # 【收纳段】已经在口袋里，但还不能走：叶片要落下来当闸门，
            # 物块得先退到闸门线后面，否则闸门直接压在它身上。
            #
            # 这一段【必须复用 intake_creep()】，不能另写一套。
            # 我第一版在这里写成"车停住 + 直接调 servo_intake_cycle"，结果
            # 单项探针能把红块收到 0.1196，整局却死在 0.1422 一动不动 ——
            # 差别不在机构，在于这里少了 intake_creep 的分段送料和啮合判据。
            # 教训：同一个物理动作只能有一份控制逻辑。
            if _stow_since is None:
                _stow_since = now
                globals()["_stow_best_tf"] = None
                globals()["_stow_gain_t"] = now
                globals()["_stow_anchor"] = (x, z)
                reset_intake_shot()
            node = target_nodes.get(intake_target_id)
            stowed = True
            tf = half = 0.0
            if node is not None:
                tf, _tl = relative_to_robot(node)
                half = target_half_extent(node, targets_by_id[intake_target_id].kind, heading)
                stowed = tf + half <= STOW_GATE_LINE
            # 【收纳段的三条硬停条件】。这一段原来只有"等 30 秒超时"一条，
            # 而超时期间每一步都在发 20 mm/s 的前爬指令 —— 物块卡在前铲上
            # 跟着车一起走，tf 永远不变，判据永远不满足，于是这 30 秒车
            # 实打实往前爬了 600 mm，一路顶到墙上。整局里"识别到物块之后
            # 就慢慢漂移"看到的就是这个。
            #   A) 没进展就停：tf 在 1.5 s 内没往里走够 1 mm，说明这一扫已经
            #      到头了，再顶下去只会推土，立刻停。
            #   B) 位移上限：收纳段总共不许再往前走过 INTAKE_STOW_ADVANCE_MAX。
            #      这是【结构性】的兜底 —— 就算判据 A 哪天又写漏了，也漂不出去。
            #   C) 原来的 30 s 计时保留做最后一道。
            stall = False
            if _stow_best_tf is None or tf < _stow_best_tf - 0.001:
                globals()["_stow_best_tf"] = tf
                globals()["_stow_gain_t"] = now
            elif _servo_phase == "done" and now - _stow_gain_t > INTAKE_STOW_STALL_S:
                stall = True
            advanced = math.hypot(x - _stow_anchor[0], z - _stow_anchor[1])
            if stowed:
                reached = True
            elif stall or advanced > INTAKE_STOW_ADVANCE_MAX \
                    or now - _stow_since > STOW_TIMEOUT_S:
                # reached=True 之后还要等 settle 才换事件，这几十步会重复进来，
                # 所以只在第一次记一笔（上一版刷了十行同样的 STOW_TIMEOUT）。
                if intake_target_id not in stow_timeouts:
                    stow_timeouts.append(intake_target_id)
                    why = ("无进展" if stall
                           else "位移超限" if advanced > INTAKE_STOW_ADVANCE_MAX
                           else "计时超时")
                    print(f"STOW_TIMEOUT target={intake_target_id} forward={tf:.4f} "
                          f"gap={(tf + half - STOW_GATE_LINE) * 1000:.1f}mm "
                          f"原因={why} 收纳段已前进{advanced * 1000:.0f}mm "
                          f"耗时{now - _stow_since:.1f}s "
                          f"(物块留在取料口，下一个物块会被它顶住)", flush=True)
                    # 【直接问物理引擎"它顶着什么"】。
                    # 物块每次都停在 forward=0.1375±0.003，而叶片形式、斜面倾角、
                    # 前铲摩擦、地面摩擦、起扫时机、车体动力学、底盘闭环
                    # 七个互相独立的变量全部零响应 —— 这不是"力差一点"的特征
                    # （那会有渐变响应），是【硬几何阻挡】。与其继续猜，
                    # 不如把接触点连同"对面是谁"一起打出来。
                    if node is not None:
                        try:
                            pts = node.getContactPoints(True)
                            print(f"STOW_CONTACTS n={len(pts)}", flush=True)
                            for cp in pts[:8]:
                                px, py, pz = cp.point
                                dxr, dzr = px - x, pz - z
                                f_ = math.cos(heading) * dxr + math.sin(heading) * dzr
                                l_ = -math.sin(heading) * dxr + math.cos(heading) * dzr
                                # Webots 的 ContactPoint 给的是 node_id，不是 node。
                                # 第一版写成 cp.node，异常被内层 try 吞掉，
                                # 六个接触点全打成"对面=?" —— 等于白测。
                                other = "?"
                                try:
                                    o = robot.getFromId(cp.node_id)
                                    if o is None:
                                        other = "地面/静态体"
                                    else:
                                        nf = o.getField("name")
                                        other = (nf.getSFString() if nf
                                                 else f"id={cp.node_id}")
                                except Exception as e2:
                                    other = f"读不到({e2})"
                                print(f"   接触点 车体系(前{f_ * 1000:+7.1f} "
                                      f"横{l_ * 1000:+7.1f} 高{py * 1000:6.1f}) mm "
                                      f"对面={other}", flush=True)
                        except Exception as exc:
                            print(f"STOW_CONTACTS 读取失败 {exc}", flush=True)
                reached = True
            else:
                # 【收纳段改用动力学动作】。原来这里是 20 mm/s 慢爬 ——
                # 物块卡在铲子上会跟着车一起走，慢爬永远推不进去，只是把整台车
                # 往前挪（就是那 600 mm 漂移）。
                # 现在换成"猛前冲 + 缓收"：靠整车加速度产生的惯性力把物块甩进仓，
                # 需要 a > 4.63 m/s²，而慢爬那条路的加速度只有 1.95 m/s²。
                sx, sy, sacc, busy = intake_dynamic_shot(now)
                if busy:
                    command_velocity(sx, clamp(2.0 * _tl, -0.12, 0.12), sy, sacc)
                else:
                    command_velocity(intake_creep(tf), clamp(2.0 * _tl, -0.12, 0.12))
            if reached:
                command_velocity(0.0, 0.0)
                reset_intake_shot()
        elif intake_target_id is not None:
            target_forward, target_lateral = relative_to_robot(target_nodes[intake_target_id])
            if not _intake_tracking and target_forward <= INTAKE_TRACK_START:
                _intake_tracking = True
            if _intake_start_pos is None and target_forward <= INTAKE_ENGAGE_FORWARD:
                _intake_start_pos = (x, z)
            if _intake_tracking and _intake_start_pos is not None:
                pushed = math.hypot(x - _intake_start_pos[0], z - _intake_start_pos[1])
                lifted = (target_nodes[intake_target_id].getPosition()[1]
                          - (0.015 if targets_by_id[intake_target_id].kind == "yellow"
                             else 0.0125))
                if _sweep_since is not None and lifted < INTAKE_LIFT_MIN \
                        and now - _sweep_since > INTAKE_LIFT_DEADLINE_S:
                    abandon_target(
                        f"target_{intake_target_id}_not_lifted_"
                        f"after_{now - _sweep_since:.0f}s_of_sweeping_"
                        f"lift={lifted * 1000:.1f}mm_local=({target_forward:.3f},{target_lateral:.3f})"
                    )
                    continue   # 【不是 break】：break 退的是主循环，整局就结束了 —— 放弃单个物块必须继续跑
                if pushed > INTAKE_BULLDOZE_LIMIT:
                    # 把【真正的原因】写进去，而不是只报"推土了"。
                    # 实测绝大多数推土是被上一个卡在取料口的物块顶住的：
                    # 前一个物块停在 forward≈0.137，新物块顶到它就再也进不来。
                    blockers = [i for i in stow_timeouts if i in target_nodes]
                    hint = ""
                    for b in blockers:
                        bf, bl = relative_to_robot(target_nodes[b])
                        if 0.05 < bf < 0.22 and abs(bl) < 0.09:
                            hint = (f"_取料口被target_{b}占着"
                                    f"(它在forward={bf:.3f})")
                            break
                    abandon_target(
                        f"target_{intake_target_id}_bulldozed_"
                        f"robot_moved_{pushed * 1000:.0f}mm_target_still_at_"
                        f"({target_forward:.3f},{target_lateral:.3f})_"
                        f"lift={lifted * 1000:.1f}mm{hint}"
                    )
                    continue   # 【不是 break】：break 退的是主循环，整局就结束了 —— 放弃单个物块必须继续跑
                # 单次行程已经结束但目标仍未越过收纳线，说明机构真实堵转/漏收。
                # 立即停车报告，不能再靠车体继续推 350 mm 才发现问题。
                if (_servo_phase == "done" and intake_target_id not in captured
                        and target_forward > STOW_GATE_LINE):
                    abandon_target(
                        f"target_{intake_target_id}_servo_cycle_finished_not_stowed_"
                        f"servo={intake_sensor.getValue():.3f}_"
                        f"local=({target_forward:.3f},{target_lateral:.3f})"
                    )
                    continue   # 【不是 break】：break 退的是主循环，整局就结束了 —— 放弃单个物块必须继续跑
            if not _intake_tracking:
                # 还在赶路阶段：按规划的接近位姿走，不套用进料判据。
                # 和 move 段同样的两段策略：远了转车头直行，近了全向平移。
                if distance > HOLONOMIC_SWITCH_RADIUS:
                    speed = min(MAX_LINEAR_SPEED,
                                math.sqrt(max(distance - 0.02, 0.0) * 1.2))
                    command_velocity(speed * max(0.15, math.cos(steer_error)),
                                     clamp(2.6 * steer_error,
                                           -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED))
                else:
                    v = max(0.06, min(HOLONOMIC_SPEED_CAP, 1.2 * distance))
                    command_velocity(v * math.cos(steer_error),
                                     clamp(2.2 * heading_error,
                                           -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED),
                                     v * math.sin(steer_error))
            elif not (INTAKE_RECOVER_MIN <= target_forward <= INTAKE_RECOVER_MAX
                      and abs(target_lateral) <= INTAKE_RECOVER_LATERAL):
                abandon_target(
                    f"target_{intake_target_id}_lost_during_intake_"
                    f"local=({target_forward:.3f},{target_lateral:.3f})"
                )
                continue   # 【不是 break】：break 退的是主循环，整局就结束了 —— 放弃单个物块必须继续跑
            elif abs(steer_error) > math.radians(35) and target_forward > 0.30:
                command_velocity(0.0, clamp(2.8 * steer_error, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED))
            else:
                # 真实进料分三段，核心是"擦碰阶段不能停、咬住之后必须停"，
                # 判据都在 intake_creep 里，是实测出来的失效模式反推的。
                globals()["_shot_accel_now"] = None
                creep, yaw, side = intake_drive(
                    target_forward, target_lateral,
                    targets_by_id[intake_target_id].kind,
                    target_nodes[intake_target_id].getPosition()[1],
                    heading_error)
                # _shot_accel_now 由 intake_creep 在堵转前冲时写入
                command_velocity(creep, yaw, side, _shot_accel_now)
        elif event.kind in ("dock_approach", "depot_exit"):
            # 卸料区是狭窄的直线工位，不是普通自由路径点。普通追点器会把
            # 原地转向留下的 10--20 mm 横向误差当成“必须斜着追回”，实测车头
            # 会从 -90 deg 被拉到 -131 deg，卸料点偏出绿色区，退出时又在墙角抽搐。
            # 对接段只允许两个动作：先对准规划航向，再沿车身轴线直进/直退；
            # 横向小误差不在台面边缘用大角度去补。
            cross_track = dx * (-math.sin(target_heading)) + dz * math.cos(target_heading)
            # 四轮原地转向围绕轮轴中心，Robot 原点会画小圆弧。所以“到等待点
            # 再转 -90 deg”之后会留下确定的横向误差。只在绿色台面北侧、且是
            # dock_approach 时允许一次低速对线；一旦接近台面就必须锁定直进。
            # ======== 麦轮靠泊：横移对线，车头全程锁死 ========
            # 上面那段注释描述的是【差速时代】的困境，现在整段作废了。
            # 差速底盘修横向误差只有一条路：拿车头去斜着追（车道跟踪），
            # 于是就有了"越接近终点瞄准角越大"、"斜入时圆柱先顶住 4 mm 台边"、
            # "车头被从 -90° 拉到 -131°"这一串补丁，最后卸料点还是偏出绿区。
            #
            # 麦轮把这个问题整个删掉：横向误差【直接横着走过去】，车头一动不动。
            # 三个自由度同时发（实测三轴 前 94% 横 97% 转 99%），
            # 所以"退到位、对正、修横差"是一个动作，不是三段。
            #
            # 卸料落点精度直接取决于这一步：推板沿车身轴线推出，
            # 车心横向偏多少，物块就落偏多少。
            heading_lock = clamp(2.4 * heading_error,
                                 -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED)
            # 保留一道跑飞保护。阈值从差速时代的 25 mm 放宽到 90 mm ——
            # 麦轮是【主动往回横移】，而且现在等待点 x=-1.24、卸货点 x=-1.29
            # 是【有意设计的 50 mm 横移】（等待点要留原地转向余量，卸货点要
            # 顶到目标区里），所以进场时横差本来就有 50 mm。
            # 但如果横差还在长大，说明符号或坐标系错了，要立刻停下来报出来，
            # 不能让车贴着台面边缘一路蹭过去。
            if abs(cross_track) > 0.090:
                abandon_target(f"{event.kind}_cross_track_runaway_{cross_track:.4f}m_"
                     f"heading_err={math.degrees(heading_error):.1f}deg")
                continue   # 【不是 break】：break 退的是主循环，整局就结束了 —— 放弃单个物块必须继续跑
            if abs(signed_remaining) < 0.010 and abs(cross_track) < 0.008 \
                    and abs(heading_error) < math.radians(1.5):
                command_velocity(0.0, 0.0)
                reached = True
            else:
                # 沿工位轴线的进给：sqrt 减速，实测滑行 29 mm 所以 12 mm 内收油
                along = direction * min(
                    0.16, max(0.030, math.sqrt(max(abs(signed_remaining) - 0.008, 0.0) * 0.9)))
                if abs(signed_remaining) < 0.010:
                    along = 0.0
                # 垂直工位轴线的对中：全向平移，上限 0.10 保证末端不过冲。
                # 【符号】：dx,dz = 目标 − 当前，cross_track 就是"目标在车左边多少"，
                # 而 command_velocity 的 +vy = 向左，所以是【正号】。
                lateral_fix = clamp(1.6 * cross_track, -0.10, 0.10)
                if abs(cross_track) < 0.008:
                    lateral_fix = 0.0
                # cross_track / signed_remaining 是【世界系沿工位轴】的量，
                # 车头已经锁在 target_heading 上，所以车体系里
                # 前进 = 沿轴、横移 = 垂直轴，直接对应，不需要再投影。
                command_velocity(along, heading_lock, lateral_fix)
        elif distance < 0.025:
            command_velocity(0.0, 0.0)
            reached = True
        else:
            # ============ 全向行驶：三自由度同时闭环 ============
            # 差速底盘必须"先转到朝着目标 -> 再直行"，一条腿两段。
            # 上一版虽然改成了麦轮，却因为我误判"平移+旋转同时只剩 50%"，
            # 仍然把两者【分开发】：航向差大就停下来转，转好了再走。
            # 修正后的标定数据是：走+转 前 94% 横 98% 转 93%，三轴 前 91% 横 96% 转 98%
            # —— 合成运动和纯运动一样准。所以这里三个自由度【同时发】：
            #   一边朝任意方向平移，一边把车头拧到规划航向，两件事并行完成。
            #
            # 车头朝向仍然收敛到规划航向，不是放任不管：前铲、拨轮、摄像头
            # 全在车头，朝向有工艺含义；而且最终要换成"只靠前视摄像头"定位。
            bearing_body = wrap_rad(math.atan2(dz, dx) - heading)
            # 末端减速：实测滑行距离 前进 29 mm / 横移 21 mm。
            # 用 sqrt 型（匀减速的解析形式），比线性收敛快且不过冲。
            v_cap = math.sqrt(max(distance - 0.020, 0.0) * 1.2)

            if distance > HOLONOMIC_SWITCH_RADIUS:
                # ---------- 远段：车头对上行进方向，全速直行 ----------
                # 直行上限 0.50（94%），全向上限只有 0.25 —— 差一倍。
                # 长腿必须用直行。关键是【转向和前进同时做】，不停车：
                # 修正后的标定给出 走+转 前 95% 转 98%，合成运动完全可用。
                #
                # 用 steer_error 而不是"车头指向目标"。两者的区别是
                # 【steer_error 已经算进了倒着走这个选项】：规划里 direction=-1
                # 的腿（比如 pickup_retreat 往回退），车头保持不动倒车即可。
                # 我第一版写成 aim = atan2(dz,dx) − heading，忽略了 direction，
                # 结果 pickup_retreat 时车为了"把脸转向目标"原地转了 162°，
                # 整局日志里就是 heading 163° → 17.8° → −85.6° 那一串大回旋。
                # 麦轮前后完全对称，倒车和前进一样快，没有任何理由为此转身。
                yaw_cmd = clamp(2.6 * steer_error,
                                -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED)
                # 车头没对上时降速，避免画出很大的圆弧绕远路。
                # cos 型衰减：偏 90° 时几乎不走，偏 30° 时还有 87%。
                v = min(MAX_LINEAR_SPEED, v_cap) * max(0.12, math.cos(steer_error))
                command_velocity(direction * v, yaw_cmd, 0.0)
            else:
                # ---------- 近段：全向平移，车头收敛到规划航向 ----------
                # 这一段才是麦轮真正不可替代的地方：横向误差【原地就能修掉】，
                # 不用像差速那样"退回去、转个角度、再进来"（实测那个过程对
                # 圆柱是发散的：横向误差 8.0 → 8.1 → 8.5 → 10.6 越修越偏）。
                v = min(HOLONOMIC_SPEED_CAP, v_cap)
                v = max(0.06, v)
                vx = v * math.cos(bearing_body)
                # 【符号实测标定】：写成 -sin 时，目标在车体系 +83° 而车往
                # -0.243 m 平移，正好反向，撞到场地边界卡死。
                vy = v * math.sin(bearing_body)
                yaw_cmd = clamp(2.2 * heading_error,
                                -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED)
                command_velocity(vx, yaw_cmd, vy)
    elif planned_turn > 1e-5:
        if abs(heading_error) < math.radians(2.0):
            command_velocity(0.0, 0.0)
            reached = True
        else:
            command_velocity(
                0.0,
                clamp(2.8 * heading_error, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED),
            )
    else:
        command_velocity(0.0, 0.0)
        dwell = max(0.0, event.time_s - previous.time_s)
        if reached_since is None:
            reached_since = now
        reached = now - reached_since >= dwell

    if reached:
        if reached_since is None:
            reached_since = now
        settle = 0.10 if planned_translation > 1e-5 or planned_turn > 1e-5 else 0.0
        if now - reached_since >= settle:
            if event.kind == "pickup" and event.target_id not in captured:
                abandon_target(f"target_{event.target_id}_not_inside_capture_zone")
                continue   # 【不是 break】：break 退的是主循环，整局就结束了 —— 放弃单个物块必须继续跑
            if event.kind == "unload":
                for ident in sorted(captured):
                    p = target_nodes[ident].getPosition()
                    print(
                        f"UNLOAD_POSITION target={ident} world=({p[0]:.4f},{p[1]:.4f},{p[2]:.4f})",
                        flush=True,
                    )
                onboard.clear()
            print(
                f"PHYSICS_EVENT_COMPLETE index={event_index} kind={event.kind} "
                f"target={event.target_id} t={now:.3f}",
                flush=True,
            )
            event_index += 1
            reached_since = None
            event_started = now
            reset_intake_tracking()
            # 收集后保持 180°；只有卸料/离开卸料区后才复位到 0°。
            # 容量固定为 1，因此不会在两次收集之间强行反扫上一件物块。
            if event.kind in ("unload", "depot_exit"):
                reset_servo()
            _stow_since = None
            if event_index >= len(events) or (
                event_index == len(events) - 1 and events[event_index].kind == "finish"
            ):
                finish()
                break
    else:
        # 零位移的 pickup/unload 等停留事件要跨多个时间步累计 dwell；
        # 只有运动/转向事件尚未到达时才清空到达计时。
        if planned_translation > 1e-5 or planned_turn > 1e-5:
            reached_since = None

    # 真实进料要靠单叶拨轮一次次扒，比力场时代慢得多。
    # 60 s 不够：实测物块在 60 s 时还在往里挪（局部 0.114 -> 0.1055，还差 16 mm），
    # 超时一到 fail() 就主动 simulationQuit —— 这正是"收了一个就停、程序结束"的
    # 直接原因，不是崩溃，是我自己设的保护阈值太紧。
    # 放到 150 s；真跑不动时 INTAKE_MAX_RETRY 的卡料退让会先报出来。
    # pickup_retreat 只是"收完往后让一点"，不是任务的必要步骤。
    # 实测有一局车在这一步被压在物块上出不来（10 s 位移 <3 mm、车身抬高 0.8 mm），
    # 硬等 45 s 然后把【整局】判死 —— 这个代价和它的重要性完全不匹配。
    # 给 8 s，到点就当它完成，继续往下走。
    if event.kind == "pickup_retreat" and now - event_started > 8.0:
        # 【必须直接推进事件】。上一版在这里写 reached = True 没用 ——
        # 这段代码在事件推进逻辑【之后】，标志位当场就被下一帧覆盖，
        # 结果这行打印了 3085 次，整局还是照样超时挂掉。
        print(f"RETREAT_GIVEUP index={event_index} t={now:.1f} 退让超时，跳过继续", flush=True)
        command_velocity(0.0, 0.0)
        event_index += 1
        reached_since = None
        event_started = now
        reset_intake_tracking()
        if event.kind in ("unload", "depot_exit"):
            reset_servo()
        _stow_since = None
        continue
    if event.kind == "intake_approach":
        timeout = INTAKE_EVENT_TIMEOUT_S
    elif event.kind == "unload":
        timeout = 60.0
    else:
        timeout = 45.0 if planned_translation > 1e-5 else 60.0
    if now - event_started > timeout:
        abandon_target(f"event_timeout_{event_index}_{event.kind}")
        continue   # 【不是 break】：break 退的是主循环，整局就结束了 —— 放弃单个物块必须继续跑
    if now > EPISODE_BUDGET_S:
        fail(f"episode_budget_{EPISODE_BUDGET_S:.0f}s_exceeded")
        break
