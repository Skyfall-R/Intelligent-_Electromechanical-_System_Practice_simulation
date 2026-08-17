# -*- coding: utf-8 -*-
"""终稿小车的唯一几何/电气事实来源 —— 全部从 `智能小车.STEP` 实测得到。

【为什么有这个文件】
上一轮最贵的两个教训：(1)「我以为改了、其实没改」；(2) 数值散落在世界文件、
控制器、报告三处，改一处另两处不动。所以这一版把所有数放这里，世界文件由
`build_world.py` 生成，控制器 import 同一个模块。**不要手改 .wbt。**

【坐标系】
STEP 装配（SolidWorks，右手系）：+X 车头，+Y 向上，+Z 车右侧。
  —— 右手系里 X(前)×Y(上)=Z，而"面朝北、上为天"时东在右手边，故 +Z = 右。
  这一条上一版世界文件搞反了（见《下次开工先看》Code Review 第 9 条），
  这次左右命名与几何一致。
本模块的机器人局部系与 Webots 机器人局部系相同：
  原点 = 四轮轴心的几何中心（麦轮底盘的旋转中心），高度 = 轮轴高度。
  CAD -> 局部：  x = (X_cad + 14.0)/1000
                 y = (Y_cad - 11.85)/1000
                 z = (Z_cad - 120.0)/1000
  地面在 y = -WHEEL_R。
单位一律 SI（m, rad, kg, N, N·m, s）。注释里的 h=xx 指"离地高度(mm)"。
"""

from math import radians, pi

# ============================================================ 0. CAD -> 局部
CAD_ORIGIN = (-14.0, 11.85, 120.0)          # mm，四轮轴心中心


def L(X=None, Y=None, Z=None):
    """CAD 毫米 -> 局部米。只传一个轴时返回标量。"""
    out = []
    if X is not None:
        out.append((X - CAD_ORIGIN[0]) / 1000.0)
    if Y is not None:
        out.append((Y - CAD_ORIGIN[1]) / 1000.0)
    if Z is not None:
        out.append((Z - CAD_ORIGIN[2]) / 1000.0)
    return out[0] if len(out) == 1 else tuple(out)


# ============================================================ 1. 场地（任务书）
ARENA_X = 3.000                  # 场地长（Webots 世界 X）
ARENA_Z = 2.000                  # 场地宽
WALL_H = 0.250                   # 围挡高
WALL_T = 0.050
TARGET_ZONE = (0.300, 0.200)     # 目标区 300 x 200 mm
TARGET_STEP = 0.004              # 高于地面 4 mm —— 底盘一切最低点必须 > 这个数
BLOCK_YELLOW = (0.030, 0.030)    # 黄圆柱 Ø30 x 30
BLOCK_RED = 0.025                # 红方块 25 mm
BLOCK_MASS = 0.010               # 各 10 g

# ============================================================ 2. 底盘
WHEEL_R = 0.029750               # CAD 实测 Ø59.6（标称 Ø60），Y -17.9~41.6
WHEEL_W = 0.032                  # 轮宽 Z 向 32.0
WHEELBASE = 0.139900             # 前后轮心 X: 55.95 / -83.95
TRACK = 0.315200                 # 左右轮心 Z: -37.6 / +277.6
WHEEL_X = WHEELBASE / 2          # ±0.06995
WHEEL_Z = TRACK / 2              # ±0.15760
GROUND_Y = -WHEEL_R              # 局部系里的地面高度

# 麦轮辊子角。X 型排布：FL 与 RR 同向、FR 与 RL 同向。
#
# 【符号是推出来的，不是沿用的】——上一版沿用了旧世界文件的符号，结果与麦轮逆解【反向】：
# 纯旋转时逆解发的目标轮速是无滑移解的 2.6 倍，轮子被迫横向擦过辊子（μ=1.0 那一路），
# 等效摩擦系数 0.83，实测原地转要 320% 额定扭矩，电子熔断一动作车就转不动了。
# 整局 600 s 里 approach 占 63%、evade 占 31%、一个物块都没收到，根子就在这里。
#
# 推导：轮子滚动方向 u=(1,0)，frictionRotation=γ 把 μ=1.0 的方向转到 (cosγ, sinγ)，
# 于是辊子自由滑动方向 d=(-sinγ, cosγ)，受约束方向 n⊥d。无滑移条件：
#     ω_w·R = (v·n)/(u·n)，   v = 车体速度 + ω×r
# 代入四个轮位解出来，只有下面这组符号能让 ω_w 等于逆解发的 ±(a+b)ω/R。
ROLLER_ROT = {"fl": +pi / 4, "fr": -pi / 4, "rl": -pi / 4, "rr": +pi / 4}
MU_ROLL_ALONG = 0.05             # 沿辊轴（辊子自由滚）
MU_ROLL_CROSS = 1.00             # 垂直辊轴（驱动方向）

# ============================================================ 3. 车体钣金
# 底板 X -154~240.2, Y -12.95~-8.95, Z 0~240 —— 板底 h=5.0，板顶 h=9.0
# ⚠【前端有一个大缺口】：X 126~240.18、Z 55.84~190（114.2 深 x 134.2 宽，向前敞开）。
# 缺口正对车厢口（车厢前沿也在 X=126），物块就是从这里被刮上铲板、越过门槛进舱的。
# 上一版我把底板当成一整块 394x240 实心板，物块根本进不来 —— 用户当场指出，是真 bug。
BASE_X = (L(X=-154.0), L(X=240.2))
BASE_Y = (L(Y=-12.95), L(Y=-8.95))
BASE_Z = (L(Z=0.0), L(Z=240.0))
BASE_NOTCH_X = (L(X=126.0), L(X=240.2))       # 缺口纵向范围
BASE_NOTCH_Z = (L(Z=55.84), L(Z=190.0))       # 缺口横向范围（左 -64.2 ~ 右 +70.0 mm）

# 电机-联轴器-轮毂：填在底板边缘与车轮内侧面之间那 21.6 mm
# （联轴器 Ø28x16 CAD Z -21.6~-5.6 / 245.6~261.6；电机支座 25 系列 26.5x34x34）
# 上一版没建，看上去就是"轮子和车体之间有一段空气"。
HUB_X_HALF = 0.0133                            # X 42.7~69.2 -> 26.5 长
HUB_Y = (L(Y=-8.9), L(Y=25.1))
HUB_Z_IN = L(Z=0.0)                            # 底板边缘
HUB_Z_OUT = L(Z=-21.6)                         # 车轮内侧面（左）；右侧取镜像

# 车厢侧板（挡板）4 mm：左 Z 61~65、右 Z 175~179；X -154~126；Y -8.95~76.05
BIN_WALL_T = 0.004
BIN_IN_Z = (L(Z=65.0), L(Z=175.0))       # 舱内净宽 110 mm
BIN_X = (L(X=-154.0), L(X=126.0))
BIN_WALL_Y = (L(Y=-8.95), L(Y=76.05))

# 舱底（斜坡#1）：4 mm 板，上表面 (X-154.19,Y-4.95) -> (X121.01,Y3.79)，1.82° 前高后低
BIN_FLOOR_REAR = (L(X=-154.19), L(Y=-4.95))     # h=12.95
BIN_FLOOR_FRONT = (L(X=121.01), L(Y=3.79))      # h=21.70  <- 进舱门槛高度
BIN_FLOOR_T = 0.004
BIN_FLOOR_SLOPE = 0.031756                       # tan = 8.74/275.2  -> 1.82°

# 舱顶（斜坡#2）：下表面 (X-149.01,Y62.45) -> (X126.14,Y72.06)
BIN_ROOF_REAR = (L(X=-149.01), L(Y=62.45))       # h=80.35
BIN_ROOF_FRONT = (L(X=126.14), L(Y=72.06))       # h=89.96
BIN_ROOF_T = 0.004

# 顶层盖板 X -154~126, Y 76.05~80.05, Z 20~220
TOP_X = (L(X=-154.0), L(X=126.0))
TOP_Y = (L(Y=76.05), L(Y=80.05))
TOP_Z = (L(Z=20.0), L(Z=220.0))

# 电池仓（电池槽，可装牛眼轮）X -154.2~-89.8, Y -4.8~52.0, Z 71.8~152.8
BATT_X = (L(X=-154.2), L(X=-89.8))
BATT_Y = (L(Y=-4.8), L(Y=52.0))
BATT_Z = (L(Z=71.8), L(Z=152.8))
# 储物仓 = 电池仓前脸到进舱门槛
STOW_X = (BATT_X[1], BIN_FLOOR_FRONT[0])         # 0.211 m

# ============================================================ 4. 铲板（舵机 A）
# 铰轴 = 轴#1，CAD (128.8, 2.5)，Ø6，沿 Z；宽 Z 62~178（116 mm）
SCOOP_PIVOT = (L(X=128.8), L(Y=2.5))
SCOOP_W = 0.116
SCOOP_T = 0.004
# 截面（CAD mm，STEP 边表重建）。这是一块弯板，从后往前：
#   后尖 (121.43,2.93) h=20.8  —— 正好搭在进舱门槛 (121.01,h21.70) 上
#   陡背 -> (126.89,14.18) h=32.1
#   驼峰 (126.89,14.18)->(136.78,16.04)->(141.64,15.02)  h≈32~34
#   前坡 (141.64,15.02)-圆弧->(176.70,1.56)  平均 -29.3°（前低后高）
#   前刃 (182.61,-8.03) h=9.9，最低点 (152.87,-14.28) h=3.62
SCOOP_REAR_TIP = (L(X=121.43), L(Y=2.93))
SCOOP_HUMP = ((L(X=126.89), L(Y=14.18)), (L(X=141.64), L(Y=15.02)))
SCOOP_RAMP = ((L(X=141.64), L(Y=15.02)), (L(X=176.70), L(Y=1.56)))
SCOOP_LIP = ((L(X=176.70), L(Y=1.56)), (L(X=182.61), L(Y=-8.03)))
SCOOP_BOTTOM = ((L(X=121.43), L(Y=2.93)), (L(X=149.64), L(Y=-13.64)),
                (L(X=181.82), L(Y=-9.19)))
SCOOP_LOW_H = 0.00362            # 最低点离地 —— ⚠ < TARGET_STEP，见冲突 C4
SCOOP_ANGLE_CAD = 0.0            # CAD 姿态定义为 0（= 落下位）
# 【铲板是软&韧的柔性件，不是刚体】——这是你们的设计意图，不是缺陷。
# 所以铲板不直接固连在舵机轴上：舵机驱动一个小轮毂，铲板本体通过扭簧铰链挂在轮毂上。
# 这样拨轮叶片扫过铲板时两者互相让位，而不是像刚体那样打架。
# 刚度取值：铲板自重 + 3 个物块的重力矩约 0.031 N·m，取 0.45 N·m/rad 时静挠 ≈ 4°，
# 既撑得住料，又能在被叶片顶到时让开。比叶片(0.12)硬，因为它要托着物块。
SCOOP_SPRING = 0.45
SCOOP_DAMPING = 0.02
SCOOP_HUB_R = 0.005
SCOOP_LIFT = radians(30.0)       # 抬起角（待整局标定）
SCOOP_RANGE = (radians(-2.0), radians(45.0))

# ============================================================ 5. 拨轮（舵机 B）
# 铰轴 = 轴#2，CAD (200.58, 63.76) h=81.66，Ø6，沿 Z；叶片宽 Z 67~173（106 mm）
PADDLE_PIVOT = (L(X=200.58), L(Y=63.76))
PADDLE_W = 0.106
PADDLE_HUB_R = 0.0045
PADDLE_BLADE_R0 = 0.0043         # 叶根半径
PADDLE_BLADE_R1 = 0.0825         # 叶尖半径（CAD 实测 82.5）
PADDLE_BLADE_T = 0.003
# 碰撞体比实件厚一倍：3 mm 的薄板在 ODE 里会被高速接触穿透（用户看到叶片扎进墙里）。
# 加厚只往【背离物块】的一侧长，朝向物块那个面位置不变。
PADDLE_BLADE_T_COL = 0.006
PADDLE_ANGLE_CAD = radians(-32.9)
# 0° = 叶片水平朝前。−90° = 正下（叶尖 h=-0.84，⚠ 低于地面，见冲突 C3）
PADDLE_PARK = radians(-60.0)     # 停放角：整条叶片都在相机视场之外（算式见文档）

# 【拨轮是连续旋转的桨轮，不是往复摆臂】—— 2026-08-16 按用户给的动作序列改正。
# 用户定的一整套：铲板放下 -> 拨轮转到 0°（叶片水平朝前，落在物块前方）
#   -> 连续负转半圈到 -180°：叶片自上而下扫过物块，把它推过 21.7 mm 门槛送进舱
#   -> 再负转半圈到 -360°(≡0°)：叶片从舱口里带出来抬到 81.7 mm，卸料通道全开
# 几何全部对得上（core 校核见 git 提交说明）：
#   -140°  叶尖 x=0.1514 h=28.6 mm  比门槛(0.1350) 还靠前 16.4 mm —— 物块顶在口边【没进去】
#   -180°  叶尖 x=0.1321 h=81.7 mm  已越过门槛 2.9 mm、抬到 82 mm —— 物块留在舱内
# 上一版 PADDLE_RANGE=(-165°,0°) + INTAKE_SWEEP_LO=-140° 是按【刚性摆臂】建的模：
# 扫到 -140° 就正转回停放角，等于【又把物块扒拉出来】。
# 这多半就是一直查不出的"叶片碰到了物块、但物块没走掉"。
# 所以关节【不能给角度限位】。整圈中最紧的一处是叶片挤过舱顶前缘（需挠曲 7.6 mm），
# 柔性叶片按设计让位，扭簧 0.12 N·m/rad x 0.092 rad = 0.011 N·m，远低于额定 0.1226。
PADDLE_RANGE = None              # None = 连续旋转，世界文件不写 min/maxPosition
PADDLE_SWEEP_IN = radians(-180.0)    # 半圈：把物块扫进舱
PADDLE_TURN = radians(-360.0)        # 整圈：叶片抬离舱口，卸料通道全开
# 卸料前叶尖必须高过物块：停放角 -60° 时叶尖离地只有 10.2 mm，物块 25~30 mm，
# 推出来正好撞上；转到 0° 抬到 81.7 mm 才是"口完全打开"。
PADDLE_OPEN = 0.0
# 柔性叶片：扭簧铰链串在舵机与物块之间 —— 能传给 10 g 物块的力由扭簧封顶，
# 这是上一版唯一让"进料 32.7 s -> 7.3 s"的改动，别换成刚性板。
PADDLE_SPRING = 0.12             # N·m/rad
PADDLE_DAMPING = 0.006

# ============================================================ 6. 推板（舵机 C + 齿轮齿条）
# 齿轮 m1 z24：齿顶圆 R13.0、分度圆 R12.0，中心 CAD (-26.5, 26.5)，轴沿 Z。
# 齿条 CAD X -132.4~66.3（长 198.7 ≈ 200 mm，即零件名 Pusher_200mm），
# 齿顶 Y 16.8 / 齿根 4.3，分度线 Y=14.5 = 26.5-12 ✓ 与齿轮啮合。
# 推板本体：2 mm 薄板，下沿 CAD (67.4, 12.70) 上沿 (65.1, 62.73)，后倾 2.6°，
# 宽 Z 67~173。下沿离舱底 8.7~15.6 mm —— 正好让开 1.82° 的斜底，不会卡住。
PUSHER_PINION_R = 0.012
PUSHER_PLATE_T = 0.005                           # 碰撞体加厚（实件 2 mm，ODE 受不了）
PUSHER_PLATE_Z = (L(Z=67.0), L(Z=173.0))         # 106 mm
PUSHER_PLATE_Y = (L(Y=12.70), L(Y=62.73))        # h=30.6 ~ 80.6，让开 1.82° 的斜舱底
PUSHER_CAD_FACE_X = L(X=68.39)                   # CAD 姿态下推板前脸
# 【齿条先删掉】（你们后面还要调结构，先别让它伸出车外）。
# 行程按【实际需要】定：从电池仓前脸推到舱口，中间不留死区。
PUSHER_HOME_X = L(X=-88.0)                       # 贴电池仓前脸(-89.8)，留 1.8 mm
PUSHER_END_X = L(X=118.0)                        # 停在进舱门槛(121)前 3 mm，不撞铲板后尖
PUSHER_STROKE = PUSHER_END_X - PUSHER_HOME_X     # 0.206 m，储物仓全覆盖，无死区
PUSHER_TURNS = PUSHER_STROKE / (2 * pi * PUSHER_PINION_R)   # 仍需多圈，见 A 组说明

# ============================================================ 7. 传感器
# --- 三个 VL53L1X(TOF400C-4M)，全部 h=112.0 ---
TOF_H = L(Y=94.10)
TOF = {
    # 名字, 位置(局部 m), 朝向(rotation axis-angle, Webots 局部)
    "tof_left_front": dict(pos=(L(X=86.25), TOF_H, L(Z=20.55)), yaw=+pi / 2),
    "tof_left_rear":  dict(pos=(L(X=-128.75), TOF_H, L(Z=20.55)), yaw=+pi / 2),
    "tof_rear":       dict(pos=(L(X=-153.45), TOF_H, L(Z=119.75)), yaw=pi),
}
TOF_BASELINE = L(X=86.25) - L(X=-128.75)         # 0.215 m —— 侧向双点定航向的基线
TOF_RANGE = 4.00                 # ST 官方：Up to 400 cm
TOF_FOV_FULL = radians(27.0)     # ST 官方：27° typical full FoV（ROI 可编程缩小）
TOF_MAX_HZ = 50.0                # ST 官方：up to 50 Hz
TOF_MIN = 0.040
TOF_FOV = radians(15.5)          # 缩 ROI 后的窄视场（默认全视场 27°）
TOF_RAYS = 9
TOF_NOISE = 0.010                # 相对噪声，1%（ST 未给统一精度指标，取工程常用值）
TOF_RATE_HZ = 50.0

# --- JY901S（维特智能，MPU9250 内核）。参数全部来自《实验材料说明.pdf》第 19~20 页 ---
# 按【六轴】用：只取角速度与加速度，磁力计不用（车上四个直流电机 + 两块 L298N）。
# 材料说明原文：九轴算法航向 1°（不受磁场干扰情况下）；六轴算法静态 0.5°，
# "动态存在积分累计误差" —— 这正是为什么绝对航向必须由侧向双 ToF 给。
IMU_POS = (L(X=-21.3), L(Y=82.55), L(Z=116.3))
IMU_RATE_HZ = 200.0              # pdf：输出速率 最大 200 Hz
IMU_WARMUP_S = 1.0               # pdf：启动时间 1000 ms —— 上电 1 s 内的数不能信
GYRO_RANGE_DPS = 2000.0
GYRO_LSB_DPS = 0.061             # pdf：±2000°/s 时分辨率 0.061 (°/s)/LSB —— 要量化
GYRO_NOISE_DPS = 0.07            # pdf：RMS 噪声 0.028~0.07 (°/s)-rms @BW100Hz，取上界
GYRO_BIAS_DPS = 1.0              # pdf：静止零漂 ±0.5~1 °/s，取上界
GYRO_BIAS_WALK_DPS_S = 0.002     # 温漂 ±0.005~0.015 (°/s)/°C 折算，估计值
ACC_RANGE_G = 16.0
ACC_LSB_G = 0.0005               # pdf：±16g 时 0.0005 g/LSB
ACC_NOISE_MS2 = 0.0098           # pdf：0.75~1 mg-rms，取 1 mg
ACC_BIAS_MS2 = 0.392             # pdf：静止零漂 ±20~40 mg，取 40 mg —— 不标定就是这么大

# --- OpenMV Cam H7 Plus（OV5640 + 2.8 mm F2.0）。pdf 第 5~6 页 ---
# 原文："在 QVGA (320X240) 及以下的分辨率时，大多数简单的算法可以运行 30FPS"
# 镜头：焦距 2.8 mm、光圈 F2.0、尺寸 1/3"、HFOV 70.8° VFOV 55.6°、M12*0.5、
#       红外滤光片 650 nm 可拆卸。
# 位姿取 CAD 里 openmv视场范围 参考体的锥顶；俯角由锥轴反算 = 38.40°。
CAM_POS = (L(X=166.905), L(Y=193.85), L(Z=120.0))
CAM_H = 0.21175
CAM_PITCH = radians(38.40)
CAM_HFOV = radians(70.8)
CAM_VFOV = radians(55.6)
CAM_W, CAM_H_PX = 320, 240       # QVGA
CAM_FPS = 30.0                   # pdf 明写 30 FPS @QVGA
CAM_PERIOD_MS = 32               # 30 FPS=33.3 ms，取 basicTimeStep(4) 的整数倍 -> 31.25 FPS
CAM_NOISE = 0.02
CAM_GROUND_NEAR = 0.2735
CAM_GROUND_FAR = 1.339

# --- 编码器（随电机）---
ENC_PPR_MOTOR = 11               # 霍尔 11 PPR（电机轴）
ENC_QUAD = 4

# ============================================================ 8. 电气额定值
# 【来源】ASLONG 官方 12 V 规格表。表里没有"280 rpm"这一档，最接近的是
# 减速比 1:21.3 那一行：空载 399 rpm、**额定 279 rpm**、额定 0.55 kg·cm、
# 额定 250 mA、堵转 2.2 kg·cm / 1200 mA。所以清单上的"12V/280RPM"极可能指
# 这一行的【额定转速】而非空载转速。减速比必须实测复核（选材清单已列为待办）。
KGCM = 0.0980665                 # kg·cm -> N·m
BATT_V = 12.0
L298N_DROP = 2.5                 # L298N 压降 2~3 V，取中值 -> 电机实到 9.5 V
MOTOR_V = BATT_V - L298N_DROP
MOTOR_RATIO = 21.3
MOTOR_NOLOAD_RPM_12V = 399.0
MOTOR_STALL_NM_12V = 2.2 * KGCM          # 0.2158
MOTOR_RATED_NM = 0.55 * KGCM             # 0.0539  <- 热限，与电压无关
MOTOR_STALL_A = 1.200
MOTOR_NOLOAD_A = 0.050
MOTOR_RATED_A = 0.250
# 按电压线性缩放到实际供电
MOTOR_NOLOAD_W = MOTOR_NOLOAD_RPM_12V * 2 * pi / 60 * (MOTOR_V / BATT_V)   # 33.08 rad/s
MOTOR_STALL_NM = MOTOR_STALL_NM_12V * (MOTOR_V / BATT_V)                   # 0.1708 N·m
MOTOR_KT = MOTOR_STALL_NM_12V / MOTOR_STALL_A                              # 0.180 N·m/A
MOTOR_R_OHM = BATT_V / MOTOR_STALL_A                                       # 10.0 Ω
MOTOR_KE = BATT_V / (MOTOR_NOLOAD_RPM_12V * 2 * pi / 60)                   # 0.287 V·s/rad

# STS3032（飞特，官方页）：4.8~6 V，堵转 4.5 kg·cm@6V，空载 0.09 s/60°@6V，
# 空载 150 mA / 堵转 1200 mA，金属齿，360°/4096 分辨率，舵机模式/电机模式。
# ⚠ 官方未给"连续额定扭矩"。这里取堵转的 1/3 作为额定，属工程假设，不是厂家数据。
SERVO_V = 5.0                    # 龙邱电源模块 5 V 轨
SERVO_STALL_NM_6V = 4.5 * KGCM   # 0.4413
SERVO_STALL_NM = SERVO_STALL_NM_6V * (SERVO_V / 6.0)      # 0.3678
SERVO_RATED_NM = SERVO_STALL_NM / 3.0                     # 0.1226  <- 假设
SERVO_NOLOAD_W_6V = (60.0 / 0.09) * pi / 180              # 11.64 rad/s
SERVO_NOLOAD_W = SERVO_NOLOAD_W_6V * (SERVO_V / 6.0)      # 9.70 rad/s
SERVO_STALL_A = 1.200
SERVO_RES = 2 * pi / 4096

# 收料时叶尖线速度上限：10 g 物块，叶尖打太快会直接打飞（上一版实测过）。
PADDLE_W_MAX = 1.5               # rad/s -> 叶尖 0.12 m/s
SCOOP_W_MAX = 2.0
PUSHER_V_MAX = SERVO_NOLOAD_W * PUSHER_PINION_R           # 0.116 m/s
PUSHER_F_STALL = SERVO_STALL_NM / PUSHER_PINION_R         # 30.6 N
PUSHER_F_RATED = SERVO_RATED_NM / PUSHER_PINION_R         # 10.2 N

# ============================================================ 9. 质量（估算，待实测）
MASS_BODY = 2.30                 # 车体（含电池、板卡、支架，不含轮/机构）
MASS_WHEEL = 0.0875              # 麦轮一组 4 个 0.35 kg
MASS_SCOOP = 0.060
MASS_PADDLE_HUB = 0.020
MASS_PADDLE_BLADE = 0.014
MASS_PUSHER = 0.070
MASS_TOTAL_EST = MASS_BODY + 4 * MASS_WHEEL + MASS_SCOOP + \
    MASS_PADDLE_HUB + MASS_PADDLE_BLADE + MASS_PUSHER
COM_BODY = (-0.020, 0.005, 0.0)  # 电池在尾部，重心偏后

# ============================================================ 10. 摩擦
MU_FLOOR_BLOCK = 0.45            # ⚠ 未实测。斜面起滑角法测出来之前，一切涉及摩擦的结论都是条件性的
MU_SCOOP_BLOCK = 0.15            # 铲板工作面贴 PTFE/亚克力（实机几块钱）
MU_BLADE_BLOCK = 1.10
MU_BIN_BLOCK = 0.30
MU_WALL_BLOCK = 0.35


# ============================================================ 11. 供电（pdf 第 36~38 页）
# 12V 电池：Delipow 18650x6，6000 mAh，**持续 ≤6 A、瞬时 <12 A**，55x66x36 mm
# （与 CAD 里 电源 56.6x38.5x66 对得上）。
BATT_CAP_AH = 6.0
BATT_I_CONT_A = 6.0
BATT_I_PEAK_A = 12.0
# 龙邱多电源 V3.1：输入 DC6~25V，输出 3.3V / 5V / 1.25V~Vin，
# **每一路各带 2 A 自恢复保险丝**。pdf 原文说 ADJ 那一路"可为舵机供电"。
RAIL_FUSE_A = 2.0
# L298N（pdf 第 33 页）：逻辑 5V，驱动 5~35V，**单桥 2 A(MAX)**，最大功率 25 W。
L298N_BRIDGE_A = 2.0
# ⇒ 硬约束：三个 STS3032 同时堵转 3.6 A > 舵机轨 2 A 保险丝；
#   四个电机同时堵转 4.8 A，一块 L298N 上两个同时堵转 2.4 A > 单桥 2 A。
#   状态机必须保证【三个舵机不同时动作】、且不要让四轮同时堵转。


# ============================================================ 12. 起始位姿与场地墙
# 赛前把车放在指定起点，这个位姿【算法是知道的】（人放的），不是上帝视角。
# build_world.py 用同一个值写进世界文件，两边不会走散。
START_POSE = (-1.10, -0.55, 0.60)        # (x, z, theta) 世界系，theta = 车头方向
# 四面墙的内表面。定位用的射线求交就打在这四条线上。
WALLS = (("x", -ARENA_X / 2), ("x", +ARENA_X / 2), ("z", -ARENA_Z / 2), ("z", +ARENA_Z / 2))

# ============================================================ 13. 视觉（OpenMV 等效）
# 针孔模型：fx = (W/2)/tan(HFOV/2)。用它反算 VFOV 应当 ≈ 材料说明的 55.6°。
CAM_FX = (CAM_W / 2) / __import__("math").tan(CAM_HFOV / 2)
CAM_FY = CAM_FX
CAM_CX, CAM_CY = CAM_W / 2.0, CAM_H_PX / 2.0
# 色块阈值。OpenMV 上是 LAB 阈值，这里用 RGB 比值判据 —— 对光照变化更钝，
# 而且实机标定时同样是"调阈值"这一件事，迁移代价一致。
BLOB_MIN_PX = 12                 # 低于这个像素数不认（QVGA 下 25 mm 物块在 1.3 m 处约 15 px）
VISION_STRIDE = 2                # 每 2 个像素取一个，等效 160x120，够用且快
VISION_MAX_RANGE = 1.30          # 超过这个距离的反投影不可信（视场远端 1.34 m）

# ============================================================ 14. 进料闭环整定
INTAKE_TORQUE_TOUCH = 0.020      # 叶片碰到东西的判据（N·m），远低于额定 0.1226
INTAKE_TORQUE_LIMIT = SERVO_RATED_NM * 0.85   # 逼近额定就退让，绝不硬顶
INTAKE_STALL_S = 0.25            # 超上限持续这么久就判卡料
INTAKE_MAX_RETRY = 3             # 同一个物块最多试这么多次
INTAKE_SWEEP_LO = PADDLE_SWEEP_IN     # 兼容旧名；真正的值见上面 PADDLE_SWEEP_IN
INTAKE_APPROACH_MM = 0.0         # approach 的余量由视觉给，不写死


# ============================================================ 15. 接近与避障的两个关键距离
# 【进料甜点】物块必须落在 铲板前刃(x=0.197) 与 停放叶尖(x=0.256) 之间，
# 取中点。上一版写成 0.20 + 车头长 = 0.497 m —— 车停在物块半米外就开始扫，
# 叶片扫的是空气，所以进料一次都没成过。
SCOOP_LIP_X = L(X=182.61)
PADDLE_TIP_PARK_X = PADDLE_PIVOT[0] + PADDLE_BLADE_R1 * __import__("math").cos(PADDLE_PARK)
INTAKE_DOCK_X = (SCOOP_LIP_X + PADDLE_TIP_PARK_X) / 2

# 【墙距下限】wall_clearance 是从【车体原点】沿车头方向量到墙的距离，
# 而车头最前点本身就在原点前 0.000 m。所以下限必须 > 车头长，否则"减速"发生时
# 鼻子已经进墙了 —— 上一版取 0.28 < 0.297，正是卡墙的直接原因。
CAR_FRONT_X = PADDLE_PIVOT[0] + PADDLE_BLADE_R1
WALL_KEEP = CAR_FRONT_X + 0.085
