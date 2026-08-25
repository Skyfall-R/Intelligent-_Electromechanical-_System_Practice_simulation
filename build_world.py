# -*- coding: utf-8 -*-
"""从 car_params.py 生成 worlds/collection_route_study.wbt。

【为什么改成生成器，而不是继续手改 .wbt】
同一个尺寸在世界文件里会出现在四个地方：视觉件、碰撞体、关节锚点、限位。
手改必然漏一处，本项目为此踩过三次"我以为改了、其实没改"。
现在真值只有 car_params.py 一份，.wbt 是产物。**不要手改 .wbt。**

【Webots 器件轴向约定（已核对 E-puck.proto 实证，不是猜的）】
  DistanceSensor 的射线沿器件局部 +X（E-puck PS2 在 -Y 侧、rotation 把 +X 转到 -Y）；
  Camera 的视线也沿局部 +X（E-puck 相机 rotation 为单位四元数且朝前）。
  但相机的【像平面】按 FLU 定义：像"上"= 局部 +Z、像"右"= 局部 -Y。
  本世界用 NUE（局部 +Y 向上、+Z 向右），所以相机必须额外绕 X 转 -90°，
  否则整幅图会躺倒 90°。见 camera_rotation()。

用法：
    python build_world.py             # 生成 + 自检
    python build_world.py --check     # 只自检
"""
from __future__ import annotations

import io
import math
import sys
from pathlib import Path

import car_params as P

HERE = Path(__file__).resolve().parent
MESH_DIR = HERE / "meshes"
# 视觉件用【CAD 实体网格】，碰撞体仍用凸体近似 —— 这正是《下次开工先看》第 1 节
# 定的流程："视觉件可以用 STL/IndexedFaceSet，碰撞体一律用 Box/Cylinder 凸体近似"。
# 上一版我把视觉件也搭成盒子，结果仿真长得跟你们的 CAD 完全不像。那是我的错。
# 网格由 tessellate_step.py 从 智能小车.STEP 直接三角化，原点已对齐到各自的关节坐标系。
# 【2026-08-17 这就是"彻底穿模"的原因】meshes/ 里的 STL 是【旧 CAD】三角化出来的，
# 而 car_params 已经换成新 CAD 的坐标原点（轮轴从 (-14, 11.85) 挪到 (9.7, 11.8)）。
# 旧网格套新坐标系 = 整车视觉件整体错位 24 mm，车长、车高、轮径全都对不上 ——
# 你看到的"彻底的穿模"是这个，不是物理引擎的问题（碰撞体一直是对的，只是看不见）。
# 在把新 STEP 重新三角化之前，一律用凸体盒子当视觉件：看着朴素，但【看到的就是碰到的】。
USE_MESH = False


def mesh(name, color, transparency=0.0):
    if not USE_MESH:
        return None
    return ("Shape { appearance PBRAppearance { baseColor %s roughness 0.55 metalness 0.15%s }"
            " geometry Mesh { url [ \"../meshes/%s.stl\" ] } }"
            % (color, "" if transparency <= 0 else " transparency %.2f" % transparency, name))
OUT = HERE / "worlds" / "collection_route_study.wbt"


# ---------------------------------------------------------------- 小工具
def f(v):
    return ("%.6f" % v).rstrip("0").rstrip(".") or "0"


def v3(t):
    return " ".join(f(x) for x in t)


def mid(a, b):
    return (a + b) / 2.0


def axis_angle(M):
    """3x3 旋转矩阵 -> Webots axis-angle。"""
    tr = M[0][0] + M[1][1] + M[2][2]
    c = max(-1.0, min(1.0, (tr - 1) / 2))
    ang = math.acos(c)
    if ang < 1e-9:
        return (0, 0, 1, 0)
    s = 2 * math.sin(ang)
    ax = ((M[2][1] - M[1][2]) / s, (M[0][2] - M[2][0]) / s, (M[1][0] - M[0][1]) / s)
    return (ax[0], ax[1], ax[2], ang)


def camera_rotation(pitch_down):
    """列向量 = 相机局部 X/Y/Z 在机器人系里的方向。
    X(视线) = ( cos p, -sin p, 0)  前下
    Y(像左) = ( 0, 0, -1)          车左 = -Z
    Z(像上) = ( sin p,  cos p, 0)  上
    """
    p = pitch_down
    cx, cy, cz = (math.cos(p), -math.sin(p), 0.0), (0.0, 0.0, -1.0), (math.sin(p), math.cos(p), 0.0)
    M = [[cx[i], cy[i], cz[i]] for i in range(3)]
    return axis_angle(M)


def plate(p0, p1, thick, width, z=0.0, inward=+1):
    """由一条【表面线】(p0->p1，XY 平面) 生成一块板的 (中心, 旋转角, 尺寸)。
    inward=+1 表示板体长在这条线的左侧法向（(-sin,cos)），-1 则相反。"""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    L = math.hypot(dx, dy)
    ang = math.atan2(dy, dx)
    nx, ny = -math.sin(ang) * inward, math.cos(ang) * inward
    cx = mid(p0[0], p1[0]) + nx * thick / 2
    cy = mid(p0[1], p1[1]) + ny * thick / 2
    return (cx, cy, z), ang, (L, thick, width)


def box_pose(center, ang, size, geom=True):
    inner = "Box { size %s }" % v3(size)
    if geom:
        inner = "Shape { geometry %s }" % inner
    r = "" if abs(ang) < 1e-9 else " rotation 0 0 1 %s" % f(ang)
    return "Pose { translation %s%s children [ %s ] }" % (v3(center), r, inner)


def box_vis(center, ang, size, color, transparency=0.0, rough=0.7):
    tr = "" if transparency <= 0 else " transparency %s" % f(transparency)
    r = "" if abs(ang) < 1e-9 else " rotation 0 0 1 %s" % f(ang)
    return ("Pose { translation %s%s children [ Shape { appearance PBRAppearance "
            "{ baseColor %s roughness %s%s metalness 0 } geometry Box { size %s } } ] }"
            % (v3(center), r, color, f(rough), tr, v3(size)))


# ---------------------------------------------------------------- 几何装配
G = P.GROUND_Y


def chassis_pieces():
    """返回 [(名字, 中心, 角度, 视觉尺寸, 碰撞尺寸, 碰撞中心, 颜色, 透明度)]"""
    out = []
    # 1 底板：拆成【三块】，把前端 X126~240 / Z55.84~190 的大缺口留出来。
    #   缺口正对车厢口，物块从这里被刮上铲板。整块实心板会把物块全挡在车外。
    #   碰撞体只向【上】加厚 —— 向下加厚会吃掉离地 4.95 mm 的余量。
    bt = P.BASE_Y[1] - P.BASE_Y[0]
    for nm, xr, zr in (
            ("底板-主体", (P.BASE_X[0], P.BASE_NOTCH_X[0]), (P.BASE_Z[0], P.BASE_Z[1])),
            ("底板-左前臂", (P.BASE_NOTCH_X[0], P.BASE_X[1]), (P.BASE_Z[0], P.BASE_NOTCH_Z[0])),
            ("底板-右前臂", (P.BASE_NOTCH_X[0], P.BASE_X[1]), (P.BASE_NOTCH_Z[1], P.BASE_Z[1]))):
        c = (mid(*xr), mid(*P.BASE_Y), mid(*zr))
        sz = (xr[1] - xr[0], bt, zr[1] - zr[0])
        cc = (c[0], P.BASE_Y[0] + 0.003, c[2])
        out.append((nm, c, 0.0, sz, (sz[0], 0.006, sz[2]), cc, "0.72 0.76 0.80", 0))
    # 2 车厢侧板：碰撞体向【外】加厚，内壁位置不动
    # 【符号写反过一次，代价很大】原来写的是 zin - sign*BIN_WALL_T，
    # 对左板(sign=-1) 得到 -0.055+0.004 = -0.051 —— 板子长到【舱内】去了，
    # 碰撞体再往内加厚 4 mm，内壁实际落在 ±47 mm，舱口净宽从 110 缩到 94 mm。
    # 而叶片宽 106 mm，于是叶片每一轮扫到 -150.7° 就【被两侧板夹住】，
    # 出力顶到额定上限也过不去 —— 实测 9 轮进料里堵转 73 次、只成功 1 次，
    # 我一开始还以为是物块卡住。板子必须往【外】长：内壁位置一点都不能动。
    for sign, nm in ((-1, "左侧板"), (+1, "右侧板")):
        zin = P.BIN_IN_Z[0] if sign < 0 else P.BIN_IN_Z[1]
        zout = zin + sign * P.BIN_WALL_T
        c = (mid(*P.BIN_X), mid(*P.BIN_WALL_Y), mid(zin, zout))
        s = (P.BIN_X[1] - P.BIN_X[0], P.BIN_WALL_Y[1] - P.BIN_WALL_Y[0], P.BIN_WALL_T)
        cc = (c[0], c[1], zin + sign * 0.004)
        out.append((nm, c, 0.0, s, (s[0], s[1], 0.008), cc, "0.85 0.88 0.92", 0.55))
    # 3 舱底（1.82° 前高后低）
    c, a, s = plate(P.BIN_FLOOR_REAR, P.BIN_FLOOR_FRONT, P.BIN_FLOOR_T,
                    P.BIN_IN_Z[1] - P.BIN_IN_Z[0], inward=-1)
    cc, _, _ = plate(P.BIN_FLOOR_REAR, P.BIN_FLOOR_FRONT, 0.006,
                     P.BIN_IN_Z[1] - P.BIN_IN_Z[0], inward=-1)
    out.append(("舱底", c, a, s, (s[0], 0.006, s[2]), cc, "0.78 0.80 0.84", 0))
    # 4 舱顶
    c, a, s = plate(P.BIN_ROOF_REAR, P.BIN_ROOF_FRONT, P.BIN_ROOF_T,
                    P.BIN_IN_Z[1] - P.BIN_IN_Z[0], inward=+1)
    cc, _, _ = plate(P.BIN_ROOF_REAR, P.BIN_ROOF_FRONT, 0.006,
                     P.BIN_IN_Z[1] - P.BIN_IN_Z[0], inward=+1)
    out.append(("舱顶", c, a, s, (s[0], 0.006, s[2]), cc, "0.80 0.84 0.90", 0.55))
    # 5 顶层盖板
    c = (mid(*P.TOP_X), mid(*P.TOP_Y), mid(*P.TOP_Z))
    s = (P.TOP_X[1] - P.TOP_X[0], P.TOP_Y[1] - P.TOP_Y[0], P.TOP_Z[1] - P.TOP_Z[0])
    out.append(("顶盖", c, 0.0, s, (s[0], 0.005, s[2]), c, "0.75 0.85 0.95", 0.72))
    # 6 电池仓（同时是储物仓的后壁）
    c = (mid(*P.BATT_X), mid(*P.BATT_Y), mid(*P.BATT_Z))
    s = (P.BATT_X[1] - P.BATT_X[0], P.BATT_Y[1] - P.BATT_Y[0], P.BATT_Z[1] - P.BATT_Z[0])
    out.append(("电池仓", c, 0.0, s, s, c, "0.35 0.38 0.45", 0))
    # 7 前甲板立柱 —— 2026-08-17 新 STEP 重新量：8 根 6x6 方柱，Y -8.9~48.3
    # （旧版我建错过一次：位置估的，内侧面落在 z=-56.1，凭空在叶片边上造了条 3 mm 的缝，
    #   横放圆柱滚进去就卡死，害我查了大半天。所以这一版每根都按 STEP 的包络写。）
    for xc, zc in ((148.7, 9.0), (148.7, 44.5), (195.0, 9.0), (195.0, 44.5),
                   (146.2, 199.0), (146.2, 234.5), (192.5, 199.0), (192.5, 234.5)):
        nm = "立柱 x%.0f z%+.0f" % (xc, P.L(Z=zc) * 1000)
        c = (P.L(X=xc), P.L(Y=19.7), P.L(Z=zc))
        s = (0.006, 0.0572, 0.006)
        out.append((nm, c, 0.0, s, s, c, "0.55 0.58 0.62", 0))
    # 8 前甲板顶横梁（新 STEP：支架 Y48.3~52.3，两侧各一条）
    for x0, x1, z0, z1, nm in ((132.6, 236.8, 0.0, 50.0, "左横梁"),
                               (130.1, 234.3, 190.0, 240.0, "右横梁")):
        c = (P.L(X=(x0 + x1) / 2), P.L(Y=50.3), P.L(Z=(z0 + z1) / 2))
        s = ((x1 - x0) / 1000.0, 0.004, (z1 - z0) / 1000.0)
        out.append((nm, c, 0.0, s, s, c, "0.55 0.58 0.62", 0))
    # 9 相机桅杆（新 STEP：openmv支架-接顶板 X76~126 Y105.1~211.1 Z95~145）
    out.append(("桅杆", (P.L(X=101.0), P.L(Y=158.1), P.L(Z=120.0)), 0.0,
                (0.050, 0.106, 0.050), (0.050, 0.106, 0.050),
                (P.L(X=101.0), P.L(Y=158.1), P.L(Z=120.0)), "0.55 0.16 0.62", 0))
    # openmv 本体支架 X112.4~149.4 Y174.6~234 Z100~140
    out.append(("相机臂", (P.L(X=130.9), P.L(Y=204.3), P.L(Z=120.0)), 0.0,
                (0.037, 0.059, 0.040), (0.037, 0.059, 0.040),
                (P.L(X=130.9), P.L(Y=204.3), P.L(Z=120.0)), "0.55 0.16 0.62", 0))
    # 10 电机-联轴器-轮毂：底板边缘到车轮内侧面那 21.6 mm。
    #    上一版没建，看上去就是"轮子和车体之间有一段空气"。
    for sx in (+1, -1):
        for sz in (+1, -1):
            zc = sz * mid(abs(P.HUB_Z_IN), abs(P.HUB_Z_OUT))
            c = (sx * P.WHEEL_X, mid(*P.HUB_Y), zc)
            sz_ = (2 * P.HUB_X_HALF, P.HUB_Y[1] - P.HUB_Y[0], abs(P.HUB_Z_OUT - P.HUB_Z_IN))
            out.append(("传动-%s%s" % ("前" if sx > 0 else "后", "右" if sz > 0 else "左"),
                        c, 0.0, sz_, sz_, c, "0.45 0.47 0.50", 0))
    return out


def cyl_z(height, radius, subdivision):
    """轴向沿【Z】的圆柱碰撞体 —— 在本世界里就是【裸 Cylinder】，不要包 Pose。

    ⚠⚠ 2026-08-17 我在这里犯过一次代价很大的错，写清楚免得再犯：

    我以为 Webots 的 Cylinder 轴向是局部 +Y，于是给所有绕 Z 的铰链
    包了一层 `Pose { rotation 1 0 0 1.5708 }`。**方向反了。**
    用 worlds/wheel_only.wbt 实测（三个轮子自由落体，只看落稳高度）：

        裸 Cylinder          停在 29.75 mm（=半径）  接触线 dx=0.0  dz=32.0 mm
        Pose 包了 90° 的     停在 16.00 mm（=半高）  接触面 dx=62.7 dz=30.2 mm

    dz=32.0 正好是轮宽 —— 说明裸 Cylinder 的接触是【沿 Z 的一条线】，
    也就是它的轴本来就沿 Z，本来就是个正经轮子。
    包了 Pose 之后变成平躺的饼，车轴掉 13.75 mm，而底盘离地只有 4.95 mm，
    于是整车砸在肚皮上 —— 那一版"整车平躺、四个轮只有一个受力"就是这么来的。

    结论：**本世界（coordinateSystem NUE）里 Cylinder 的轴就是 +Z，裸写即可。**
    这个函数留着只是为了把这段教训钉在代码里，别再有人去"修"它。
    """
    return "Cylinder { height %s radius %s subdivision %d }" % (f(height), f(radius),
                                                                subdivision)


def scoop_shell(thick=None):
    """铲板 = 以【拨轮轴】为圆心的同心圆弧（2026-08-17 新构型）。

    用户定的形状：铲板【型面圆弧】的圆心与拨轮轴共点（不是安装点共点）。
    好处：叶尖半径 82.5、工作面半径 84 -> 间隙【全程恒定 1.5 mm】，
    叶片一次就能把整块铲板面扫干净，中途不需要抬铲板去躲。

    铲板占的角度区间 -152°~-114° 是按 CAD 型面点反算的（见 car_params 注释），
    全部在拨轮轴的【后下方】——铲板不伸到车头前面，也不捅进车厢里：
        -114° x=0.1804 离地  5.0 mm  前刃，贴地接料
        -133° x=0.1573 离地 20.3 mm  正好到门槛高度
        -152° x=0.1404 离地 42.3 mm  舱前脸外 0.4 mm，物块在这里脱手落进舱
    """
    thick = P.SCOOP_T if thick is None else thick
    R, N = P.SCOOP_ARC_R, 12
    cx, cy = P.SCOOP_ARC_C                     # 圆心在铲板局部系的位置
    a0, a1 = P.SCOOP_ARC_SPAN
    hub = P.PADDLE_PIVOT[1] + P.WHEEL_R        # 拨轮轴离地
    out = []
    for i in range(N):
        t0 = a0 + (a1 - a0) * i / N
        t1 = a0 + (a1 - a0) * (i + 1) / N
        tm = (t0 + t1) / 2
        seg = 2 * R * math.sin((t1 - t0) / 2) * 1.08
        # 【厚度到前端要收薄】板体长在背离圆心（= 朝下）的一侧，
        # 越靠近圆弧最低处，"往下长"越容易扎进地面。所以逐段把厚度卡到
        # "外表面刚好不入地"：(R + t)·|sin| <= 轴高。前端因此自然收成一个薄刃，
        # 这跟真件"前缘是薄而韧的刃口"也是一致的。
        tk = thick
        if math.sin(tm) < 0:
            # 限的是【盒子外下角】而不是外表面中点：盒子有长度，角比中点更低。
            # 上一版只限中点，结果碰撞体最低点还是入地 1.13 mm。
            lim = math.sqrt(max(0.0, (hub / abs(math.sin(tm))) ** 2 - (seg / 2) ** 2)) - R
            tk = max(P.SCOOP_EDGE_T, min(thick, lim))
            # 上面是按"中点角"解的近似，盒角实际比它再低一点点（实测还差 1 mm）。
            # 直接把盒子四个角算出来，低于地面就继续收薄，收到最薄为止。
            for _ in range(8):
                rc_ = R + tk / 2
                cy_ = cy + rc_ * math.sin(tm)
                lowest = (P.SCOOP_PIVOT[1] + cy_) + P.WHEEL_R \
                    - abs(seg / 2 * math.sin(tm + math.pi / 2)) \
                    - abs(tk / 2 * math.cos(tm + math.pi / 2))
                if lowest >= 0.0002 or tk <= P.SCOOP_EDGE_T:
                    break
                tk = max(P.SCOOP_EDGE_T, tk - 0.0004)
        rc = R + tk / 2
        out.append(((cx + rc * math.cos(tm), cy + rc * math.sin(tm), 0.0),
                    tm + math.pi / 2, (seg, tk, P.SCOOP_W)))

    # ---------------- 尾部舌头：新 CAD 消掉"出料坎"的那一段 ----------------
    # 圆弧后端只到 CAD X=128.9（离地 30.9 mm），而门槛在 X=121.81（离地 27.74 mm）。
    # 光有圆弧的话，铲板尾端比门槛【高 3.2 mm】，物块出舱还是要爬坎。
    # 新 CAD 在圆弧后面接了一段直的斜面，一路探到 X=121.6 / 离地 26.2 mm ——
    # 比门槛【低 1.5 mm】。物块推到门槛边是往下掉，不是往上爬。
    # 这一段【不在圆弧上】，必须单独建：往后延长圆弧只会更高，坎又回来了。
    (ax, ay), (bx, by) = P.SCOOP_TONGUE
    ax, ay = ax - P.SCOOP_PIVOT[0], ay - P.SCOOP_PIVOT[1]      # 换到铲板局部系
    bx, by = bx - P.SCOOP_PIVOT[0], by - P.SCOOP_PIVOT[1]
    dx, dy = bx - ax, by - ay
    ln = math.hypot(dx, dy)
    ang = math.atan2(dy, dx)
    tt = P.SCOOP_TONGUE_T if thick is None else max(P.SCOOP_TONGUE_T, thick * 0.6)
    # 盒心要沿法线往【下】偏半个厚度，让盒子的【上表面】落在实测的型面线上，
    # 否则舌头会整体抬高 tt/2，1.5 mm 的余量直接被吃掉。
    nx, ny = math.sin(ang), -math.cos(ang)
    if ny > 0:                                   # 法线必须朝【下】，否则舌头整体抬高 tt/2
        nx, ny = -nx, -ny
    out.append((((ax + bx) / 2 + nx * tt / 2, (ay + by) / 2 + ny * tt / 2, 0.0),
                ang, (ln, tt, P.SCOOP_W)))
    return out

def contact_props():
    L = []

    def cp(m1, m2, mu, extra=""):
        L.append("  ContactProperties { material1 \"%s\" material2 \"%s\" coulombFriction [ %s ]"
                 " bounce 0 bounceVelocity 0 softCFM 0.00005 softERP 0.5%s }" % (m1, m2, mu, extra))

    for w in ("fl", "fr", "rl", "rr"):
        # 麦轮 = 各向异性摩擦 + 绕接触法线转 ±45°（Webots 没有麦轮节点，这是标准近似）
        # 【麦轮接触，照 Webots 官方 KUKA youBot 的写法】
        # youbot.wbt 原文：coulombFriction [ 0, 2, 0 ]，frictionRotation ±0.785398 0，
        #                  forceDependentSlip [ 10, 0 ]
        # 我原来写的是 coulombFriction [ 1, 0.05 ] —— **两个值给反了**：
        # 第一个槽位对应的是【被 frictionRotation 转过去的那根轴】，也就是辊子轴，
        # 它必须接近 0（辊子自由滚，几乎不受力）；第二个槽位才是垂直方向的抓地力。
        # 我把 1（抓地）放在辊子轴上、0.05 放在垂直方向，等于把麦轮做成了
        # 一个"横向几乎不受力、纵向死抓"的怪东西 —— 横移当然一步都走不了。
        # forceDependentSlip 也不能漏：辊子轴 mu=0 时必须靠它给出可控的滑移率，
        # 否则接触是退化的。
        L.append("  ContactProperties { material1 \"wheel-%s\" material2 \"floor\""
                 " coulombFriction [ %s, %s, 0 ] frictionRotation %s 0"
                 " forceDependentSlip [ 10, 0 ]"
                 " bounce 0 bounceVelocity 0 softCFM 0.00005 softERP 0.5 }"
                 % (w, f(P.MU_ROLL_ALONG), f(P.MU_ROLL_CROSS), f(P.ROLLER_ROT[w])))
        cp("wheel-%s" % w, "zone", "0.6")
        cp("wheel-%s" % w, "wall", "0.5")
    for m in ("floor", "wall", "zone", "block"):
        cp("body", m, "0.30")
    heavy = " maxContactJoints 12"
    cp("block", "floor", f(P.MU_FLOOR_BLOCK), " rollingFriction 0.0005 0 0.0005" + heavy)
    cp("block", "zone", f(P.MU_FLOOR_BLOCK), " rollingFriction 0.0005 0 0.0005" + heavy)
    cp("block", "block", "0.35", heavy)
    cp("block", "wall", f(P.MU_WALL_BLOCK), heavy)
    cp("block", "bin", f(P.MU_BIN_BLOCK), heavy)
    cp("block", "scoop", f(P.MU_SCOOP_BLOCK), heavy)
    cp("block", "pusher", "0.30", heavy)
    # 柔性叶片：高摩擦 + 软 CFM 近似橡胶变形，避免把 10 g 物块打飞
    L.append("  ContactProperties { material1 \"block\" material2 \"blade\""
             " coulombFriction [ %s ] bounce 0 bounceVelocity 0 softCFM 0.0008"
             " softERP 0.25 maxContactJoints 12 }" % f(P.MU_BLADE_BLOCK))
    for m in ("floor", "zone", "wall"):
        cp("scoop", m, "0.30")
        cp("blade", m, "0.30")
        cp("bin", m, "0.30")
    return "\n".join(L)


def build():
    T = []
    A = T.append
    A("#VRML_SIM R2025a utf8")
    A("# ============================================================================")
    A("# 本文件由 build_world.py 从 car_params.py 生成 —— 不要手改，改动会被覆盖。")
    A("# 几何全部来自 智能小车.STEP 实测（2026-08-16 终稿）。")
    A("# ============================================================================")
    A("WorldInfo {")
    A("  # 25 mm 物块在 12 ms 步长下一步能走 2.4 mm，接触求解来不及收敛 —— 穿模主因。")
    A("  # 4 ms 让最小特征尺寸内至少有 6~10 个求解步；控制器按其整数倍运行。")
    A("  basicTimeStep 4")
    A("  coordinateSystem \"NUE\"")
    A("  defaultDamping Damping { linear 0.02 angular 0.05 }")
    A("  # 关掉自动休眠：仓内静止物块被 ODE 冻结后，推板推它时不会及时唤醒。")
    A("  physicsDisableTime 0")
    A("  contactProperties [")
    A(contact_props())
    A("  ]")
    A("}")
    A("DEF VIEW Viewpoint { orientation 1 0 0 -1.5708 position 0 4.2 0 fieldOfView 0.75 }")
    A("Background { skyColor [ 0.88 0.91 0.95 ] }")
    A("DirectionalLight { direction -0.5 -1 -0.4 intensity 1.2 castShadows TRUE }")
    A("")
    A("DEF FLOOR Solid { name \"floor\" translation 0 -0.015 0 contactMaterial \"floor\"")
    A("  children [ Shape { appearance PBRAppearance { baseColor 0.82 0.82 0.80 roughness 0.8 }")
    A("    geometry Box { size %s 0.03 %s } } ]" % (f(P.ARENA_X), f(P.ARENA_Z)))
    A("  boundingObject Box { size %s 0.03 %s } }" % (f(P.ARENA_X), f(P.ARENA_Z)))
    A("")
    A("# 目标区 = 高于地面 4 mm 的实体台面，不是油漆。物块要被真推上这 4 mm 才算送达。")
    tz = (-(P.ARENA_X / 2) + P.TARGET_ZONE[0] / 2, P.TARGET_STEP / 2,
          -(P.ARENA_Z / 2) + P.TARGET_ZONE[1] / 2)
    A("DEF TARGET_ZONE Solid { name \"target zone\" contactMaterial \"zone\"")
    A("  translation %s" % v3(tz))
    A("  children [ Shape { appearance PBRAppearance { baseColor 0.18 0.48 0.72 roughness 0.7 }")
    A("    geometry Box { size %s %s %s } } ]" % (f(P.TARGET_ZONE[0]), f(P.TARGET_STEP), f(P.TARGET_ZONE[1])))
    A("  boundingObject Box { size %s %s %s } }" % (f(P.TARGET_ZONE[0]), f(P.TARGET_STEP), f(P.TARGET_ZONE[1])))
    A("")
    hw = P.WALL_H / 2
    for nm, tx, tz_, sx, sz in (
            ("north", 0, P.ARENA_Z / 2 + P.WALL_T / 2, P.ARENA_X + 2 * P.WALL_T, P.WALL_T),
            ("south", 0, -(P.ARENA_Z / 2 + P.WALL_T / 2), P.ARENA_X + 2 * P.WALL_T, P.WALL_T),
            ("east", P.ARENA_X / 2 + P.WALL_T / 2, 0, P.WALL_T, P.ARENA_Z + 2 * P.WALL_T),
            ("west", -(P.ARENA_X / 2 + P.WALL_T / 2), 0, P.WALL_T, P.ARENA_Z + 2 * P.WALL_T)):
        A("DEF WALL_%s Solid { name \"%s wall\" contactMaterial \"wall\" translation %s %s %s"
          % (nm.upper(), nm, f(tx), f(hw), f(tz_)))
        A("  children [ Shape { appearance PBRAppearance { baseColor 0.70 0.72 0.75 roughness 0.85 }")
        A("    geometry Box { size %s %s %s } } ] boundingObject Box { size %s %s %s } }"
          % (f(sx), f(P.WALL_H), f(sz), f(sx), f(P.WALL_H), f(sz)))
    A("")
    A("# 裁判进程：只有它是 Supervisor。机器人本体 supervisor FALSE —— 全自主的硬边界。")
    A("DEF REFEREE Robot { name \"referee\" supervisor TRUE controller \"referee\"")
    A("  controllerArgs [ ] children [ ] }")
    A("")

    # ---------------- 机器人 ----------------
    A("DEF CAR Robot {")
    # 叶片参数面板（Webots 机器人窗口）。双击车体就能打开。
    # 只挂窗口，不改任何物理 —— 窗口能改的"热改项"是控制器参数，
    # "冷改项"要写回 JSON + 重新 build_world 才生效，窗口里已经写清楚了。
    A("  window \"blade_panel\"")
    A("  # 局部系：+X 车头，+Y 上，+Z 车右（右手系）。原点 = 四轮轴心中心，高度 = 轮轴高。")
    A("  translation -1.10 %s -0.55" % f(P.WHEEL_R))
    A("  rotation 0 1 0 0.6")
    A("  name \"car\"")
    A("  contactMaterial \"body\"")
    A("  supervisor FALSE")
    A("  controller \"car_controller\"")
    A("  controllerArgs [ ]")
    A("  children [")
    # --- IMU ---
    A("    # JY901S（MPU9250 内核）。按【六轴】用：只取角速度与加速度，磁力计不用 ——")
    A("    # 车上四个直流电机 + 两块 L298N 会把地磁淹掉（选材清单第五节）。")
    A("    # 绝对航向由侧向双 ToF 给出，不是磁力计，也不是 InertialUnit。")
    A("    Pose { translation %s children [" % v3(P.IMU_POS))
    A("      Gyro { name \"gyro\" }")
    A("      Accelerometer { name \"accel\" }")
    A("    ] }")
    # --- ToF ---
    for nm, d in P.TOF.items():
        rot = "0 1 0 %s" % f(d["yaw"])
        A("    DistanceSensor { name \"%s\" translation %s rotation %s" % (nm, v3(d["pos"]), rot))
        A("      type \"generic\" numberOfRays %d aperture %s" % (P.TOF_RAYS, f(P.TOF_FOV)))
        A("      lookupTable [ 0 0 0, %s %s %s, %s %s %s ]"
          % (f(P.TOF_MIN), f(P.TOF_MIN), f(P.TOF_NOISE),
             f(P.TOF_RANGE), f(P.TOF_RANGE), f(P.TOF_NOISE)))
        A("      children [ Shape { appearance PBRAppearance { baseColor 0.1 0.1 0.1 }")
        A("        geometry Box { size 0.0075 0.0182 0.0195 } } ] }")
    # --- Camera ---
    ax = camera_rotation(P.CAM_PITCH)
    A("    # OpenMV Cam H7 Plus：OV5640 + 2.8 mm F2.0，HFOV 70.8°/VFOV 55.6°（选材清单）。")
    A("    # 位姿取自 CAD 的 openmv视场范围 参考体：光心离地 %.1f mm、俯角 %.2f°。"
      % (P.CAM_H * 1000, math.degrees(P.CAM_PITCH)))
    A("    Camera { name \"openmv\" translation %s rotation %s" % (v3(P.CAM_POS), v3(ax[:3]) + " " + f(ax[3])))
    A("      fieldOfView %s width %d height %d near 0.03 far 4.0 noise %s"
      % (f(P.CAM_HFOV), P.CAM_W, P.CAM_H_PX, f(P.CAM_NOISE)))
    A("      children [ Shape { appearance PBRAppearance { baseColor 0.05 0.05 0.06 }")
    A("        geometry Box { size 0.010 0.035 0.035 } } ] }")
    A("    # 左上角 HUD：把三路 ToF / 陀螺 / 编码器 / 额定占用画出来。")
    A("    # 这是【车自己画自己的读数】，不是上帝视角 —— 画的就是控制器手里那份数。")
    A("    Display { name \"hud\" width 330 height 200 }")
    A("")
    # --- 车体视觉件 ---
    mv = mesh("chassis", "0.70 0.74 0.78")
    if mv:
        A("    # 车体外形 = CAD 实体网格（碰撞体在下面的 boundingObject 里，仍是凸体）")
        A("    " + mv)
    else:
        for nm, c, a, s, cs, cc, col, tr in chassis_pieces():
            A("    # %s" % nm)
            A("    " + box_vis(c, a, s, col, tr))
    A("")
    # --- 铲板 ---
    A("    # ================= 铲板（舵机 A，STS3032）=================")
    A("    # 铰轴 = CAD 轴#1 (128.8, 2.5)，Ø6 沿 Z。0° = CAD 落下位（最低点离地 %.2f mm）。"
      % (P.SCOOP_LOW_H * 1000))
    A("    HingeJoint {")
    A("      jointParameters HingeJointParameters { axis 0 0 1 anchor %s %s 0 dampingConstant 0.0008 }"
      % (f(P.SCOOP_PIVOT[0]), f(P.SCOOP_PIVOT[1])))
    A("      device [")
    # 铲板同理：质量比叶片还小，20 rad/s² 明显偏保守，提到 200。
    A("        RotationalMotor { name \"scoop motor\" maxVelocity %s acceleration 200"
      % f(P.SCOOP_W_MAX * 1.02))
    A("          maxTorque %s minPosition %s maxPosition %s }"
      % (f(P.SERVO_RATED_NM), f(P.SCOOP_RANGE[0]), f(P.SCOOP_RANGE[1])))
    A("        PositionSensor { name \"scoop sensor\" }")
    A("      ]")
    A("      endPoint DEF SCOOP_HUB Solid { translation %s %s 0 name \"scoop hub\""
      % (f(P.SCOOP_PIVOT[0]), f(P.SCOOP_PIVOT[1])))
    A("        children [")
    A("          Shape { appearance PBRAppearance { baseColor 0.5 0.5 0.55 } geometry")
    A("            Cylinder { height %s radius %s subdivision 12 } }"
      % (f(P.SCOOP_W * 0.2), f(P.SCOOP_HUB_R)))
    A("          # 【铲板是软&韧的柔性件】：舵机驱动这个轮毂，铲板本体通过扭簧铰链挂上去。")
    A("          # 叶片扫过铲板时两者互相让位，这是设计意图，不是干涉缺陷。")
    A("          # 舵机位置传感器读的是【轮毂角】——真实总线舵机回读的也是它自己的轴角，")
    A("          # 铲板实际角度与它差一个挠曲量，这个差正是柔性件的物理含义。")
    A("          HingeJoint {")
    A("            jointParameters HingeJointParameters { axis 0 0 1 anchor 0 0 0")
    A("              springConstant %s dampingConstant %s }"
      % (f(P.SCOOP_SPRING), f(P.SCOOP_DAMPING)))
    A("            endPoint DEF SCOOP Solid { translation 0 0 0 name \"scoop\" contactMaterial \"scoop\"")
    A("              children [")
    # 铲板改成同心圆弧之后，老 CAD 网格（scoop.stl）已经不是这个形状了，
    # 再拿它当视觉就会"看到的和碰到的不是一个东西"。所以视觉直接用弧段本身。
    for c, a, sz in scoop_shell():
        A("                " + box_vis(c, a, sz, "0.30 0.62 0.45"))
    A("              ]")
    A("              boundingObject Group { children [")
    for c, a, sz in scoop_shell(P.SCOOP_T_COL):
        A("                " + box_pose(c, a, sz, geom=False))
    A("              ] }")
    A("              physics Physics { density -1 mass %s }" % f(P.MASS_SCOOP))
    A("            } }")
    A("        ]")
    A("        boundingObject " + cyl_z(P.SCOOP_W * 0.2, P.SCOOP_HUB_R, 8))
    A("        physics Physics { density -1 mass 0.012 }")
    A("      }")
    A("    }")
    A("")
    A("    # ================= 拨轮（舵机 B，STS3032）=================")
    A("    # 铰轴 = CAD 轴#2 (200.58, 63.76)，离地 %.2f mm；叶尖半径 %.1f mm。"
      % ((P.PADDLE_PIVOT[1] - G) * 1000, P.PADDLE_BLADE_R1 * 1000))
    A("    # 0° = 叶片水平朝前；停放 %.0f°（整条叶片都在相机视场之外）。"
      % math.degrees(P.PADDLE_PARK))
    A("    # 叶片【柔性】：扭簧串在舵机与物块之间，能传给 10 g 物块的力由扭簧封顶。")
    A("    # 上一版把它换成刚性板 -> 整车楔死开不动，别再换。")
    A("    HingeJoint {")
    A("      jointParameters HingeJointParameters { axis 0 0 1 anchor %s %s 0 dampingConstant 0.0004 }"
      % (f(P.PADDLE_PIVOT[0]), f(P.PADDLE_PIVOT[1])))
    A("      device [")
    # 【角加速度从 30 提到 400】原来 30 rad/s² 是随手写的保守值，代价很实在：
    # 扫入 165°(2.88 rad) 时，光加减速就要 2 x 7.5/30 = 0.5 s，
    # 一轮进料里【一半时间花在爬速度上】，把 maxVelocity 提上去完全没用。
    # 按物理算：叶片+轮毂转动惯量 3.2e-5 kg·m²，额定扭矩 0.267 N·m
    # -> 理论角加速度 8300 rad/s²。给减速箱折算惯量和控制器爬升留 20 倍余量，
    # 取 400 rad/s²（加速到 7.5 只要 19 ms）。仍然是保守值，不是理论极限。
    A("        RotationalMotor { name \"paddle motor\" maxVelocity %s acceleration 400"
      % f(P.PADDLE_W_MAX * 1.02))
    # 【不写 min/maxPosition】—— 拨轮要连续整圈转：半圈把物块扫进舱，半圈把叶片带出舱口。
    # 写了限位就转不满一圈，物块会被叶片回摆时扒拉出来。
    if P.PADDLE_RANGE is None:
        A("          maxTorque %s }" % f(P.SERVO_RATED_NM))
    else:
        A("          maxTorque %s minPosition %s maxPosition %s }"
          % (f(P.SERVO_RATED_NM), f(P.PADDLE_RANGE[0]), f(P.PADDLE_RANGE[1])))
    A("        PositionSensor { name \"paddle sensor\" }")
    A("      ]")
    A("      endPoint DEF PADDLE Solid { translation %s %s 0 name \"paddle\" contactMaterial \"blade\""
      % (f(P.PADDLE_PIVOT[0]), f(P.PADDLE_PIVOT[1])))
    A("        children [")
    mv = mesh("paddle", "0.12 0.38 0.80")
    if mv:
        A("          " + mv)
    else:
        A("          Shape { appearance PBRAppearance { baseColor 0.10 0.40 0.82 roughness 0.6 }")
        A("            geometry Cylinder { height %s radius %s subdivision 16 } }"
          % (f(P.PADDLE_W), f(P.PADDLE_HUB_R)))
    # ============ 叶片：直/弧形 x 单片/双片，**双片是一体件** ============
    # 【用户 2026-08-18 纠正："双叶就是一体式的啊"】上一版我做成了两个独立的扭簧铰链，
    # 那等于两片各自挂在轮毂上、互不相干。实件是**一次成型的一个零件**：
    # 两条叶臂长在同一个根部上，共用一个根部铰链、一根扭簧，
    # 受力时两臂一起偏转，不会一片让位另一片不动。
    # 建模上的差别很实在：一体件的等效根部刚度是【两臂并联】，
    # 而且两臂之间是刚性的 —— 短臂被顶住时长臂跟着一起退，这正是"协同"的意思。
    def arm_boxes(alpha, r0, r1, fat=1.0):
        """一条叶臂在【叶片根部坐标系】里的盒子列表 (中心x, 中心y, 转角, 长度)。

        根部坐标系原点在铰链轴上，+X 指向第一条臂。alpha 是这条臂相对 +X 的夹角。
        r0/r1 传【视觉半径】时得到可见外形；传【碰撞半径】时得到碰撞体。
        """
        ln = (r1 - r0) * fat
        out = []
        if abs(P.BLADE_CURVE) < 1e-6:
            out.append(((r0 + ln / 2) * math.cos(alpha),
                        (r0 + ln / 2) * math.sin(alpha), alpha, ln))
        else:
            n, th = 6, P.BLADE_CURVE
            Rc = ln / abs(th)
            sgn = 1.0 if th > 0 else -1.0
            for i in range(n):
                a0 = th * (i / n - 0.5)
                a1 = th * ((i + 1) / n - 0.5)
                am = (a0 + a1) / 2
                # 先在"沿 +X 的直臂"里排好，再整体绕根部转 alpha
                lx = r0 + ln / 2 + Rc * math.sin(am)
                ly = sgn * Rc * (1 - math.cos(am))
                ca, sa = math.cos(alpha), math.sin(alpha)
                out.append((lx * ca - ly * sa, lx * sa + ly * ca, alpha + am,
                            2 * Rc * math.sin(abs(a1 - a0) / 2) * 1.06))
        return out

    arms = [(0.0, P.PADDLE_BLADE_R0, P.PADDLE_BLADE_R1)]
    if P.BLADE_N >= 2:
        # 第二条臂【落后】第一条一个角度：扫入是负向转，所以放在 +BLADE2_OFF，
        # 扫的时候短臂先到、长臂随后 —— 前面拦一下、后面扫进去。
        arms.append((P.BLADE2_OFF, P.PADDLE_BLADE_R0, P.BLADE2_R1))

    # ---- 碰撞半径 != 视觉半径 ----------------------------------------------
    # check_clipping.py 对 paddle.stl 实测：叶片在轮毂坐标系里 X 从 -4.39 伸到
    # 84.00 mm，而名义叶根/叶尖是 4.5 / 82.52 mm。也就是说实件根部有一段【伸到轴
    # 后面】的过渡料，叶尖也比名义值长。2026-08-16 那版按名义叶长给碰撞盒，结果
    # 叶尖 1.5 mm 是"看得见碰不着"的，物块从叶尖穿过去。
    # 2026-08-18 重写成一体件时我又把这条丢了（碰撞盒只盖 2.9~84.1 mm），
    # 于是整局一个都收不到。碰撞体【绝不能小于真实件】，这里按实测范围补回来：
    #   根部一律拉到 PADDLE_COL_X[0]，叶尖在名义值上加实测余量 COL_TIP_EXTRA。
    # 用【相对名义尺寸的偏置】，不要用写死的绝对端点 —— 预设会改叶长，
    # 写死端点的话短叶片的碰撞盒会比真件长一大截（dual_tpu 短臂就差 19 mm）。
    COL_R0 = P.PADDLE_BLADE_R0 - P.PADDLE_COL_ROOT_EXTRA    # 默认 -0.0055
    COL_TIP_EXTRA = P.PADDLE_COL_TIP_EXTRA                  # +0.00248
    boxes, cboxes, mass, k_tot = [], [], 0.0, 0.0
    for alpha, r0, r1 in arms:
        boxes += arm_boxes(alpha, r0, r1)
        cboxes += arm_boxes(alpha, COL_R0, r1 + COL_TIP_EXTRA)
        ln = r1 - r0
        mass += max(0.001, P.BLADE_RHO * P.PADDLE_W * P.PADDLE_BLADE_T * ln)
        # 一体件 = 两臂并联，根部等效刚度相加（各自按自己的自由长算）
        k_tot += (P.PADDLE_SPRING if P.BLADE_E_MPA is None else
                  P._blade_stiffness(P.BLADE_E_MPA, P.PADDLE_W, P.PADDLE_BLADE_T, ln))

    A('          # 叶片本体：%d 条臂长在同一个根部上，共用一个扭簧铰链（一体件）'
      % len(arms))
    # 【铰链必须落在叶根，不能和电机轴同心】—— 这是重写成一体件时踩的坑，值得记死。
    # 我一开始把 anchor 写成 (0,0,0)，也就是和拨轮电机的轴同心。几何看着一模一样，
    # 结果整局"一次都没碰到东西"：叶片扫过物块，电机却读不到任何负载。
    # 原因是力学的：接触力作用在叶片上，通过铰链销传回轮毂。
    #   · 销子和电机轴【同心】时，这个力【过轴心】，对电机轴的力臂是 0 -> 力矩为 0，
    #     电机只能感觉到扭簧那一点点回复力矩（10 g 物块 -> 远低于 0.020 N·m 的接触门限）。
    #   · 销子偏置 R0=4.5 mm 时，销子力对电机轴有力臂，接触力才传得到扭矩反馈上。
    # 而进料"碰到没碰到"的判据 (_guard) 用的正是电机扭矩 —— 同心等于把这条链路掐断。
    # 物理上偏置也是对的：柔性叶片的等效铰链在【柔性段的根部】，即轮毂外缘 R0 处，
    # 不在轴心。
    _r0 = P.PADDLE_BLADE_R0
    A('          HingeJoint {')
    A('            jointParameters HingeJointParameters { axis 0 0 1 anchor %s 0 0'
      % f(_r0))
    A('              springConstant %s dampingConstant %s }'
      % (f(k_tot), f(P.PADDLE_DAMPING * len(arms))))
    A('            endPoint Solid { translation %s 0 0 name "paddle blade"'
      ' contactMaterial "blade"' % f(_r0))
    A('              children [')
    for bx, by, ang, sl in boxes:
        A('                Pose { translation %s %s 0 rotation 0 0 1 %s children ['
          % (f(bx - _r0), f(by), f(ang)))
        # 【叶片颜色不能乱改 —— 它是本车视野里最大的一块自身表面】
        # 2026-08-18 我把叶片从蓝改成橙 (0.90 0.55 0.15)，整局收集率直接塌到 1/12。
        # 原因：停放角 PADDLE_PARK=-60°，叶片正好垂在相机视场里，而橙色在
        # vision.classify() 的黄判据 (R>130, G>95, B<0.62G, |R-G|<90) 边界上，
        # 光照一变就被判成【黄色圆柱】，反投影出来是车前 0.22 m 的"物块"。
        # 车于是一遍遍开去收一个不存在的东西（真物块其实在 0.44 m 外）。
        # 蓝色 (0.08 0.34 0.72) 在红/黄两条判据下都是死的 R=20，安全。
        A('                  Shape { appearance PBRAppearance { baseColor 0.08 0.34 0.72'
          ' roughness 0.7 } geometry Box { size %s %s %s } } ] }'
          % (f(sl), f(P.PADDLE_BLADE_T), f(P.PADDLE_W)))
    A('              ]')
    A('              boundingObject Group { children [')
    for bx, by, ang, sl in cboxes:
        A('                Pose { translation %s %s 0 rotation 0 0 1 %s children ['
          % (f(bx - _r0), f(by), f(ang)))
        A('                  Box { size %s %s %s } ] }'
          % (f(sl), f(P.PADDLE_BLADE_T_COL), f(P.PADDLE_W)))
    A('              ] }')
    A('              physics Physics { density -1 mass %s }' % f(mass))
    A('            } }')
    A("        ]")
    A("        boundingObject " + cyl_z(P.PADDLE_W, P.PADDLE_HUB_R, 10))
    A("        physics Physics { density -1 mass %s damping Damping { linear 0 angular 0.02 } }"
      % f(P.MASS_PADDLE_HUB))
    A("      }")
    A("    }")
    A("")
    # --- 推板 ---
    A("    # ================= 卸料推板（舵机 C + m1z24 齿轮齿条）=================")
    A("    # 推板前脸行程 %.0f mm。" % (P.PUSHER_STROKE * 1000))
    A("    # 齿条已按你们要求删掉（后面还要调结构，先别让它伸出车外）。")
    A("    # 行程按实际需要定：电池仓前脸 X_cad -88 -> 舱口 X_cad 118，储物仓全覆盖无死区。")
    plate_cx = P.PUSHER_HOME_X - P.PUSHER_PLATE_T / 2
    A("    SliderJoint {")
    A("      jointParameters JointParameters { axis 1 0 0 minStop -0.002 maxStop %s dampingConstant 0.6 }"
      % f(P.PUSHER_STROKE + 0.002))
    A("      device [")
    A("        LinearMotor { name \"pusher motor\" maxVelocity %s maxForce %s minPosition 0 maxPosition %s }"
      % (f(P.PUSHER_V_MAX * 1.02), f(P.PUSHER_F_STALL), f(P.PUSHER_STROKE)))
    A("        PositionSensor { name \"pusher sensor\" }")
    A("      ]")
    A("      endPoint DEF PUSHER Solid { translation %s %s %s name \"pusher\" contactMaterial \"pusher\""
      % (f(plate_cx), f(mid(*P.PUSHER_PLATE_Y)), f(mid(*P.PUSHER_PLATE_Z))))
    A("        children [ %s ]" % (mesh("pusher", "0.94 0.45 0.10") or
      ("Shape { appearance PBRAppearance { baseColor 0.94 0.45 0.10 roughness 0.65 } geometry Box { size %s %s %s } }"
       % (f(P.PUSHER_PLATE_T), f(P.PUSHER_PLATE_Y[1] - P.PUSHER_PLATE_Y[0]),
          f(P.PUSHER_PLATE_Z[1] - P.PUSHER_PLATE_Z[0])))))
    A("        boundingObject Box { size %s %s %s }"
      % (f(P.PUSHER_PLATE_T), f(P.PUSHER_PLATE_Y[1] - P.PUSHER_PLATE_Y[0]),
         f(P.PUSHER_PLATE_Z[1] - P.PUSHER_PLATE_Z[0])))
    A("        physics Physics { density -1 mass %s }" % f(P.MASS_PUSHER))
    A("      }")
    A("    }")
    A("")
    # --- 车轮 ---
    A("    # ================= 四个麦轮 =================")
    A("    # 名字与几何一致：+Z = 车右。上一版名字左右反了（Code Review 第 9 条）。")
    for key, nm, sx, sz in (("fl", "front left", +1, -1), ("fr", "front right", +1, +1),
                            ("rl", "rear left", -1, -1), ("rr", "rear right", -1, +1)):
        ax_, az = sx * P.WHEEL_X, sz * P.WHEEL_Z
        A("    HingeJoint {")
        A("      jointParameters HingeJointParameters { axis 0 0 1 anchor %s 0 %s"
          % (f(ax_), f(az)))
        A("        # 阻尼由电机空载电流反推：kt*i0 = 0.18*0.05 = 0.009 N·m @ 33 rad/s")
        A("        # -> 0.00027 N·m·s/rad。旧值 0.02 是照【比实物强 3 倍】的假电机配的，")
        A("        # 单它一项就把最高速卡在 0.2 m/s（0.171/0.02/0.02975），是建模假象不是物理。")
        A("        dampingConstant 0.0003 staticFriction 0.002 }")
        A("      device [")
        A("        RotationalMotor { name \"%s wheel motor\" maxVelocity %s maxTorque %s }"
          % (nm, f(P.MOTOR_NOLOAD_W * 1.02), f(P.MOTOR_STALL_NM)))
        A("        PositionSensor { name \"%s wheel sensor\" }" % nm)
        A("      ]")
        A("      endPoint DEF WHEEL_%s Solid { translation %s 0 %s name \"%s wheel\""
          % (key.upper(), f(ax_), f(az), nm))
        A("        contactMaterial \"wheel-%s\"" % key)
        wm = mesh("wheel_%s" % ("r" if sz > 0 else "l"), "0.13 0.13 0.15")
        A("        children [ %s ]" % (wm or
          ("Shape { appearance PBRAppearance { baseColor 0.10 0.10 0.12 roughness 1 } "
           "geometry Cylinder { height %s radius %s subdivision 24 } }"
           % (f(P.WHEEL_W), f(P.WHEEL_R)))))
        A("        boundingObject " + cyl_z(P.WHEEL_W, P.WHEEL_R, 16))
        A("        physics Physics { density -1 mass %s }" % f(P.MASS_WHEEL))
        A("      }")
        A("    }")
    A("  ]")
    A("  boundingObject Group { children [")
    A("    # 碰撞体一律【只向背离物块的一侧加厚】—— ODE 对薄 Box 条件数极差，")
    A("    # 但朝向物块的那个面位置一点没变，接触几何不受影响。")
    for nm, c, a, s, cs, cc, col, tr in chassis_pieces():
        A("    " + box_pose(cc, a, cs, geom=False) + "   # %s" % nm)
    A("  ] }")
    A("  physics Physics { density -1 mass %s centerOfMass [ %s ] }"
      % (f(P.MASS_BODY), v3(P.COM_BODY)))
    A("}")
    return "\n".join(T) + "\n"


# ---------------------------------------------------------------- 自检
def selfcheck():
    bad, warn, info = [], [], []

    def chk(cond, msg, hard=True):
        (bad if hard else warn).append(msg) if not cond else None

    # C-A 底盘一切最低点必须高于目标区 4 mm 台面
    clr = (P.BASE_Y[0] - G)
    chk(clr > P.TARGET_STEP, "底板离地 %.2f mm <= 目标区台面 4 mm，开不上台面" % (clr * 1000))
    chk(clr - P.TARGET_STEP > 0.002,
        "底板离地仅比台面高 %.2f mm，余量 < 2 mm，上台面必刮" % ((clr - P.TARGET_STEP) * 1000), hard=False)
    # C-A 铲板（同心圆弧构型）。SCOOP_LOW_H 是【老 CAD 弯壳】的最低点，
    # 现在的铲板就是 scoop_shell() 那些弧段，最低点得从它们身上量。
    sc_low = min((P.SCOOP_PIVOT[1] + c[1] - abs(sz[0] / 2 * math.sin(a))
                  - abs(sz[1] / 2 * math.cos(a))) - G
                 for c, a, sz in scoop_shell(P.SCOOP_T_COL))
    chk(sc_low > -0.0005, "铲板碰撞体最低点 %.2f mm 已经扎进地面，会犁地" % (sc_low * 1000),
        hard=False)
    if sc_low <= P.TARGET_STEP:
        info.append("铲板前刃最低 %.2f mm，低于目标区台面 4 mm，上台面前必须先抬起（设计如此）"
                    % (sc_low * 1000))
    # C-B 拨轮扫掠圆
    low = (P.PADDLE_PIVOT[1] - P.PADDLE_BLADE_R1) - G
    if low <= 0:
        info.append("叶尖扫掠最低点 %.2f mm 在地面以下，靠柔性挠曲让位（设计如此）" % (low * 1000))
    # C-C 拨轮 vs 舱顶前缘 / 铲板
    ax_, ay = P.PADDLE_PIVOT
    # 【叶片与铲板都是软&韧的柔性件】——扫掠圆切入结构是设计意图（互相让位），
    # 不是干涉缺陷。所以这里只报【挠曲量】，不判风险。挠曲量太大才是问题。
    # 铲板已经改成【与叶尖同心】的圆弧，间隙全程恒定，不再需要逐点报挠曲量。
    # 这里直接把恒定间隙报出来，反倒是它变了才要警觉。
    gap = P.SCOOP_ARC_R - P.PADDLE_BLADE_R1
    chk(gap > 0, "铲板工作面半径 %.1f 小于叶尖半径 %.1f，叶片会直接铲进铲板"
        % (P.SCOOP_ARC_R * 1000, P.PADDLE_BLADE_R1 * 1000))
    info.append("叶尖-铲板间隙【全程恒定 %.1f mm】（同心，%.0f°~%.0f° 一次扫完）"
                % (gap * 1000, math.degrees(P.SCOOP_ARC_SPAN[0]),
                   math.degrees(P.SCOOP_ARC_SPAN[1])))
    for nm, pt in (("舱顶前缘", P.BIN_ROOF_FRONT),):
        d = math.hypot(pt[0] - ax_, pt[1] - ay)
        # 只有【行程真的扫得到】的那些点才算数。改成"扫到 -180 再原路退回"之后，
        # 有的点已经落在行程之外，再报就是虚惊。
        a_pt = math.atan2(pt[1] - ay, pt[0] - ax_)
        for k in (-2 * math.pi, 0.0, 2 * math.pi):
            if P.PADDLE_RANGE[0] <= a_pt + k <= P.PADDLE_RANGE[1]:
                if d < P.PADDLE_BLADE_R1:
                    info.append("叶片扫过%s（%.0f°处）时需挠曲 %.1f mm（柔性件，设计如此）"
                                % (nm, math.degrees(a_pt + k), (P.PADDLE_BLADE_R1 - d) * 1000))
                break
        else:
            if d < P.PADDLE_BLADE_R1:
                info.append("%s 在扫掠圆内但【不在行程内】(%.0f° 不在 %.0f~%.0f°)，扫不到，不算干涉"
                            % (nm, math.degrees(a_pt), math.degrees(P.PADDLE_RANGE[0]),
                               math.degrees(P.PADDLE_RANGE[1])))
    # C-D 推板
    chk(P.PUSHER_HOME_X <= P.BATT_X[1] + 0.004,
        "推板起点 %.1f 没贴到电池仓前脸 %.1f，中间会留死区"
        % (P.PUSHER_HOME_X * 1000, P.BATT_X[1] * 1000), hard=False)
    # C-0 接地检查。**这条是 2026-08-17 整局失败之后加的，别删。**
    # Webots 的 Cylinder 轴向是 +Y，本车所有转动副的轴是 Z；忘了转 90° 的话
    # 轮子碰撞体变成"立着的饼"，四个轮子成了四个凸轮，整车靠底板蹭地。
    # 这种错在日志里只表现为"扭矩很大、走不动"，非常难反查，所以必须在生成时就拦住。
    import os as _os
    _wbt = _os.path.join(_os.path.dirname(_os.path.abspath(__file__)),
                         "worlds", "collection_route_study.wbt")
    body_txt = io.open(_wbt, encoding="utf-8").read() if _os.path.exists(_wbt) else ""
    chk("boundingObject Pose { rotation 1 0 0 1.5708 children [ Cylinder" not in body_txt,
        "有 Cylinder 被 Pose{rotation 1 0 0 1.5708} 包着当碰撞体 —— 方向反了！"
        "NUE 世界里 Cylinder 的轴本来就是 +Z（= 铰轴），裸写即可。"
        "包一层 90° 会把轮子转成平躺的饼、车轴掉 13.75 mm、整车砸在肚皮上。"
        "实测见 worlds/wheel_only.wbt")
    wheel_low = -P.WHEEL_R                       # Z 向圆柱，最低点与转角无关
    chassis_low = min(c[1] - sz[1] / 2 for _, c, _, sz, _, _, _, _ in chassis_pieces())
    print("--- 接地检查：轮子碰撞体最低点 %.2f mm（=地面，与转角无关）；"
          "底盘最低碰撞点离地 %.2f mm ---"
          % ((wheel_low - G) * 1000, (chassis_low - G) * 1000))
    chk(chassis_low > wheel_low + 0.002,
        "底盘碰撞体最低点只比轮子低点高 %.2f mm，车会拿肚皮蹭地"
        % ((chassis_low - wheel_low) * 1000))

    chk(P.PUSHER_TURNS <= 1.0,
        "推板要转 %.2f 圈，STS3032 舵机模式只有 1 圈 —— 必须走电机模式 + 多圈计数"
        % P.PUSHER_TURNS, hard=False)
    span = math.degrees(P.PADDLE_RANGE[1] - P.PADDLE_RANGE[0])
    chk(span <= 360.0, "拨轮行程 %.0f° 超过一圈，STS3032 位置模式放不下" % span, hard=False)
    print("--- 拨轮行程 %.0f°~%.0f°（跨度 %.0f°，一圈之内，位置模式够用）---"
          % (math.degrees(P.PADDLE_RANGE[0]), math.degrees(P.PADDLE_RANGE[1]), span))
    chk(P.PUSHER_PLATE_Y[0] > P.BIN_FLOOR_FRONT[1],
        "推板下沿低于进舱门槛，推到头会卡住舱底前缘")
    # C-D2 推板不能撞铲板（同一 Robot 内不自碰撞，Webots 不会报，只能几何保证）
    # 【2026-08-18 这条校核本身是错的，改掉】原来拿【圆弧中心线】的端点当"铲板尾端"，
    # 漏了碰撞盒的半厚和角点外扩，把真实尾端算大了 4.2 mm；
    # 更要命的是它只算 0° 姿态，而卸货时铲板是抬到 SCOOP_LIFT 的，
    # 抬起来尾端还会【继续往舱里缩】（跷跷板：前刃抬高 = 尾端下沉且后移）。
    # 现在改成扫真实碰撞轮廓，并且扫遍整个抬角范围取最坏值。
    def _scoop_rear_x(lift):
        sx, sy = P.SCOOP_PIVOT
        ca, sa = math.cos(lift), math.sin(lift)
        best = 1e9
        for c, ang, sz in scoop_shell(P.SCOOP_T_COL):
            hw, hh = sz[0] / 2.0, sz[1] / 2.0
            cb, sb = math.cos(ang), math.sin(ang)
            for ex in (-hw, hw):
                for ey in (-hh, hh):
                    px = c[0] + ex * cb - ey * sb
                    py = c[1] + ex * sb + ey * cb
                    qx = sx + px * ca - py * sa
                    qy = sy + px * sa + py * ca
                    if P.PUSHER_PLATE_Y[0] - 0.002 <= qy <= P.PUSHER_PLATE_Y[1]:
                        best = min(best, qx)
        return best
    _scoop_rear = min(_scoop_rear_x(math.radians(a)) for a in (0, 10, 20, 30, 40, 45))
    chk(P.PUSHER_END_X < _scoop_rear - 0.001,
        "推板终点 %.1f 会顶死铲板尾端 %.1f（整个抬角范围内的最坏值）" %
        (P.PUSHER_END_X * 1000, _scoop_rear * 1000))
    # 卸货用的抬角单独再报一次，方便对着 car_params 的注释核
    chk(abs(_scoop_rear_x(P.SCOOP_UNLOAD) - P.PUSHER_TAIL_CLEAR_X) < 0.0008,
        "car_params.PUSHER_TAIL_CLEAR_X=%.1f 与实测尾端 %.1f 对不上（CAD 改过就要同步）" %
        (P.PUSHER_TAIL_CLEAR_X * 1000, _scoop_rear_x(P.SCOOP_UNLOAD) * 1000), hard=False)
    # C-E0 底板缺口必须罩得住铲板，否则物块进不来
    chk(P.BASE_NOTCH_Z[1] - P.BASE_NOTCH_Z[0] >= P.SCOOP_W,
        "底板缺口宽 %.1f mm < 铲板宽 %.1f mm" %
        ((P.BASE_NOTCH_Z[1] - P.BASE_NOTCH_Z[0]) * 1000, P.SCOOP_W * 1000))
    chk(P.BASE_NOTCH_X[0] <= P.BIN_FLOOR_FRONT[0] + 0.006,
        "底板缺口后沿 %.1f 落在车厢口 %.1f 之后，物块会被底板挡住" %
        (P.BASE_NOTCH_X[0] * 1000, P.BIN_FLOOR_FRONT[0] * 1000))
    # C-E 舱口尺寸 vs 物块
    sill = P.BIN_FLOOR_FRONT[1] - G
    chk(P.BIN_IN_Z[1] - P.BIN_IN_Z[0] > 1.2 * P.BLOCK_YELLOW[0], "舱内净宽不足")
    # C-F 相机视场
    near = P.CAM_H / math.tan(P.CAM_PITCH + math.atan(math.tan(P.CAM_HFOV / 2) * P.CAM_H_PX / P.CAM_W))
    far = P.CAM_H / math.tan(P.CAM_PITCH - math.atan(math.tan(P.CAM_HFOV / 2) * P.CAM_H_PX / P.CAM_W))
    near_x, far_x = P.CAM_POS[0] + near, P.CAM_POS[0] + far
    front = P.PADDLE_PIVOT[0] + P.PADDLE_BLADE_R1
    chk(near_x < front, "相机视场近端 %.0f mm 在车头 %.0f mm 之外 -> 车头前有盲区 %.0f mm"
        % (near_x * 1000, front * 1000, (near_x - front) * 1000), hard=False)
    print("--- 视场：近端 x=%.3f m（车头 x=%.3f）远端 x=%.3f m ---" % (near_x, front, far_x))
    print("--- 额定核算：四轮额定推力 %.2f N（整车 %.2f kg -> %.3f g），附着极限 %.2f N ---"
          % (4 * P.MOTOR_RATED_NM / P.WHEEL_R, P.MASS_TOTAL_EST,
             4 * P.MOTOR_RATED_NM / P.WHEEL_R / (P.MASS_TOTAL_EST * 9.81),
             0.9 * P.MASS_TOTAL_EST * 9.81))
    print("--- 进舱门槛离地 %.1f mm；舱内 %.0f(宽) x %.0f(高) mm ---"
          % (sill * 1000, (P.BIN_IN_Z[1] - P.BIN_IN_Z[0]) * 1000,
             (P.BIN_ROOF_REAR[1] - P.BIN_FLOOR_REAR[1]) * 1000))
    for m in info:
        print("[设计意图·已按柔性件建模] " + m)
    A_GROUP = ("推板要转",)                                   # 仿真已绕过
    a = [m for m in warn if any(k in m for k in A_GROUP)]
    b_ = [m for m in warn if m not in a]
    if b_:
        print("[B 组·实机必炸，要改 CAD] 详见 CAD改动清单.md")
        for m in b_:
            print("   " + m)
    if a:
        print("[A 组·仿真已绕过]")
        for m in a:
            print("   " + m)
    for m in bad:
        print("[不合格] " + m)
    return not bad


if __name__ == "__main__":
    ok = selfcheck()
    if "--check" not in sys.argv:
        OUT.parent.mkdir(parents=True, exist_ok=True)
        OUT.write_text(build(), encoding="utf-8", newline="\n")
        print("已生成 %s（%d 行）" % (OUT, len(build().splitlines())))
    sys.exit(0 if ok else 1)
