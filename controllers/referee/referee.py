# -*- coding: utf-8 -*-
"""裁判进程 —— 全场唯一的 Supervisor。

【它做什么】发料、计分、判定、超时、卡死检测、把真值写进日志。
【它不做什么】**不向小车控制器传任何东西。** 两个进程之间没有通道，
物理上不可能作弊。上一版是"控制器自己是 Supervisor、自己读真值位姿"，
那是过渡状态，现在拆掉了。

真值只用于**评分与排障日志**。看日志的是人，不是算法。

环境变量：
    SCENARIO=rig|random   rig=在车前方固定位置摆料（机构工装用，隔离感知与导航）
    N_BLOCKS=6            random 模式的物块数
    SEED=1
    BUDGET_S=600          整局时间闸口（Webots 走管道会吞掉最后几行，所以
                          退出前留 25 步刷新——上一版踩过，日志只剩 Terminating.）
"""
from __future__ import annotations

import math
import os
import sys

from controller import Supervisor

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import car_params as P                                     # noqa: E402

STEP_MS = 12
SCENARIO = os.environ.get("SCENARIO", "random")
N_BLOCKS = int(os.environ.get("N_BLOCKS", "10"))
SEED = int(os.environ.get("SEED", "1"))
# 技术挑战赛就是 10 min。**低于 600 s 的自动收局一律不允许** —— 除非物件真坏了。
# 上一轮我把它压到 240 s 又加了"车报完工就收局"，那是把能成的一局提前判死，
# 交接文档里明写过这个坑，我又犯了一次。现在写死 600 s 下限。
BUDGET_S = max(600.0, float(os.environ.get("BUDGET_S", "600")))
RESULTS = os.path.join(os.path.dirname(os.path.dirname(
    os.path.dirname(os.path.abspath(__file__)))), "results")


class Rand:
    def __init__(self, s):
        self.s = (s * 2862933555777941757 + 3037000493) & ((1 << 64) - 1)

    def u(self):
        self.s = (self.s * 2862933555777941757 + 3037000493) & ((1 << 64) - 1)
        return ((self.s >> 11) & ((1 << 53) - 1)) / float(1 << 53)

    def uni(self, a, b):
        return a + (b - a) * self.u()


def block_proto(idx, kind, x, z, yaw=0.0, lying=False, dy=0.0):
    """kind: 'red' 25 mm 立方（3 分）| 'yellow' Ø30x30 圆柱（2 分）。各 10 g。

    圆柱【横放与竖放都要有】—— 两种姿态对机构完全不是一回事：
      竖放：接触是一个圆面，前刃一推就滑上斜面；
      横放：接触是一条母线，会顺着轴线滚，可能沿铲板横着跑掉。
    Webots 的 Cylinder 固有轴是 Y。竖放就用原姿态；横放绕 Z 转 90° 再绕 Y 转 yaw。
    """
    if kind == "red":
        a = P.BLOCK_RED
        geo = "Box { size %f %f %f }" % (a, a, a)
        y, rot = a / 2 + dy, "0 1 0 %f" % yaw
        col = "0.85 0.13 0.13"
    else:
        r, hh = P.BLOCK_YELLOW[0] / 2, P.BLOCK_YELLOW[1]
        geo = "Cylinder { height %f radius %f subdivision 20 }" % (hh, r)
        if lying:
            # 放倒 = 先绕世界 Z 转 90°（Webots 圆柱固有轴是 Y，转完轴变成 X），
            # 再绕世界 Y 转 yaw 让它朝向随机。两步合成一个轴角：q = q_y * q_z。
            y = r + dy                             # 躺下时轴心离地 = 半径
            cz, sz2 = math.cos(math.pi / 4), math.sin(math.pi / 4)
            cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
            w = cy * cz
            v = (sy * sz2, sy * cz, cy * sz2)
            n = math.sqrt(sum(t * t for t in v)) or 1.0
            rot = "%f %f %f %f" % (v[0] / n, v[1] / n, v[2] / n,
                                   2 * math.acos(max(-1.0, min(1.0, w))))
        else:
            y, rot = hh / 2 + dy, "0 1 0 %f" % yaw
        col = "0.95 0.78 0.10"
    node = ("DEF BLOCK_%d Solid { translation %f %f %f rotation %s name \"block_%d\" "
            "contactMaterial \"block\" children [ Shape { appearance PBRAppearance "
            "{ baseColor %s roughness 0.6 metalness 0 } geometry %s } ] "
            "boundingObject %s physics Physics { density -1 mass %f } }"
            % (idx, x, y, z, rot, idx, col, geo, geo, P.BLOCK_MASS))
    return node


class Referee:
    def __init__(self):
        self.sv = Supervisor()
        self.root = self.sv.getRoot().getField("children")
        self.car = self.sv.getFromDef("CAR")
        self.rng = Rand(SEED)
        self.blocks = []
        self.zone = self._zone_rect()
        self.place_car()          # 只记 _pose_line，不能在这儿 say（t / log 还没有）
        self.spawn()
        self.t = 0.0
        self.stuck_t = 0.0
        self.last_car = self._car_xz()
        self.log = open(os.path.join(RESULTS, "referee.log"), "w", encoding="utf-8", buffering=1)
        if getattr(self, "_pose_line", None):
            self.say(self._pose_line)
        for ln in getattr(self, "_spawn_tbl", []):
            self.say(ln)
        self.say("SCENARIO=%s N=%d SEED=%d BUDGET=%.0fs" % (SCENARIO, len(self.blocks), SEED, BUDGET_S))
        self.say("目标区 x[%.3f,%.3f] z[%.3f,%.3f]  台阶 %.0f mm"
                 % (self.zone[0], self.zone[1], self.zone[2], self.zone[3], P.TARGET_STEP * 1000))

    # ---------------------------------------------------------------- 工具
    def say(self, s):
        print("[REF %7.2f] %s" % (self.t, s))
        self.log.write("[%7.2f] %s\n" % (self.t, s))

    def _zone_rect(self):
        n = self.sv.getFromDef("TARGET_ZONE")
        t = n.getField("translation").getSFVec3f()
        return (t[0] - P.TARGET_ZONE[0] / 2, t[0] + P.TARGET_ZONE[0] / 2,
                t[2] - P.TARGET_ZONE[1] / 2, t[2] + P.TARGET_ZONE[1] / 2)

    def _car_xz(self):
        t = self.car.getField("translation").getSFVec3f()
        return (t[0], t[2])

    def _car_frame(self):
        """返回 (x, z, yaw)。yaw = 车头方向在世界 XZ 平面里的角度。"""
        t = self.car.getField("translation").getSFVec3f()
        R = self.car.getOrientation()          # 3x3 行主序，列 0 = 局部 X 在世界的方向
        yaw = math.atan2(-R[6], R[0])
        return (t[0], t[2], yaw)

    def to_car(self, wx, wz):
        x, z, yaw = self._car_frame()
        dx, dz = wx - x, wz - z
        c, s = math.cos(yaw), math.sin(yaw)
        # 世界->局部：局部 +X 在世界为 (c, -s)；局部 +Z（车右）为 (s, c)
        return (dx * c - dz * s, dx * s + dz * c)

    # ---------------------------------------------------------------- 发料
    def place_car(self):
        """按 CAR_POSE 把小车挪到随机初始位姿。

        【为什么由裁判来挪，而不是每局重新 build_world】
        重新生成世界文件要几秒，80 局就是好几分钟，而且世界文件一改就有版本对不上的风险。
        裁判本来就是 Supervisor，开局第 0 步把车放好，代价接近零。
        【这不算给车喂信息】车不知道自己被放在哪，它照样要靠 ToF+陀螺自己收敛位姿 ——
        恰恰相反，随机初始位姿是把"开局位姿已知"这个隐含假设【拿掉】，测得更严。
        位置约束：离墙 ≥0.35 m（不然一开局就顶墙）、离目标区 ≥0.5 m（别压着送达区）。
        """
        if os.environ.get("CAR_POSE", "fixed") != "random":
            return
        car = self.sv.getFromDef("CAR")
        if car is None:
            return
        hx, hz = P.ARENA_X / 2 - 0.35, P.ARENA_Z / 2 - 0.35
        zc = ((self.zone[0] + self.zone[1]) / 2, (self.zone[2] + self.zone[3]) / 2)
        for _ in range(200):
            x = self.rng.uni(-hx, hx)
            z = self.rng.uni(-hz, hz)
            if math.hypot(x - zc[0], z - zc[1]) > 0.50:
                break
        yaw = self.rng.uni(0, 2 * math.pi)
        car.getField("translation").setSFVec3f([x, P.WHEEL_R, z])
        car.getField("rotation").setSFRotation([0, 1, 0, yaw])
        car.resetPhysics()
        self._car_pose0 = (x, z, yaw)
        # ⚠ 这里【不能调 say()】：place_car 在 __init__ 里比 self.t / self.log 更早，
        # say 里要用它俩，一调就 AttributeError，整个裁判直接退出、连日志都没有。
        # （夜跑冒烟测试就是这么炸的：只有 car.log，referee.log 根本没生成。）
        self._pose_line = ("随机初始位姿：车放在 (%.3f, %.3f) 朝向 %.0f°"
                           % (x, z, math.degrees(yaw)))

    def _push_out_of_car(self, bx, bz, hf, x0, z0, yaw0, how):
        """把物块推出【底盘的水平投影】，保证它不是穿模生成的。

        底盘离地 8.5 mm，物块 25~30 mm 高 —— 任何落在底盘投影里的物块都是穿模，
        Webots 一开局就会把它猛地弹出去，那不是"极端工况"，是穿帮。
        wheelgap 那一类是【故意】贴着车放的，但它落在轮心面上、在底盘投影之外，
        所以同样过得了这一关；过不了就说明配方算错了，直接往外推。
        """
        c, sn = math.cos(yaw0), math.sin(yaw0)
        for _ in range(40):
            dx = (bx - x0) * c - (bz - z0) * sn          # 世界 -> 车体
            dz = -(bx - x0) * sn - (bz - z0) * c
            inx = P.BASE_X[0] - hf < dx < P.BASE_X[1] + hf
            inz = P.BASE_Z[0] - hf < dz < P.BASE_Z[1] + hf
            if not (inx and inz):
                return bx, bz
            push = (P.BASE_Z[1] + hf + 0.004) * (1 if dz >= 0 else -1)
            bx = x0 + dx * c - push * sn                # 往车体侧向推出去
            bz = z0 - dx * sn - push * c
        return bx, bz

    def _spawn_check(self, specs):
        """发料完了【逐个验尸】：出界、原点、重叠、压车底 —— 一律大声报错并就地重摆。

        【为什么必须有这一关】2026-08-21 查一局 rig 的视觉数据，发现同色物块中心
        相距不到 28 mm（红方块边长才 25 mm，物理上不可能），顺着查下去才发现根本
        不是视觉的问题：那一局 10 个物块里有 7 个被静默摆在 (0,0) 叠成一摞，
        开局 0.26 s 就被 Webots 弹到 2 m 高，106 s 时已经掉到 y=-30000 m。
        整局跑完 600 s、日志一行报错都没有、results 里的数字看着完全正常。
        —— 这就是最坏的一种 bug：**它不报错，它只是让所有结论都变成假的**。
        所以这里不做"聪明"的事，只做一件笨事：把摆完的坐标当成陌生人的输入来查。
        查不过的先如实记一笔（进 referee.log 和 results 的 spawn_bad），再随机重摆，
        让这一局至少物理上成立；想完全不重摆，就把 SCENARIO 换掉或者改车的初始位姿。
        """
        self._spawn_bad = []
        hx, hz = P.ARENA_X / 2, P.ARENA_Z / 2
        x0, z0, yaw0 = self._car_frame()
        for i, sp in enumerate(specs):
            hf = (P.BLOCK_RED if sp[0] == "red" else P.BLOCK_YELLOW[0]) / 2
            why = ""
            bx, bz = sp[1], sp[2]
            if bx is None or bz is None:
                why = "没摆下（可用车位不够）"
            elif bx != bx or bz != bz:            # NaN
                why = "坐标是 NaN"
            elif abs(bx) > hx - hf or abs(bz) > hz - hf:
                why = "出界 (%+.3f, %+.3f)" % (bx, bz)
            elif abs(bx) < 1e-9 and abs(bz) < 1e-9:
                why = "落在原点 (0,0)"
            else:
                for j in range(i):
                    q = specs[j]
                    if q[1] is None or sp[5] or q[5]:
                        continue                  # 叠放是【故意】同 xz 的，放行
                    hq = (P.BLOCK_RED if q[0] == "red" else P.BLOCK_YELLOW[0]) / 2
                    if math.hypot(bx - q[1], bz - q[2]) < hf + hq - 0.001:
                        why = "和 BLOCK_%d 穿模" % j
                        break
            if not why:
                continue
            self._spawn_bad.append("BLOCK_%d %s" % (i, why))
            for _ in range(400):                  # 兜底：随机重摆一个物理上成立的位置
                bx = self.rng.uni(-hx + 0.10, hx - 0.10)
                bz = self.rng.uni(-hz + 0.10, hz - 0.10)
                if math.hypot(bx - x0, bz - z0) < 0.40:
                    continue
                if (self.zone[0] - 0.05 < bx < self.zone[1] + 0.05 and
                        self.zone[2] - 0.05 < bz < self.zone[3] + 0.05):
                    continue
                if all(q[1] is None or
                       math.hypot(bx - q[1], bz - q[2]) > 0.09
                       for k2, q in enumerate(specs) if k2 != i):
                    break
            bx, bz = self._push_out_of_car(bx, bz, hf, x0, z0, yaw0, "repair")
            sp[1], sp[2], sp[5] = bx, bz, 0.0
        if self._spawn_bad:
            head = ("!! 发料自检不过 %d/%d 个，已就地重摆（这一局不是原定场景）："
                    % (len(self._spawn_bad), len(specs)))
            print("[REF] " + head)
            for s in self._spawn_bad:
                print("[REF]    " + s)

    def spawn(self):
        """10 个物块。黄圆柱【横放与竖放各占一半】—— 两种姿态对进料机构完全不是
        一回事：竖放是圆面接触、一推就滑上斜面；横放是母线接触、会顺着轴线滚，
        很可能沿着铲板横着跑掉。只测竖放等于没测。"""
        cx, cz = self._car_xz()
        specs = []
        n_y = 0
        for i in range(N_BLOCKS):
            kind = "red" if i % 2 == 0 else "yellow"
            lying = False
            if kind == "yellow":
                lying = (n_y % 2 == 1)          # 黄柱交替：竖、横、竖、横…
                n_y += 1
            specs.append([kind, 0.0, 0.0, self.rng.uni(0, 2 * math.pi), lying, 0.0])
        if SCENARIO == "rig":
            # 机构工装：车头前方按行摆料，隔离感知与导航，只考机构本身。
            #
            # 【2026-08-21 修一个把整局作废的 bug】旧版长这样：
            #     k = 0                      # ← 在 for 【外面】，而且从不重置
            #     for sp in specs:
            #         bx = bz = 0.0
            #         while k < 60: ...; k += 1; if 在场内: break
            #         sp[1], sp[2] = bx, bz
            # 两处静默失败：
            #   1. 候选位置只朝【一侧】铺（lat 恒为正），车头一斜就整排出界。
            #      车固定在 (-1.10,-0.55) 朝 34°，正前方到墙只剩 0.65 m，
            #      于是从第 3 个物块起 58 个候选全部出界、k 被一口气耗到 60；
            #      而 while 退出时 bx/bz 还留着【最后一次算的那个场外坐标】，
            #      BLOCK_2 就被摆到 (-1.592, -2.758) —— 场地才 3.0×2.0 m。
            #   2. k 不重置，后面 7 个物块 while 条件直接不成立，一次都不进循环，
            #      bx=bz=0.0 原样交出去 —— 7 个物块【叠在原点穿模】。
            #      referee.log 实测：BLOCK_3..9 全是 (+0.000, +0.000)，
            #      blocks.csv 里 0.26 s 就被弹到 y=+2.1 m，106 s 时 y=-30000 m。
            #      也就是说那一局 10 个物块只有 3 个真在场上，跑出来的数全是废的。
            # 新版：先把【可用车位】整张表列出来（出界/压目标区的直接不进表），
            # 再一个萝卜一个坑；表不够就大声报错，绝不静默落在原点。
            x, z, yaw = self._car_frame()
            lats, _s = [0.0], 1
            while len(lats) < 7:                  # 0, ±0.15, ±0.30, ±0.45：两侧都铺
                lats += [_s * 0.15, -_s * 0.15]
                _s += 1
            c, sn = math.cos(yaw), math.sin(yaw)
            free = []
            for _r in range(8):
                d = 0.36 + 0.16 * _r              # 0.36 ~ 1.48 m，由近及远
                for lat in lats:
                    bx = x + d * c - lat * sn
                    bz = z - d * sn - lat * c
                    if abs(bx) > P.ARENA_X / 2 - 0.10 or abs(bz) > P.ARENA_Z / 2 - 0.10:
                        continue                  # 出界的位置【不入表】，也不许被当成结果
                    if (self.zone[0] - 0.05 < bx < self.zone[1] + 0.05 and
                            self.zone[2] - 0.05 < bz < self.zone[3] + 0.05):
                        continue                  # 别一开局就摆进目标区
                    free.append((bx, bz))
            for i, sp in enumerate(specs):
                if i < len(free):
                    sp[1], sp[2] = free[i]
                else:
                    sp[1], sp[2] = None, None     # 交给 _spawn_check 兜底 + 报错
        elif SCENARIO == "pair":
            # ============ 【并排两块】专门复现用户机器上那一局 ============
            # 2026-08-20 用户跑 SEED=1 的真值：整局 211 s、38 次停稳取料只成功 1 次，
            # 其中 36 次（95%）铲板扫掠区里【并排躺着两个物块】，横向间距约 47 mm；
            # 唯一成功的那一次扫掠区里只有一个。也就是说"两个挨着就谁都收不进去"。
            # 随机局里这种摆位靠运气才出现，没法复现、也就没法验证修法。
            # 这个场景把 5 对物块按 45 mm 间距成对摆好（红黄各一），
            # 位置随机但配对关系固定 —— 每一局都必然把机构逼到那个工况上。
            # 【配对方式：同色优先】2026-08-20
            # 第一版按 (0,1)(2,3)… 配，而 kind 是红黄交替的，于是每一对都是
            # 一红一黄 —— 颜色阈值本来就把它们分成两个色块，
            # "同色两块贴在一起会不会并成一个色块"这个真正要测的情况一次都没出现。
            # 改成先按颜色分组再两两配：红(0,2)(4,6)、黄(1,3)(5,7)，剩下两个混色一对。
            _red = [i for i in range(len(specs)) if specs[i][0] == "red"]
            _yel = [i for i in range(len(specs)) if specs[i][0] == "yellow"]
            _pairs = []
            for _g in (_red, _yel):
                for _q in range(0, len(_g) - 1, 2):
                    _pairs.append((_g[_q], _g[_q + 1]))
            _used = {a for pr in _pairs for a in pr}
            _rest = [i for i in range(len(specs)) if i not in _used]
            for _q in range(0, len(_rest) - 1, 2):
                _pairs.append((_rest[_q], _rest[_q + 1]))
            _used_pos = []
            for _ia, _ib in _pairs:
                for _try in range(200):
                    cx = self.rng.uni(-P.ARENA_X / 2 + 0.35, P.ARENA_X / 2 - 0.35)
                    cz = self.rng.uni(-P.ARENA_Z / 2 + 0.35, P.ARENA_Z / 2 - 0.35)
                    if cx < self.zone[1] + 0.30 and cz < self.zone[3] + 0.30:
                        continue                    # 别摆进目标区
                    if all(math.hypot(cx - specs[j][1], cz - specs[j][2]) > 0.45
                           for j in _used_pos):
                        break
                ang = self.rng.uni(0, 2 * math.pi)
                for _k, _idx in enumerate((_ia, _ib)):
                    sp = specs[_idx]
                    sgn = -1.0 if _k == 0 else 1.0
                    sp[1] = cx + sgn * 0.0225 * math.cos(ang)
                    sp[2] = cz + sgn * 0.0225 * math.sin(ang)
                    _used_pos.append(_idx)
        elif SCENARIO == "extreme":
            # ================= 极端局：专门用来测鲁棒性 =================
            # 常规随机局里物块离墙至少 100 mm、彼此至少 90 mm，机构从来不会被真正为难。
            # 而实机上最容易丢分的恰恰是那几种：贴墙、卡角、压在车底、叠在一起。
            # 这里按【固定配方】摆，保证每一局都覆盖到这几类，不靠运气：
            #     2 个贴墙（离墙面只留 2 mm）
            #     2 个卡在墙角（避开目标区那个角，那儿本来就是终点）
            #     1 个压在小车两轮之间（开局就在车底下，得先退出来才收得到）
            #     2 个叠放（一个骑在另一个上面）
            #     1 个压在目标区边线上（送达判据的边界）
            #     其余随机
            # 位置在配方内仍然随机，所以 5 局极端局互不相同。
            x0, z0, yaw0 = self._car_frame()
            hx, hz = P.ARENA_X / 2, P.ARENA_Z / 2
            zc = ((self.zone[0] + self.zone[1]) / 2, (self.zone[2] + self.zone[3]) / 2)
            recipe = (["wall"] * 2 + ["corner"] * 2 + ["wheelgap"] + ["stack"] * 2
                      + ["zone_edge"] + ["free"] * max(0, N_BLOCKS - 8))
            prev = None
            for sp, how in zip(specs, recipe[:len(specs)]):
                hf = (P.BLOCK_RED if sp[0] == "red" else P.BLOCK_YELLOW[0]) / 2
                bx = bz = 0.0
                if how == "wall":
                    side = int(self.rng.uni(0, 4)) % 4
                    off = hf + 0.002
                    if side == 0:
                        bx, bz = -hx + off, self.rng.uni(-hz + 0.25, hz - 0.25)
                    elif side == 1:
                        bx, bz = hx - off, self.rng.uni(-hz + 0.25, hz - 0.25)
                    elif side == 2:
                        bx, bz = self.rng.uni(-hx + 0.25, hx - 0.25), -hz + off
                    else:
                        bx, bz = self.rng.uni(-hx + 0.25, hx - 0.25), hz - off
                elif how == "corner":
                    cs = [(-1, 1), (1, -1), (1, 1)]      # 不含目标区那个角 (-1,-1)
                    sx, sz = cs[int(self.rng.uni(0, 3)) % 3]
                    bx, bz = sx * (hx - hf - 0.002), sz * (hz - hf - 0.002)
                elif how == "wheelgap":
                    # 【"卡在两个轮子之间"要摆得物理】—— 用户 2026-08-18 提醒得对：
                    # 底盘最低碰撞点离地只有 8.5 mm，而物块 25/30 mm 高，
                    # **根本钻不到车底下**。摆在原点等于让物块和底盘穿模，那不是极端局，是穿帮。
                    # 量一下真实缝隙：
                    #     底盘外沿 |z|=120 mm，轮内侧 |z|=136 mm  -> 横向缝只有 16 mm，塞不下
                    #     同侧前后轮 x=±56.8、轮半径 33.2      -> 纵向净空 47.2 mm，塞得下
                    # 所以"两轮之间"唯一物理成立的解释是：**车体侧面、同侧前后轮之间的
                    # 那道 47 mm 纵向缝**，物块坐在地上，既不在底盘下也不压着轮子。
                    # 这个位置很刁钻：相机朝前看不见它，车一转弯轮子就把它踢走。
                    side = 1.0 if self.rng.uni(0, 1) > 0.5 else -1.0
                    lx = self.rng.uni(-0.012, 0.012)          # 纵向留在 47 mm 缝中间
                    # 【左右哪一边由场地说了算】车贴着墙的时候，随机挑到朝墙那侧
                    # 会把物块摆到墙外面去（自检抓到过 extreme/BLOCK_4 (-1.500,+0.901)）。
                    # 两侧都试，谁在场内用谁；都不行就交给 _spawn_check 兜底。
                    for _sd in (side, -side):
                        lz = _sd * (P.TRACK / 2)              # 横向落在轮心面上（轮子外侧就是空地）
                        bx = x0 + lx * math.cos(yaw0) - lz * math.sin(yaw0)
                        bz = z0 - lx * math.sin(yaw0) - lz * math.cos(yaw0)
                        if abs(bx) < hx - hf and abs(bz) < hz - hf:
                            break
                elif how == "stack" and prev is not None:
                    bx, bz = prev                        # 同一 xz，靠 y 抬高叠上去
                elif how == "zone_edge":
                    bx = self.zone[1] + hf * 0.3         # 一半在区内一半在区外
                    bz = self.rng.uni(self.zone[2], self.zone[3])
                else:
                    for _ in range(400):
                        bx = self.rng.uni(-hx + 0.10, hx - 0.10)
                        bz = self.rng.uni(-hz + 0.10, hz - 0.10)
                        if math.hypot(bx - cx, bz - cz) > 0.40:
                            break
                bx, bz = self._push_out_of_car(bx, bz, hf, x0, z0, yaw0, how)
                sp[1], sp[2] = bx, bz
                if how == "stack":
                    if prev is None:
                        prev = (bx, bz)
                    else:
                        sp[5] = 0.035          # 骑在下面那个上面（下面最高 30 mm）
                        prev = None
                else:
                    prev = None
        else:
            margin = 0.10                        # 任务书：随机投放，不贴墙
            for sp in specs:
                for _ in range(400):
                    bx = self.rng.uni(-P.ARENA_X / 2 + margin, P.ARENA_X / 2 - margin)
                    bz = self.rng.uni(-P.ARENA_Z / 2 + margin, P.ARENA_Z / 2 - margin)
                    if math.hypot(bx - cx, bz - cz) < 0.40:
                        continue
                    if self.zone[0] - 0.05 < bx < self.zone[1] + 0.05 and \
                       self.zone[2] - 0.05 < bz < self.zone[3] + 0.05:
                        continue                 # 别一开局就摆在目标区里
                    if all(math.hypot(bx - q[1], bz - q[2]) > 0.09 for q in specs if q[1] or q[2]):
                        break
                sp[1], sp[2] = bx, bz
        self._spawn_check(specs)
        for i, (kind, bx, bz, yaw, lying, dy) in enumerate(specs):
            self.root.importMFNodeFromString(-1, block_proto(i, kind, bx, bz, yaw, lying, dy))
        for i, (kind, bx, bz, yaw, lying, dy) in enumerate(specs):
            n = self.sv.getFromDef("BLOCK_%d" % i)
            self.blocks.append({"node": n, "kind": kind, "lying": lying, "in_bin": False,
                                "delivered": False,
                                "half": (P.BLOCK_RED / 2 if kind == "red"
                                         else P.BLOCK_YELLOW[0] / 2)})
        ny = sum(1 for b in self.blocks if b["kind"] == "yellow")
        nl = sum(1 for b in self.blocks if b["lying"])
        self._spawn_tbl = ["发料 %d 个：红方块 %d，黄圆柱 %d（横放 %d / 竖放 %d）"
                           % (len(self.blocks), len(self.blocks) - ny, ny, nl, ny - nl)]
        for i, (kind, bx, bz, yaw, lying, dy) in enumerate(specs):
            self._spawn_tbl.append(
                "  BLOCK_%-2d %-6s (%+.3f, %+.3f)  yaw %3.0f°  %s"
                % (i, kind, bx, bz, math.degrees(yaw),
                   ("横放" if lying else ("竖放" if kind == "yellow" else "—"))
                   + ("  叠放" if dy else "")))
        for s in getattr(self, "_spawn_bad", []):
            self._spawn_tbl.append("  !! 自检不过并重摆：" + s)

    # ---------------------------------------------------------------- 判定
    def in_bin(self, b):
        """物块中心是否落在车厢储物仓的体积里（车体系）。"""
        t = b["node"].getField("translation").getSFVec3f()
        lx, lz = self.to_car(t[0], t[2])
        ly = t[1] - P.WHEEL_R          # 车原点在轮轴高
        return (P.BATT_X[1] - 0.01 <= lx <= P.BIN_FLOOR_FRONT[0] + 0.01
                and P.BIN_IN_Z[0] <= lz <= P.BIN_IN_Z[1]
                and P.BIN_FLOOR_REAR[1] - 0.01 <= ly <= P.BIN_ROOF_REAR[1])

    def in_zone(self, b):
        """任务书：物品【任何部分】超出目标区边界即失败 —— 用外接盒判，不是中心点。"""
        t = b["node"].getField("translation").getSFVec3f()
        h = b["half"]
        # 用户 2026-08-17 明确：目标区内【允许叠放】，只要不滚出边界就算送达。
        # 所以只判水平投影落在区内，不再限制高度 ——
        # 旧版限 h < 54 mm，等于把所有叠上去的都判失败，实测 9 个进舱只认 1 个。
        return (self.zone[0] <= t[0] - h and t[0] + h <= self.zone[1]
                and self.zone[2] <= t[2] - h and t[2] + h <= self.zone[3])

    # ---------------------------------------------------------------- 主循环
    def run(self):
        prog = os.path.join(RESULTS, "route_progress.txt")
        # 真值轨迹。**只有裁判写，车永远不读** —— 用来事后核对"指令让车往哪走、
        # 车实际往哪走"。麦轮辊子方向对不对，只有这份数据能一锤定音。
        truth = open(os.path.join(RESULTS, "truth.csv"), "w", encoding="utf-8", buffering=1)
        truth.write("t,x,y,z,yaw_deg,roll_deg,pitch_deg,n_fl,n_fr,n_rl,n_rr,n_body\n")
        nxt_truth = 0.0
        # 【为什么要记 y 和接触点数】"车平躺在地上、轮子压不住地"这句话，
        # 光看 x/z 看不出来。y 直接说明车沉了多少（轮轴应恒在 29.75 mm）；
        # 每个轮子的 getContactPoints() 条数直接说明它到底有没有压在地上。
        # 静态几何逐项核对过都是对的，所以问题只可能出在【运行时】—— 那就必须现场量。
        wheels = {}
        for k, d in (("fl", "WHEEL_FL"), ("fr", "WHEEL_FR"),
                     ("rl", "WHEEL_RL"), ("rr", "WHEEL_RR")):
            wheels[k] = self.sv.getFromDef(d)
        # 【进料现场记录】卡料查不出来的原因是"只知道卡了、不知道物块在哪"。
        # 这里把【离车最近那个物块在车体系里的坐标】按 20 Hz 记下来，
        # 车体系 +x 朝前、y 是离地高度。有了它就能直接回答：
        # 叶片下来的时候物块在 x=? —— 在叶尖入地窗口(0.203~0.226)前面还是后面。
        near = open(os.path.join(RESULTS, "nearest_block.csv"), "w", encoding="utf-8",
                    buffering=1)
        near.write("t,idx,kind,x_car,h,z_car,d\n")
        nxt_near = 0.0
        # 【全场真值快照】2026-08-20：排"眼前的料为什么不收"只有这一张表能一锤定音。
        # 每 0.25 s 把 10 个物块的世界坐标全部写下来（世界系 x/z + 离地高 y）。
        # 有了它可以直接回答三个问题：
        #   1. 收第 N 个的时候，旁边那个到底有没有被撞走、撞了多远；
        #   2. 车"空扫"的那一刻，车前 0.5 m 内到底有没有地面物块；
        #   3. 哪个物块是从舱里掉出去的（y 由 >0.03 变回 <0.02）。
        allb = open(os.path.join(RESULTS, "blocks.csv"), "w", encoding="utf-8",
                    buffering=1)
        allb.write("t," + ",".join(
            "b%d_kind,b%d_x,b%d_y,b%d_z" % (i, i, i, i)
            for i in range(len(self.blocks))) + "\n")
        nxt_allb = 0.0
        nxt_say = 0.0
        # 【进料特写】SHOT=1 时：物块靠近车头就把视点搬到车侧面平视进料口，
        # 每 0.12 s 存一张图。查"物块到底被什么挡住了"只能靠看，算是算不出来的。
        shot = os.environ.get("SHOT", "") == "1"
        vp = self.sv.getFromDef("VIEW") if shot else None
        shot_dir = os.path.join(RESULTS, "frames")
        if shot and not os.path.isdir(shot_dir):
            os.makedirs(shot_dir)
        nxt_shot, n_shot = 0.0, 0
        while self.sv.step(STEP_MS) != -1:
            self.t += STEP_MS / 1000.0
            if self.t >= nxt_truth:
                nxt_truth = self.t + 0.05
                fx, fz, fyaw = self._car_frame()
                pos = self.car.getField("translation").getSFVec3f()
                Rm = self.car.getOrientation()
                roll = math.degrees(math.atan2(Rm[7], Rm[4]))
                pitch = math.degrees(math.asin(max(-1.0, min(1.0, -Rm[1]))))
                nc = {}
                for k, nd in wheels.items():
                    try:
                        nc[k] = len(nd.getContactPoints()) if nd else -1
                    except Exception:
                        nc[k] = -1
                try:
                    nb = len(self.car.getContactPoints(True)) - sum(max(0, v) for v in nc.values())
                except Exception:
                    nb = -1
                truth.write("%.3f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%d,%d,%d,%d,%d\n"
                            % (self.t, fx, pos[1], fz, math.degrees(fyaw), roll, pitch,
                               nc.get("fl", -1), nc.get("fr", -1),
                               nc.get("rl", -1), nc.get("rr", -1), nb))
                if self.t >= nxt_say:
                    nxt_say = self.t + 5.0
                    self.say("接地 y=%.1f mm（轮轴应 %.1f）横滚 %+.1f° 俯仰 %+.1f° | "
                             "轮接触点 fl=%d fr=%d rl=%d rr=%d 车身其余=%d"
                             % (pos[1] * 1000, P.WHEEL_R * 1000, roll, pitch,
                                nc.get("fl", -1), nc.get("fr", -1),
                                nc.get("rl", -1), nc.get("rr", -1), nb))
            if self.t >= nxt_allb:
                nxt_allb = self.t + 0.25
                row = ["%.3f" % self.t]
                for b in self.blocks:
                    q = b["node"].getField("translation").getSFVec3f()
                    row += [b["kind"], "%.4f" % q[0], "%.4f" % q[1], "%.4f" % q[2]]
                allb.write(",".join(row) + "\n")
            if self.t >= nxt_near:
                nxt_near = self.t + 0.05
                fx, fz, fyaw = self._car_frame()
                best = None
                for i, b in enumerate(self.blocks):
                    p = b["node"].getField("translation").getSFVec3f()
                    dx, dz = p[0] - fx, p[2] - fz
                    # 世界 -> 车体：+x 朝车头
                    # ============ 【车体系 z 的符号必须和控制器一致】============
                    # 2026-08-20 踩的坑：这里原来写的是 bz = -(dx*sin + dz*cos)，
                    # 而控制器 localize.to_body 用的是 bz = +(dx*sin + dz*cos)。
                    # 同一个仓库里两套相反的约定，裁判的 CSV 和控制器的 det.csv
                    # 横向坐标是镜像的。用它们做对照分析时，所有不在中线上的物块
                    # 都配不上，算出来的"视觉检出率"只有 47%，而真值是 98%。
                    # 差点据此把视觉模块当成罪魁祸首去大改。
                    # 统一到【控制器的约定】：+z = 车的左手侧（与 to_body 一致）。
                    bx = dx * math.cos(fyaw) - dz * math.sin(fyaw)
                    bz = dx * math.sin(fyaw) + dz * math.cos(fyaw)
                    d = math.hypot(bx, bz)
                    # 【只统计还在地上的物块】2026-08-20：车一旦载了料，
                    # "最近的物块"永远是自己舱里那个（车体 x≈0.03、离地 36 mm），
                    # 这张表就再也回答不了"车前面到底有没有料"这个问题 ——
                    # 而那恰恰是排查"眼前的物块被忽略"唯一需要的数据。
                    # 舱底离地 33 mm，地上的物块中心高 ≤ 20 mm，用 25 mm 一刀切开。
                    if p[1] > 0.025:
                        continue
                    if best is None or d < best[-1]:
                        best = (i, b["kind"], bx, p[1], bz, d)
                if best is not None and best[-1] < 0.60:
                    near.write("%.3f,%d,%s,%.4f,%.4f,%.4f,%.4f\n" % ((self.t,) + best))
                if vp is not None and best is not None and best[-1] < 0.34 \
                        and self.t >= nxt_shot and n_shot < 220:
                    nxt_shot = self.t + 0.12
                    n_shot += 1
                    cpos = self.car.getField("translation").getSFVec3f()
                    Rc = self.car.getOrientation()      # 行主序 3x3
                    fwd = (Rc[0], Rc[3], Rc[6])         # 车头方向（局部 +X）
                    rgt = (Rc[2], Rc[5], Rc[8])         # 车右方向（局部 +Z）

                    def off(a_, b_, c_):
                        return [cpos[i] + fwd[i] * a_ + rgt[i] * b_ + (0, 1, 0)[i] * c_
                                for i in range(3)]
                    ex, ey, ez = off(0.02, -0.60, 0.10)   # 站在车左侧
                    tx, ty, tz = off(0.16, 0.0, -0.01)    # 看进料口
                    f_ = [tx - ex, ty - ey, tz - ez]
                    n_ = math.sqrt(sum(q * q for q in f_)) or 1.0
                    f_ = [q / n_ for q in f_]
                    # Webots 视点：看向 -Z_cam，上为 +Y_cam
                    zc = [-f_[0], -f_[1], -f_[2]]
                    up = [0.0, 1.0, 0.0]
                    xc = [up[1] * zc[2] - up[2] * zc[1], up[2] * zc[0] - up[0] * zc[2],
                          up[0] * zc[1] - up[1] * zc[0]]
                    nx = math.sqrt(sum(q * q for q in xc)) or 1.0
                    xc = [q / nx for q in xc]
                    yc = [zc[1] * xc[2] - zc[2] * xc[1], zc[2] * xc[0] - zc[0] * xc[2],
                          zc[0] * xc[1] - zc[1] * xc[0]]
                    M = [[xc[0], yc[0], zc[0]], [xc[1], yc[1], zc[1]], [xc[2], yc[2], zc[2]]]
                    tr = M[0][0] + M[1][1] + M[2][2]
                    ang = math.acos(max(-1.0, min(1.0, (tr - 1) / 2)))
                    if ang < 1e-6:
                        ax = [0.0, 1.0, 0.0]
                    else:
                        s2 = 2 * math.sin(ang)
                        ax = [(M[2][1] - M[1][2]) / s2, (M[0][2] - M[2][0]) / s2,
                              (M[1][0] - M[0][1]) / s2]
                    vp.getField("position").setSFVec3f([ex, ey, ez])
                    vp.getField("orientation").setSFRotation(ax + [ang])
                    self.sv.exportImage(os.path.join(shot_dir, "f%03d_%06.2f.jpg"
                                                     % (n_shot, self.t)), 88)
            for i, b in enumerate(self.blocks):
                if not b["in_bin"] and self.in_bin(b):
                    b["in_bin"] = True
                    self.say("物块 %d (%s) 进舱" % (i, b["kind"]))
                if not b["delivered"] and self.in_zone(b):
                    b["delivered"] = True
                    self.say("物块 %d (%s) 送达目标区" % (i, b["kind"]))
                elif b["delivered"] and not self.in_zone(b):
                    b["delivered"] = False
                    self.say("⚠ 物块 %d 又跑出目标区了" % i)
            # 卡死检测（对抗赛：卡住 >= 5 s 需复位）
            cx, cz = self._car_xz()
            if math.hypot(cx - self.last_car[0], cz - self.last_car[1]) < 0.002:
                self.stuck_t += STEP_MS / 1000.0
            else:
                self.stuck_t = 0.0
                self.last_car = (cx, cz)
            if int(self.t * 100) % 100 == 0:
                with open(prog, "w", encoding="utf-8") as fp:
                    fp.write("t=%.1f in_bin=%d delivered=%d stuck=%.1f\n"
                             % (self.t, sum(b["in_bin"] for b in self.blocks),
                                sum(b["delivered"] for b in self.blocks), self.stuck_t))
            # 【不再因为"车报完工"提前收局】。整局一律跑满 600 s：
            # 车跑完了就怠速，日志里看得到 state=done，不需要靠提前收局来省时间。
            if self.t >= BUDGET_S:
                self.finish("时间闸口 %.0f s 到" % BUDGET_S)
                return
        self.finish("仿真结束")

    def finish(self, why):
        score = sum(3 if b["kind"] == "red" else 2 for b in self.blocks if b["delivered"])
        self.say("=== %s ===" % why)
        self.say("captured=%d/%d delivered=%d/%d score=%d 用时 %.1f s"
                 % (sum(b["in_bin"] for b in self.blocks), len(self.blocks),
                    sum(b["delivered"] for b in self.blocks), len(self.blocks), score, self.t))
        # 【逐块落点清单】"没送达"这三个字什么都不告诉人：是没收到、还是收到了
        # 压在台阶边上差 20 mm。下一局改哪儿全看这张表，所以真值必须逐块打出来。
        for i, b in enumerate(self.blocks):
            q = b["node"].getField("translation").getSFVec3f()
            hf = b["half"]
            ox = max(self.zone[0] - (q[0] - hf), (q[0] + hf) - self.zone[1], 0.0)
            oz = max(self.zone[2] - (q[2] - hf), (q[2] + hf) - self.zone[3], 0.0)
            self.say("  BLOCK_%-2d %-6s (%+.3f, %+.3f) h=%2.0fmm 进过舱=%d  %s"
                     % (i, b["kind"], q[0], q[2], q[1] * 1000, b["in_bin"],
                        "送达" if b["delivered"]
                        else "出区 x %.0f mm / z %.0f mm" % (ox * 1000, oz * 1000)))
        # ---------- 给批量测试用的机器可读结果 ----------
        # 夜跑 80 局靠人看日志是不现实的。这里额外吐一份 JSON，
        # 字段一律是【真值】，不掺控制器自己的估计，免得把"车以为收了几个"
        # 当成"实际收了几个"来统计。
        try:
            import json as _json
            det = []
            for i, b in enumerate(self.blocks):
                q = b["node"].getField("translation").getSFVec3f()
                det.append({"i": i, "kind": b["kind"], "lying": b["lying"],
                            "x": round(q[0], 4), "z": round(q[2], 4),
                            "h_mm": round(q[1] * 1000, 1),
                            "in_bin": bool(b["in_bin"]), "delivered": bool(b["delivered"])})
            out = {
                "scenario": SCENARIO, "seed": SEED, "blade": os.environ.get("BLADE", ""),
                "car_pose_mode": os.environ.get("CAR_POSE", "fixed"),
                "spawn_bad": getattr(self, "_spawn_bad", []),
                "car_pose0": getattr(self, "_car_pose0", None),
                "n": len(self.blocks),
                "captured": sum(b["in_bin"] for b in self.blocks),
                "delivered": sum(b["delivered"] for b in self.blocks),
                "score": score, "t_end": round(self.t, 2), "why": why,
                "blocks": det,
            }
            with open(os.path.join(RESULTS, "summary.json"), "w", encoding="utf-8") as fp:
                _json.dump(out, fp, ensure_ascii=False, indent=1)
        except Exception as e:
            self.say("写 summary.json 失败：%s" % e)
        for _ in range(25):                    # 留步数刷新，别让管道吞掉最后几行
            if self.sv.step(STEP_MS) == -1:
                break
        self.log.close()
        # 【时间闸口到了就把 Webots 关掉】—— 批量测试必须有这一条。
        # 没有它，闸口之后仿真会一直空跑（实测跑到 t=694 s 还在跑），
        # 批处理只能等 --timeout 兜底，80 局就是白等几十小时。
        # 这【不违反"不许少于 10 分钟就退出"】：这里退出的时刻正好是 600 s 闸口本身，
        # 是打满全场之后正常收尾，不是提前收工。
        if os.environ.get("NO_QUIT", "0") != "1":
            self.sv.simulationQuit(0)


if __name__ == "__main__":
    Referee().run()
