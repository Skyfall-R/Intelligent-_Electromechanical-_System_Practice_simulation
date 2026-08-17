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


def block_proto(idx, kind, x, z, yaw=0.0, lying=False):
    """kind: 'red' 25 mm 立方（3 分）| 'yellow' Ø30x30 圆柱（2 分）。各 10 g。

    圆柱【横放与竖放都要有】—— 两种姿态对机构完全不是一回事：
      竖放：接触是一个圆面，前刃一推就滑上斜面；
      横放：接触是一条母线，会顺着轴线滚，可能沿铲板横着跑掉。
    Webots 的 Cylinder 固有轴是 Y。竖放就用原姿态；横放绕 Z 转 90° 再绕 Y 转 yaw。
    """
    if kind == "red":
        a = P.BLOCK_RED
        geo = "Box { size %f %f %f }" % (a, a, a)
        y, rot = a / 2, "0 1 0 %f" % yaw
        col = "0.85 0.13 0.13"
    else:
        r, hh = P.BLOCK_YELLOW[0] / 2, P.BLOCK_YELLOW[1]
        geo = "Cylinder { height %f radius %f subdivision 20 }" % (hh, r)
        if lying:
            # 放倒 = 先绕世界 Z 转 90°（Webots 圆柱固有轴是 Y，转完轴变成 X），
            # 再绕世界 Y 转 yaw 让它朝向随机。两步合成一个轴角：q = q_y * q_z。
            y = r                                  # 躺下时轴心离地 = 半径
            cz, sz2 = math.cos(math.pi / 4), math.sin(math.pi / 4)
            cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
            w = cy * cz
            v = (sy * sz2, sy * cz, cy * sz2)
            n = math.sqrt(sum(t * t for t in v)) or 1.0
            rot = "%f %f %f %f" % (v[0] / n, v[1] / n, v[2] / n,
                                   2 * math.acos(max(-1.0, min(1.0, w))))
        else:
            y, rot = hh / 2, "0 1 0 %f" % yaw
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
        self.spawn()
        self.t = 0.0
        self.stuck_t = 0.0
        self.last_car = self._car_xz()
        self.log = open(os.path.join(RESULTS, "referee.log"), "w", encoding="utf-8", buffering=1)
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
            specs.append([kind, 0.0, 0.0, self.rng.uni(0, 2 * math.pi), lying])
        if SCENARIO == "rig":
            # 机构工装：车头正前方一条线，隔离感知与导航，只考机构本身
            x, z, yaw = self._car_frame()
            k = 0
            for sp in specs:
                bx = bz = 0.0
                while k < 60:                     # 摆到场外就换下一行，别掉墙里
                    d = 0.36 + 0.16 * (k % 8)
                    lat = 0.30 * (k // 8)
                    bx = x + d * math.cos(yaw) - lat * math.sin(yaw)
                    bz = z - d * math.sin(yaw) - lat * math.cos(yaw)
                    k += 1
                    if abs(bx) < P.ARENA_X / 2 - 0.08 and abs(bz) < P.ARENA_Z / 2 - 0.08:
                        break
                sp[1], sp[2] = bx, bz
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
        for i, (kind, bx, bz, yaw, lying) in enumerate(specs):
            self.root.importMFNodeFromString(-1, block_proto(i, kind, bx, bz, yaw, lying))
        for i, (kind, bx, bz, yaw, lying) in enumerate(specs):
            n = self.sv.getFromDef("BLOCK_%d" % i)
            self.blocks.append({"node": n, "kind": kind, "lying": lying, "in_bin": False,
                                "delivered": False,
                                "half": (P.BLOCK_RED / 2 if kind == "red"
                                         else P.BLOCK_YELLOW[0] / 2)})
        ny = sum(1 for b in self.blocks if b["kind"] == "yellow")
        nl = sum(1 for b in self.blocks if b["lying"])
        self._spawn_tbl = ["发料 %d 个：红方块 %d，黄圆柱 %d（横放 %d / 竖放 %d）"
                           % (len(self.blocks), len(self.blocks) - ny, ny, nl, ny - nl)]
        for i, (kind, bx, bz, yaw, lying) in enumerate(specs):
            self._spawn_tbl.append(
                "  BLOCK_%-2d %-6s (%+.3f, %+.3f)  yaw %3.0f°  %s"
                % (i, kind, bx, bz, math.degrees(yaw),
                   "横放" if lying else ("竖放" if kind == "yellow" else "—")))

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
        return (self.zone[0] <= t[0] - h and t[0] + h <= self.zone[1]
                and self.zone[2] <= t[2] - h and t[2] + h <= self.zone[3]
                and t[1] < P.TARGET_STEP + 0.05)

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
        nxt_say = 0.0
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
        for _ in range(25):                    # 留步数刷新，别让管道吞掉最后几行
            if self.sv.step(STEP_MS) == -1:
                break
        self.log.close()


if __name__ == "__main__":
    Referee().run()
