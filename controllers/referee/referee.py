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
SCENARIO = os.environ.get("SCENARIO", "rig")
N_BLOCKS = int(os.environ.get("N_BLOCKS", "6"))
SEED = int(os.environ.get("SEED", "1"))
BUDGET_S = float(os.environ.get("BUDGET_S", "240"))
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


def block_proto(idx, kind, x, z):
    """kind: 'red' 25 mm 立方（3 分）| 'yellow' Ø30x30 圆柱（2 分）。各 10 g。"""
    if kind == "red":
        s = P.BLOCK_RED
        geo = "Box { size %f %f %f }" % (s, s, s)
        y = s / 2
        col = "0.85 0.13 0.13"
    else:
        r, h = P.BLOCK_YELLOW[0] / 2, P.BLOCK_YELLOW[1]
        geo = "Cylinder { height %f radius %f subdivision 20 }" % (h, r)
        y = h / 2
        col = "0.95 0.78 0.10"
    return ("DEF BLOCK_%d Solid { translation %f %f %f name \"block_%d\" "
            "contactMaterial \"block\" children [ Shape { appearance PBRAppearance "
            "{ baseColor %s roughness 0.6 metalness 0 } geometry %s } ] "
            "boundingObject %s physics Physics { density -1 mass %f } }"
            % (idx, x, y, z, idx, col, geo, geo, P.BLOCK_MASS))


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
        cx, cz = self._car_xz()
        specs = []
        if SCENARIO == "rig":
            # 机构工装：在车头正前方一条线上摆料，隔离感知与导航，
            # 只考机构本身。位置由车的起始位姿推出。
            x, z, yaw = self._car_frame()
            for i, kind in enumerate(["red", "yellow", "red", "yellow"][:N_BLOCKS] or ["red"]):
                d = 0.36 + 0.16 * i
                specs.append((kind, x + d * math.cos(yaw), z - d * math.sin(yaw)))
        else:
            margin = 0.10                       # 任务书：随机投放，不贴墙
            for i in range(N_BLOCKS):
                for _ in range(200):
                    bx = self.rng.uni(-P.ARENA_X / 2 + margin, P.ARENA_X / 2 - margin)
                    bz = self.rng.uni(-P.ARENA_Z / 2 + margin, P.ARENA_Z / 2 - margin)
                    if math.hypot(bx - cx, bz - cz) < 0.35:
                        continue
                    if all(math.hypot(bx - s[1], bz - s[2]) > 0.09 for s in specs):
                        break
                specs.append(("red" if i % 2 == 0 else "yellow", bx, bz))
        for i, (kind, bx, bz) in enumerate(specs):
            self.root.importMFNodeFromString(-1, block_proto(i, kind, bx, bz))
        for i in range(len(specs)):
            n = self.sv.getFromDef("BLOCK_%d" % i)
            self.blocks.append({"node": n, "kind": specs[i][0], "in_bin": False,
                                "delivered": False, "half": (P.BLOCK_RED / 2 if specs[i][0] == "red"
                                                             else P.BLOCK_YELLOW[0] / 2)})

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
        while self.sv.step(STEP_MS) != -1:
            self.t += STEP_MS / 1000.0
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
            # 车报完工就收局。这是【裁判读车】，方向单向，不构成对算法的输入。
            if self.t > 5.0 and int(self.t * 100) % 50 == 0:
                try:
                    with open(os.path.join(RESULTS, "car_status.txt"), encoding="utf-8") as fp:
                        if "state=done" in fp.read():
                            self.finish("车报告动作序列完成")
                            return
                except Exception:
                    pass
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
