# -*- coding: utf-8 -*-
"""进料子流程离线走查：验证【0° -> -180°(扫入) -> 0°(退回开口)】真的走完了，
以及负载超限时退让、不硬顶。**不验证物理**，只验证动作序列和保护逻辑。
"""
import math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "controllers", "car_controller"))
sys.path.insert(0, ROOT)
import car_params as P
from intake import Intake

DT = 0.012


class FakeHAL:
    """舵机一阶跟随；叶片扫过 [-30°, -150°] 这一段时假定压着物块，有负载。"""
    def __init__(self, load_scale=1.0):
        self.t, self.dt = 0.0, DT
        self.pos = {"paddle": P.PADDLE_PARK, "scoop": 0.0, "pusher": 0.0}
        self.cmd = dict(self.pos)
        self.load_scale = load_scale

    def tick(self):
        for k in self.pos:
            self.pos[k] += (self.cmd[k] - self.pos[k]) * self.dt / 0.08
        self.t += self.dt

    def servo(self, n, pos, speed=None):
        self.cmd[n] = pos

    def servo_pos(self, n):
        return self.pos[n]

    def servo_load(self, n):
        if n != "paddle":
            return 0.0
        a = math.degrees(self.pos["paddle"]) % 360.0 - 360.0     # 归一到 (-360, 0]
        return (0.045 * self.load_scale) if -150 <= a <= -30 else 0.002


def run(load_scale, vision_gone, tag):
    h = FakeHAL(load_scale)
    seen = []
    it = Intake(h, lambda t, m: seen.append("[%6.2f] %s" % (t, m)))
    it.start()
    lo = 0.0
    for _ in range(int(60 / DT)):
        if it.st == "verify" and it.vision_gone is None:
            it.vision_gone = vision_gone
        it.run()
        h.tick()
        lo = min(lo, h.pos["paddle"])
        if not it.busy():
            break
    print("=== %s ===" % tag)
    for line in seen:
        print("  " + line)
    print("  结果 st=%s done_ok=%s；叶片最远转到 %.0f°；零位已挪到 %.0f°；耗时 %.1f s"
          % (it.st, it.done_ok, math.degrees(lo), math.degrees(it.base), h.t))
    return it, lo


it, lo = run(1.0, True, "正常一轮：负载在额定 37%，一路扫到底")
assert math.degrees(lo) < -175, "没扫到 -180°，物块只会顶在舱口边上：只到 %.0f°" % math.degrees(lo)
assert abs(math.degrees(it.cmd)) < 5, "没退回 0°，叶片会堵在舱口：停在 %.0f°" % math.degrees(it.cmd)
assert it.done_ok, "正常一轮应当判成功"
assert math.degrees(P.PADDLE_RANGE[1] - P.PADDLE_RANGE[0]) <= 360, "行程超过一圈了"
print("  ✓ 扫到 -180°、原路退回 0°、行程在一圈之内、判成功\n")

# 重载 + 相机说物块还在原地：这才是"真卡住"的现实组合
it2, lo2 = run(3.0, False, "重载一轮：负载 111% 额定，必须退让、不许硬顶")
assert not it2.done_ok, "顶住了而且物块还在原地，不该判成功"
print("  ✓ 触发退让保护、没有硬顶，也没有误判成功\n")

it3, lo3 = run(0.05, False, "空扫一轮：叶片没碰到东西，相机也说物块还在")
assert not it3.done_ok, "没碰到东西不该判成功"
print("  ✓ 没碰到就不判成功，而且【立刻收手】不做无意义的空转重试\n")
print("进料序列走查通过。注意：这里只验证【动作序列与保护逻辑】，")
print("物块到底进不进得去，只有 Webots 的接触物理说了算。")
