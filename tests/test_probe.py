# -*- coding: utf-8 -*-
"""开环探针离线走查：确认 14 段真的都会跑到、marks 文件写得出来、不会卡住。
（用假 HAL，不验证物理——物理正是这个探针要去 Webots 里量的东西。）"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(HERE, "fake"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "car_controller"))
sys.path.insert(0, ROOT)
import car_controller as CC

DT = 0.012


class FakeHAL:
    def __init__(self):
        self.t, self.dt = 0.0, DT
        self.last = None

    def brake(self):
        self.last = ("brake",)

    def drive(self, vx, vy=0.0, wz=0.0):
        self.last = ("drive", vx, vy, wz)

    def set_wheel_duty(self, d):
        self.last = ("duty", dict(d))

    def wheel_rates(self):
        return {w: 0.0 for w in ("front left", "front right", "rear left", "rear right")}

    def wheel_angles(self):
        return self.wheel_rates()

    def draw_hud(self, s=""):
        pass

    def report(self):
        return "(假 HAL)"


h = FakeHAL()
p = CC.Probe(h)
seen_drive, seen_duty = set(), set()
while h.t < 120:
    p.run()
    if h.last and h.last[0] == "drive" and h.last[1:] != (0, 0, 0):
        seen_drive.add(h.last[1:])
    if h.last and h.last[0] == "duty":
        for k, v in h.last[1].items():
            if v:
                seen_duty.add((k, v > 0))
    h.t += DT
    if p.st == "done":
        break
print("跑到 st=%s，用时 %.1f s，写下 %d 段" % (p.st, h.t, len(p.marks)))
print("整车指令覆盖 %d 种：%s" % (len(seen_drive), sorted(seen_drive)))
print("单轮覆盖 %d 种（轮 x 正反）" % len(seen_duty))
assert p.st == "done", "探针没跑完就停了"
assert len(p.marks) == 14, "段数不对：%d" % len(p.marks)
assert len(seen_drive) == 6, "整车指令没覆盖全：%d" % len(seen_drive)
assert len(seen_duty) == 8, "单轮没覆盖全：%d" % len(seen_duty)
print("探针走查通过：14 段全部跑到，不会卡住。")
