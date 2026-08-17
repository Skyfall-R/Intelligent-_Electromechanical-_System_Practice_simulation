# -*- coding: utf-8 -*-
"""最基础、也最该早就有的一条：**把控制器真 import 一遍**。

`ast.parse` 只查语法。类体里的列表推导式引用同一个类体的名字、拼错的模块级常量、
写错的默认参数——这些全是语法正确、import 时才炸。
2026-08-17 就是这么把整局 600 s 白跑掉的（Probe.SEGS 里用了类属性 D1 -> NameError）。

    python tests/test_import.py
"""
import os, sys, traceback
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(HERE, "fake"))      # 假的 controller 模块
sys.path.insert(0, os.path.join(ROOT, "controllers", "car_controller"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "referee"))
sys.path.insert(0, ROOT)

bad = 0
for mod in ("car_params", "localize", "vision", "intake", "car_hal", "car_controller"):
    try:
        __import__(mod)
        print("  [OK] import %s" % mod)
    except Exception:
        bad += 1
        print("  [X ] import %s 失败：" % mod)
        traceback.print_exc()

# 把每个任务类的类体常量都摸一遍（类体在 import 时就求值，但方法体不会）
try:
    import car_controller as CC
    for name in ("Auto", "Probe", "DriveCal", "Rig", "Patrol"):
        cls = getattr(CC, name)
        n = len([k for k in vars(cls) if not k.startswith("__")])
        print("  [OK] %-9s 类体常量 %d 个" % (name, n))
    print("  [OK] Probe 有 %d 段" % len(CC.Probe.SEGS))
    assert len(CC.Probe.SEGS) == 14, "探针段数不对：%d" % len(CC.Probe.SEGS)
except Exception:
    bad += 1
    traceback.print_exc()

print("\n%s" % ("import 冒烟测试通过" if not bad else "有 %d 处失败，别去跑 Webots" % bad))
sys.exit(1 if bad else 0)
