# -*- coding: utf-8 -*-
"""把 keypoint_bench.py 在 PC 上跑一遍（stub 掉 sensor/image/time）。

目的只有一个：**抓运行时错误**。板子上跑不起来是最贵的失败
（一次往返要你插板子、开 IDE、点运行、拍照发给我），能在这里拦下就别放过去。

跑的是 tools/make_device_copy.py 生成的**精简副本** —— 那才是真正烧进相机的
东西；测主文件等于测了个不会被交付的版本。
两种模式各跑一遍：手持（HANDHELD=True）和装车（False），因为它们的
画图分支和串口分支不一样，只测一个的话另一个的代码一行都没执行过。
"""
import io, math, sys, types

TRUE_P, TRUE_H = 32.0, 0.150      # 假装相机这样装着
TRUE_ROLL = 2.0                   # 而且装歪了 2 度（用来跑通横滚搜索这条路径）
F = 225.1; CXp = 160.0; CYp = 120.0
# 目标尺寸直接从源文件读，绝不在测试里写死 ——
# 上一次就是因为源文件把 SIZE_A 从 0.070 改成 0.030（换成真物块），
# 而 stub 还在按 70 mm 画图，端到端解出来的高度差了 2.33 倍。
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bench_consts import consts
CUP_D = consts()['SIZE_A']

def row_of(d, p=TRUE_P, h=TRUE_H):
    return CYp + F * math.tan(math.atan(h / d) - math.radians(p))


def depth_of(x):
    """前向距离 -> 沿光轴深度。视宽由**深度**决定，这是真实小孔成像。"""
    return (x * math.cos(math.radians(TRUE_P))
            + TRUE_H * math.sin(math.radians(TRUE_P)))

class Blob(object):
    def __init__(s, x, y, w, h, px=None, mc=None):
        s.x, s.y, s.w, s.h = int(x), int(y), int(w), int(h)
        s.cx, s.cy = s.x + s.w // 2, s.y + s.h // 2
        s.pixels = int(px if px is not None else 0.8 * s.w * s.h)
        s.min_corners = mc

class Stat(object):
    l_lq, l_uq, a_lq, a_uq, b_lq, b_uq = 40, 70, -25, -5, 10, 30

class Img(object):
    def __init__(s): s.t = 0
    def _scene(s):
        """一个真杯子（由近到远来回挪）+ 一块笔记本屏幕背景。"""
        ph = (s.t % 120) / 120.0
        d = 0.20 + 0.42 * (ph if ph < 0.5 else 1.0 - ph) * 2
        w = max(4, int(round(CUP_D * F / depth_of(d))))
        # 左右也扫（不然列跨度不够，横滚那条路径根本不会被执行到）
        uc = CXp + 110.0 * math.sin(2 * math.pi * s.t / 37.0)
        vb = row_of(d) + (uc - CXp) * math.tan(math.radians(TRUE_ROLL))
        hgt = int(w * 1.3)
        cup = Blob(int(uc - w / 2), int(vb) - hgt, w, hgt)
        # 背景屏幕：细长、不密实、位置几乎不动 —— 应该被闸门挡掉
        scr = Blob(10, 40, 90, 26, px=int(0.3 * 90 * 26))
        return [cup, scr], d
    def find_blobs(s, ths, roi=None, pixels_threshold=1, area_threshold=1,
                   merge=True, **kw):
        bs, _ = s._scene()
        if roi is None:
            return bs
        rx, ry, rw, rh = roi
        out = []
        for b in bs:
            if b.x < rx + rw and b.x + b.w > rx and b.y < ry + rh and b.y + b.h > ry:
                out.append(Blob(max(b.x, rx), ry, min(b.w, rw), rh))
        return out
    def get_statistics(s, roi=None): return Stat()
    def width(s): return 320
    def height(s): return 240
    def __getattr__(s, n):
        if n.startswith("draw_"):
            def f(*a, **k):
                if "scale" in k and not isinstance(k["scale"], (tuple, list)):
                    raise TypeError("object 'int' isn't a tuple or list")
                return None
            return f
        raise AttributeError(n)

_IMG = Img(); _T = [0]
sensor = types.ModuleType("sensor")
sensor.RGB565 = 0; sensor.QVGA = 1; sensor.VGA = 2   # VGA 也要有，否则 USE_VGA=True 时这个桩会假报错
for fn in ("reset", "set_pixformat", "set_framesize", "skip_frames",
           "set_auto_gain", "set_auto_whitebal", "set_auto_exposure"):
    setattr(sensor, fn, lambda *a, **k: None)
sensor.width = lambda: 320
sensor.height = lambda: 240
def _snap():
    _IMG.t += 1; _T[0] += 40; return _IMG
sensor.snapshot = _snap
tm = types.ModuleType("time")
tm.ticks_ms = lambda: _T[0]
tm.ticks_diff = lambda a, b: a - b
class _Clk(object):
    def tick(s): pass
    def fps(s): return 25.0
tm.clock = lambda: _Clk()
sys.modules["sensor"] = sensor
sys.modules["time"] = tm
sys.modules["image"] = types.ModuleType("image")


# 【跑的是精简副本，不是带注释的主文件】
sys.path.insert(0, '/home/claude/sim/tools')
from make_device_copy import build as _build_slim
import re
_master, src = _build_slim()
_slim_bytes = len(src.encode('utf-8'))
_BUDGET = 120000
print("精简副本 %d 字节（上限 %d，超了板子上会 OOM）" % (_slim_bytes, _BUDGET))
if _slim_bytes > _BUDGET:
    print("!! 精简副本超过体积上限")


def _setk(t, name, val):
    """改一个模块级常量的值，不碰注释。"""
    return re.sub(r"(?m)^%s = [^\n#]*" % name, "%s = %s " % (name, val), t, count=1)


src = _setk(src, "PRINT_EVERY", "6")
src = src.replace("while True:", "for _it in range(400):", 1)


def _run_once(src_text):
    buf = io.StringIO()
    gg = {"__name__": "__main__"}
    with contextlib.redirect_stdout(buf):
        _IMG.t = 0
        _T[0] = 0
        exec(compile(src_text, "keypoint_bench.py", "exec"), gg)
    return gg, buf.getvalue()


import contextlib
g1, out1 = _run_once(_setk(src, "HANDHELD", "True"))
g2, out2 = _run_once(_setk(src, "HANDHELD", "False"))

print()
print("=== stub 跑完，没有抛异常 ===")

_hand_ok = ("手持 HANDHELD=True" in out1 and "标出：" in out1
            and "关键点 (" in out1 and "方位" in out1 and "估距" in out1
            and "KP," in out1
            and "dv" not in out1.split("标出：")[-1][:400])
print("手持模式跑通：串口有关键点坐标+方位角+估距、有 KP 机器行、不含 dv"
      if _hand_ok else "!! 手持模式不对")
if not _hand_ok:
    print(out1[-800:])

_car_ok = ("装车 HANDHELD=False" in out2 and "dv" in out2
           and "方位" in out2 and "KP," in out2)
print("装车模式跑通：串口有方位角（转向）和 dv（停车）两个控制误差"
      if _car_ok else "!! 装车模式不对")
if not _car_ok:
    print(out2[-800:])

# KP 行必须是能直接 split(",") 解析的 8 段
_kp_ok = True
_nkp = 0
for _l in out1.split("\n"):
    if _l.startswith("KP,"):
        _nkp += 1
        _p = _l.split(",")
        # KP,颜色,u,v,宽,高,方位角,估距mm,第几个,共几个  -> 10 段
        if len(_p) != 12:
            _kp_ok = False
        else:
            try:
                [int(x) for x in _p[2:6]]
                float(_p[6]); float(_p[7])
                [int(x) for x in _p[8:10]]
                float(_p[10]); float(_p[11])
            except ValueError:
                _kp_ok = False
print("KP 机器行格式正确（%d 行，12 段：颜色/u/v/宽/高/方位角/估距/第几个/共几个/du/dv）" % _nkp
      if (_kp_ok and _nkp > 0) else "!! KP 行格式不对")

# 【不变量：KPEND 报的数 == 这一帧真正发出来的 KP 行数】
# 2026-08-24 起 KP 行每帧都发（CSV_EVERY=1），帧与帧之间靠 KPEND 断开。
# STM32 就是按这个断帧的：收满 KPEND 里那个数就认为这一帧收全了。
# 两边对不上 = 要么少发了一个目标（下游看来就是物块凭空消失），
# 要么多算了一个（下游会一直等一条永远不来的行）。
_blocks = []
_cnt = 0
for _l in out1.split("\n"):
    if _l.startswith("KP,"):
        _cnt += 1
    elif _l.startswith("KPEND,"):
        _blocks.append((int(_l.split(",")[1]), _cnt))
        _cnt = 0
_bad = [b for b in _blocks if b[0] != b[1]]
print("KPEND 计数 == KP 行数：%d 帧全对" % len(_blocks) if (_blocks and not _bad)
      else "!! KPEND 和 KP 行数对不上：%s" % _bad[:4])
