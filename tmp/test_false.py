# -*- coding: utf-8 -*-
"""**没有物块的时候必须一个都不报。**

【为什么这个文件是补上来的 —— 这是我测试体系里的一个大洞】
在这之前我写的每一个测试都是"渲染一个真物块，问能不能找到"。
一个测试都没有问过反过来的那一句：**画面里没有物块时，会不会凭空报出来？**
于是我一路靠"把闸门放宽"去修漏标，测试全绿，实测却在办公室地面上
一口气报出 5 个"黄物块"（15x20、19x23、5x21、9x23、6x3，全贴着画面下沿），
在剪切垫上报出 4x5、5x6 的"红方块"。

漏标和虚警是一枚硬币的两面，只测一面，另一面必然烂掉。
"""
import ast, io, math, os, sys
import numpy as np
from scipy import ndimage

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_img import Blob, MaskImg
from bench_consts import consts
import render_blocks as RB

SRC = '/home/claude/sim/tools/openmv_keypoint_bench.py'
W, H = RB.W, RB.H
F = RB.F
rng = np.random.RandomState(31415)


def make_ns(camh, pitch, handheld=True):
    ns = {'math': math}
    ns.update(consts())
    ns.update({'W': W, 'H': H, 'CX': W / 2.0, 'CY': H / 2.0, 'F_PX': F,
               'CAM_X': 0.0, 'CAM_Z': 0.0, '_H': camh, '_TR': 0.0,
               '_CP': math.cos(math.radians(pitch)),
               '_SP': math.sin(math.radians(pitch)),
               'EXT_OK': False, '_P': pitch, 'HANDHELD': handheld,
               'V_HORIZON': H / 2.0 - F * math.tan(math.radians(pitch))})
    NAMES = ('member', 'merge_frags', 'edge_relax', 'in_bay', 'deroll', 
             'ground_line', 'col_bands', 'col_profile', 'hull_deficit',
             'notch_list', 'split_cuts', 'sub_box', '_mk', 'cand')
    CLS = ('Frag', 'Track', 'Tracker')
    body = [n for n in ast.parse(io.open(SRC, encoding='utf-8').read()).body
            if (isinstance(n, ast.FunctionDef) and n.name in NAMES)
            or (isinstance(n, ast.ClassDef) and n.name in CLS)]
    exec(compile(ast.Module(body=body, type_ignores=[]), '<x>', 'exec'), ns)
    return ns


TH = (0, 100, -128, 127, -128, 127)
CAMH, PITCH = 0.15, 20.0
ns = make_ns(CAMH, PITCH)


def run(m, shape='cyl'):
    sz = 0.025 if shape == 'cube' else 0.030
    return ns['cand'](MaskImg(m.astype(np.uint8)), TH, 'blk', sz,
                      shape=shape)


ok = True

# ---------- ① 画面下沿的碎片：只该毙掉"形状上不可能是物块"的 ----------
# 【这一节的判据改过一次，原因必须写清楚，免得以后又被"修回去"】
# 我一度加过一条：底边被切的色块，视宽必须落在 [25, 尺寸*F/0.08]。
# 它确实挡住了办公室地面被下沿裁出来的碎片，但**同时挡住了正在进舱的物块** ——
# 而画面底部恰恰是要盯着物块运动、判断有没有被正确收进去的关键区域。
# 后来想明白了：一个颜色对、形状也像物块的色块贴在下沿，
# **几何上根本没法区分**"地面碎片"和"正在进舱的物块"——
# 它们的外接框可以逐像素相同，区别在颜色和上下文，不在长宽。
# 办公室那一幕的真正原因是**颜色阈值把地面框进来了**，我却拿几何去打补丁。
# 所以现在只保留"形状上不可能是物块"的判定（细条），
# 而像物块的那些**按设计就是要报出来的**，挡它们是颜色阈值的职责。
print("① 画面下沿的碎片")
print("   a) 形状上不可能是物块的细条 -> 必须 0 个")
for wpx, hpx in ((5, 21), (9, 23), (4, 30), (6, 26)):
    m = np.zeros((H, W), np.uint8)
    m[H - hpx:H, 80:80 + wpx] = 1
    rs = run(m)
    good = len(rs) == 0
    ok = ok and good
    print("      %s%dx%-2d（宽/高 %.2f）-> 报出 %d 个"
          % ("OK " if good else "!! ", wpx, hpx, wpx / float(hpx), len(rs)))
print("   b) 形状像物块的 -> **应该**报出来（可能是正在进舱的物块）")
for wpx, hpx in ((15, 20), (19, 23), (24, 23)):
    m = np.zeros((H, W), np.uint8)
    m[H - hpx:H, 80:80 + wpx] = 1
    rs = run(m)
    good = len(rs) >= 1
    ok = ok and good
    print("      %s%dx%-2d（宽/高 %.2f）-> 报出 %d 个"
          % ("OK " if good else "!! ", wpx, hpx, wpx / float(hpx), len(rs)))

# ---------- ② 小噪声块 ----------
print()
print("② 画面中间的小噪声块 -> 必须 0 个")
for wpx, hpx in ((6, 3), (5, 6), (4, 5), (3, 7), (4, 6), (7, 7)):
    m = np.zeros((H, W), np.uint8)
    m[100:100 + hpx, 150:150 + wpx] = 1
    rs = run(m)
    good = len(rs) == 0
    ok = ok and good
    print("   %s%dx%-2d -> 报出 %d 个" % ("OK " if good else "!! ", wpx, hpx, len(rs)))

# ---------- ③ 随机杂波：一堆随机小块 ----------
print()
# 【尺寸必须**明显小于**物块尺度，这个测试才公平】
# 一个 10x9 的实心矩形，长宽比 1.1、密实度 1.0 —— 它和"远处的真物块"
# 在图像上**逐像素相同**，任何算法都不可能把它判掉。所以杂波只取 2~7 px，
# 也就是明显在物块尺度以下的那一档；再大的就不是"虚警"而是"歧义"了。
print("③ 随机杂波（每帧 25 个 2~7 px 的小块，跑 40 帧）")
print("   分两个口径看：**每帧候选**允许偶尔有（8x8、长宽比 1.0 的实心杂波")
print("   和远处真物块逐像素相同，判不掉）；**跟踪器确认出来的目标必须是 0**，")
print("   因为杂波不会连着两帧出现在同一个地方。画面上画出来的是后者。")
tot = 0
confirmed = 0
tk = ns['Tracker']()
for _ in range(40):
    m = np.zeros((H, W), np.uint8)
    for _k in range(25):
        x = rng.randint(0, W - 12); y = rng.randint(0, H - 12)
        w = rng.randint(2, 8); h = rng.randint(2, 8)
        m[y:y + h, x:x + w] = 1
    cs = run(m)
    tot += len(cs)
    confirmed += len(tk.update(cs))
good = (confirmed == 0) and (tot <= 4)
ok = ok and good
print("   %s40 帧：每帧候选一共 %d 个，跟踪器确认出来 %d 个"
      % ("OK " if good else "!! ", tot, confirmed))

# ---------- ④ 一大片地面（贴下沿的大色块）----------
# 这一类**不是**靠尺寸能挡的：它又大又贴边。挡它的是长宽比 + 密实度。
print()
C = consts()
print("④ 画面下方一整片地面")
print("   宽度超过画面 %.0f%% 的 -> 必须 0 个（那尺寸不可能是物块）"
      % (100 * C['BLOB_MAX_W']))
for wpx, hpx in ((200, 40), (320, 25), (260, 60)):
    m = np.zeros((H, W), np.uint8)
    x0 = max(0, (W - wpx) // 2)
    m[H - hpx:H, x0:x0 + wpx] = 1
    rs = run(m)
    good = len(rs) == 0
    ok = ok and good
    print("      %s%dx%-3d -> 报出 %d 个"
          % ("OK " if good else "!! ", wpx, hpx, len(rs)))
print("   比这窄的一片（比如 120x60）和一个很近的物块在几何上不可分，")
print("   按设计会报出来 —— 挡它是颜色阈值的职责，不是几何闸门的。")

# ---------- ⑤ 有真物块 + 杂波：真的要报出来，假的不能报 ----------
print()
print("⑤ 真物块 + 杂波混在一起 -> 只报真的那一个")
for X in (0.20, 0.30, 0.45):
    m = RB.render([('cyl', X, 0.0, 15)], CAMH, PITCH).astype(np.uint8)
    for _k in range(15):
        x = rng.randint(0, W - 10); y = rng.randint(0, H - 10)
        w = rng.randint(2, 8); h = rng.randint(2, 8)
        m[y:y + h, x:x + w] = 1
    bb = RB.bbox(RB.render([('cyl', X, 0.0, 15)], CAMH, PITCH))
    rs = run(m)
    good = (len(rs) == 1)
    ok = ok and good
    print("   %s物块在 %.2f m（%dx%d px）+ 15 个杂波 -> 报出 %d 个"
          % ("OK " if good else "!! ", X, bb[2], bb[3], len(rs)))

print()
print("全部通过" if ok else "有不通过的用例")
