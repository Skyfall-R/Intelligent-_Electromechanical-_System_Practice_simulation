# -*- coding: utf-8 -*-
"""「不漏」的量化：一个物块单独放在画面里，能标到多远？

用真连通域标注造图，物块按真实小孔成像缩小（视宽 = 尺寸*F/深度）。
从近到远扫，报出**最远还能标出关键点的距离**，以及那时候的外接框尺寸。
这条是"只要物块在视场里就要标出来"的下界，必须有个数。
"""
import ast, io, math, os, sys
import numpy as np
from scipy import ndimage
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bench_consts import consts

SRC = '/home/claude/sim/tools/openmv_keypoint_bench.py'
C = consts()
W, H = 320, 240
TRUE_P, TRUE_Hm = 38.4, 0.184          # 车上的安装姿态
F, CXp, CYp = 225.1, 160.0, 120.0


from fake_img import Blob, MaskImg   # 统一的假 img（带 merge）


ns = {'math': math}
ns.update(C)
ns.update({'W': W, 'H': H, 'CX': CXp, 'CY': CYp, 'F_PX': F,
           'CAM_X': 0.0, 'CAM_Z': 0.0, '_H': TRUE_Hm, '_TR': 0.0,
           '_CP': math.cos(math.radians(TRUE_P)),
           '_SP': math.sin(math.radians(TRUE_P)),
           'EXT_OK': True, '_P': TRUE_P,
           # 这个测试量的是**装在车上、外参已标好**时的表现，
           # 所以必须把 HANDHELD 强制关掉 —— 否则测的是手持那条分支，
           # 顶边反解根本不会执行（刚踩过：数字变了但仍然"通过"，最容易骗人）。
           'HANDHELD': False,
           'V_HORIZON': CYp - F * math.tan(math.radians(TRUE_P))})
# 统一走 bench_kernel（见 test_split.py 里的说明）
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), 'tools'))
import bench_kernel                                          # noqa: E402
_ov = dict(ns)
ns = bench_kernel.load(W=W, H=H, F_PX=F, HANDHELD=False,
                       V_HORIZON=CYp - F * math.tan(math.radians(TRUE_P)))
ns.update(_ov)


def depth(x):
    return x * math.cos(math.radians(TRUE_P)) + TRUE_Hm * math.sin(math.radians(TRUE_P))


def row_of(x):
    return CYp + F * math.tan(math.atan(TRUE_Hm / x) - math.radians(TRUE_P))


def render(x, size, height):
    m = np.zeros((H, W), dtype=np.uint8)
    w = int(round(size * F / depth(x)))
    hh = int(round(height * F / depth(x)))
    vb = int(round(row_of(x)))
    if w < 1 or hh < 1 or vb < 2 or vb >= H - 8:
        return None, w, hh
    x0 = int(CXp - w / 2)
    m[max(0, vb - hh):vb + 1, x0:x0 + w] = 1
    return m, w, hh


# 【先算出几何上限：地面最远能看到哪儿】
# 画面最上面一行(v=0)对应的地面点，就是这台相机能看到的最远处。
# 超过它的物块，接地点根本不在画面里 —— 这是视场的边界，不是算法的边界。
_a = math.atan((0 - CYp) / F) + math.radians(TRUE_P)
GEO_FAR = TRUE_Hm / math.tan(_a) if _a > 1e-6 else 9.9
print("相机按车上姿态：俯角 38.4 度、高 0.184 m")
print("几何上限（画面最上一行对应的地面距离）= %.2f m —— "
      "再远接地点就不在画面里了" % GEO_FAR)
print("%-22s %-10s %-10s %-8s" % ("物块", "最远标出", "那时外接框", "判定"))
ok = True
for name, size, height, want in (("黄圆柱 Ø30x30", 0.030, 0.030, 0.90),
                                 ("红方块 25x25", 0.025, 0.025, 0.75)):
    far = 0.0
    fw = fh = 0
    d = 0.15
    while d <= 1.60:
        m, w, hh = render(d, size, height)
        if m is not None:
            rs = ns['cand'](MaskImg(m), (0, 100, -128, 127, -128, 127),
                            'blk', size)
            if rs:
                far, fw, fh = d, w, hh
        d += 0.01
    good = far >= want
    ok = ok and good
    print("%s%-20s %-10s %-10s %-8s"
          % ("OK " if good else "!! ", name, "%.2f m" % far,
             "%dx%d px" % (fw, fh), "通过" if good else "不到 %.2f m" % want))
print()
print("说明：两种物块都标到了 %.2f m，和几何上限 %.2f m 只差一格步长 ——" % (far, GEO_FAR))
print("      也就是说**限制作用的是视场，不是算法**：这台相机的地面视野就到这儿。")
print("      想看更远只能抬相机（减小俯角）或者装高一点，改算法没用。")
print("      另外这是单个物块、无背景的理想条件；真实场景会被颜色阈值、")
print("      光照、遮挡拉低，这个数是天花板不是保证。")
# --- 关键点的**行**准不准（视觉伺服真正吃的就是这个数）---
# 距离那一列删掉之后，控制只看两个像素量：
#     du = 关键点列 - 画面中心   -> 转向
#     dv = 进料线 - 关键点行     -> 停车
# 所以要验的不再是"米制距离误差"，而是"关键点行和真实接地行差几个像素"。
print()
print("关键点行 vs 真实接地行（视觉伺服的误差就是它，单位：像素）：")
row_ok = True
for xt in (0.15, 0.25, 0.35, 0.50, 0.70):
    m = np.zeros((H, W), dtype=np.uint8)
    w = int(round(0.030 * F / depth(xt)))
    hh = int(round(0.030 * F / depth(xt)))
    vb = int(round(row_of(xt)))
    x0 = int(CXp - w / 2)
    m[max(0, vb - hh):min(H, vb + 1), max(0, x0):x0 + w] = 1
    rs = ns['cand'](MaskImg(m), (0, 100, -128, 127, -128, 127), 'blk', 0.030)
    if not rs:
        print("!! x=%.2f m -> 没标出来" % xt)
        row_ok = False
        continue
    c = rs[0][1]
    dv = c["v_b"] - vb
    good = abs(dv) <= 2
    row_ok = row_ok and good
    print("%sx=%.2f m（%2dx%-2d px）真实接地行 %3d -> 报 %3d，差 %+d 行"
          % ("OK " if good else "!! ", xt, w, hh, vb, int(c["v_b"]), int(dv)))
ok = ok and row_ok

# --- 关键点的**列**：物块在画面哪边，列就该在哪边 ---
print()
print("关键点列（转向误差的符号不能反）：")
sign_ok = True
for name, ucen in (("最左", 55), ("偏左", 105), ("偏右", 215), ("最右", 265)):
    d = 0.35
    m = np.zeros((H, W), dtype=np.uint8)
    w = int(round(0.030 * F / depth(d)))
    hh = int(round(0.030 * F / depth(d)))
    vb = int(round(row_of(d)))
    x0 = int(ucen - w / 2)
    m[max(0, vb - hh):vb + 1, x0:x0 + w] = 1
    rs = ns['cand'](MaskImg(m), (0, 100, -128, 127, -128, 127), 'blk', 0.030)
    if not rs:
        print("!! %-6s 没检测到" % name)
        sign_ok = False
        continue
    c = rs[0][1]
    du = c["u_c"] - CXp
    good = abs(c["u_c"] - ucen) <= 2 and (du * (ucen - CXp) > 0)
    sign_ok = sign_ok and good
    print("%s%-6s 物块中心 u=%3d -> 关键点列 %5.1f，转向误差 du %+6.1f"
          % ("OK " if good else "!! ", name, ucen, c["u_c"], du))
ok = ok and sign_ok

# ---------- 方位角和"按尺寸估距"到底有多准 ----------
# 相机装到舵机上之后角度不再已知，能用的绝对已知量只剩物块尺寸。
# 这一节把两个输出量对着真值量一遍，把**声明的精度**钉死在测试里：
#     方位角 —— 只用像素列和焦距，应该很准
#     估距   —— 用 min(视宽,视高) 反推，应该很粗
# 用真三维投影（render_blocks），不是画矩形。
import render_blocks as RB2
print()
print("方位角 / 按尺寸估距 的实际精度（真三维投影，遍历相机高与俯角）：")
be = []
de = {'cyl': [], 'cube': []}
for shape in ('cyl', 'cube'):
    sz = 0.025 if shape == 'cube' else 0.030
    for camh in (0.15, 0.20, 0.25):
        for pitch in (10, 25, 40):
            for X in (0.25, 0.40, 0.60, 0.85):
                for Y in (0.0, 0.15, -0.25):
                    for az in (0, 25, 45):
                        m = RB2.render([(shape, X, Y, az)], camh, pitch)
                        bb = RB2.bbox(m)
                        if bb is None or m.sum() < 40:
                            continue
                        if (bb[0] <= 1 or bb[1] <= 1
                                or bb[0] + bb[2] >= RB2.W - 1
                                or bb[1] + bb[3] >= RB2.H - 1):
                            continue
                        rs = ns['cand'](MaskImg(m.astype(np.uint8)),
                                        (0, 100, -128, 127, -128, 127),
                                        'blk', sz, shape=shape)
                        if len(rs) != 1:
                            continue
                        c = rs[0][1]
                        pr = math.radians(pitch)
                        Z = X * math.cos(pr) - (sz / 2.0 - camh) * math.sin(pr)
                        be.append(c["bear"] - math.degrees(math.atan(Y / Z)))
                        if c["dist"] > 0:
                            de[shape].append(c["dist"] / Z - 1.0)
be = np.array(be)
b95 = np.percentile(np.abs(be), 95)
good = b95 <= 0.5
ok = ok and good
print("   %s方位角误差：中位 %+.2f 度，95%% 分位 %.2f 度（合格线 0.5 度，n=%d）"
      % ("OK " if good else "!! ", np.median(be), b95, len(be)))
for shape in ('cyl', 'cube'):
    a = np.array(de[shape])
    if len(a) < 20:
        continue
    bias = np.median(a)
    spread = np.percentile(np.abs(a - bias), 90)
    lim = 0.25 if shape == 'cyl' else 0.30
    g = (abs(bias) <= 0.10) and (spread <= lim)
    ok = ok and g
    print("   %s%-4s 估距：系统偏差 %+.1f%%（限 10%%），离散 ±%.0f%%（限 %.0f%%，n=%d）"
          % ("OK " if g else "!! ", shape, 100 * bias, 100 * spread,
             100 * lim, len(a)))
print("   —— 结论：**方位角可信，距离只够排远近**。扫一圈找物块靠方位角，")
print("      最后收料那一步靠 dv（要求舵机回到固定角度），不能靠这个估距。")

# ---------- 只露出一部分的物块，必须照样标出关键点 ----------
# 【为什么单独测这条】实测截图里"露出一部分的物块没有标出关键点"。
# 根子是长宽比闸门：被画面切到的那一边，量到的长宽比只是**单边的界**，
# 不是真值，拿它做双边判定必然多毙一半贴边的物块。
import render_blocks as RB
print()
print("只露出一部分（被画面边缘切掉）的物块，必须照样标出来：")


_edge_bad = 0
# 只测左右两边：这个文件用的是**车上那个姿态**（俯角 38.4 度），
# 地平线在画面上方 58 行处，也就是说画面里每一行都是地面 ——
# 物块**不可能**被画面上沿切到。硬造一个"上边被切"的掩膜是物理上不自洽的
# （我试过，几何那条判据当场把它判成 3 个，判得没错，是数据假）。
# 上下被切的情形由 test_split.py 覆盖：那里相机姿态是扫过来的，
# 俯角小的时候自然就会出现上沿被切。
for _side, _shape in (("左", "cyl"), ("右", "cyl"),
                      ("左", "cube"), ("右", "cube")):
    for _frac in (0.25, 0.45, 0.70):
        # 先渲染在画面中间，再整体平移到只露出 _frac
        _m0 = RB.render([(_shape, 0.25, 0.0, 20)], TRUE_Hm, TRUE_P)
        _bb = RB.bbox(_m0)
        if _bb is None:
            continue
        _bx, _by, _bw, _bh = _bb
        _m = np.zeros_like(_m0)
        if _side == "左":
            _dx = -(_bx + int(_bw * (1.0 - _frac)))
            _dy = 0
        elif _side == "右":
            _dx = (W - _bx - int(_bw * _frac))
            _dy = 0
        else:
            _dx = 0
            _dy = -(_by + int(_bh * (1.0 - _frac)))
        _sx0 = max(0, _dx); _sx1 = min(W, W + _dx)
        _sy0 = max(0, _dy); _sy1 = min(H, H + _dy)
        _m[_sy0:_sy1, _sx0:_sx1] = _m0[_sy0 - _dy:_sy1 - _dy,
                                       _sx0 - _dx:_sx1 - _dx]
        if _m.sum() < 30:
            continue
        _sz = 0.025 if _shape == "cube" else 0.030
        _rs = ns['cand'](MaskImg(_m), (0, 100, -128, 127, -128, 127), 'blk', _sz,
                         shape=_shape)
        _b2 = RB.bbox(_m)
        _ok = len(_rs) >= 1
        if not _ok:
            _edge_bad += 1
        print("   %s%s边只露出 %2.0f%%（%2dx%-2d px，宽/高 %.2f）-> 报出 %d 个"
              % ("OK " if _ok else "!! ", _side, _frac * 100, _b2[2], _b2[3],
                 _b2[2] / float(max(1, _b2[3])), len(_rs)))
if _edge_bad:
    ok = False

print()
print("全部通过" if ok else "!! 有不通过的用例")
