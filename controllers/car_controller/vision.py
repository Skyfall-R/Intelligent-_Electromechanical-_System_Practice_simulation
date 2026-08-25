# -*- coding: utf-8 -*-
"""仿真的眼睛。**识别这一层直接跑真机那份程序，不是抄一份。**

【为什么必须同源】仿真存在的意义是"拿它迭代真机上要跑的算法"。
如果仿真跑的是另写的一份，那它验证的就是另一个程序 —— 识别率、收集率
这些数一个都不能往真机上推；而且两份必然分叉：真机那边调了阈值，
仿真这边不知道，越走越远。2026-08-21 之前就是这个状态（这边 RGB 比值、
那边 LAB find_blobs，拆分/合并/闸门全是两套）。

现在的分工：
    tools/openmv_keypoint_bench.py   —— 唯一的识别算法（真机烧的就是它）
    tools/bench_kernel.py            —— 把它的纯函数层原样取出来
    本文件                            —— 只做两件真机不用做的事：
        1) 把 Webots 的 BGRA 帧变成一个能 find_blobs 的对象（真机上是硬件干的）
        2) 把关键点像素反投影成车体系坐标（真机上相机在舵机上、俯角不定，
           所以那边改用"已知尺寸估距"；仿真相机是固定的，几何精确可用）

【为什么反投影这一步不跟真机走】《新构型数值表》里比过：δv=1 px 时，
已知尺寸法在 500 mm 处误差 ±36 mm，地平面反投影只有 ±5.5 mm。
仿真要当"真值参照"，位置这一项就该用准的那个；**识别决策**（有没有、
是几个、算不算数）才是要和真机对齐的部分，那部分现在完全同源。

【取色块底边，不是取质心】质心在物块表面、离地十几毫米，反投影会系统性偏远。
底边中点才真在地平面上。这个点由真机那边的 ground_line() 给出。
"""
from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import car_params as P                                       # noqa: E402

try:
    import numpy as np
except Exception:
    np = None


sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))), "tools"))
import bench_kernel                                          # noqa: E402

# 真机那份算法的纯函数层。常量在这里按【仿真这台相机】覆盖：
# 仿真相机本来就是照着 OpenMV 配的（QVGA 320x240、HFOV 70.8 度、俯角 38.4 度），
# 所以除了 HANDHELD 之外几乎没有要改的 —— 这本身就说明两边是同一台相机。
# 【分辨率换算：必须按仿真相机自己的尺寸算，不能跟着真机那份的 USE_VGA 走】
# keypoint_bench.py 里有个 USE_VGA 开关，打开之后 bench_kernel 读到的是整套
# VGA 常数（EDGE_PX=12、FRAG_PX=16……）。可仿真相机在世界文件里写死是
# 320x240 —— 直接拿 VGA 的像素常数来量 QVGA 的画面，边缘判据和碎片门限
# 全部差一倍。所以这里按 P.CAM_W 和源文件当前 W 的比例，自己重标一遍。
# 【想让仿真真的跟着上 VGA】要改三处：世界文件里相机的 width/height、
# car_params 的 CAM_W / CAM_H_PX、以及 CAM_HFOV 不变（视场不变、像素翻倍）。
# 在那之前，仿真验证的是 QVGA 那一档 —— 这一点必须记着，别拿它的数去
# 给 VGA 背书。
_LEN_C = ("HORIZON_MARGIN", "DOCK_ROW", "EDGE_PX", "MERGE_GAP_PX")
_AREA_C = ("FRAG_PX",)
_B = bench_kernel.consts()
_k = P.CAM_W / float(_B["W"])
_SC = {}
for _n in _LEN_C:
    _SC[_n] = max(1, int(round(_B[_n] * _k)))
for _n in _AREA_C:
    _SC[_n] = max(1, int(round(_B[_n] * _k * _k)))

_K = bench_kernel.load(
    HANDHELD=False,                       # 装在车上，不是手持：闸门用装车那套
    W=P.CAM_W, H=P.CAM_H_PX,
    F_PX=P.CAM_FX,
    PITCH_DEG=math.degrees(P.CAM_PITCH),
    ROLL_DEG=0.0,
    **_SC
)
_CAND = _K["cand"]


# ------------------------------------------------------------------ LAB 掩膜
# 真机的 find_blobs 吃的是 LAB 阈值（TH_A 黄 / TH_B 红）。仿真这边必须用
# **同一组阈值**，否则"颜色这一关"两边又分叉了。
# 做法：把 RGB 量化到 5 bit（32768 种），开机时算一张查找表，
# 每帧只做整数索引 —— 和 OpenMV 内部拿 RGB565 查表是同一个路子，也够快。
def _srgb_lin(c):
    c = c / 255.0
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def _lab_lut(th):
    """给一组 LAB 阈值算一张 32768 项的布尔查找表。"""
    lo_l, hi_l, lo_a, hi_a, lo_b, hi_b = th
    v = np.arange(32) * (255.0 / 31.0)
    r = _srgb_lin(v).reshape(32, 1, 1)
    g = _srgb_lin(v).reshape(1, 32, 1)
    bl = _srgb_lin(v).reshape(1, 1, 32)
    x = (r * 0.4124 + g * 0.3576 + bl * 0.1805) / 0.95047
    y = (r * 0.2126 + g * 0.7152 + bl * 0.0722)
    z = (r * 0.0193 + g * 0.1192 + bl * 0.9505) / 1.08883
    x, y, z = np.broadcast_arrays(x, y, z)

    def f(t):
        return np.where(t > 0.008856, np.cbrt(np.maximum(t, 1e-12)),
                        7.787 * t + 16.0 / 116.0)

    fx, fy, fz = f(x), f(y), f(z)
    L = 116.0 * fy - 16.0
    A = 500.0 * (fx - fy)
    B = 200.0 * (fy - fz)
    return ((L >= lo_l) & (L <= hi_l) & (A >= lo_a) & (A <= hi_a)
            & (B >= lo_b) & (B <= hi_b)).reshape(-1)


class _MaskImg(object):
    """给真机那份 find_blobs 用的图像对象。

    真机的纯函数层【只用到 img.find_blobs 这一个方法】（全文三处调用），
    所以这里只要把它实现对就行。语义照 OpenMV 文档：
      merge —— 把外接框（先按 margin 膨胀）相交的色块并起来，是**传递**的。
    掩膜是预先算好的，阈值参数被忽略（掩膜本身就是分割结果）。
    """

    def __init__(s, mask):
        s.m = mask if mask.dtype == np.bool_ else (mask != 0)
        s.H, s.W = s.m.shape

    def width(s):
        return s.W

    def height(s):
        return s.H

    def find_blobs(s, ths, roi=None, pixels_threshold=1, area_threshold=1,
                   merge=False, margin=0, **kw):
        rx, ry, rw, rh = roi if roi else (0, 0, s.W, s.H)
        rx, ry = max(0, int(rx)), max(0, int(ry))
        sub = s.m[ry:ry + int(rh), rx:rx + int(rw)]
        if sub.size == 0 or not sub.any():
            return []
        out = _label(sub, rx, ry, max(1, int(pixels_threshold)))
        if merge:
            out = _merge_boxes(out, margin)
        return out

    def __getattr__(s, n):
        if n.startswith("draw_"):                 # 真机上画在屏幕上，仿真里不画
            return lambda *a, **k: None
        raise AttributeError(n)


def _label(sub, x_off, y_off, pix_min):
    """连通域标注（**4 邻接**，和 OpenMV 固件一致，依据见下面的注释），返回 Frag 列表。

    不用 scipy —— Webots 自带的 Python 不一定有。
    做法：numpy 一次性把每一行的"连续段"抽出来（这一步是向量化的），
    再对段做并查集（段数很少，纯 Python 也就几百次循环）。
    """
    h, w = sub.shape
    pad = np.zeros((h, w + 2), np.int8)
    pad[:, 1:-1] = sub
    d = np.diff(pad, axis=1)
    rs, cs0 = np.nonzero(d == 1)
    _r2, cs1 = np.nonzero(d == -1)
    n = len(rs)
    if n == 0:
        return []
    rs = rs.tolist()
    cs0 = cs0.tolist()
    cs1 = cs1.tolist()                            # 右端开区间
    par = list(range(n))

    def find(i):
        while par[i] != i:
            par[i] = par[par[i]]
            i = par[i]
        return i

    row_start = {}
    for i, r in enumerate(rs):
        if r not in row_start:
            row_start[r] = i
    for i in range(n):
        r = rs[i]
        j = row_start.get(r - 1)
        if j is None:
            continue
        while j < n and rs[j] == r - 1:
            # 【4 邻接，不含斜角 —— 和 OpenMV 固件一致，查证过】
            # openmv/lib/imlib/blob.c，imlib_find_blobs 的扫描线泛洪：
            # 往上一行找时 `for (int i = top_left; i <= right; i++)`，
            # 往下一行找时 `for (int i = bot_left;  i <= right; i++)`，
            # 两处都**没有把范围扩到 ±1**，所以是 4 邻接（8 邻接会写成 left-1 ~ right+1）。
            # 源：https://github.com/openmv/openmv/blob/master/lib/imlib/blob.c
            # 这也正好和 tmp/fake_img.py 里给 7 个回归测试当基准的
            # scipy.ndimage.label 默认结构一致 —— 固件、仿真、测试三处同一套定义。
            if cs0[j] < cs1[i] and cs0[i] < cs1[j]:
                a_, b_ = find(i), find(j)
                if a_ != b_:
                    par[a_] = b_
            elif cs0[j] > cs1[i]:
                break
            j += 1
    acc = {}
    for i in range(n):
        k = find(i)
        q = acc.get(k)
        npx = cs1[i] - cs0[i]
        if q is None:
            acc[k] = [cs0[i], cs1[i] - 1, rs[i], rs[i], npx]
        else:
            if cs0[i] < q[0]:
                q[0] = cs0[i]
            if cs1[i] - 1 > q[1]:
                q[1] = cs1[i] - 1
            if rs[i] < q[2]:
                q[2] = rs[i]
            if rs[i] > q[3]:
                q[3] = rs[i]
            q[4] += npx
    Frag = _K["Frag"]
    out = []
    for x0, x1, y0, y1, npx in acc.values():
        if npx < pix_min:
            continue
        out.append(Frag(x_off + x0, y_off + y0, x1 - x0 + 1, y1 - y0 + 1, npx))
    return out


def _merge_boxes(bs, margin):
    """OpenMV find_blobs(merge=True) 的语义：外接框膨胀 margin 后相交就并。"""
    Frag = _K["Frag"]
    changed = True
    while changed and len(bs) > 1:
        changed = False
        for i in range(len(bs)):
            for j in range(i + 1, len(bs)):
                a, b = bs[i], bs[j]
                if (a.x - margin < b.x + b.w + margin
                        and b.x - margin < a.x + a.w + margin
                        and a.y - margin < b.y + b.h + margin
                        and b.y - margin < a.y + a.h + margin):
                    x0, y0 = min(a.x, b.x), min(a.y, b.y)
                    x1 = max(a.x + a.w, b.x + b.w)
                    y1 = max(a.y + a.h, b.y + b.h)
                    bs = [q for k, q in enumerate(bs) if k not in (i, j)] \
                        + [Frag(x0, y0, x1 - x0, y1 - y0, a.pixels + b.pixels)]
                    changed = True
                    break
            if changed:
                break
    return bs


_LUT = None


class Vision:
    def __init__(self, hal):
        self.h = hal
        self.last = []          # [(kind, bx, bz, px_count, dist)]，车体系
        self.last_ahead = (None, None)   # (墙距, 目标区台面距)，防撞用
        self.ahead_pts = []              # 相机命中的非地面地面点（车体系）

    # ------------------------------------------------------------ 反投影
    def pixel_to_ground(self, u, v):
        """像素 -> 车体系地面点 (x, z)。看不到地面（射线朝上）就返回 None。"""
        ly = (P.CAM_CX - u) / P.CAM_FX          # 像"左" = 相机 +Y
        lz = (P.CAM_CY - v) / P.CAM_FY          # 像"上" = 相机 +Z
        cp, sp = math.cos(P.CAM_PITCH), math.sin(P.CAM_PITCH)
        dx = cp + lz * sp
        dy = -sp + lz * cp
        dz = -ly
        if dy > -1e-6:
            return None                          # 射线不朝下，打不到地面
        t = (P.GROUND_Y - P.CAM_POS[1]) / dy
        if t <= 0:
            return None
        return (P.CAM_POS[0] + t * dx, P.CAM_POS[2] + t * dz)

    # ------------------------------------------------------------ 找料
    def detect(self):
        """一帧 -> [(颜色, x, z, 像素数, 距离)]，车体系。

        识别这一段【一行算法都不在这里】：颜色阈值、碎片合并、四道闸门、
        挨在一起的拆分、接地行的判定，全部由 tools/openmv_keypoint_bench.py
        里的 cand() 做 —— 真机烧的就是那个文件。这里只负责喂图和收结果。
        """
        fr = self.h.camera_frame()
        if fr is None:
            return None                          # 本步没有新帧
        if np is None:
            raise RuntimeError("视觉这一路需要 numpy（Webots 自带的 Python 里装一下）")
        w, hgt, img = fr
        global _LUT
        if _LUT is None:                          # 开机算一次，之后每帧只查表
            _LUT = (_lab_lut(_K["TH_A"]), _lab_lut(_K["TH_B"]))
        a = np.frombuffer(img, np.uint8).reshape(hgt, w, 4)
        # BGRA -> RGB555 索引。和 OpenMV 拿 RGB565 查表是同一个路子。
        idx = (((a[:, :, 2] >> 3).astype(np.uint16) << 10)
               | ((a[:, :, 1] >> 3).astype(np.uint16) << 5)
               | (a[:, :, 0] >> 3))
        out = []
        for th_key, lut, kind, size_m, shape in (
                ("TH_A", _LUT[0], "yellow", P.BLOCK_YELLOW[0], "cyl"),
                ("TH_B", _LUT[1], "red", P.BLOCK_RED, "cube")):
            mi = _MaskImg(lut[idx])
            for _score, c in _CAND(mi, _K[th_key], kind, size_m, shape):
                # 关键点 = 接地行中点（cand 给的 u_c / v_b）。反投影到地面。
                g = self.pixel_to_ground(c["u_c"], c["v_b"])
                if g is None:
                    continue
                # 【近距硬闸：比相机地面近界还近的"物块"一定是本车自己】
                # 相机俯角固定，视场里最近的那条地面在 CAM_GROUND_NEAR。
                # 放在地面上的物块，底边反投影【不可能】比这更近。真更近，
                # 只可能是车自己的零件（叶片停在 -60 度就正垂在视场里）或者
                # 自己舱里载着的料 —— 它们悬空，按地平面反投影就成了"很近的地面物体"。
                # 2026-08-18 的教训：叶片改成橙色后被判成黄柱、稳定报在 0.22 m，
                # 整局都在追一个不存在的目标，收集率从 10/10 掉到 1/12。
                if g[0] < max(P.CAM_GROUND_NEAR - 0.010, P.VISION_SELF_LOAD_X):
                    continue
                d = math.hypot(g[0], g[1])
                if d > P.VISION_MAX_RANGE:
                    continue
                out.append((kind, g[0], g[1], c["npx"], d))
        out = self._dedup(out)
        out.sort(key=lambda t: t[4])
        self.last = out
        return out

    # 同色目标的【物理最小间距】兜底。红方块边长 25 mm、黄柱直径 30 mm，
    # 两个实心物块的中心【不可能】比一个物块还近 —— 真出现了，只能是一个物块
    # 被 _split 拆成了两份（它只按"宽度是单块的几倍"拆，一条高光带就能骗到它）。
    # 阈值取物理下限的 0.9 倍：两块紧挨着（中心距 = 一个边长）时【不会】被并掉，
    # 只并那些几何上根本不成立的。这条闸门不改变任何合法结果，只删不可能的。
    # 2026-08-21 起加：那天一局 rig 的 112 帧里，26 帧有检出，其中 11 帧（42%）
    # 存在同色中心距 <28 mm 的一对。—— 顺带说明，那一局本身是废的
    # （裁判把 7 个物块静默摆在原点，开局就被弹飞），所以 42% 这个数不能当真值，
    # 这条闸门是【不管那一局有没有毛病都该有】的几何常识，不是照着坏数据调的参数。
    DEDUP_K = 0.9

    def _dedup(self, out):
        keep = []
        for t in sorted(out, key=lambda q: -q[3]):     # 像素多的先占坑，它测得准
            a = P.BLOCK_RED if t[0] == "red" else P.BLOCK_YELLOW[0]
            dup = False
            for k in keep:
                if k[0] != t[0]:
                    continue
                if math.hypot(k[1] - t[1], k[2] - t[2]) < self.DEDUP_K * a:
                    dup = True
                    break
            if not dup:
                keep.append(t)
        return keep

    # ================================================================ 前方净空
    # 【为什么必须有这一条】三路 ToF 全是【侧向 + 后向】，车头正前方没有任何测距。
    # 现在"前面还有多远到墙"完全靠 EKF 位姿推算 —— 位姿一飘就照直撞上去。
    # 实测撞过两次：一次巡场时 EKF 在 x 上跑飞 2 m，车顶死在墙上十秒；
    # 一次回仓时判据说"顶住了"，其实离墙还有 640 mm。
    #
    # 【做法】相机看得见地面，也看得见地面【到哪儿为止】。
    # 逐列从图像底部往上扫，找到第一行"不像地面"的像素，把它反投影到地平面 ——
    # 那就是前方最近的非地面物体（墙或障碍）的距离。取中间那几列的最小值。
    #
    # 【它和 ToF/EKF 的关系】三条链路的失效模式完全不相关：
    #     EKF   —— 累积漂移、镜像解；   相机 —— 光照/遮挡；   加速度计 —— 只能事后
    # 所以速度整形取 min(EKF, 相机)，撞击兜底用加速度计。
    #
    # ⚠ 【实机迁移代价要说清楚】这里用的是"地面亮度参考"：拿图像最底部几行
    # （那一定是车前 0.27 m 的地面）的中位亮度当基准，偏离超过 RATIO 就算非地面。
    # 仿真里地面 0.82 灰、墙 0.70 灰，差 15%，好分。真实场地的地面/墙对比度、
    # 阴影、反光都不一样，**这个阈值必须在实际光照下重新标定**，
    # 和颜色阈值是同一类活儿。标不好就退化成"只信 EKF"，不会更糟。
    FLOOR_ROWS = 6                 # 最底部这么多行（乘以 stride）当地面基准
    WALL_RATIO = 0.86              # 亮度掉到基准的这个比例以下 = 非地面
    # 【为什么从 0.5 改成 1.0】原来只扫中间一半的列，然后对这些列的
    # "反投影前向距离 g[0]" 取最小值，当成"正前方净空"。这两步都不对：
    #   · 取 min 的那些列张角是 ±HFOV/4 = ±17.7°，边缘列打到的可能是【侧墙】。
    #     侧墙上的点前向分量 g[0] 很小，于是被报成"正前方 0.40 m 有东西"，
    #     而车其实离正前方那面墙 0.62 m —— 巡场 12 个观察点全报"墙距不足"就是这么来的
    #     （实测帧 140：逐列命中的 g[0] 从左到右是 0.395 -> 1.312 m 一条斜线，
    #      那是【斜着看到的墙脚线】，算法却只取了最左那一列的 0.395）。
    #   · 净空是【和运动方向绑定】的量。同一堵墙，直着开过去要减速，
    #     平行着走则完全无关。只给一个标量根本没法回答"这个方向能不能走"。
    # 现在改成：扫全宽，把每列的命中点作为【车体系地面点】存下来，
    # 由 clear_along(phi) 按运动方向 + 车宽走廊现算。
    AHEAD_COLS = 1.0               # 扫全宽；方向筛选交给 clear_along()
    CORRIDOR_HALF_W = 0.185        # 走廊半宽 = 轮外沿 166 mm + 19 mm 余量

    # ---- 诊断用：CAMDUMP=1 时把原始帧存成 npy，离线量阴影/墙的像素值 ----
    # 只在排查"相机把自家影子当障碍"这类问题时开，平时完全不产生开销。
    _dump_n = 0

    def dump_frame(self, tag=""):
        import os
        if os.environ.get("CAMDUMP", "") != "1" or np is None:
            return
        fr = self.h.camera_frame(peek=True)
        if fr is None:
            return
        w, hgt, img = fr
        a = np.frombuffer(img, dtype=np.uint8).reshape(hgt, w, 4).copy()
        d = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
            os.path.abspath(__file__)))), "results")
        np.save(os.path.join(d, "cam_%03d%s.npy" % (Vision._dump_n, tag)), a)
        Vision._dump_n += 1

    def clear_ahead(self):
        """返回 (墙/障碍距离, 目标区台面距离)，单位 m，看不出来的那一路是 None。

        两个距离都是【车体原点】到它的 x 距离，和 loc.wall_clearance() 同口径。
        分两路的意义：墙是【绝不能碰】的，目标区台面是【必须顶上去】的，
        用同一个数管这两件事必然出错。
        """
        fr = self.h.camera_frame(peek=True)
        if fr is None or np is None:
            return (None, None)
        w, hgt, img = fr
        a = np.frombuffer(img, dtype=np.uint8).reshape(hgt, w, 4)
        lum = a[:, :, :3].astype(np.int16).sum(axis=2)          # 0..765
        st = P.VISION_STRIDE
        c0 = int(w * (0.5 - self.AHEAD_COLS / 2))
        c1 = int(w * (0.5 + self.AHEAD_COLS / 2))
        base = float(np.median(lum[hgt - self.FLOOR_ROWS * st:, c0:c1]))
        if base <= 1:
            return (None, None)
        thr = base * self.WALL_RATIO
        # 红/黄物块不算"墙"：它们是要去收的，不是要躲的
        R = a[:, :, 2].astype(np.int16)
        G = a[:, :, 1].astype(np.int16)
        B = a[:, :, 0].astype(np.int16)
        blk = ((R > 110) & (R > 1.7 * G) & (R > 1.7 * B)) | \
              ((R > 130) & (G > 95) & (B < 0.62 * G) & (np.abs(R - G) < 90))
        # 目标区是蓝色台面（0.18,0.48,0.72），亮度只有地面的 57%，
        # 光按亮度判会把它当成"墙"，车就永远不敢靠近目标区了。
        # 而它恰恰是【允许接触、必须靠近】的东西 —— 只有相机分得清它和墙，
        # ToF/EKF 都分不清。所以单独认出来，分两路返回。
        zone = (B > 90) & (B > 1.25 * R) & (B > 1.15 * G)
        best = None
        zbest = None
        pts = []                 # 命中的"非地面"地面点（车体系 x,z），给 clear_along 用
        # 【必须先把"车自己"排掉】相机装在车上，视场下缘看得见自家的铲板和叶片。
        # 而叶片的漆色是 (0.08,0.34,0.72) —— 蓝的，和目标区台面(0.18,0.48,0.72)同族，
        # 于是"台面距离"被恒定读成 0.228 m（那正是叶片在车体系的位置），
        # 车永远以为前面 0.23 m 就有台阶，全程只敢爬 0.06 m/s。
        # 判据很干净：反投影出来的地面点如果落在【车头包络以内】，那就是车自己，丢掉。
        _self = P.CAR_FRONT_X + 0.010
        for u in range(c0, c1, st * 2):
            col = lum[:, u]
            bad = np.nonzero((col < thr) & (~blk[:, u]) & (~zone[:, u]))[0]
            zb = np.nonzero(zone[:, u])[0]
            if len(bad):
                v = int(bad.max())      # 从底往上第一行非地面 = 行号最大的那个
                if v < hgt - 2:
                    g = self.pixel_to_ground(u, v)
                    if g is not None and g[0] > _self:
                        pts.append(g)
                        if best is None or g[0] < best:
                            best = g[0]
            if len(zb):
                g = self.pixel_to_ground(u, int(zb.max()))
                if g is not None and g[0] > _self and (zbest is None or g[0] < zbest):
                    zbest = g[0]
        self.ahead_pts = pts
        # last_ahead[0] 保留成【车头正前走廊内】的最近点，只用于日志和粗判；
        # 真正做决策的是 clear_along(phi)。
        fwd = [g[0] for g in pts if abs(g[1]) < self.CORRIDOR_HALF_W]
        self.last_ahead = (min(fwd) if fwd else None, zbest)
        return self.last_ahead

    def clear_along(self, phi, reach=1.4):
        """沿车体系方向 phi 的净空（m，从车体原点算）。

        判据是几何的：把每个命中点投到运动方向上，
        纵向分量 s = x·cosφ + z_·sinφ（z_ = −z，车体 +Y 即 −Z），
        横向偏移 q = −x·sinφ + z_·cosφ。
        只有 |q| < 走廊半宽 的点才挡路 —— 站在旁边的墙不影响平行走。
        看不到任何挡路的点就返回 None（由 EKF 那一路兜底）。
        """
        import math as _m
        pts = getattr(self, "ahead_pts", None)
        if not pts:
            return None
        c, s_ = _m.cos(phi), _m.sin(phi)
        best = None
        for x, z in pts:
            y = -z                       # 车体 +Y = 车体 −Z
            s = x * c + y * s_
            q = -x * s_ + y * c
            if s <= 0 or s > reach or abs(q) >= self.CORRIDOR_HALF_W:
                continue
            if best is None or s < best:
                best = s
        return best
