# -*- coding: utf-8 -*-
"""把**真实三维物块**投影成掩膜（给拆分测试用）。

为什么要它：原来的拆分测试拿"实心矩形"当单个物块，那是假的 ——
真实的立方体投影是个**凸六边形**，圆柱投影是"矩形+顶上椭圆"。
两个挨着的物块的并集通常在接缝处有个**凹口**，而单个物块的侧影永远是凸的。
这条差别是判"一个还是两个"唯一不需要标定的硬证据，
所以测试必须画真东西，不能画矩形。

相机模型（和主程序一致）：
  世界系  X 前、Y 右、Z 上，相机在 (0,0,h)，俯角 p（低头为正）
  光轴    z_c = ( cos p, 0, -sin p)
  像右    x_c = ( 0,     1,  0    )
  像下    y_c = (-sin p, 0, -cos p)
  u = CX + F*(d·x_c)/(d·z_c),  v = CY + F*(d·y_c)/(d·z_c)
已用地平面公式 row = CY + F*tan(atan(h/X) - p) 对过，一致。
"""
import math
import numpy as np

W, H = 320, 240
F = 225.1
CX, CY = W / 2.0, H / 2.0


def project(pts, cam_h, pitch_deg):
    """世界点 -> 像素。返回 [(u,v)]，光心后面的点丢掉。"""
    p = math.radians(pitch_deg)
    cp, sp = math.cos(p), math.sin(p)
    out = []
    for (X, Y, Z) in pts:
        dx, dy, dz = X, Y, Z - cam_h
        zc = dx * cp - dz * sp
        if zc <= 0.02:
            continue
        xc = dy
        yc = -dx * sp - dz * cp
        out.append((CX + F * xc / zc, CY + F * yc / zc))
    return out


def cube_pts(x0, y0, s, az_deg):
    c, sn = math.cos(math.radians(az_deg)), math.sin(math.radians(az_deg))
    h = s / 2.0
    pts = []
    for sx in (-h, h):
        for sy in (-h, h):
            X = x0 + sx * c - sy * sn
            Y = y0 + sx * sn + sy * c
            pts.append((X, Y, 0.0))
            pts.append((X, Y, s))
    return pts


def cyl_pts(x0, y0, d, ht, n=36):
    r = d / 2.0
    pts = []
    for i in range(n):
        a = 2 * math.pi * i / n
        X, Y = x0 + r * math.cos(a), y0 + r * math.sin(a)
        pts.append((X, Y, 0.0))
        pts.append((X, Y, ht))
    return pts


def hull(pts):
    """凸包（Andrew monotone chain）。凸体的侧影 = 顶点投影的凸包。"""
    pts = sorted(set((round(u, 3), round(v, 3)) for u, v in pts))
    if len(pts) < 3:
        return pts
    def cross(o, a, b):
        return (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
    lo = []
    for q in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], q) <= 0:
            lo.pop()
        lo.append(q)
    up = []
    for q in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], q) <= 0:
            up.pop()
        up.append(q)
    return lo[:-1] + up[:-1]


def fill_poly(mask, poly):
    """扫描线填充（含边界），直接写进 mask。"""
    if len(poly) < 3:
        return
    vs = np.max([p[1] for p in poly]); ve = np.min([p[1] for p in poly])
    y0 = max(0, int(math.floor(ve)))
    y1 = min(H - 1, int(math.ceil(vs)))
    n = len(poly)
    for y in range(y0, y1 + 1):
        yc = y + 0.5
        xs = []
        for i in range(n):
            (ax, ay), (bx, by) = poly[i], poly[(i + 1) % n]
            if (ay <= yc < by) or (by <= yc < ay):
                t = (yc - ay) / (by - ay)
                xs.append(ax + t * (bx - ax))
        if len(xs) < 2:
            continue
        xs.sort()
        for k in range(0, len(xs) - 1, 2):
            a = max(0, int(math.ceil(xs[k] - 0.5)))
            b = min(W - 1, int(math.floor(xs[k + 1] - 0.5)))
            if b >= a:
                mask[y, a:b + 1] = 1


def render(objs, cam_h, pitch_deg):
    """objs: [(shape, x, y, az)]，shape in {'cube','cyl'}。返回掩膜。"""
    m = np.zeros((H, W), dtype=np.uint8)
    for (shape, x, y, az) in objs:
        if shape == 'cube':
            pts = cube_pts(x, y, 0.025, az)
        else:
            pts = cyl_pts(x, y, 0.030, 0.030)
        pr = project(pts, cam_h, pitch_deg)
        if len(pr) < 3:
            continue
        fill_poly(m, hull(pr))
    return m


def bbox(m):
    ys, xs = np.where(m > 0)
    if len(xs) == 0:
        return None
    return int(xs.min()), int(ys.min()), int(xs.max()-xs.min()+1), int(ys.max()-ys.min()+1)


# ==================================================================
# 【带光照的渲染 —— 这一段是实测逼出来的】
# 原来只渲染"侧影"，等于假设颜色阈值把整个物体完整分割出来。
# 真机上不是这样：立方体两个可见侧面亮度不同，顶面往往还有高光；
# 亮度一差，LAB 阈值就会**在物体内部**啃出一条缝或者削掉一个面。
# 实测那张图里，红方块中间的明暗分界线正好被"凹口"判据当成了两个物块的接缝。
# 所以测试必须能造出这种掩膜，否则永远测不到这个失败模式。
# ==================================================================

def cube_faces(x0, y0, s, az_deg):
    """立方体 6 个面，每个面给 (4 个世界点, 外法线)。"""
    c, sn = math.cos(math.radians(az_deg)), math.sin(math.radians(az_deg))
    h = s / 2.0

    def P(sx, sy, sz):
        return (x0 + sx * c - sy * sn, y0 + sx * sn + sy * c, sz)

    def N(nx, ny, nz):
        return (nx * c - ny * sn, nx * sn + ny * c, nz)

    return [
        ([P(h, -h, 0), P(h, h, 0), P(h, h, s), P(h, -h, s)], N(1, 0, 0)),
        ([P(-h, -h, 0), P(-h, h, 0), P(-h, h, s), P(-h, -h, s)], N(-1, 0, 0)),
        ([P(-h, h, 0), P(h, h, 0), P(h, h, s), P(-h, h, s)], N(0, 1, 0)),
        ([P(-h, -h, 0), P(h, -h, 0), P(h, -h, s), P(-h, -h, s)], N(0, -1, 0)),
        ([P(-h, -h, s), P(h, -h, s), P(h, h, s), P(-h, h, s)], N(0, 0, 1)),
    ]


def render_shaded(objs, cam_h, pitch_deg, drop="none", light=(0.4, -0.6, 0.7)):
    """带"某个面被阈值漏掉"的渲染。

    drop = "none"      正常（和 render 等价，只是按面画）
           "top"       顶面被高光冲掉（立方体最常见）
           "dark"      最暗的那个侧面掉出阈值
           "band"      竖直方向啃掉一条 15% 宽的缝（圆柱高光/暗边）
    """
    m = np.zeros((H, W), dtype=np.uint8)
    ln = math.sqrt(sum(q * q for q in light))
    light = tuple(q / ln for q in light)
    for (shape, x, y, az) in objs:
        if shape == 'cube':
            faces = cube_faces(x, y, 0.025, az)
            # 相机大致在 (0,0,cam_h)，用面心到相机的方向判可见性
            vis = []
            for pts, n in faces:
                cx = sum(p[0] for p in pts) / 4.0
                cy = sum(p[1] for p in pts) / 4.0
                cz = sum(p[2] for p in pts) / 4.0
                vx, vy, vz = -cx, -cy, cam_h - cz
                if n[0] * vx + n[1] * vy + n[2] * vz <= 0:
                    continue                      # 背面
                lam = max(0.0, n[0] * light[0] + n[1] * light[1] + n[2] * light[2])
                vis.append((lam, pts, n))
            if not vis:
                continue
            if drop == "top":
                vis = [v for v in vis if abs(v[2][2]) < 0.9] or vis
            elif drop == "dark":
                vis = sorted(vis, key=lambda q: -q[0])[:max(1, len(vis) - 1)]
            for lam, pts, n in vis:
                pr = project(pts, cam_h, pitch_deg)
                if len(pr) >= 3:
                    fill_poly(m, hull(pr))
        else:
            pts = cyl_pts(x, y, 0.030, 0.030)
            pr = project(pts, cam_h, pitch_deg)
            if len(pr) >= 3:
                fill_poly(m, hull(pr))
            if drop == "top":
                # 顶面那块椭圆被冲掉：把顶上 25% 的行删掉
                bb = bbox(m)
                if bb:
                    m[bb[1]:bb[1] + max(1, int(bb[3] * 0.25)), :] = np.where(
                        m[bb[1]:bb[1] + max(1, int(bb[3] * 0.25)), :] > 0, 0, 0)
    if drop == "band":
        bb = bbox(m)
        if bb:
            bx, by, bw, bh = bb
            x0 = bx + int(bw * 0.42)
            m[by:by + bh, x0:x0 + max(1, int(bw * 0.15))] = 0
    return m


def apply_vignette(m, strength=1.0, r0=0.55):
    """镜头暗角：越靠画面边角，掩膜像素被"啃掉"的概率越大。

    真实机制：镜头边缘进光量下降 + 传感器色彩响应衰减，
    同一个物体挪到画面边上，颜色阈值只能框住它的一部分，
    掩膜从"完整一块"碎成"几条竖条"。
    这正是用户说的"物块靠近边缘时，要么识别不出来，要么被识别成两个"。
    没有这个模型，所有测试都在画面正中做题，测不到这个失败模式。
    """
    ys, xs = np.nonzero(m)
    if len(xs) == 0:
        return m
    cx, cy = W / 2.0, H / 2.0
    rmax = math.sqrt(cx * cx + cy * cy)
    r = np.sqrt((xs - cx) ** 2 + (ys - cy) ** 2) / rmax
    p = np.clip((r - r0) / max(1e-6, 1.0 - r0), 0.0, 1.0) * strength
    rng = np.random.RandomState(20260821)
    keep = rng.rand(len(xs)) >= p
    out = np.zeros_like(m)
    out[ys[keep], xs[keep]] = 1
    return out
