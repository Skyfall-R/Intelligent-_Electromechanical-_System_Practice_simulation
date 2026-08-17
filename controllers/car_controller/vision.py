# -*- coding: utf-8 -*-
"""OpenMV 等效视觉：颜色阈值找色块 -> 地平面反投影 -> 物块在车体系的坐标。

【为什么是"地平面反投影"而不是"已知尺寸测距"】
《新构型数值表》里比过：δv=1 px 时，已知尺寸法在 500 mm 处误差 ±36 mm，
地平面反投影只有 ±5.5 mm。差 6 倍。代价是【必须知道相机外参】，
所以俯角标定是必须项 —— 材料说明里 1° 俯角误差在 500 mm 处就是 ±15 mm。

【取色块底边，不是取质心】
质心在物块表面、离地十几毫米，反投影到地面会系统性偏远。
取色块【最下面一行】的中点当作物块与地面的接触点，这个点才真在地平面上。

【和实机的对应】阈值这一步在 OpenMV 上是 find_blobs 的 LAB 阈值，
这里用 RGB 比值判据。两边都得在【场地实际光照下】重新标定，迁移代价一样。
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


def classify(r, g, b):
    """返回 'red' / 'yellow' / None。判据用比值，对整体明暗不敏感。"""
    if r > 110 and r > 1.7 * g and r > 1.7 * b:
        return "red"
    if r > 130 and g > 95 and b < 0.62 * g and abs(int(r) - int(g)) < 90:
        return "yellow"
    return None


class Vision:
    def __init__(self, hal):
        self.h = hal
        self.last = []          # [(kind, bx, bz, px_count, dist)]，车体系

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

    # ------------------------------------------------------------ 找色块
    def detect(self):
        fr = self.h.camera_frame()
        if fr is None:
            return None                          # 本步没有新帧
        w, hgt, img = fr
        st = P.VISION_STRIDE
        cells = {}                               # (kind) -> list of (u,v)
        if np is not None:
            a = np.frombuffer(img, dtype=np.uint8).reshape(hgt, w, 4)[::st, ::st]
            B, G, R = a[:, :, 0].astype(np.int16), a[:, :, 1].astype(np.int16), a[:, :, 2].astype(np.int16)
            m_red = (R > 110) & (R > 1.7 * G) & (R > 1.7 * B)
            m_yel = (R > 130) & (G > 95) & (B < 0.62 * G) & (np.abs(R - G) < 90)
            for kind, m in (("red", m_red), ("yellow", m_yel)):
                vs, us = np.nonzero(m)
                if len(us):
                    cells[kind] = list(zip((us * st).tolist(), (vs * st).tolist()))
        else:
            for v in range(0, hgt, st):
                row = v * w * 4
                for u in range(0, w, st):
                    i = row + u * 4
                    k = classify(img[i + 2], img[i + 1], img[i])
                    if k:
                        cells.setdefault(k, []).append((u, v))
        out = []
        for kind, pts in cells.items():
            for blob in self._cluster(pts):
                if len(blob) < P.BLOB_MIN_PX:
                    continue
                vmax = max(p[1] for p in blob)                       # 底边
                bottom = [p[0] for p in blob if p[1] >= vmax - st]
                u_c = sum(bottom) / len(bottom)
                g = self.pixel_to_ground(u_c, vmax)
                if g is None:
                    continue
                d = math.hypot(g[0], g[1])
                if d > P.VISION_MAX_RANGE:
                    continue
                out.append((kind, g[0], g[1], len(blob), d))
        out.sort(key=lambda t: t[4])
        self.last = out
        return out

    @staticmethod
    def _cluster(pts, gap=14):
        """把像素按邻近聚成色块。网格并查集太重，这里用"按 u 排序 + 泛洪"够用。"""
        pts = sorted(pts)
        used = [False] * len(pts)
        idx = {}
        for i, p in enumerate(pts):
            idx.setdefault(p[0] // gap, []).append(i)
        groups = []
        for i in range(len(pts)):
            if used[i]:
                continue
            stack, grp = [i], []
            used[i] = True
            while stack:
                j = stack.pop()
                grp.append(pts[j])
                cj = pts[j][0] // gap
                for cc in (cj - 1, cj, cj + 1):
                    for k in idx.get(cc, ()):
                        if not used[k] and abs(pts[k][0] - pts[j][0]) <= gap \
                           and abs(pts[k][1] - pts[j][1]) <= gap:
                            used[k] = True
                            stack.append(k)
            groups.append(grp)
        return groups
