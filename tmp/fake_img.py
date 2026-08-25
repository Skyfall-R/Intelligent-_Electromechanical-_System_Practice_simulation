# -*- coding: utf-8 -*-
"""假的 img 对象：用真连通域标注（scipy.ndimage.label）实现 find_blobs。

【为什么单独抽出来】原来三个测试文件各写了一份，其中两份**没实现 merge**。
结果就是：程序里 find_blobs(merge=True, margin=3) 把碎片并回一个物体，
而测试里没并，同一块物体被当成三个 —— 测试报出来的"失败"是假的，
真正的程序行为反而没测到。这种测试和被测对象不一致的坑，最难查。
以后所有测试统一从这里 import。
"""
import numpy as np
from scipy import ndimage


class Blob(object):
    def __init__(s, x, y, w, h, px):
        s.x, s.y, s.w, s.h = int(x), int(y), int(w), int(h)
        s.cx, s.cy = s.x + s.w // 2, s.y + s.h // 2
        s.pixels = int(px)


class MaskImg(object):
    """mask 是 0/1 的 numpy 数组；ths 被忽略（掩膜就是分割结果）。"""

    def __init__(s, mask):
        s.m = mask
        s.H, s.W = mask.shape

    def find_blobs(s, ths, roi=None, pixels_threshold=1, area_threshold=1,
                   merge=True, **kw):
        rx, ry, rw, rh = roi if roi else (0, 0, s.W, s.H)
        rx, ry = max(0, rx), max(0, ry)
        sub = s.m[ry:ry + rh, rx:rx + rw]
        if sub.size == 0:
            return []
        lab, n = ndimage.label(sub)
        out = []
        for i in range(1, n + 1):
            ys, xs = np.where(lab == i)
            if len(xs) < max(1, pixels_threshold):
                continue
            out.append(Blob(rx + xs.min(), ry + ys.min(),
                            xs.max() - xs.min() + 1,
                            ys.max() - ys.min() + 1, len(xs)))
        if merge:
            out = _merge(out, kw.get("margin", 0))
        return out

    def width(s):
        return s.W

    def height(s):
        return s.H

    def __getattr__(s, n):
        if n.startswith("draw_"):
            return lambda *a, **k: None
        raise AttributeError(n)


def _merge(bs, margin):
    """照 OpenMV 文档的语义：把**外接框（先膨胀 margin）相交**的色块并起来。
    文档原文：merge - merge all not filtered out blobs whose bounding
    rectangles intersect each other; margin - dilating/eroding the
    bounding boxes before the intersection test."""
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
                    x0 = min(a.x, b.x); y0 = min(a.y, b.y)
                    x1 = max(a.x + a.w, b.x + b.w)
                    y1 = max(a.y + a.h, b.y + b.h)
                    nb = Blob(x0, y0, x1 - x0, y1 - y0, a.pixels + b.pixels)
                    bs = [q for k, q in enumerate(bs) if k not in (i, j)] + [nb]
                    changed = True
                    break
            if changed:
                break
    return bs
