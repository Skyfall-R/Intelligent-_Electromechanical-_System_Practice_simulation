# -*- coding: utf-8 -*-
"""拿**仿真里存下来的真实帧**离线回放视觉，不用启动 Webots。

results/cam_*.npy 是之前跑仿真时 dump 下来的原始相机帧（240x320x4 BGRA）。
把它们喂给 vision.Vision，就能在几秒内比较两套检测的差别 ——
而跑一局 Webots 要 6~13 分钟。
"""
import os
import sys
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "controllers", "car_controller"))


class FakeHal(object):
    """只提供 Vision 需要的那一个方法。"""

    def __init__(self):
        self.frame = None

    def camera_frame(self):
        if self.frame is None:
            return None
        h, w = self.frame.shape[:2]
        return (w, h, self.frame.tobytes())


def load_frames(n=None):
    import glob
    fs = sorted(glob.glob(os.path.join(ROOT, "results", "cam_*.npy")))
    if n:
        fs = fs[:n]
    return [(os.path.basename(f), np.load(f)) for f in fs]


def run(vis_cls, frames):
    """返回 [(帧名, [(kind, x, z, px, d), ...])]。"""
    hal = FakeHal()
    v = vis_cls(hal)
    out = []
    for name, fr in frames:
        hal.frame = fr
        try:
            r = v.detect()
        except Exception as e:
            r = ("ERR", str(e))
        out.append((name, r))
    return out


if __name__ == "__main__":
    from vision import Vision
    frames = load_frames()
    res = run(Vision, frames)
    n_hit = sum(1 for _n, r in res if r)
    tot = sum(len(r) for _n, r in res if isinstance(r, list))
    print("帧数 %d，其中有检出的 %d 帧，累计检出 %d 个目标" % (len(res), n_hit, tot))
    from collections import Counter
    c = Counter(k for _n, r in res if isinstance(r, list) for k, *_ in r)
    print("按颜色：", dict(c))
    print()
    print("前 12 帧明细：")
    for name, r in res[:12]:
        if not isinstance(r, list):
            print("  %s  %s" % (name, r))
            continue
        s = "  ".join("%s x%.2f z%+.2f px%d" % (k, x, z, p) for k, x, z, p, _d in r)
        print("  %-12s %d 个   %s" % (name, len(r), s))


# ---------------------------------------------------------------- 命令行
if __name__ == "__main__":
    import math
    frames = load_frames()
    from vision import Vision
    res = run(Vision, frames)
    n_f = sum(1 for _, r in res if r)
    n_t = sum(len(r) for _, r in res)
    bad = []
    for name, r in res:
        for i in range(len(r)):
            for j in range(i + 1, len(r)):
                if r[i][0] != r[j][0]:
                    continue
                d = math.hypot(r[i][1] - r[j][1], r[i][2] - r[j][2])
                a = 0.025 if r[i][0] == "red" else 0.030
                if d < a:
                    bad.append((name, r[i][0], 1000 * d))
    print("帧 %d，有检出 %d 帧，目标 %d 个" % (len(frames), n_f, n_t))
    print("同色中心距 < 一个物块宽 的对数：%d（涉及 %d 帧）"
          % (len(bad), len(set(b[0] for b in bad))))
    for b in bad[:12]:
        print("   %s %-6s 相距 %.1f mm" % (b[0], b[1], b[2]))
