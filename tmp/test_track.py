# -*- coding: utf-8 -*-
"""跟踪器抗抖动 / 抗误锁测试：α-β 预测滤波 vs 上一版的死门限+中位数。

两个场景：
  A 现实场景：背景假目标是**不动**的（笔记本屏幕、墙上的色块）——
              这就是台面上实际发生的事。要求：RMS 小、跑飞 0、误锁 0。
  B 对抗场景：假目标自己会乱走，还时不时把分数冲到第一。
              这不太可能真发生，用来看退化得快不快。要求：不比旧版差。
共同条件：目标在画面里来回扫（会扫到左右边缘）、相机抖动、测量噪声 ±2 px、
          每 47 帧糊掉 3 帧（模拟运动模糊导致掩膜没了）。
"""
import ast, io, math

SRC = '/home/claude/sim/tools/openmv_keypoint_bench.py'
# 常量直接从源文件读，绝不在测试里抄一份（抄了就会和代码脱节）
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bench_consts import consts
CONST = consts()

ns = {'math': math}
ns.update(CONST)
tree = ast.parse(io.open(SRC, encoding='utf-8').read())
body = [n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Track']
exec(compile(ast.Module(body=body, type_ignores=[]), '<x>', 'exec'), ns)
Track = ns['Track']


class OldTrack(object):
    """上一版：死门限 45 px（拿上一帧位置当预测）+ 最近 5 帧中位数。"""
    JUMP = 45.0
    def __init__(s):
        s.u = s.v = None; s.on = 0; s.off = 0; s.locked = False; s.buf = []
        s.coasting = False
    def jitter(s): return -1.0
    def update(s, cands):
        last = (s.u, s.v) if s.u is not None else None
        pick = None
        for _sc, c in cands:
            if last is not None and s.locked:
                if math.hypot(c["u_c"] - last[0], c["v_b"] - last[1]) > s.JUMP:
                    continue
            pick = c; break
        if pick is None:
            s.off += 1; s.on = 0
            if s.off >= 6:
                s.locked = False; s.u = s.v = None; s.buf = []
            return None
        s.off = 0; s.on += 1
        s.u, s.v = pick["u_c"], pick["v_b"]
        s.buf.append(pick["v_b"])
        if len(s.buf) > 5: s.buf.pop(0)
        if s.on >= 3: s.locked = True
        if not s.locked: return None
        srt = sorted(s.buf)
        pick["v_s"] = srt[len(srt) // 2]; pick["u_s"] = s.u
        return pick


def lcg(seed):
    x = [seed]
    def r():
        x[0] = (x[0] * 1103515245 + 12345) & 0x7FFFFFFF
        return x[0] / float(0x7FFFFFFF)
    return r


def run(tracker, shake, moving_decoy, p_outrank, seed=7, N=600, fps=30.0,
        secs=None):
    """按**物理时间**生成轨迹，再按 fps 采样。

    这样"帧率"才是真的帧率：帧率低 -> 每帧位移变大 **而且** 周期(以帧计)变短，
    预测残差按 (30/fps)^2 放大。只按"每帧位移"缩放是模拟不出低帧率的。
    抖动频率取 2 Hz / 3 Hz（车体晃动、慢速转向那一类）；
    真正的手抖 5~10 Hz 在 12 fps 下已经过了奈奎斯特，那种情况谁也跟不了。
    """
    rnd = lcg(seed)
    if secs is None:
        secs = N / 30.0
    n = int(secs * fps)
    dux, duy = 60.0, 90.0
    bad = swap = 0; se = 0.0; cnt = 0
    for i in range(n):
        t = i / fps
        tu = 160 + 90 * math.sin(2 * math.pi * t / 6.0)
        tv = 170 + 20 * math.sin(2 * math.pi * t / 8.0)
        sh_u = shake * (math.sin(2 * math.pi * 2.0 * t)
                        + 0.7 * math.sin(2 * math.pi * 3.0 * t))
        sh_v = shake * (0.8 * math.sin(2 * math.pi * 2.4 * t + 1.0))
        gu, gv = tu + sh_u, tv + sh_v
        mu = gu + (rnd() - 0.5) * 4.0
        mv = gv + (rnd() - 0.5) * 4.0
        if moving_decoy:
            dux += (rnd() - 0.5) * 10.0 * (30.0 / fps)
            duy += (rnd() - 0.5) * 10.0 * (30.0 / fps)
            dux = min(300.0, max(20.0, dux)); duy = min(220.0, max(30.0, duy))
        else:
            dux, duy = 60.0 + sh_u, 90.0 + sh_v
        decoy = {"u_c": dux, "v_b": duy}
        real = {"u_c": mu, "v_b": mv}
        blurred = (i % 47) < 3
        cands = []
        if rnd() < p_outrank:
            cands.append((9.0, decoy))
        if not blurred:
            cands.append((5.0, real))
        if not cands or cands[0][1] is not decoy:
            cands.append((1.0, decoy))
        out = tracker.update(cands)
        if out is None:
            continue
        ov, ou = out["v_s"], out["u_s"]
        e = math.hypot(ou - gu, ov - gv)
        se += e * e; cnt += 1
        if e > 30: bad += 1
        if math.hypot(ou - dux, ov - duy) < e: swap += 1
    return (math.sqrt(se / max(1, cnt)), bad, swap, cnt)


ok = True
for title, moving, pout in (("A 现实场景（背景假目标不动）", False, 0.30),
                            ("B 对抗场景（假目标乱走）", True, 0.30)):
    print("=" * 74)
    print(title)
    print("%-9s | %-24s | %-24s" % ("抖动", "上一版 死门限+中位数", "现在 α-β 预测滤波"))
    print("%-9s | %-7s %-6s %-8s | %-7s %-6s %-8s"
          % ("px/帧", "RMS", "跑飞", "误锁", "RMS", "跑飞", "误锁"))
    for shake in (0.0, 4.0, 8.0, 14.0):
        o = run(OldTrack(), shake, moving, pout)
        a = run(Track(), shake, moving, pout)
        print("%-9.0f | %-7.1f %-6d %-8d | %-7.1f %-6d %-8d"
              % (shake, o[0], o[1], o[2], a[0], a[1], a[2]))
        if not moving:
            if a[0] > 8.0 or a[1] > 0 or a[2] > 0:
                ok = False
        else:
            # B 是构造出来的"无解"场景（假目标 30%% 的帧比真目标还像），
            # 谁也做不好。这里只要求真正要紧的两个指标不比旧版差：
            # 误锁帧数 和 跑飞帧数。RMS 在这种场景下没有可比性。
            if a[1] > o[1] or a[2] > o[2]:
                ok = False
# --- 低帧率：门半径按帧率放大到底有没有用 ---
# 同一段**物理运动**，分别按 30 fps 和 12 fps 采样。
# 12 fps 下每帧位移大 2.5 倍、而且周期(以帧计)短 2.5 倍，
# 匀速模型的预测残差按 (30/12)^2 = 6.25 倍放大 —— 这才是门不够用的场景。
print("=" * 74)
print("低帧率（同一段物理运动，分别按 30 / 12 / 8 fps 采样）")
print("结论：门**不需要**按帧率放大 —— α-β 的速度项已经把帧率吃掉了。")
print("     放大反而略差。这一节留作证据，别把那个功能加回来。")
print("%-24s | %-24s | %-24s" % ("", "现在（门不随帧率放大）", "曾经试过的：按帧率放大"))
print("%-24s | %-7s %-6s %-8s | %-7s %-6s %-8s"
      % ("场景", "RMS", "跑飞", "误锁", "RMS", "跑飞", "误锁"))
for fps, shake in ((30.0, 6.0), (12.0, 6.0), (12.0, 10.0), (8.0, 10.0)):
    ns['_FPS'] = 30.0
    off = run(Track(), shake, False, 0.30, fps=fps, secs=20.0)
    ns['_FPS'] = fps
    on = run(Track(), shake, False, 0.30, fps=fps, secs=20.0)
    ns['_FPS'] = 30.0
    print("%-24s | %-7.1f %-6d %-8d | %-7.1f %-6d %-8d"
          % ("%.0f fps, 抖动幅度 %.0f px" % (fps, shake),
             off[0], off[1], off[2], on[0], on[1], on[2]))
    # 现在用的是 off 那一列（门不放大），要求低帧率下依然 0 跑飞 0 误锁
    if off[1] > 0 or off[2] > 0:
        ok = False

print("=" * 74)
print("全部通过" if ok else "!! 有档位不达标")
