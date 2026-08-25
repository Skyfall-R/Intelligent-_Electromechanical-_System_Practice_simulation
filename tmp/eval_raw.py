# -*- coding: utf-8 -*-
"""【真机帧基准】拿 tmp/raw/*.png 里的真实相机帧量识别算法，对着人工真值算分。

这批帧是 OpenMV IDE 帧缓冲里右键存下来的**原始帧**（没有任何叠加绘制），
所以可以直接当输入喂给真机那份算法。跑的是 tools/openmv_keypoint_bench.py
的纯函数层（bench_kernel 摘出来的），**和真机烧的是同一份源码**。

【为什么用 HANDHELD=True】这些帧是手持拍的，俯角不定，所以
  1) 地平线闸门必须关（关不掉就会把远处的物块当"地平线以上"毙掉）
  2) 尺寸闸门用手持那一套 HH_MIN_SIDE / HH_PIX_MIN
这和真机手持扫视时跑的配置一致。

用法：
    python3 tmp/eval_raw.py            # 全部帧
    python3 tmp/eval_raw.py r6 r7      # 只跑指定帧
"""
import os
import sys

import numpy as np
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "car_controller"))
import bench_kernel                                          # noqa: E402
from vision import _lab_lut, _MaskImg                        # noqa: E402

# ------------------------------------------------------------------ 每帧的配置
# (宽, 高, 焦距像素, 环境, 这帧的颜色可不可信)
# 【焦距像素】VGA 和 QVGA 是同一个视场（2026-08-24 实测：把 VGA 整幅缩到
# 320x240 再和 QVGA 比，相关系数 0.855；取 VGA 正中间 320x240 比只有 0.264
# —— 所以 VGA 是"缩"不是"裁"，焦距像素直接翻倍）。
# 【颜色可不可信】OpenMV IDE 默认是 **JPEG 串流**的，右键存下来的图过了一道
# JPEG（判据：传感器出 RGB565，没压过的话 R 只该有 32 种取值；r*/f* 那批
# 全是 256 种）。所以那批帧**只能用来量尺寸和几何，不能用来定颜色阈值**。
# v1/v2/q1 是关掉 JPG 之后存的，R 恰好 32 种，颜色可信。
QVGA = (320, 240, 225.1)
VGA = (640, 480, 450.2)
BENCH = "桌面绿垫(旧环境,仅防退化)"
FLOOR = "实验室白地砖(真实场地)"
FLOOR_RAW = "真实场地/未压缩(定阈值只认这组)"
CFG = {}
for _n in ("r1", "r2", "r3", "r4", "r5", "r6", "r7"):
    CFG[_n] = QVGA + (BENCH, False)
for _n in ("f1", "f2", "f3"):
    CFG[_n] = QVGA + (FLOOR, False)
CFG["q1"] = QVGA + (FLOOR_RAW, True)
CFG["v1"] = VGA + (FLOOR_RAW, True)
CFG["v2"] = VGA + (FLOOR_RAW, True)
CFG["v3"] = VGA + (FLOOR_RAW, True)

_KC = {}


# 跟分辨率有关的常数：按长度缩放的 / 按面积缩放的。
# 【为什么这里要自己缩，不能只传 W/H/F_PX】源文件里有个 USE_VGA 开关，
# 打开之后 bench_kernel 读到的是**整套 VGA 常数**。而这批基准帧是固定
# 分辨率的（r*/f*/q1 是 QVGA，v1/v2 是 VGA），必须**按每一帧自己的分辨率**
# 换算，不能跟着源文件当前的档位走 —— 否则拿 VGA 的 EDGE_PX 去量 QVGA 的帧。
_LEN = ("HORIZON_MARGIN", "DOCK_ROW", "EDGE_PX", "MERGE_GAP_PX")
_AREA = ("FRAG_PX",)
_BASE = bench_kernel.consts()


def kernel(name, **over):
    w, h, f = CFG[name][:3]
    key = (w, h, f, tuple(sorted(over.items())))
    if key not in _KC:
        k = w / float(_BASE["W"])                 # 相对源文件当前档位的比例
        sc = {}
        for n in _LEN:
            sc[n] = max(1, int(round(_BASE[n] * k)))
        for n in _AREA:
            sc[n] = max(1, int(round(_BASE[n] * k * k)))
        sc.update(over)
        _KC[key] = bench_kernel.load(HANDHELD=True, W=w, H=h, F_PX=f, **sc)
    return _KC[key]

# ------------------------------------------------------------------ 人工真值
# 每一项 = (颜色, 中心 x, 中心 y, 说明)。中心是**肉眼在 320x240 原图上量的**，
# 不是算法输出的 —— 用算法自己的输出当真值就成了自证。
# 判定：算法给的框中心离真值 < TOL_PX 就算命中；多出来的算误检。
TOL_PX = 14

TRUTH = {
    # r1~r5：2026-08-24 用带坐标网格的放大图逐个量的（tmp 里的 /tmp/grid.py）。
    # r2 是**空场**帧，一个物块都没有 —— 专门用来量误检。
    "r1": [("yellow", 167, 130, "前排黄柱（左）"),
           ("yellow", 180, 120, "前排黄柱（右，和左边那个挨着）"),
           ("yellow", 211, 116, "黄柱（红方块正后方）"),
           ("red",    215, 130, "红方块")],
    "r2": [],
    "r3": [("yellow", 166,  71, "最远黄柱（在远处桌沿）"),
           ("yellow", 200,  98, "中距黄柱（左）"),
           ("yellow", 230,  97, "中距黄柱（右）"),
           ("red",    242, 172, "红方块（近）")],
    "r4": [("yellow",  12, 100, "左侧贴边黄柱"),
           ("yellow", 104,  79, "远处小黄柱"),
           ("red",    300, 114, "红方块（右）"),
           ("yellow", 237, 204, "近处大黄柱（过曝）")],
    "r5": [("yellow",  55, 100, "左侧黄柱"),
           ("yellow", 133,  88, "远处黄柱"),
           ("red",    310, 112, "红方块（右，贴边）"),
           ("yellow", 240, 153, "近处大黄柱")],
    "r6": [("yellow", 106,  85, "远处黄柱"),
           ("red",    161, 115, "红方块"),
           ("yellow",  61, 139, "左侧黄柱"),
           ("yellow", 135, 226, "底边黄柱（被画面下沿切）")],
    "r7": [("yellow", 154,  44, "最远黄柱（背景是白色打印件）"),
           ("yellow",  86,  64, "远处黄柱（左侧，紧挨杂物）"),
           ("red",    277,  86, "红方块"),
           ("yellow", 194, 131, "近处黄柱")],
    # ---- f 开头 = **真正的比赛场地**：实验室白色反光地砖，不是绿色垫子。
    # 2026-08-24 用户纠正："真实环境不是这样的"。r1~r7 那批全是桌面绿垫，
    # 只能当"别的环境别退化"的旁证，**定阈值必须以 f 这批为准**。
    "f1": [("yellow", 153, 108, "远处黄柱（约 1.1 m）"),
           ("red",    127, 168, "红方块"),
           ("yellow", 164, 170, "近处黄柱")],
    "f2": [("yellow", 139, 136, "远处黄柱（约 1.2 m）"),
           ("red",    106, 175, "红方块"),
           ("yellow", 156, 178, "近处黄柱")],
    # f3 和用户发的那张带叠加的是**同一场景不同帧**（相机横向挪了约 25 px），
    # 板子当时报的是 ylw=4 red=0 —— 正好可以拿来对我离线这一套算得准不准。
    "f3": [("red",    127,  21, "红方块（很远，画面顶部）"),
           ("yellow", 112,  61, "黄柱-远中"),
           ("yellow", 172,  75, "黄柱-右"),
           ("yellow",  69,  78, "黄柱-左"),
           ("yellow", 113, 107, "黄柱-近")],
    # ---- 关掉 IDE 的 JPG 之后存的**未压缩**帧。定颜色阈值只能用这一组。
    # v1/v2 是 VGA 640x480，q1 是 QVGA 320x240，同一片场地。
    "q1": [("red",    153,  42, "红方块（约 2.5 m）"),
           ("yellow", 158,  57, "黄柱（远，约 2.4 m）"),
           ("yellow", 132,  95, "黄柱（左）"),
           ("yellow", 216,  99, "黄柱（右）")],
    "v1": [("red",    187, 217, "红方块（近）"),
           ("yellow", 230, 240, "黄柱（近）"),
           ("yellow", 281, 158, "黄柱（中，约 1.5 m）"),
           ("yellow", 315, 128, "黄柱（远，约 2.5 m）")],
    "v2": [("red",    272,  94, "红方块（约 2.5 m）"),
           ("yellow", 306,  94, "黄柱（远右，约 2.5 m）"),
           ("yellow", 270, 130, "黄柱（中）"),
           ("yellow", 215, 215, "黄柱（近）")],
    # v3 中距那处放大看是**两根挨在一起**的，不是一根（我第一次数错了）。
    "v3": [("yellow", 293,  93, "黄柱（远）"),
           ("red",    368, 100, "红方块（远）"),
           ("yellow", 283, 124, "黄柱（中·左，和右边那根挨着）"),
           ("yellow", 294, 124, "黄柱（中·右）"),
           ("yellow", 321, 245, "黄柱（近）")],
}

_LUT = {}


def load_frame(path):
    a = np.asarray(Image.open(path).convert("RGB"), dtype=np.uint8)
    idx = (((a[:, :, 0] >> 3).astype(np.uint16) << 10)
           | ((a[:, :, 1] >> 3).astype(np.uint16) << 5)
           | (a[:, :, 2] >> 3))
    return idx


def run_frame(idx, name):
    """返回候选列表，每项是 cand 给的字典 + 颜色。"""
    K = kernel(name)
    out = []
    for th_key, kind, size_m, shape in (("TH_A", "yellow", 0.030, "cyl"),
                                        ("TH_B", "red", 0.025, "cube")):
        th = K[th_key]
        if th not in _LUT:
            _LUT[th] = _lab_lut(th)
        mi = _MaskImg(_LUT[th][idx])
        for _s, c in K["cand"](mi, th, kind, size_m, shape):
            out.append(c)
    return out


def match(cands, truth, scale=1.0):
    """把候选和真值配对。返回 (命中列表, 漏掉列表, 误检列表)。"""
    left = list(cands)
    hit, miss = [], []
    for t in truth:
        best, bd = None, 1e9
        for c in left:
            if c["kind"] != t[0]:
                continue
            d = ((c["bx"] + c["bw"] / 2.0 - t[1]) ** 2
                 + (c["by"] + c["bh"] / 2.0 - t[2]) ** 2) ** 0.5
            if d < bd:
                best, bd = c, d
        if best is not None and bd <= TOL_PX * scale:
            hit.append((t, best, bd))
            left.remove(best)
        else:
            miss.append((t, bd if best is not None else -1))
    return hit, miss, left


def main(names):
    """按环境分组算分。返回 {环境: (命中, 漏, 误检)}。"""
    acc = {}
    for n in names:
        p = os.path.join(ROOT, "tmp", "raw", n + ".png")
        if not os.path.exists(p):
            print("!! 没有 %s" % p)
            continue
        env = CFG[n][3]
        cands = run_frame(load_frame(p), n)
        truth = TRUTH.get(n)
        print("\n=== %s（%s，%dx%d%s）===  候选 %d 个"
              % (n, env, CFG[n][0], CFG[n][1],
                 "" if CFG[n][4] else "，颜色被 JPEG 压过", len(cands)))
        if truth is None:
            for c in sorted(cands, key=lambda q: q["by"]):
                print("   %-6s 框 %3d,%3d %2dx%-2d  px%-4d 关键点(%.0f,%d) "
                      "方位%+6.1f度 估距%.2fm"
                      % (c["kind"], c["bx"], c["by"], c["bw"], c["bh"], c["npx"],
                         c["u_c"], c["v_b"], c["bear"], c["dist"]))
            print("   （这一帧还没有人工真值，只列输出）")
            continue
        hit, miss, fp = match(cands, truth, CFG[n][0] / 320.0)
        a = acc.setdefault(env, [0, 0, 0])
        a[0] += len(hit); a[1] += len(miss); a[2] += len(fp)
        for t, c, d in hit:
            print("   命中 %-6s %-22s 框 %3d,%3d %2dx%-2d px%-4d "
                  "偏差%.1fpx 方位%+6.1f度 估距%s"
                  % (t[0], t[3], c["bx"], c["by"], c["bw"], c["bh"], c["npx"],
                     d, c["bear"],
                     "%.2fm" % c["dist"] if c["dist"] > 0 else "—(贴边/拆过)"))
        for t, d in miss:
            print("   ×漏 %-6s %-22s 真值(%d,%d)  最近同色候选 %s"
                  % (t[0], t[3], t[1], t[2],
                     "%.1f px 之外" % d if d >= 0 else "一个都没有"))
        for c in fp:
            print("   ×误 %-6s 框 %3d,%3d %2dx%-2d px%-4d ar%.2f"
                  % (c["kind"], c["bx"], c["by"], c["bw"], c["bh"], c["npx"],
                     c["ar"]))
    print()
    for env in sorted(acc):
        h, m, f = acc[env]
        print("---- %s：命中 %d/%d，漏 %d，误检 %d ----" % (env, h, h + m, m, f))
    return acc


# ---------------------------------------------------------------- 及格线
# 【为什么这个文件必须进回归总表】2026-08-24 实测：把 TH_A 的 b 下界从 40
# 一路压到 24（真帧上冒出一堆误检），**八项合成回归照样全绿**。
# 也就是说，原来那套用例对"颜色阈值"这一维是**完全瞎的** —— 而我上一次
# 把程序搞到 FPS 0，栽的恰恰就是改颜色阈值。"跑完回归全绿才交付"这条规矩
# 在那一维上根本没保护到我。所以拿真帧的成绩当第九项，把这个洞堵上。
#
# 【两个环境分开记分，不许合并】合并会让"真实场地退步"被"桌面绿垫进步"盖掉。
# 定阈值只认 f 这一组（实验室白色反光地砖 = 真正的比赛场地）。
# 及格线按环境分开，只许好不许坏。**定阈值只认 FLOOR_RAW 那一组**（未压缩）。
MIN_HIT = {FLOOR_RAW: 11,     # q1 2 + v1 3 + v2 2 + v3 4
           FLOOR: 5,          # f1 1 + f2 1 + f3 3（这组颜色被压过，只算尺寸参考）
           BENCH: 20}
# 【误检预算按环境分开，而且把已知的那几个写清楚】
# 只数总数的话，"修好一个旧的、冒出一个新的"会看不出来。下面每一条都是
# 查过、认过的；再多出来一个就会红。
#   v1  (150,0) 28x32  画面顶部有人穿红衣服 —— 框底 y=32，**在地平线以上**，
#                      装车后（俯角已知、地平线闸门打开）会被免费毙掉。
#   r7  (0,45)  10x8   远处台面上一件真的红色工具。r7 是桌面绿垫那一组，
#                      既不是比赛场地、颜色又被 JPEG 压过，只作参考。
#                      同样在画面上半部。
# 这两个都是 2026-08-24 把红阈值 a 从 25 放到 20 之后的账：a>=25 时 r7
# 那件工具进不来，但那个阈值也让 v3 的远处红方块整个丢掉（掩膜 47 px）。
# 拿"背景里一件红工具"换"场地里一个真物块"，我认为值。
MAX_FP = {FLOOR_RAW: 1, FLOOR: 0, BENCH: 1}

if __name__ == "__main__":
    ns = sys.argv[1:]
    full = not ns
    if full:
        import glob
        ns = sorted(os.path.basename(f)[:-4]
                    for f in glob.glob(os.path.join(ROOT, "tmp", "raw", "*.png")))
    acc = main(ns)
    if not full:
        sys.exit(0)
    bad = []
    tot_fp = 0
    for env, need in MIN_HIT.items():
        h, m, f = acc.get(env, [0, 0, 0])
        tot_fp += f
        if h < need:
            bad.append("%s 命中 %d（要 >=%d）" % (env, h, need))
        if f > MAX_FP[env]:
            bad.append("%s 误检 %d（要 <=%d）" % (env, f, MAX_FP[env]))
    if bad:
        print("!! 真帧基准不达标：" + "；".join(bad))
        sys.exit(1)
    print("真帧基准通过：" + "，".join(
        "%s %d/%d" % (e, acc.get(e, [0, 0, 0])[0],
                      acc.get(e, [0, 0, 0])[0] + acc.get(e, [0, 0, 0])[1])
        for e in MIN_HIT) + "，误检 %d" % tot_fp)
