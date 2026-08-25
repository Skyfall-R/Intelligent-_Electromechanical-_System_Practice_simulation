# -*- coding: utf-8 -*-
"""发料自检回归测试（不开 Webots，纯离线）。

要防的是 2026-08-21 查出来的那一类【静默失败】：
物块被摆到场外 / 叠在原点 / 互相穿模，Webots 开局就把它们弹飞，
可是日志一行不报，results 里的数字看着还挺正常 —— 结论全是假的。
所以这里对 4 个场景 × 多种车姿 × 多个 seed 逐个验尸。
"""
import io, math, os, sys, types

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)


# ---------------------------------------------------------- 假的 Webots
class _F(object):
    def __init__(self, v):
        self.v = v

    def getSFVec3f(self):
        return list(self.v)

    def getSFRotation(self):
        return list(self.v)

    def setSFVec3f(self, v):
        self.v = list(v)

    def setSFRotation(self, v):
        self.v = list(v)


class _Node(object):
    def __init__(self, t=(0, 0, 0), yaw=0.0):
        self.f = {"translation": _F(t), "rotation": _F([0, 1, 0, yaw])}
        self.yaw = yaw

    def getField(self, n):
        return self.f.setdefault(n, _F([0, 0, 0]))

    def getOrientation(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return [c, 0, s, 0, 1, 0, -s, 0, c]      # 行主序，和 referee 里的取法一致

    def resetPhysics(self):
        pass


class _Root(object):
    def __init__(self):
        self.nodes = []

    def importMFNodeFromString(self, _i, s):
        self.nodes.append(s)


class _SV(object):
    def __init__(self, car, zone_t, zone_s):
        self.car = car
        self.zone = _Node(zone_t)
        self.zone.f["size"] = _F(zone_s)

    def getFromDef(self, name):
        if name == "CAR":
            return self.car
        if name == "TARGET_ZONE":
            return self.zone
        return _Node()


sys.modules["controller"] = types.ModuleType("controller")
sys.modules["controller"].Supervisor = object
os.environ.setdefault("SEED", "1")
sys.path.insert(0, os.path.join(ROOT, "controllers", "referee"))
import referee as R                                          # noqa: E402
import car_params as P                                       # noqa: E402


def build(scenario, seed, car_xz, yaw, n=10):
    R.SCENARIO, R.SEED, R.N_BLOCKS = scenario, seed, n
    r = R.Referee.__new__(R.Referee)
    car = _Node((car_xz[0], P.WHEEL_R, car_xz[1]), yaw)
    r.sv = _SV(car, (-1.35, 0.0, -0.90), P.TARGET_ZONE)
    r.car = car
    r.root = _Root()
    r.rng = R.Rand(seed)
    r.blocks = []
    r.zone = r._zone_rect()
    # 裁判自检不过时会往 stdout 大声打印（生产代码里就该这样）。
    # 测试里把它接住，别让 "!!" 混进总入口的判定行里 —— 这里【预期】它会响。
    import contextlib
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        r.spawn()
    r._say_dbg = buf.getvalue()
    return r


def verdict(r):
    """返回不合格项列表。物理上必须成立：在场内、不重叠、不在原点。"""
    hx, hz = P.ARENA_X / 2, P.ARENA_Z / 2
    pts = []
    for i, b in enumerate(r.blocks):
        pass
    bad = []
    for i, s in enumerate(r._specs_dbg):
        kind, bx, bz, yaw, lying, dy = s
        hf = (P.BLOCK_RED if kind == "red" else P.BLOCK_YELLOW[0]) / 2
        if bx is None or bz is None:
            bad.append("BLOCK_%d 没坐标" % i)
            continue
        if abs(bx) > hx - hf + 1e-9 or abs(bz) > hz - hf + 1e-9:
            bad.append("BLOCK_%d 出界 (%+.3f,%+.3f)" % (i, bx, bz))
        if abs(bx) < 1e-9 and abs(bz) < 1e-9:
            bad.append("BLOCK_%d 在原点" % i)
        pts.append((i, kind, bx, bz, hf, dy))
    for a in range(len(pts)):
        for b in range(a + 1, len(pts)):
            ia, ka, xa, za, ha, da = pts[a]
            ib, kb, xb, zb, hb, db = pts[b]
            if da or db:
                continue                        # 叠放是故意的
            if math.hypot(xa - xb, za - zb) < ha + hb - 0.001:
                bad.append("BLOCK_%d 和 BLOCK_%d 穿模（相距 %.0f mm）"
                           % (ia, ib, 1000 * math.hypot(xa - xb, za - zb)))
    return bad


# spawn 里 specs 是局部变量，测试要能看到 —— 用 importMFNodeFromString 反解太脏，
# 直接在 _spawn_check 里存一份（生产代码里也就一行，且只在测试里读）。
_orig = R.Referee._spawn_check


def _hook(self, specs):
    _orig(self, specs)
    self._specs_dbg = [list(s) for s in specs]


R.Referee._spawn_check = _hook

POSES = [((-1.10, -0.55), 0.6),      # 世界文件里的固定位姿（就是它把旧版打爆的）
         ((0.0, 0.0), 0.0),
         ((1.30, 0.85), 2.4),        # 贴着右上角，朝场外
         ((-1.35, 0.88), 4.9),
         ((1.35, -0.88), 3.14159)]
fail = 0
for sc in ("rig", "random", "pair", "extreme"):
    for seed in (1, 2, 3):
        for xz, yaw in POSES:
            r = build(sc, seed, xz, yaw)
            bad = verdict(r)
            nfix = len(getattr(r, "_spawn_bad", []))
            if bad:
                fail += 1
                print("[X] %-8s seed=%d 车(%.2f,%.2f)@%.0f°  %s"
                      % (sc, seed, xz[0], xz[1], math.degrees(yaw), "；".join(bad[:3])))
            elif nfix:
                print("   %-8s seed=%d 车(%.2f,%.2f)@%.0f°  自检重摆 %d 个（已如实记录）"
                      % (sc, seed, xz[0], xz[1], math.degrees(yaw), nfix))
print("-" * 60)
print("发料自检：4 场景 × 3 seed × %d 车姿 = %d 局，不合格 %d 局"
      % (len(POSES), 4 * 3 * len(POSES), fail))
print("全部通过" if fail == 0 else "有不通过")


# =============================================================== 视觉去重
# 只查一件事：物理上【可能】的间距一个都不许被并掉，
#            物理上【不可能】的间距一个都不许留下。
sys.path.insert(0, os.path.join(ROOT, "controllers", "car_controller"))
try:
    from vision import Vision                                # noqa: E402
except Exception as e:                                       # pragma: no cover
    print("[X] 载入 vision.py 失败：%s" % e)
    Vision = None

if Vision is not None:
    v = Vision.__new__(Vision)
    cases = [
        ("两个红方块紧挨着（中心距 = 一个边长）", "red", 25.0, 2),
        ("两个红方块隔开一点", "red", 40.0, 2),
        ("一个红方块被拆成两半（几何上不可能）", "red", 12.0, 1),
        ("两个黄柱紧挨着（中心距 = 一个直径）", "yellow", 30.0, 2),
        ("一个黄柱被拆成两半", "yellow", 14.0, 1),
        ("红黄各一个、离得很近 —— 不同色不许并", "mix", 8.0, 2),
    ]
    vf = 0
    for note, kind, gap, want in cases:
        k1 = "red" if kind in ("red", "mix") else "yellow"
        k2 = "yellow" if kind == "mix" else k1
        out = [(k1, 0.500, 0.000, 80, 0.500),
               (k2, 0.500, gap / 1000.0, 70, 0.500)]
        got = len(v._dedup(out))
        ok = (got == want)
        vf += 0 if ok else 1
        print("%s %-44s 间距 %4.1f mm -> 留下 %d 个（应 %d）"
              % ("  " if ok else "[X]", note, gap, got, want))
    print("-" * 60)
    print("视觉去重：%d 项，不通过 %d 项" % (len(cases), vf))
    print("全部通过" if vf == 0 and fail == 0 else "有不通过")


# ====================================================== 连通域标注等价性
# 仿真现在直接跑真机那份识别算法（tools/openmv_keypoint_bench.py），
# 唯一新写的代码是"把 Webots 的帧变成一个能 find_blobs 的对象"。
# 那段自己写的连通域标注要是和真的 find_blobs 语义不一样，
# 上面所有测试就都在测一个假的输入 —— 所以这里拿 scipy 的标注当基准逐帧对齐。
if Vision is not None:
    import numpy as _np
    sys.path.insert(0, HERE)
    import fake_img as FI                                    # noqa: E402
    import render_blocks as RB                               # noqa: E402
    import vision as _V                                      # noqa: E402

    def _key(bs):
        return sorted((b.x, b.y, b.w, b.h, b.pixels) for b in bs)

    scenes = [
        ("单个圆柱 0.5 m", [("cyl", 0.50, 0.00, 0.0)]),
        ("两个圆柱挨着", [("cyl", 0.50, -0.016, 0.0), ("cyl", 0.50, 0.016, 0.0)]),
        ("三个方块连排", [("cube", 0.45, -0.026, 0.0), ("cube", 0.45, 0.0, 0.0),
                     ("cube", 0.45, 0.026, 0.0)]),
        ("一近一远", [("cube", 0.30, 0.05, 0.0), ("cyl", 1.00, -0.10, 0.0)]),
        ("贴左边缘", [("cyl", 0.40, -0.22, 0.0)]),
    ]
    # 干净掩膜上 4 邻接和 8 邻接结果一样，测不出差别 ——
    # 再补三张【麻点】掩膜，斜角相邻多得是，两种邻接一定给出不同的块数。
    _rs = _np.random.RandomState(7)
    speck = [("麻点 5%", (_rs.rand(240, 320) < 0.05)),
             ("麻点 12%", (_rs.rand(240, 320) < 0.12)),
             ("方块 + 麻点", None)]
    _blk = _np.zeros((240, 320), bool)
    _blk[100:140, 140:180] = True
    speck[2] = ("方块 + 麻点", _blk | (_rs.rand(240, 320) < 0.03))
    lf = 0
    for note, objs in scenes:
        m = RB.render(objs, P.CAM_H if hasattr(P, "CAM_H") else 0.212,
                      math.degrees(P.CAM_PITCH))
        m = (_np.asarray(m) != 0)
        ref, got = FI.MaskImg(m), _V._MaskImg(m)
        for tag, kw in (("不合并", dict(merge=False, pixels_threshold=4)),
                        ("合并 margin=3", dict(merge=True, margin=3,
                                              pixels_threshold=1))):
            a_ = _key(ref.find_blobs([None], **kw))
            b_ = _key(got.find_blobs([None], **kw))
            ok = (a_ == b_)
            lf += 0 if ok else 1
            print("%s %-16s %-14s scipy %d 块 / 自己写的 %d 块%s"
                  % ("  " if ok else "[X]", note, tag, len(a_), len(b_),
                     "" if ok else "  <<< 不一致 %s vs %s" % (a_[:3], b_[:3])))
    print("-" * 60)
    for note, m in speck:
        ref, got = FI.MaskImg(m), _V._MaskImg(m)
        for tag, kw in (("不合并", dict(merge=False, pixels_threshold=4)),
                        ("合并 margin=3", dict(merge=True, margin=3,
                                              pixels_threshold=1))):
            a_ = _key(ref.find_blobs([None], **kw))
            b_ = _key(got.find_blobs([None], **kw))
            ok = (a_ == b_)
            lf += 0 if ok else 1
            print("%s %-16s %-14s scipy %d 块 / 自己写的 %d 块%s"
                  % ("  " if ok else "[X]", note, tag, len(a_), len(b_),
                     "" if ok else "  <<< 不一致"))
    print("连通域标注等价性：%d 项，不通过 %d 项"
          % ((len(scenes) + len(speck)) * 2, lf))
    print("全部通过" if lf == 0 and vf == 0 and fail == 0 else "有不通过")


# ============================================ 端到端：合成真值下的召回与定位
# 前面所有测试都只测"零件对不对"。这一节测的是整条链路：
#   已知位置渲染一张彩色图 -> Vision.detect() -> 反投影出来的坐标对不对。
# 这是【不开 Webots 也能拿到真值】的唯一办法，也是回答
# "换成真机算法之后仿真效果有没有变好"时唯一算数的证据。
if Vision is not None:
    CAM_H_M = P.CAM_POS[1] - P.GROUND_Y
    PITCH_D = math.degrees(P.CAM_PITCH)
    FLOOR = (209, 209, 209)               # 仿真地面 0.82 灰
    COLOR = {"cube": (217, 33, 33), "cyl": (242, 199, 26)}   # .wbt 里的 baseColor
    KIND = {"cube": "red", "cyl": "yellow"}

    class _Hal(object):
        def __init__(s, bgra):
            s.b = bgra

        def camera_frame(s, peek=False):
            h, w = s.b.shape[:2]
            return (w, h, s.b.tobytes())

    def _frame(objs):
        """按真值渲染一张 BGRA 彩色图（每个物块单独渲染再上色）。"""
        img = _np.zeros((240, 320, 4), _np.uint8)
        img[:, :, 0], img[:, :, 1], img[:, :, 2] = FLOOR[2], FLOOR[1], FLOOR[0]
        for o in objs:
            m = (_np.asarray(RB.render([o], CAM_H_M, PITCH_D)) != 0)
            r, g, b = COLOR[o[0]]
            img[m, 0], img[m, 1], img[m, 2] = b, g, r
        return img

    def _truth(o):
        """渲染用的是相机系；转成车体系（相机在车上有个前向/侧向安装位）。"""
        return (P.CAM_POS[0] + o[1], P.CAM_POS[2] + o[2])

    v2 = Vision(None)
    singles, hit, errs = 0, 0, []
    for shape in ("cube", "cyl"):
        # 距离是【相机系】的。可用区间由几何定死，不是随便挑的：
        #   近端 —— 车体系 x < VISION_SELF_LOAD_X(0.358) 一律当成"车自己"，
        #           换算成相机系就是 0.237 m 以内的一概不报（这是【故意】的）；
        #   远端 —— 画面最顶那一行的射线只下倾 10.34 度，打到地面就是 1.19 m，
        #           再远的地面【物理上不在视场里】，和算法无关。
        for d in (0.26, 0.40, 0.55, 0.70, 0.85, 1.00, 1.12):
            for lat in (-0.30 * d, 0.0, 0.30 * d):
                o = (shape, d, lat, 0.0)
                singles += 1
                v2.h = _Hal(_frame([o]))
                r = v2.detect() or []
                tx, tz = _truth(o)
                same = [q for q in r if q[0] == KIND[shape]]
                if len(same) == 1:
                    hit += 1
                    errs.append(1000 * math.hypot(same[0][1] - tx, same[0][2] - tz))
    errs.sort()
    med = errs[len(errs) // 2] if errs else -1
    p95 = errs[int(0.95 * (len(errs) - 1))] if errs else -1
    print("单块：%d 组，恰好报出 1 个的 %d 组（%.0f%%）；定位误差 中位 %.0f mm / 95%% %.0f mm"
          % (singles, hit, 100.0 * hit / singles, med, p95))

    # 两个同色挨着：这是最难、也是最要紧的一档（并成一个色块就会一起卡在铲板口）
    pair_n, pair_ok = 0, 0
    for shape, gap in (("cube", 0.026), ("cube", 0.035), ("cyl", 0.031), ("cyl", 0.042)):
        for d in (0.35, 0.55, 0.75, 0.95):
            objs = [(shape, d, -gap / 2, 0.0), (shape, d, gap / 2, 0.0)]
            pair_n += 1
            v2.h = _Hal(_frame(objs))
            r = [q for q in (v2.detect() or []) if q[0] == KIND[shape]]
            if len(r) == 2:
                pair_ok += 1
    print("两个同色挨着：%d 组，拆对（报出 2 个）%d 组（%.0f%%）"
          % (pair_n, pair_ok, 100.0 * pair_ok / pair_n))

    # 空场：地面上什么都没有的时候，一个都不许报
    v2.h = _Hal(_frame([]))
    ghost = len(v2.detect() or [])
    print("空场虚警：%d 个（必须是 0）" % ghost)
    e2e_bad = (hit < singles * 0.90) or (ghost != 0) or (med > 30)
    print("-" * 60)
    print("端到端：%s" % ("全部通过" if not e2e_bad else "有不通过"))
