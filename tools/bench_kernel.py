# -*- coding: utf-8 -*-
"""把 keypoint_bench.py 里的【纯函数层】原样取出来，给仿真和测试共用。

【为什么要这么干，而不是把算法抄一份到仿真里】
仿真存在的意义是"用它迭代真机上要跑的算法"。如果仿真跑的是抄过去的另一份，
那它验证的就是另一个程序 —— 相机识别率、收集率这些数一个都不能往真机上推。
抄一份还必然分叉：真机那边改了阈值，仿真这边不知道，两边越走越远。

所以这里不抄，直接**读同一个源文件**，用 ast 把纯函数摘出来 exec 到一个命名空间里。
摘的时候把模块级常量一起灌进去，改一次只有一处。

【为什么不能直接 import】keypoint_bench.py 是给 OpenMV 写的：
文件末尾有 sensor.reset()、还有一个 while True 主循环，import 进来会直接挂死。
纯函数全部在那之前，摘出来不带任何硬件依赖。

【纯函数层需要的图像接口只有一个】`img.find_blobs(...)` —— 全文只用了这一个方法
（ground_line / col_bands / cand 各调一次）。所以仿真只要给一个能 find_blobs 的
对象就行，见 controllers/car_controller/vision.py 里的 _MaskImg。
"""
import ast
import io
import os

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   "openmv_keypoint_bench.py")

# 纯函数层：不碰硬件、不画图，只吃 (img, 框, 常量)。
# 【当前跟的是 openmv_keypoint_bench.py（旧版）】候选版 openmv_keypoint_v2.py
# 的纯函数层只有 6 个名字（member/deroll/sub_box/_mk/cand），换过去时要同时改这里。
NAMES = ("member", "merge_frags", "edge_relax", "deroll", "ground_line",
         "col_bands", "col_profile", "hull_deficit", "notch_list",
         "split_cuts", "sub_box", "_mk", "cand", "in_bay")


def consts(path=SRC):
    """把模块级的常量赋值原样读出来（只认字面量，函数调用的跳过）。

    【为什么还要认 if 分支】keypoint_bench.py 里有一个 `if USE_VGA:` 段，
    把和分辨率有关的常数整体重标一遍。如果这里只读顶层字面量，仿真和回归
    测试就会永远停在 QVGA 那一组，**和真机烧的那份分叉** —— 而这个文件存在
    的全部意义就是不让两边分叉。所以按源码顺序走，遇到顶层的
    `if <名字>:` 就照那个名字当前的真假值挑一个分支继续读。
    只支持"测试是一个裸名字"这一种写法，别的 if 一律跳过（不做通用求值器）。
    """
    out = {}

    def one(n):
        if not isinstance(n, ast.Assign) or len(n.targets) != 1:
            return
        t = n.targets[0]
        try:
            val = ast.literal_eval(n.value)
        except Exception:
            return
        if isinstance(t, ast.Name):
            out[t.id] = val
        elif isinstance(t, ast.Tuple):          # AR_LO, AR_HI = 0.40, 2.40
            names = [e.id for e in t.elts if isinstance(e, ast.Name)]
            if len(names) == len(t.elts) and isinstance(val, tuple) \
                    and len(val) == len(names):
                for k, v in zip(names, val):
                    out[k] = v

    def walk(body):
        for n in body:
            if isinstance(n, ast.If) and isinstance(n.test, ast.Name):
                if n.test.id in out:
                    walk(n.body if out[n.test.id] else n.orelse)
                continue
            one(n)

    walk(ast.parse(io.open(path, encoding="utf-8").read()).body)
    return out


def load(path=SRC, **override):
    """返回一个命名空间 dict，里面是纯函数 + 常量。override 覆盖常量。

    用法：
        K = bench_kernel.load(HANDHELD=False, PITCH_DEG=32.0)
        cands = K["cand"](img, K["TH_B"], "red", 0.025, "cube")
    """
    import math
    src = io.open(path, encoding="utf-8").read()
    tree = ast.parse(src)
    ns = {"math": math}
    ns.update(consts(path))
    ns.update(override)
    # 这几个量在源文件里是由常量算出来的（不是字面量），consts() 读不到，
    # 而 _mk / cand 会用。按 override 之后的值重算，保证和覆盖过的俯角一致。
    ns.setdefault("GATE_LOG", {})
    # 【CX/CY 必须由最终的 W/H 现算，不能用 setdefault】
    # 源文件里 `CX, CY = W / 2.0, H / 2.0` 是算出来的，consts() 读不到 ——
    # 但 USE_VGA 那个分支里写的是字面量 `CX, CY = 320.0, 240.0`，consts()
    # **读得到**。于是调用方传了 W=320 覆盖分辨率时，setdefault 看见 CX 已经
    # 存在就不管了，画面中心还停在 VGA 的 320,240，V_HORIZON 跟着一起错，
    # 仿真端到端识别率从 100% 掉到 29%（2026-08-24 被回归用例逮到）。
    # 除非调用方**明确**传了 CX/CY，否则一律按 W/H 现算。
    if "CX" not in override:
        ns["CX"] = ns["W"] / 2.0
    if "CY" not in override:
        ns["CY"] = ns["H"] / 2.0
    ns["_TR"] = math.tan(math.radians(ns.get("ROLL_DEG", 0.0)))
    ns["V_HORIZON"] = (ns["CY"] - ns["F_PX"]
                       * math.tan(math.radians(ns.get("PITCH_DEG", 0.0))))
    body = [n for n in tree.body
            if (isinstance(n, ast.FunctionDef) and n.name in NAMES)
            or (isinstance(n, ast.ClassDef) and n.name == "Frag")]
    exec(compile(ast.Module(body=body, type_ignores=[]), "<bench_kernel>", "exec"), ns)
    return ns
