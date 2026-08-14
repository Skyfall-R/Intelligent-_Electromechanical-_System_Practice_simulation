"""世界文件物理体检：专查 ODE 求解器最容易被搞崩的那几件事。

    python check_physics.py

为什么要这个脚本：Webots 报
    "The current physics step could not be computed correctly."
的时候只会叫你"简化碰撞体、减少关节、减小时间步"，不会告诉你【是哪一个】。
这条告警的含义是：ODE 的 LCP（线性互补问题）求解器在这一步没收敛，
那一步的约束力被丢掉了 —— 表现是车突然没劲、物块穿模、关节被拉开。
它不是"性能不够"，是【数值条件数坏了】。

ODE 条件数变坏的原因就那么几类，这里逐条量化：

  1) 质量比。约束矩阵里质量比越大条件数越差。经验阈值：
     直接接触的两个刚体质量比 > 100 就要小心，> 1000 基本必崩。
  2) 惯量比。同一个刚体三个主惯量之间差太多（细长杆、薄板）同样坏条件。
  3) 薄碰撞体。ODE 的接触点法线由几何求交给出，Box 越薄法线方向越不稳定，
     而且穿透一步就穿到另一侧，接触法线会翻转。
  4) 超静定接触。四轮刚性底盘同时着地是超静定的（4 个接触点约束 6 个自由度里的
     3 个），LCP 有无穷多解，求解器只能靠正则化挑一个。
  5) 时间步 vs 最小特征尺寸。一步走过的距离必须远小于最薄碰撞体的厚度，
     否则一步就穿过去了。
  6) 弹簧关节的固有频率。springConstant/惯量 决定固有频率，
     每个振动周期至少要 10 步，否则显式积分发散。

阈值来源写在每一条里；不确定的地方标了"经验值"，不要当成硬指标。
"""

from __future__ import annotations

import math
import re
from pathlib import Path

WORLD = Path(__file__).with_name("worlds") / "collection_route_study.wbt"

PASS, WARN, FAIL = "  ok  ", " 注意 ", " 问题 "


def main() -> None:
    text = WORLD.read_text(encoding="utf-8")
    issues = 0

    print("=" * 74)
    print("世界文件物理体检")
    print("=" * 74)

    # ---------- 时间步 ----------
    dt = float(re.search(r"basicTimeStep\s+([\d.]+)", text).group(1)) / 1000.0
    print(f"\n[1] 时间步  basicTimeStep = {dt * 1000:.0f} ms")

    # ---------- 质量 ----------
    print("\n[2] 刚体质量与质量比")
    masses = [(m.group(2), float(m.group(1)))
              for m in re.finditer(r"mass\s+([\d.]+)([^\n]*)", text)]
    all_mass = sorted(float(m.group(1))
                      for m in re.finditer(r"physics Physics \{[^}]*?mass\s+([\d.]+)",
                                           text, re.S))
    # 上面的正则对多行 Physics 块不可靠，直接扫所有 "mass x"
    all_mass = sorted(float(m.group(1)) for m in re.finditer(r"\bmass\s+([\d.]+)", text))
    if all_mass:
        lo, hi = all_mass[0], all_mass[-1]
        ratio = hi / lo if lo > 0 else float("inf")
        tag = PASS if ratio < 100 else (WARN if ratio < 1000 else FAIL)
        if tag != PASS:
            issues += 1
        print(f"    质量列表 (kg)：{['%.3f' % v for v in all_mass]}")
        print(f"   {tag} 最重/最轻 = {hi:.3f}/{lo:.3f} = {ratio:.0f}:1"
              f"   （<100 安全，>1000 基本必崩；这是经验阈值）")
        if ratio >= 100:
            print(f"         注意：真正要紧的是【直接接触的两个刚体】之间的质量比，"
                  f"不是全场最大最小。")

    # ---------- 惯量各向异性 ----------
    print("\n[3] 显式惯量张量的各向异性与三角不等式")
    for m in re.finditer(r"mass\s+([\d.]+)\s*\n?\s*(?:centerOfMass[^\n]*\n\s*)?"
                         r"inertiaMatrix \[ ([\d.e+-]+) ([\d.e+-]+) ([\d.e+-]+),", text):
        mass = float(m.group(1))
        ix, iy, iz = (float(m.group(i)) for i in (2, 3, 4))
        aniso = max(ix, iy, iz) / max(min(ix, iy, iz), 1e-30)
        tri = (ix + iy >= iz) and (iy + iz >= ix) and (ix + iz >= iy)
        tag = PASS if (tri and aniso < 20) else (WARN if tri else FAIL)
        if tag != PASS:
            issues += 1
        print(f"   {tag} m={mass:.3f} kg  I=({ix:.2e},{iy:.2e},{iz:.2e})  "
              f"各向异性 {aniso:.1f}:1  三角不等式{'满足' if tri else '【不满足，物理上不可能】'}")

    # ---------- 薄碰撞体 ----------
    # 【只查 boundingObject 里的 Box】。第一版把视觉件也算进去了，报出
    # "最薄 1.00 mm"，其实那是前铲的视觉斜板（VIS_THICK=0.001），
    # 视觉件根本不参与碰撞。自检工具误报比不报还糟 —— 会让人去改没问题的东西。
    print("\n[4] 碰撞体最小厚度（只统计 boundingObject，视觉件不参与碰撞）")
    collide_boxes = []
    for bo in re.finditer(r"boundingObject\s+(Group\s*\{|Box|Cylinder)", text):
        start = bo.start()
        # 从 boundingObject 起截一段，取其中的 Box/Cylinder 尺寸
        chunk = text[start:start + 3000]
        depth, end = 0, len(chunk)
        for i, ch in enumerate(chunk):
            if ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
                if depth == 0:
                    end = i
                    break
        chunk = chunk[:end]
        for m in re.finditer(r"Box \{ size ([\d.]+) ([\d.]+) ([\d.]+) \}", chunk):
            dims = sorted(float(m.group(i)) for i in (1, 2, 3))
            collide_boxes.append((dims[0], m.group(0)))
    collide_boxes = sorted(set(collide_boxes))
    # 【判据要用这块板【实际】的闭合速度，不是整车最高速】。
    # 我第一版一律按 0.53 m/s 算，于是把 1.2 mm 的前铲判成"问题"。
    # 但前铲跟物块的相对闭合速度是进料爬行速度 ~0.05 m/s，一步只有 0.2 mm，
    # 1.2 mm 是它的 6 倍，其实是安全的。真正要按 0.53 m/s 算的是
    # 【会撞上墙/物块的车身外板】。判据用错，就会去改没问题的东西。
    speeds = {  # 关键字 -> (该几何真正的闭合速度 m/s, 说明)
        "0.0012": (0.16, "前铲前段：对物块是 0.05 m/s 爬行；对目标区 4 mm 台阶是靠泊 0.16 m/s"),
        "0.0035": (0.16, "前铲后段：同上"),
        "0.004": (0.06, "拨片辐条：叶尖线速度 0.6 rad/s × 0.04 m = 0.024 m/s"),
        "0.005": (0.06, "拨片主板：同上"),
    }
    for d, txt in collide_boxes[:6]:
        key = f"{d:g}"
        v, why = speeds.get(key, (0.53, "车身外板：会以整车最高速撞墙/撞物块"))
        step = v * dt
        ratio = d / step
        tag = PASS if ratio > 5 else (WARN if ratio > 2 else FAIL)
        if tag != PASS:
            issues += 1
        print(f"   {tag} 厚 {d * 1000:5.2f} mm，闭合 {v:.2f} m/s → 一步 {step * 1000:.2f} mm，"
              f"厚度是它的 {ratio:.1f} 倍")
        print(f"        {why}")
    print(f"        判据：>5 倍安全，2~5 倍高速撞击时有风险，<1 倍一步就能穿过去")

    # ---------- 接触材质覆盖 ----------
    # 【只列真的会碰上的配对】。第一版把所有材质两两组合都算了一遍，
    # 报出 35 组"缺失"，里面绝大多数物理上不可能发生：
    #   wheel-fl|wheel-fr —— 两个轮子永远碰不到；
    #   body|collector    —— 同一个 Robot 内部，Webots 默认关闭自碰撞；
    #   pusher|wall       —— 推板在货舱里，够不到墙。
    # 自检工具报一堆不可能的项，等于把真正缺的那两条淹掉了。
    print("\n[5] 接触材质配对（只检查【物理上会发生】的组合）")
    pairs = set()
    for m in re.finditer(r'material1 "([^"]+)"\s*\n?\s*material2 "([^"]+)"', text):
        pairs.add(tuple(sorted((m.group(1), m.group(2)))))
    # 车上的零件（同一 Robot，自碰撞默认关闭，彼此之间不用定义）
    # pusher 全程封闭在货舱里，够不到地面和墙，只会碰 target —— 单列。
    # ramp 是死配置（没有实体在用），不进"需要定义"的集合，否则又是假警报。
    on_robot = {"body", "collector", "collector-return",
                "wheel-fl", "wheel-fr", "wheel-rl", "wheel-rr"}
    enclosed = {"pusher"}
    world = {"floor", "wall"}
    # target 是运行时由控制器 importMFNodeFromString 建的，不在 .wbt 里，
    # 扫 .wbt 的 contactMaterial 找不到它 —— 必须手工列进来，否则漏掉最重要的一个。
    movable = {"target"}
    need = set()
    for a in on_robot:
        for b in world | movable:
            need.add(tuple(sorted((a, b))))
    for a in movable:
        for b in world | movable:
            need.add(tuple(sorted((a, b))))
    for a in enclosed:                      # 封闭件只和物块接触
        need.add(tuple(sorted((a, "target"))))
    missing = sorted("|".join(p) for p in need - pairs)
    tag = PASS if not missing else WARN
    if missing:
        issues += 1
    print(f"    需要定义 {len(need)} 组，已定义 {len(need & pairs)} 组")
    print(f"   {tag} 缺 {len(missing)} 组（缺的会退回 Webots 默认："
          f"μ=1、**bounce=0.5**，回弹会让物块在仓里乱跳）")
    for x in missing:
        print(f"        缺：{x}")
    # 定义了却没有任何实体在用的材质 = 死配置。危险之处在于【看起来生效了】：
    # 世界文件里 target|ramp 写着 μ=0.15 还配了一整段自铲判据的推导，
    # 但没有任何 Solid 的 contactMaterial 是 "ramp"，前铲实际走的是 body 的 0.30。
    declared = set()
    for p in pairs:
        declared.update(p)
    assigned = set(re.findall(r'contactMaterial "([^"]+)"', text)) | {"target"}
    # collector-return 是控制器运行时 setSFString 上去的，不在 .wbt 里
    assigned.add("collector-return")
    dead = sorted(declared - assigned)
    if dead:
        issues += 1
        print(f"   {WARN} 死配置：{dead} —— 有 ContactProperties 但没有任何实体在用，"
              f"看起来生效其实没有")

    # ---------- 弹簧关节固有频率 ----------
    print("\n[6] 弹簧关节固有频率 vs 时间步")
    for m in re.finditer(r"springConstant\s+([\d.]+)\s*\n\s*dampingConstant\s+([\d.]+)",
                         text):
        k, c = float(m.group(1)), float(m.group(2))
        # 拨片绕铰链的惯量：显式张量 Izz + 平行轴项。取世界文件里的实际值。
        inertia = 3.0e-6 + 0.014 * 0.025 ** 2
        w = math.sqrt(k / inertia)
        steps = (2 * math.pi / w) / dt
        crit = 2 * math.sqrt(k * inertia)
        tag = PASS if steps > 10 else (WARN if steps > 5 else FAIL)
        if tag != PASS:
            issues += 1
        print(f"   {tag} k={k} N·m/rad, c={c}  →  固有频率 {w / (2 * math.pi):.1f} Hz，"
              f"每周期 {steps:.1f} 步（要 >10）")
        print(f"        阻尼比 ζ = {c / crit:.3f}"
              f"（<0.1 属于欠阻尼，接触时会抖）")

    # ---------- 超静定 ----------
    print("\n[7] 超静定与关节数")
    n_joint = len(re.findall(r"HingeJoint \{|SliderJoint \{", text))
    print(f"    关节数 {n_joint}（ODE 在几十个关节量级完全不吃力，这不是性能问题）")
    print(f"    注意：四轮刚性底盘同时着地是【超静定】的 —— 4 个接触点去约束"
          f"3 个自由度，LCP 有无穷多解，求解器只能靠正则化挑一个。")
    print(f"    实机靠悬挂/柔性轮胎化解，仿真里靠 softCFM。这是本模型的固有特性，"
          f"不是 bug，但它会放大上面任何一条的影响。")

    print("\n" + "=" * 74)
    print(f"共 {issues} 项需要关注" if issues else "全部通过")
    print("=" * 74)


if __name__ == "__main__":
    main()
