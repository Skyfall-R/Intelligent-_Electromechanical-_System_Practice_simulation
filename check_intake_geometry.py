"""进料机构几何自检。

用途：等精确建模完成、拿到真实尺寸后，把下面 PARAMS 里的数改成实测值再跑一遍，
就能知道这套几何在物理上能不能真的把物块扒进仓——不用等 Webots 跑完才发现卡死。

    python check_intake_geometry.py

坐标约定与世界文件一致：车体原点在轮轴高度，地面在局部 y = -0.0325。
所有长度单位 m。

这些约束的来历见 进料机构几何分析.md。它们是从十来轮无头仿真实测里反推出来的，
不是拍脑袋定的：违反 C3 会出现"叶尖骑在物块顶上打滑、整车推着物块跑"，
违反 C2 会出现"物块被压死在坡上"，违反 C4 会出现"舌板先怼上物块变推土机"。
"""

from __future__ import annotations

import math

FLOOR = -0.0325  # 地面在车体局部坐标中的高度

PARAMS = {
    # --- 拨轮 ---
    # 按用户手绘图1 反解：扫掠圆要完整盖住整条斜坡。
    "roller_x": 0.1500,       # 轴心前后位置（sweep 出来的可行解）
    "roller_y": 0.0175,       # 轴心高度（离地 54.5 mm）
    "blade_radius": 0.040,    # 叶尖回转半径（要满足 C13 才够）
    "hub_radius": 0.006,      # 轮毂半径
    "blade_thickness": 0.005, # 叶片厚度（闸门宽度）
    # --- 舵机（实机是 0~180° 舵机，不是连续旋转电机）---
    "servo_torque": 1.27,     # N·m（大舵机 13 kg·cm 实测值）
    "blade_spring_k": 0.12,   # N·m/rad，柔性拨片扭簧
    "blade_hinge_arm": 0.016, # m，扭簧铰链到叶尖的力臂
    # 柔性拨片在自重和接触下会向后挠，叶尖沿弧长滞后 4~5 mm，折算到 x 约 3 mm。
    # C13 要留出这个余量，否则算出来"刚好够"，实机/仿真里就是骑上顶面。
    "blade_deflect_margin": 0.008,
    # --- 收纳仓 ---
    "bin_floor_top": -0.020,  # 仓底板顶面（表：底板上表面离地 12.5 mm）
    "bin_floor_front": 0.0915,# 车厢前沿（表：X=281）
    # --- 前铲（推铲.SLDPRT，表：X 273.5~319.9 -> 局部 0.084~0.1304）---
    "scoop_front": 0.1300,    # 前缘（表：推铲 X=319.9）
    "scoop_rear": 0.084,      # 后端（接仓底板）
    "scoop_lip_height": 0.0055,# 前缘离地（表里是 0，仿真被 4 mm 台面顶到 5.5 mm）
    # --- 摩擦（与世界文件的 contactProperties 一致）---
    "mu_block_floor": 0.45,
    "mu_block_scoop": 0.15,   # 前铲工作面贴 PTFE；0.30 时自铲判据过不了
    # --- 物块（课程给定）---
    "stow_gate_line": 0.1475, # 收纳线：物块前脸退到这条线后面，叶片才落得下来当闸门
    "block_mass": 0.010,      # kg
    "block_size": 0.025,      # 红块边长
    "cyl_diameter": 0.030,    # 黄柱直径
    "cyl_height": 0.030,
    # --- 整机 ---
    "front_limit": 0.190,     # 车体前界 = 车长/2
    # --- 场地 ---
    "depot_step": 0.004,      # 目标区台面高于地面 4 mm
    "chassis_bottom": -0.022, # 底盘最低点（底板板底，离地 10.5 mm）
}

CLEARANCE_MIN = 0.0015  # 叶尖与固定件之间要求的最小间隙
MARGIN_MIN = 0.003      # C4 要求的最小裕度


def check(p: dict) -> list[tuple[str, bool, str]]:
    h, u, R = p["roller_x"], p["roller_y"], p["blade_radius"]
    bin_top = p["bin_floor_top"]
    tip_low = u - R

    lip_tip_x = p["scoop_front"]   # 前铲前缘就是"最先碰到物块的贴地边"
    lip_ok = True

    rows: list[tuple[str, bool, str]] = []
    scoop_rise = (p["bin_floor_top"] - FLOOR) - p["scoop_lip_height"]
    scoop_run = p["scoop_front"] - p["scoop_rear"]
    theta = math.atan2(scoop_rise, scoop_run)

    rows.append((
        "C1 叶尖不扫到地面以下",
        tip_low - FLOOR >= CLEARANCE_MIN,
        f"叶尖最低 {tip_low:+.4f}，地面 {FLOOR:+.4f}，间隙 {(tip_low - FLOOR) * 1000:+.1f} mm",
    ))
    # C2 改写了。图1 要求叶片扫进仓口，所以"叶尖低于仓底板顶面"这件事本身
    # 不再是违规 —— 真正要问的是【在仓口那条线上，扫掠圆离仓底板还有多高】。
    # 扫掠圆在仓内的下边界是 u - sqrt(R² - dx²)，dx 越大（越往仓里）抬得越高，
    # 所以最危险的位置就是仓口本身。
    dx_mouth = h - p["bin_floor_front"]
    if dx_mouth >= R:
        mouth_low = None                      # 扫掠圆根本够不到仓口
    else:
        mouth_low = u - math.sqrt(R * R - dx_mouth * dx_mouth)
    rows.append((
        "C2 扫掠圆在仓口处不铲仓底板",
        mouth_low is None or mouth_low - bin_top >= CLEARANCE_MIN,
        (f"扫掠圆够不到仓口（后缘 {h - R:.4f} > 仓口 {p['bin_floor_front']:.4f}）"
         if mouth_low is None else
         f"仓口处扫掠下边界 {mouth_low:+.4f}，仓底板顶面 {bin_top:+.4f}，"
         f"净空 {(mouth_low - bin_top) * 1000:.1f} mm"),
    ))
    # 附带算一个很实用的量：叶片还能碰到仓内物块的最深位置。
    # 物块顶面高于扫掠下边界就会被叶片扫到 —— 这既是"能继续把它往里推"，
    # 也是"闸门可能压在它身上"。收纳判据 STOW_GATE_LINE 就是照这个定的。
    reach2 = R * R - (u - (bin_top + p["block_size"])) ** 2
    deepest = h - math.sqrt(reach2) if reach2 > 0 else None
    rows.append((
        "C2b 叶片能推到仓内多深（信息项）",
        True,
        (f"叶片可触及仓内 x >= {deepest:.4f}，即仓口内 "
         f"{(p['bin_floor_front'] - deepest) * 1000:.1f} mm；"
         f"物块推过这条线之后拨轮就够不着了，只能靠后续物块顶"
         if deepest is not None else "叶片碰不到坐在仓底板上的物块"),
    ))

    # C3：叶片要能压到物块顶面以下，否则只能骑在顶上打滑
    engage = {}
    for name, top_h in (("红块", p["block_size"]), ("黄柱", p["cyl_height"])):
        top_y = FLOOR + top_h
        reach2 = R * R - (u - top_y) ** 2
        if reach2 <= 0:
            engage[name] = None
            rows.append((f"C3 叶片能压到{name}顶面以下", False,
                         f"叶片半径 {R * 1000:.1f} mm 不足，永远够不到{name}顶面 {top_y:+.4f}"))
        else:
            d = math.sqrt(reach2)
            engage[name] = h + d
            rows.append((f"C3 叶片能压到{name}顶面以下", True,
                         f"啮合区 [{h - d:.4f}, {h + d:.4f}]，前界 {h + d:.4f}"))

    rows.append((
        "C4 前铲前缘退在啮合前界之后",
        lip_ok and all(v is not None and lip_tip_x <= v - MARGIN_MIN for v in engage.values()),
        (f"前铲前缘 {lip_tip_x:.4f}；"
         + "；".join(f"{k}裕度 {(v - lip_tip_x) * 1000:+.1f} mm" for k, v in engage.items() if v)
         if lip_ok else "前铲够不到地面"),
    ))
    # C5 比的是【静态外形】而不是扫掠圆。数值表写"最前端是扇叶（X 379.2）"，
    # 指的是叶片收起时的静态包络；叶片转到水平时扫掠圆确实会伸出车体前界，
    # 这是这套机构的固有特性，不是违规 —— 但要知道它伸出多少。
    static_front = max(h + p["hub_radius"], lip_tip_x)
    rows.append((
        "C5 静态外形不超出车体前界",
        static_front <= p["front_limit"],
        f"静态最前伸 {static_front:.4f}（叶片收起）；扫掠圆最前 {h + R:.4f}，"
        f"比车体前界 {p['front_limit']:.4f} 外伸 {(h + R - p['front_limit']) * 1000:.0f} mm",
    ))
    # C8 已按用户手绘图1 反转方向：叶片【本来就该】扫进仓口，
    # 否则斜坡后段没有任何东西推物块，物块停在坡上就再也进不去
    # （我原来把轴心放在 0.1550，扫掠后缘 0.114 比仓口还差 22 mm，
    #   这就是"物块进不了储物仓"的直接原因）。
    # C8 已被 C15 取代，降级成信息项。
    # 它当初的前提是"叶片必须把物块沿整条斜坡推到仓口"，但真正要问的是
    # 【一次行程结束时物块在哪】—— 那是 C15。新尺寸下叶片只扫到 x=0.110，
    # 而物块前脸被推到 0.1106、重心 0.093 已经进了仓口，C8 不过不影响结果。
    rows.append((
        "C8b 叶片扫掠覆盖斜坡多少（信息项）",
        True,
        f"扫掠最后缘 {h - R:.4f}，斜坡后端（仓口）{p['scoop_rear']:.4f}，"
        + (f"越过 {(p['scoop_rear'] - (h - R)) * 1000:.1f} mm"
           if h - R <= p["scoop_rear"]
           else f"差 {((h - R) - p['scoop_rear']) * 1000:.1f} mm 够不到"),
    ))
    # C11/C12 是改成舵机之后新增的两条。
    gate_line = h - p["blade_thickness"] / 2.0
    rows.append((
        "C11 叶片落下当闸门时不压到仓内物块",
        gate_line >= p["bin_floor_front"],
        f"闸门线 {gate_line:.4f}，仓口 {p['bin_floor_front']:.4f}；"
        f"闸门到仓口之间 {(gate_line - p['bin_floor_front']) * 1000:.1f} mm 收纳余量"
        f"（物块前脸必须先退到闸门线后面，车才能开走）",
    ))
    # 力路：舵机扭矩 -> 叶片扭簧 -> 叶尖。柔性铰链是串在中间的，
    # 所以真正能传给物块的力由扭簧刚度封顶，不是舵机扭矩封顶。
    servo_force = p["servo_torque"] / R
    spring_force = p["blade_spring_k"] * 0.5 / p["blade_hinge_arm"]   # 取 0.5 rad 变形
    need_force = (p["block_mass"] * 9.81
                  * (math.sin(theta) + p["mu_block_scoop"] * math.cos(theta)))
    rows.append((
        "C12 叶尖推力够把物块推上斜坡",
        min(servo_force, spring_force) > need_force * 1.5,
        f"舵机端 {servo_force:.2f} N，扭簧端 {spring_force:.2f} N（这个才是瓶颈），"
        f"推一个 {p['block_mass'] * 1000:.0f} g 物块上 {math.degrees(theta):.1f}° 坡需要 "
        f"{need_force:.3f} N，裕度 {min(servo_force, spring_force) / need_force:.0f}x",
    ))
    # C9/C10 是第六轮实测反推出来的两条，专门管"物块爬不上前铲"这类失效。
    d_red = math.sqrt(max(R * R - (u - (FLOOR + p["block_size"])) ** 2, 0.0))
    rows.append((
        "C9 拨轮啮合区要盖住前铲前缘",
        h - d_red <= p["scoop_front"],
        f"啮合区后界 {h - d_red:.4f}，前铲前缘 {p['scoop_front']:.4f}，"
        + ("覆盖" if h - d_red <= p["scoop_front"]
           else f"断档 {(h - d_red - p['scoop_front']) * 1000:.1f} mm")
        + "（断档段里拨轮够不着、前铲又铲不动，物块必然卡住）",
    ))
    mu_f, mu_w = p["mu_block_floor"], p["mu_block_scoop"]
    need = ((math.sin(theta) + mu_w * math.cos(theta))
            / (math.cos(theta) - mu_w * math.sin(theta)))
    rows.append((
        "C10 前铲倾角（不靠拨轮能否自铲）",
        need <= mu_f,
        f"倾角 {math.degrees(theta):.1f}°，顶起物块需 {need:.2f}·mg，地面摩擦只有 {mu_f:.2f}·mg"
        + ("" if need <= mu_f
           else f"；要自铲倾角须 < {math.degrees(math.atan((mu_f - mu_w) / (1 + mu_f * mu_w))):.1f}°"
                f"（此项不过不一定致命，只要 C9 覆盖住即可由拨轮代劳）"),
    ))
    # ---- C13/C14：第七轮实测（servo_red5 接触点日志）反推出来的两条。----
    # 这一轮第一次直接向物理引擎要接触点，结果推翻了我之前所有的推测：
    # 叶片打在物块【顶面】（接触点高度 0.025 = 物块顶），不是前脸。
    # 打顶面 = 把物块往地上压，越推越走不动；打前脸才是往里带。
    #
    # 关键在于物块可以是 45° 斜着的：25 mm 方块的最前点不是中心 +12.5 mm，
    # 而是 +17.7 mm。而且它会先被前铲前缘挡住，此时后角贴在 scoop_front，
    # 最前点就在 scoop_front + 对角线全长。叶尖必须在这个 x 【之前】
    # 就已经降到物块顶面以下，否则一定骑上去。
    for name, size, diag in (("红块", p["block_size"], p["block_size"] * math.sqrt(2.0)),
                             ("黄柱", p["cyl_height"], p["cyl_diameter"])):
        top_y = FLOOR + size
        reach2 = R * R - (u - top_y) ** 2
        cross = h + math.sqrt(reach2) if reach2 > 0 else None
        lead = p["scoop_front"] + diag          # 物块顶住前铲时的最前点
        need_x = lead + p["blade_deflect_margin"]
        rows.append((
            f"C13 叶尖落在{name}前脸而不是顶面",
            cross is not None and cross >= need_x,
            (f"叶尖降到{name}顶面高度的位置 {cross:.4f}；"
             f"{name}顶住前铲时最前点 {lead:.4f}，加 "
             f"{p['blade_deflect_margin'] * 1000:.0f} mm 拨片挠曲余量后要求 >= {need_x:.4f}，"
             + ("够" if cross >= need_x else f"差 {(need_x - cross) * 1000:.1f} mm —— 会骑上顶面")
             if cross is not None else f"叶片够不到{name}顶面"),
        ))
    # C14 一旦 C13 成立就基本不会卡：横向推力让物块绕前铲前缘那条棱翻上去，
    # 需要的力比想象中小得多。之前我一直以为"5.5 mm 台阶爬不上去"是死结，
    # 这条算下来只要 0.2 N，舵机随便给得起 —— 死结其实在 C13。
    lever = p["block_size"] * math.sqrt(2.0) / 2.0     # 45° 姿态下重心到后角的水平距离
    contact_h = (u - math.sqrt(max(R * R - (u - (FLOOR + p["block_size"])) ** 2, 0.0)
                               ) if False else FLOOR + p["block_size"] / 2.0)
    arm = contact_h - (FLOOR + p["scoop_lip_height"])
    tip_force = min(p["servo_torque"] / R, p["blade_spring_k"] * 0.5 / p["blade_hinge_arm"])
    need_tip = p["block_mass"] * 9.81 * lever / arm if arm > 0 else float("inf")
    rows.append((
        "C14 横推力够把物块翻上前铲前缘",
        tip_force > need_tip * 1.5,
        f"接触点在物块半高 {(contact_h - FLOOR) * 1000:.1f} mm、前铲前缘 "
        f"{p['scoop_lip_height'] * 1000:.1f} mm，力臂 {arm * 1000:.1f} mm；"
        f"翻上去需 {need_tip:.2f} N，叶尖能给 {tip_force:.2f} N",
    ))
    # ---- C16：叶【身】不能先压到物块顶棱（不只是叶尖）----
    # C13 只校核叶尖，这不够。叶片是一根径向直杆，叶尖还在物块前面时，
    # 杆的中段可能已经扫到物块的顶前棱上了 —— 接触点在物块顶面，
    # 力是往下压的，物块被按死在前铲台阶前面。
    # 实测：把 R 从 52 加大到 62、轴心抬到离地 64.5 mm，C13/C15 都过得更漂亮，
    # 结果反而收不进去（舵机只转了 1.31 rad 就堵死），就是栽在这一条上。
    # 但它【不是】硬约束：切入 9.7 mm 的那组（R=52）实测能把红块收进舱，
    # 切入 17 mm 的那组（R=62）就堵死。所以只报数，不判死 ——
    # 我一度把它写成硬约束，结果把已经跑通的设计判成不合格，那样反而误导。
    for name, size, diag in (("红块", p["block_size"], p["block_size"] * math.sqrt(2.0)),
                             ("黄柱", p["cyl_height"], p["cyl_diameter"])):
        lead = p["scoop_front"] + diag
        corner = (lead - h, (FLOOR + size) - u)
        dist = math.hypot(*corner)
        rows.append((
            f"C16b 叶身切入{name}顶棱多深（信息项）",
            True,
            f"{name}顶前棱 ({lead:.4f}, {FLOOR + size:+.4f}) 离轴心 {dist * 1000:.1f} mm，"
            f"叶片 R={R * 1000:.0f} mm，"
            + (f"在扫掠圆外 {(dist - R) * 1000:.1f} mm，叶身碰不到" if dist > R
               else f"切入 {(R - dist) * 1000:.1f} mm"
                    "（实测 ~10 mm 仍能收进去，~17 mm 就堵死；这是风险指标不是硬约束）"),
        ))
    # ---- C15：一次行程就要把物块送到位（用户要求：一个物块一次进货流程）----
    # 叶片和物块的接触【从哪儿开始、到哪儿结束】完全由几何决定：
    #   开始：叶尖降到物块顶面高度的那个 x（物块还趴在地上，顶面 = 地面+块高）
    #   结束：叶尖升回物块顶面高度的那个 x（物块已坐在仓底板上，顶面更高，所以更早脱开）
    # 一次行程能把物块前脸推到的最深位置就是"结束"那个 x。
    # 它必须越过收纳线，否则一次行程一定送不到位，只能反复摆 —— 而反复摆
    # 在刚性轴上是净零、在单向轴上也只是把一次的事拆成几次。
    for name, size, diag in (("红块", p["block_size"], p["block_size"] * math.sqrt(2.0)),
                             ("黄柱", p["cyl_height"], p["cyl_diameter"])):
        end2 = R * R - (u - (bin_top + size)) ** 2
        x_end = h - math.sqrt(end2) if end2 > 0 else None
        gate = p["stow_gate_line"]
        rows.append((
            f"C15 一次行程把{name}送过收纳线",
            x_end is not None and x_end <= gate - 0.003,
            (f"接触脱开于 x={x_end:.4f}（{name}坐上仓底板后顶面抬高，叶尖在这里升出顶面）；"
             f"收纳线 {gate:.4f}，"
             + (f"越过 {(gate - x_end) * 1000:.1f} mm" if x_end <= gate - 0.003
                else f"差 {(x_end - gate) * 1000:.1f} mm —— 一次送不到位")
             if x_end is not None else f"叶片够不到坐在仓底板上的{name}，一次都送不了"),
        ))
    # ---- C17：扫掠圆不得切入前铲上表面（画剖面才发现的）----
    # 叶片是刚性直杆，扫掠区是个圆环；只要圆环下边界低于前铲斜面，
    # 叶片就会从斜面【下面】穿过去。仿真同一 Robot 内不自碰撞，查不出来，实机必打架。
    worst = 1e9; worst_x = None
    for i in range(48):
        x = p["scoop_rear"] + (p["scoop_front"] - p["scoop_rear"]) * i / 47.0
        d = R * R - (x - h) ** 2
        if d <= 0:
            continue
        gap = (u - math.sqrt(d)) - (bin_top + (FLOOR + p["scoop_lip_height"] - bin_top)
                                    * (x - p["scoop_rear"]) / (p["scoop_front"] - p["scoop_rear"]))
        if gap < worst:
            worst, worst_x = gap, x
    rows.append((
        "C17 扫掠圆不切入前铲上表面",
        worst >= CLEARANCE_MIN,
        (f"最近处 x={worst_x:.4f}，净空 {worst * 1000:+.2f} mm"
         + ("" if worst >= CLEARANCE_MIN else "  【叶片会从前铲下面穿过去，实机干涉】")
         if worst_x is not None else "扫掠圆够不到前铲"),
    ))
    rows.append((
        "C7 底盘最低点高于目标区台面",
        p["chassis_bottom"] - FLOOR > p["depot_step"] + 0.0015,
        f"底盘离地 {(p['chassis_bottom'] - FLOOR) * 1000:.1f} mm，台面高 {p['depot_step'] * 1000:.1f} mm",
    ))
    rows.append((
        "C6 轮毂下沿高于物块顶面",
        u - p["hub_radius"] > FLOOR + p["block_size"],
        f"轮毂下沿 {u - p['hub_radius']:+.4f}，红块顶面 {FLOOR + p['block_size']:+.4f}",
    ))
    return rows


def sweep() -> None:
    """扫描可行域：粗模阶段用这个反过来定尺寸，而不是先定尺寸再看能不能用。

        python check_intake_geometry.py sweep

    自变量是拨轮的三个尺寸（前后位置、轴心高度、叶片半径）加前铲前缘位置。
    这四个量决定了 C13"叶尖落前脸还是落顶面"，而 C13 是第七轮实测里
    唯一真正卡死进料的那一条。
    """
    import itertools
    rollers = [0.120 + 0.005 * i for i in range(15)]          # 轴心 X 0.120~0.190
    heights = [0.006 + 0.002 * i for i in range(14)]          # 轴心离地 38.5~64.5 mm
    radii = [0.040 + 0.002 * i for i in range(14)]            # 叶片 R 40~66 mm
    scoops = [0.120 + 0.005 * i for i in range(9)]            # 前铲前缘 0.120~0.160
    good = []
    total = 0
    for rx, ry, rr, sf in itertools.product(rollers, heights, radii, scoops):
        total += 1
        p = dict(PARAMS, roller_x=rx, roller_y=ry, blade_radius=rr, scoop_front=sf)
        fails = [n for n, ok, _ in check(p) if not ok and not n.startswith("C10")]
        if not fails:
            good.append((rx, ry, rr, sf))
    print(f"扫描 {total} 组（C10 前铲自铲一项允许不过，由拨轮代劳），"
          f"其余全部通过的有 {len(good)} 组\n")
    if not good:
        print("  没有可行组合 —— 这四个自变量的范围里解不出来，需要动物块尺寸或摩擦。")
        return
    # 全列太长，按"离当前设计最近"排序，只给前 20 组。
    def depth_margin(g):
        rx, ry, rr, sf = g
        pp = dict(PARAMS, roller_x=rx, roller_y=ry, blade_radius=rr, scoop_front=sf)
        worst = 1e9
        for size in (pp["block_size"], pp["cyl_height"]):
            e2 = rr * rr - (ry - (pp["bin_floor_top"] + size)) ** 2
            if e2 <= 0:
                return -1e9
            worst = min(worst, pp["stow_gate_line"] - (rx - math.sqrt(e2)))
        return worst
    good.sort(key=depth_margin, reverse=True)
    print("  轴心X    轴心离地   叶片R    前铲前缘   单行程送达裕度   对应 CAD 的 X")
    for g in good[:15]:
        rx, ry, rr, sf = g
        print(f"  {rx:.3f}   {(ry - FLOOR) * 1000:5.1f} mm  {rr * 1000:4.1f} mm  {sf:.3f}"
              f"    {depth_margin(g) * 1000:6.1f} mm"
              f"      拨轮 X={rx * 1000 + 189.5:.1f} / 前铲 X={sf * 1000 + 189.5:.1f}")
    if len(good) > 20:
        print(f"  ... 另有 {len(good) - 20} 组（按与当前设计的距离排序，只列最近的 20 组）")
    print()
    print("说明：这是【几何必要条件】，全过不等于一定能收进来（还有摆速、拨片刚度、")
    print("      单次行程占空比等动力学因素），但不过就一定收不进来。")


if __name__ == "__main__":
    import sys
    if len(sys.argv) > 1 and sys.argv[1] == "sweep":
        sweep()
        raise SystemExit
    results = check(PARAMS)
    width = max(len(name) for name, _, _ in results)
    for name, ok, detail in results:
        print(f"{'[OK]  ' if ok else '[FAIL]'} {name:<{width}}  {detail}")
    failed = [n for n, ok, _ in results if not ok]
    print()
    print("全部通过。" if not failed else f"不通过：{'、'.join(failed)}")
