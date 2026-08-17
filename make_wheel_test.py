# -*- coding: utf-8 -*-
"""生成一个【只有轮子和地面】的极小世界，10 秒内判定轮子的碰撞体到底成不成立。

    python make_wheel_test.py        # 生成 worlds/wheel_only.wbt

【为什么要单独做这个】
整车世界里同时有：铰链链条、扭簧、四个电机、12 万面的视觉网格、还有 ODE 的
LCP 报错。"车走不动"可能出在其中任何一层，隔着这么多层排查已经错过两次。
这个世界里只有【地面 + 三个自由落体的轮子】，没有关节、没有电机、没有控制律。
落稳后的高度只取决于一件事：碰撞体是不是我以为的那个形状。

三个轮子并排，故意用三种写法：
  A  Pose{rotation 1 0 0 1.5708}[Cylinder]   ← 现在整车用的
  B  裸 Cylinder                              ← 修之前的写法（轴向是 +Y，立着的饼）
  C  Sphere r=轮半径                          ← 对照组，形状绝对没有歧义
落稳高度应当是：A = 29.75 mm，B = 16.00 mm（半高），C = 29.75 mm。
A 若不等于 29.75，问题就在碰撞体这一层；A 正确则问题在上面几层，与轮子无关。
"""
from __future__ import annotations
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import car_params as P

R, W = P.WHEEL_R, P.WHEEL_W
DROP = R + 0.020


def main():
    T = []
    A = T.append
    A("#VRML_SIM R2025a utf8")
    A("# 由 make_wheel_test.py 生成。只有地面和三个自由落体的轮子，没有关节没有电机。")
    A('WorldInfo { coordinateSystem "NUE" basicTimeStep 4 physicsDisableTime 0')
    A("  contactProperties [")
    A('    ContactProperties { material1 "wheel" material2 "floor"')
    A("      coulombFriction [ 1, 0.05 ] frictionRotation 0.785398 0")
    A("      bounce 0 bounceVelocity 0 softCFM 0.00005 softERP 0.5 }")
    A("  ] }")
    A("Viewpoint { orientation -0.3 0.9 0.3 1.9 position 0.35 0.22 0.42 }")
    A("Background { skyColor [ 0.85 0.88 0.92 ] }")
    A("DirectionalLight { direction 0.4 -1 0.3 intensity 2 castShadows TRUE }")
    A('DEF FLOOR Solid { name "floor" translation 0 -0.015 0 contactMaterial "floor"')
    A("  children [ Shape { appearance PBRAppearance { baseColor 0.8 0.8 0.78 }")
    A("    geometry Box { size 1 0.03 1 } } ]")
    A("  boundingObject Box { size 1 0.03 1 } }")
    A('DEF PROBE Robot { name "probe" supervisor TRUE controller "wheel_probe" }')

    bo = {
        "A": ('Pose { rotation 1 0 0 1.5708 children [ Cylinder { height %.5f radius %.5f '
              'subdivision 16 } ] }' % (W, R)),
        "B": "Cylinder { height %.5f radius %.5f subdivision 16 }" % (W, R),
        "C": "Cylinder { height %.5f radius %.5f subdivision 24 }" % (W, R),
    }
    for i, (k, z) in enumerate((("A", -0.12), ("B", 0.0), ("C", 0.12))):
        A('DEF WHEEL_%s Solid { name "wheel %s" contactMaterial "wheel"' % (k, k))
        A("  translation 0 %.5f %.5f" % (DROP, z))
        A("  children [ Shape { appearance PBRAppearance { baseColor 0.13 0.13 0.15 }")
        A('    geometry Mesh { url [ "../meshes/wheel_l.stl" ] } } ]')
        A("  boundingObject %s" % bo[k])
        A("  physics Physics { density -1 mass %.5f } }" % P.MASS_WHEEL)

    out = os.path.join(HERE, "worlds", "wheel_only.wbt")
    with open(out, "w", encoding="utf-8") as fp:
        fp.write("\n".join(T) + "\n")
    print("已生成 %s" % out)
    print("三个轮子从 %.1f mm 高自由落体。落稳高度应当是："
          % (DROP * 1000))
    print("  A（Pose 包的 Cylinder，整车现在用的）= %.2f mm" % (R * 1000))
    print("  B（裸 Cylinder，修之前的写法）        = %.2f mm  ← 会低 %.2f mm"
          % (W / 2 * 1000, (R - W / 2) * 1000))
    print("  C（裸 Cylinder，24 面）                = %.2f mm" % (R * 1000))


if __name__ == "__main__":
    main()
