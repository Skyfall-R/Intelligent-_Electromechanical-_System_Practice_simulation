# -*- coding: utf-8 -*-
"""回归测试总入口（OpenMV 视觉程序 + 仿真侧）。
   每次改完 tools/openmv_keypoint_bench.py 都先跑这个，全绿才交付。
   用法：  python3 tmp/run_tests.py
"""
import subprocess, sys, os
HERE = os.path.dirname(os.path.abspath(__file__))
TESTS = [("语法检查", None),
         ("挨在一起的物块拆分", "test_split.py"),
         ("不漏：能标到多远", "test_far.py"),
         ("不虚警：没物块时不能凭空报出来", "test_false.py"),
         ("跟踪：抗抖动 / 抗误锁（单目标）", "test_track.py"),
         ("跟踪：多目标覆盖 / 不串号", "test_multi.py"),
         ("端到端（stub 掉硬件跑一遍主循环）", "test_bench_sim.py"),
         ("仿真：发料自检 / 连通域等价 / 端到端真值", "test_sim.py"),
         # 【第九项：真机拍的帧】上面八项全是合成图，对"颜色阈值"这一维是瞎的
         # —— 实测把 TH_A 的 b 下界压到 24（真帧上 11 个误检）它们照样全绿。
         # 这一项拿 tmp/raw/ 里 7 张真帧 24 个人工真值算分，把那个洞堵上。
         ("真机帧基准（13 张真帧 / 47 个人工真值，按环境分组）", "eval_raw.py")]
SRC = os.path.join(HERE, "..", "tools", "openmv_keypoint_bench.py")

def syntax():
    import ast, io
    src = io.open(SRC, encoding="utf-8").read()
    ast.parse(src)
    # 画面文字必须是纯 ASCII：OpenMV 的 draw_string 没有中文字库，
    # 中文会**整段不显示**，等于把关键提示写了个寂寞（实测踩过）。
    import re
    bad = []
    for m in re.finditer(r'dstr\(img[^\n]*(?:\n[^\n]*)?', src):
        if any('一' <= ch <= '鿿' for ch in m.group(0)):
            bad.append(m.group(0).split('\n')[0][:70])
    if bad:
        raise AssertionError("画面文字里还有中文（OpenMV 画不出来）：%s" % bad)
    return "语法 OK；画面文字全 ASCII"

ok_all = True
print("=" * 66)
for name, f in TESTS:
    if f is None:
        try:
            msg = syntax()
            print("[通过] %-34s %s" % (name, msg))
        except Exception as e:
            ok_all = False
            print("[失败] %-34s %s" % (name, e))
        continue
    r = subprocess.run([sys.executable, os.path.join(HERE, f)],
                       capture_output=True, text=True)
    out = r.stdout
    bad = (r.returncode != 0) or ("!!" in out) or ("有不通过" in out) \
          or ("不达标" in out)
    if f == "test_bench_sim.py":
        bad = bad or ("没有抛异常" not in out) \
              or ("手持模式跑通" not in out) \
              or ("装车模式跑通" not in out) \
              or ("精简副本" not in out) \
              or ("KPEND 计数 == KP 行数" not in out)
    ok_all = ok_all and not bad
    tail = [l for l in out.strip().split("\n") if l.strip()][-1:] or [""]
    print("[%s] %-34s %s" % ("失败" if bad else "通过", name, tail[0][:70]))
print("=" * 66)
print("全部通过，可以交付" if ok_all else "有失败项，不要交付")
sys.exit(0 if ok_all else 1)
