# -*- coding: utf-8 -*-
"""历史入口：常量提取已经搬到 tools/bench_kernel.py（生产代码也要用）。

这里只留一个转发，避免同一件事有两份实现 —— 旧版这个文件里还写死了
'/home/claude/sim/...' 的绝对路径，在别人机器上直接就错了。
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), "tools"))
from bench_kernel import SRC, consts                         # noqa: F401,E402
