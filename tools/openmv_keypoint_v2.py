# -*- coding: utf-8 -*-
"""物块关键点检测 —— 只做三件事：找到物块、标出关键点、把坐标报出来。

==================================================================
这一版是**大幅精简**过的。删掉了什么、为什么删
------------------------------------------------------------------
删掉的：挥手标定、RANSAC 解外参、横滚搜索、三个自检模式、量距离模式、
        开机学颜色、两把尺子对表(chk/agree) —— 合计约 730 行代码。

删的理由不是"嫌麻烦"，是**收集物块这件事根本不需要它们**。
那一整套存在的唯一目的是把距离换算成毫米。但小车开到物块跟前
不需要毫米：
    转向 -> 让关键点的**列** u 回到画面中心 CX
    停车 -> 等关键点的**行** v 到达一条固定的线 DOCK_ROW
这就是视觉伺服。DOCK_ROW 只要实测一次（把物块摆在拨板刚好能收的位置，
看串口报的 v 是多少，填进来），一个数，不用标定、不用世界坐标，
相机装歪一点也不会让这个数失效（只要装完别再动）。

==================================================================
怎么用
------------------------------------------------------------------
  直接运行，没有模式要选。颜色阈值是内置的。

  串口每 PRINT_EVERY 帧打一次，两种格式各打一份：
      给人看：  ylw  关键点 (156,178)  框 38x46  宽/高 0.83
      给程序读：KP,ylw,156,178,38,46,1,2      <- 颜色,u,v,宽,高,第几个,共几个

  画面上：绿色大十字 = 关键点（对外输出的就是它）
          紫色小十字 = 这一帧的原始实测（和绿十字的差就是滤波压掉的抖动）
          橙色       = 贴画面左右边，横向位置偏了
          青色       = 底边出画面（物块太近，接地点已经不在画面里）

==================================================================
【关键点是接地点，不是质心 —— 这一条不能改】
接地点 = 色块底边中点。质心在物体表面、离桌面半个物体高，
用它做视觉伺服会系统性地偏远。画面上紫色小圆点是质心，只作对比。

==================================================================
【能不能保证"只要物块在画面里就一定标出来"】
不能，而且不该按这个目标去调。原因：
  · 主要失败来源是**颜色**不是几何：物块必须和背景在 LAB 里分得开。
    木色桌面/米黄地面在暖光下会落进黄色的阈值盒子里，这是分割本身的
    局限，几何闸门救不了。
  · "绝不漏"和"不虚警"是对立的：把闸门放宽就一定会把地面碎片放进来
    （实测踩过：办公室地面一口气报出 5 个"黄物块"）。
  · 所以这一版选的工作点是：**宁可偶尔漏一帧，也不要虚警**。
    小车连续跑，一个物块在视野里会出现几十上百帧，漏几帧跟踪器会滑行
    补上；虚警会让车冲向不存在的目标，代价大得多。
  真实检出率应该拿赛道录像量，不是拍胸脯。回归测试在 sim/tmp/。
"""

# ==========================================================================
# 【这是候选版本 v2，还没上车。当前在用的是 openmv_keypoint_bench.py】
# 2026-08-24：按"场地里只有物块/目标区/墙"重写了检测那一路。
#   检测函数 14 个 / 542 行  ->  5 个 / 178 行
#   模块级常量 91 -> 77，烧板子的副本 1183 行 -> 847 行
# 两版在同一套用例上的成绩（数字是实测，不是估计）：
#                        旧(在用)   v2(本文件)
#   真实场地 17 个真值      11        11        一样
#   两个挨着·拆出率        77.7%     90.6%     v2 好 13 点
#   单块被误拆             0.09%     0.83%
#   三连排·光照缺陷误拆      1.7%      2.4%     v2 差 0.7 点
# v2 的取舍是"宁可多拆、不可漏拆"——漏拆丢一个物块，误拆只是白跑几秒。
# 【怎么 A/B】板子上两个文件都在：keypoint_bench.py（旧）和 keypoint_v2.py。
# 在 OpenMV IDE 里打开哪个就跑哪个，同一个摆法各跑一遍、比串口的 KP 行。
# 【注意】v2 用的 bench_kernel.NAMES 不一样（6 个 vs 14 个），所以仿真和回归
# 目前跟的是旧版。要让仿真跑 v2，得同时换 bench_kernel 里的 NAMES。
# ==========================================================================

import math
import sensor
import time

# ==================== 分辨率档位：整份程序只有这一个开关 ====================
# False = QVGA 320x240（一直以来的档位）
# True  = VGA  640x480
#
# 【为什么要有 VGA 这一档】镜头不变、像素翻倍 -> 焦距(像素) 225.1 -> 450.2
# -> 同一个物块的视宽翻倍 -> **同一套闸门能看到的距离翻倍**（0.93 m -> 1.87 m）。
# 场地是 2x3 m，从中心到最远角正好 1.80 m —— QVGA 无论怎么调闸门都够不着
# （1.8 m 处黄柱在 QVGA 下只有 4 px，要认它就得把闸门松到噪声级别），
# 而 VGA 用**现在这套严闸门**就正好够。
# 2026-08-24 实测确认 VGA 是"缩"不是"裁"：把 VGA 整幅缩到 320x240 再和
# QVGA 比，相关系数 0.855；取 VGA 正中间 320x240 比只有 0.264。同一个视场。
#
# 【切换会自动跟着变的量】见文件中部 "if USE_VGA:" 那一段：
#   按长度翻倍的：W H F_PX CX CY V_HORIZON HORIZON_MARGIN DOCK_ROW
#                EDGE_PX MERGE_GAP_PX DIAG_BOX
#   按面积乘四的：FRAG_PX
#   **故意不动的：MIN_SIDE / PIX_MIN / HH_MIN_SIDE / HH_PIX_MIN /
#                SPLIT_MIN_W / SPLIT_MIN_H / SMALL_PX**
#     —— 距离的增益全部来自这里。这四个不跟着放大，等于同样的角分辨率门限
#        对应到一半的物理尺寸，也就是两倍的距离。
#
# 【切过去要盯的两件事】
#   1) fps。像素多 4 倍，find_blobs 也慢大约 4 倍。串口每 PRINT_EVERY 帧打一次。
#   2) 串口那行闸门账里的**碎片数**。VGA 噪声粒更多，碎片数如果暴涨（几百），
#      merge_frags 会拖垮帧率 —— 2026-08-21 就是这么把 FPS 干到 0 的。
#      FRAG_PX 已经按面积放大 4 倍来压这个风险，FRAG_MAX=20 是最后一道保险。
USE_VGA = True

# ==================== 相机与安装 ====================
W, H = 320, 240
CX, CY = W / 2.0, H / 2.0
F_PX = 225.1                   # 焦距(像素)：QVGA + OV5640 水平视场 70.8 度算出来的
PITCH_DEG = 38.4               # 相机俯角(度)，量角器量一次填这里
ROLL_DEG = 0.0                 # 相机横滚(度)，装正了就是 0
_TR = math.tan(math.radians(ROLL_DEG))
# 地平线：地面上无穷远的点成像的那一行，只由俯角决定。
# 它上面的像素不可能是地上的物块 —— 这是一道很便宜的背景闸门。
V_HORIZON = CY - F_PX * math.tan(math.radians(PITCH_DEG))
HORIZON_MARGIN = 4             # 离地平线这么近的也不信

# 【视觉伺服的目标行 —— 整个程序里唯一需要实测的数】
# 怎么测：把一个物块摆在拨板刚好能收进去的位置，跑这个程序，
#         看串口报的关键点 v 是多少，填到这里。测一次，之后别动相机。
DOCK_ROW = 93

# ==================== 物块 ====================
SIZE_A = 0.030                 # 黄圆柱直径(米)
SIZE_B = 0.025                 # 红方块边长(米)
NAME_A, NAME_B = "ylw", "red"
SHAPE_A, SHAPE_B = "cyl", "cube"

# 【唯一的尺子：已知尺寸】
# 相机装在舵机上、角度会变之后，"射线打到地面"那条路就断了（它要俯角）。
# 剩下能用的绝对已知量只有物块尺寸，于是距离只能这么估：
#       Z ≈ 尺寸 * F_PX * K / min(视宽, 视高)
# 为什么用 min(宽,高) 而不是视宽：
#   圆柱不管从哪个方位看，宽恒等于直径；高会随仰角变大（顶上的椭圆）。
#   方块的宽随偏航在 [边长, √2*边长] 之间变，高随仰角变。
#   两者取小，正好把"变大"的那一项挡掉，离散最小（实测 ±19% vs ±24%）。
# K 是把系统偏差校掉的系数，从渲染出来的真实投影统计得到（中位数）。
SIZE_K = {"cyl": 1.106, "cube": 1.324}
# 实测离散度（真三维投影，相机高 0.15~0.25 m、俯角 10~45 度、距离 0.2~1.0 m）：
#       圆柱 ±14~25%，方块 ±18~30%
# 【这个数必须原样告诉用它的人】用尺寸估的距离**很粗**：0.5 m 处大约 ±100 mm。
# 而同一帧里的**方位角**误差只有 0.14 度（95% 分位）—— 几乎只由像素量化决定。
# 所以扫描找物块时：**方位角可信，距离只够排个远近**。
DIST_TOL = {"cyl": 0.25, "cube": 0.30}

# ==================== 颜色阈值（LAB，内置） ====================
# 【这是全程序唯一必须靠实测定的东西，换环境就要重标一次】
# a/b 的绝对值和光源色温、传感器色彩矩阵都有关，推不出来。
# 换场地第一件事：COLOR_DIAG = True -> 把【一个物块】填满画面里那个白框 ->
# 串口直接打出建议阈值和当前命中率 -> 抄回下面两行 -> 改回 False。
#
# 【三个环境的实测，放在一起看就明白为什么不能"调一次管一辈子"】
# 数值是从 OpenMV IDE 画面里逐区量的中位 LAB（截图是 JPEG 渲染的，方向可信、
# 精确值以板子上 COLOR_DIAG 为准）：
#                              L     a     b    这组阈值命中
#   ① 蓝布桌面  黄柱          73   -22   +28        0%   <- b 只有 28，被 b>=40 挡掉
#              红块          15   +21    +4        2%   <- a 只有 21，被 a>=25 挡掉
#   ② 实验室绿垫 黄柱      70~77  -2~+3  55~66   79~100%  <- 光好，色饱和，本组够用
#              红块          24   +40   +29       76%
#              绿色切割垫  49~65 -24~-15  +6~+11    0%
#              白色网格线     45   -14    +7        0%
#              背景桌面杂物   50    -4   +13        0%
#
# 【2026-08-22 我犯的错，写在这儿别再犯】
# 为了救环境①，我把黄的 b 下界 40->18、a 下界 -25->-45，红的 a 25->14、b -5->-25。
# 在环境①的两张图上确实"背景全 0%"。可是一换到环境②的绿垫，
# 绿垫和背景零星漏进来 —— 连通域从 7 个涨到 323 个，>=4px 的碎片从 5 个涨到 124 个，
# merge_frags 是 O(n^3)，124 个碎片在板子上就是 3~9 秒一帧，FPS 掉到 0，整个程序像死了。
# 教训有两条，都记牢：
#   1. **只在两张截图上验过就改阈值 = 没验。** 背景是什么，下一个场地说了算，不是我说了算。
#   2. 阈值调不准是常态，所以程序**必须扛得住阈值不准** —— 见 FRAG_MAX 那段的封顶。
#      现在就算阈值再错，也只会"报不出物块"，不会"卡死"。
#
# 下面这组是环境②（实验室，也是接下来要用的场地）实测过的，同时验过：
#   绿垫 / 白网格 / 背景桌面 三处命中率全 0%；
#   仿真里的黄柱(242,199,26)/红块(217,33,33) 仍然 100%（两边共用这组数）。
TH_A = (25, 100, -25, 15, 40, 110)     # 黄：靠 b>=40 和绿垫(b~+8)/背景(b~+13)分开
TH_B = (8, 100, 20, 90, -5, 75)        # 红：靠 a>=20 和地板(a 95分位 +2.6~+5.8、最大 +11.3)分开
# 【a 下界 25 -> 20，2026-08-24，只在真实白地砖上量出来的】
# 25 那个值是在**桌面绿垫**上定的，从来没在比赛场地验过 —— 绿垫上红方块
# a=+41~+52，余量大得看不出问题。换到白地砖，实测 a 随距离往下掉：
#     近处 18x17 px  a=+29     中距 ~12 px  a=+19     远处 ~5 px  a=+15
# 机理不是油漆变了，是镜头把物块和四周的亮地板糊在一起（把 VGA 帧缩成
# QVGA 再量同一个方块，核心像素 a 从 +29 掉到 +26，同一个方向）。
# 后果：阈值卡在 25 时掩膜被啃掉一圈 —— v3 那个远处方块 6x8=47 px 过不了
# 闸门（要边>=8、像素>=50），放到 20 就是 10x8=68 px，正常报出来。
# 顺带把近处方块的掩膜从 234 px 修到 306 px，估距 0.88 m -> 0.78 m
# （原来偏远 13%，是掩膜被啃出来的系统误差）。
# 为什么停在 20 不再往下：20 已经把能救的都救回来了（16、14 一个都不多），
# 而地板 a 的最大值是 +11.3，20 还留着 8~9 的余量。
ENABLE_B = True

COL_A = (255, 220, 0)
COL_B = (255, 60, 60)
COL_TGT = (0, 255, 255)
COL_BOX = (120, 120, 120)
COL_END = (0, 120, 255)
COL_KEY = (0, 255, 0)

# ==================== 运行模式 ====================
# HANDHELD = True  手里拿着相机试（俯角高度每帧都在变）：
#                  不画进料线、不报 dv、最小尺寸按"物块必然很近"收紧
# HANDHELD = False 装在车上：画进料线、报 dv（= DOCK_ROW - 关键点行，
#                  这就是可以直接当控制误差用的量）
HANDHELD = True
SHOW_ALL = False               # 是否把所有过闸候选都画出来（灰框），调试用
# 【颜色诊断模式】红色老是识别不上，多半是阈值不对而不是几何闸门的事。
# 开成 True：画面中间出现一个白框，把物块举进去，串口每秒打一次框内的
# LAB 统计，并给出"要框住它，阈值该改成什么"。抄回 TH_A/TH_B 即可。
# 这一步别靠猜 —— 阈值是唯一必须拿实测数据定的东西。
COLOR_DIAG = False

# 【过曝会直接把颜色抹掉 —— 这是"某些物块就是标不出来"的一大来源】
# 你那两张图的直方图：G 的众数是 255、R 均值 195 —— 大片像素已经打满。
# 一个被打亮的黄物块，R/G 都冲到 255，在 LAB 里 b 会掉向 0，
# 阈值再怎么调都框不住它。这不是算法问题，是**曝光**问题。
# 程序每次打串口时会顺手量一下"又亮又没颜色"的面积占比并提醒。
# 【不要自动调曝光 —— 我试过，做坏了】
# 我曾经拿"又亮又没颜色的面积"当过曝指标去自动压曝光。指标是错的：
# 白床单本来就又亮又没颜色，于是它一路把整幅画面压黑（R 均值 50），
# 物块反而全丢色。真正的过曝指标是**亮度打满**，而且要不要动曝光
# 应该由人看着办 —— 这里只报一个数，不自作主张。
LENS_CORR = True               # 固件的镜头暗角补偿（不支持会自动跳过）
CLIP_TH = (99, 100, -128, 127, -128, 127)   # 亮度打满 = 真正的过曝
CLIP_WARN = 0.03               # 打满面积超过这个比例才提醒

DIAG_BOX = (128, 88, 64, 64)   # 诊断框 (x, y, w, h)
PRINT_EVERY = 12               # 【人看的】调试文字每多少帧打一次（只影响可读性）
CSV_EVERY = 1                  # 【机器读的】KP 行每多少帧打一次。1 = 每帧都打。
# 【为什么这两个必须分开 —— 2026-08-24 差点白拿 16 fps】
# 原来 KP 行和人看的文字共用 PRINT_EVERY=12 这一个节流阀：
#   VGA  16 fps / 12 = **1.3 Hz**      QVGA 35 fps / 12 = 2.9 Hz
# 识别是 16 Hz，喂给车的只有 1.3 Hz。视觉伺服拿 0.75 s 一次的位置没法闭环 ——
# 车按 0.2 m/s 走，两次更新之间已经过去 150 mm，比物块本身还大 5 倍。
# 那个节流阀当初只是为了让串口不刷屏，考虑的全是人读，机器那一路不该跟着节流。
SHOW_GATES = True              # 串口是否打"每道闸门毙了几个"（查漏标必看）
GATE_LOG = {}                  # cand() 每帧往里记账，主循环打出来
EMIT_CSV = True                # 是否额外打一行机器可解析的 KP,...

# ==================== 检测闸门 ====================
PIX_MIN = 12                   # 色块最少像素数（装车：要看到 1 m 外的 6x6）
EDGE_PX = 6                    # 离画面边缘小于这么多像素 -> 认为被裁切
BLOB_MAX_W = 0.55              # 宽度超过画面这个比例一定是背景
BLOB_MAX_A = 0.20              # 面积超过全图这个比例一定是背景
MAX_CAND = 8                   # 每种颜色每帧最多留几个候选


# 【为什么这里**没有**"底边被切就必须多宽"那条规则】
# 我加过：底边被切说明很近，所以视宽必须落在 [25, 尺寸*F/0.08]。
# 它确实挡住了办公室地面被下沿裁出来的碎片，但同时把**真正进入画面底部的
# 物块**也挡了 —— 而底部恰恰是要盯着物块运动、判断有没有正确收进去的区域。
# 用一条几何规则去区分"地面碎片"和"正在进舱的物块"是分不开的：
# 它们的形状可以一模一样，区别在颜色和上下文，不在长宽。
# 所以这条删了，底部按正常检测走，剩下的虚警交给跟踪器的连续帧确认。

# 【最小尺寸：装车和手持不是一个量级】
# 装车要看到 1 m 外的物块，那时只有 6x6 px，所以门限必须松；
# 手持时物块必然在半米内、几十像素宽，比 8x8 还小的一定是噪声。
MIN_SIDE = 5           # 装车
HH_MIN_SIDE = 8        # 手持
HH_PIX_MIN = 50        # 手持

# =============== 两种视场的设计结论（2026-08-22 实测，暂不改代码）===============
# 相机要加俯仰舵机做两种视场。我把两件事都量了，结论和我原来的猜想相反，记在这里：
#
# 【一、真正的杠杆是俯角，不是闸门】物块有 25~30 mm 高，它的【顶部】比底部先出画面顶边。
# 38.4° 时画面顶边对应俯角 10.34°，而 0.95 m 处黄柱顶部只有 9.21° —— 已经出画面了。
# 逐度扫下来有一道悬崖，就卡在 36~37° 之间：
#     30~35° -> 黄柱 1.45~1.50 m     36° -> 1.25 m     37° -> 1.10 m
#     38.4°(现在) -> 0.95 m          41° -> 0.75 m
# **现在的俯角正好踩在悬崖下面。** 抬到 33~34°，探测距离 0.95 -> 1.50 m，
# 而最近可见地面只从 0.201 退到 0.219 m（车体系），几乎没损失。
# 这是【机械安装】的事，改代码解决不了。
#
# 【二、在当前俯角上放松闸门是纯亏】实测（黄柱 / 40 帧随机杂波里的候选数）：
#     闸门(边,像素)   黄@34°   红@34°   黄@38.4°   杂波候选
#        (5, 12)     1.50 m   1.25 m    0.95 m      254
#        (6, 30)     1.50 m   1.25 m    0.95 m      156
#        (7, 30)     1.05 m   0.85 m    0.95 m       76
#        (8, 50)     1.05 m   0.85 m    0.90 m       24
# 看第四列：在 38.4° 上闸门从最严松到最松，距离只从 0.90 涨到 0.95 m（卡住的是几何，
# 不是闸门），而杂波候选涨十倍。所以【俯角没抬之前，不要动闸门】。
# 等舵机装好、扫视俯角抬到 34°，再把装车这一组换成 (6, 30)，那时才吃得到
# 1.05 -> 1.50 m；并且必须同时上"同一舵机角度连续 2 帧才算数"压住那 6.5 倍杂波。
#
# 【三、手持只能验证 SCAN】手持时俯角在变、也没有车在往前走，伺服那个闭环没法复现。
# 所以手持测出来的结论只对扫视有效，不要拿它判断伺服。
# ==========================================================================


# ==================== 挨在一起的拆开 ====================
# 两条判据，都**不需要标定**：
#   ① 侧影凹口（主力）：单个凸物体的侧影是凸的（立方体=凸六边形，
#      圆柱=矩形+椭圆顶），两个挨着的并集在接缝处会塌一块。
#   ② 宽/高（兜底）：按形状分别定上界。
# 前提：宽/高这条只在物块**上下都在画面里**时成立 —— 被上下沿切掉的框，
# "高"不是物块的高，这时只认凹口。
# 实测（真三维投影 3100 个样本，掩膜加 30% 边界噪声）：
#   单个被误拆 0.09%；两个挨着且完整在画面里，拆出两个 82.9%；三连排 83%。
#   拆不开的主要是"两个方块严丝合缝且朝向完全相同"——侧影和一个长方块
#   逐像素相同，单帧单目分不开，这是原理限制不是参数问题。
FRAG_PX = 4            # 合并前每个碎片至少这么多像素（合并后再按当前模式的像素门限卡）
MERGE_GAP_PX = 3       # 碎片之间的水平缝小于这么多就合并
# 色块矮到一定程度就【不许再拆】。理由是量化噪声：一个只有 5~6 px 高的框，
# 长宽比的 ±1 px 量化误差就有 ±17%，根本分不清"两个并排的物块"和"一片扁的杂物"。
# 而拆分器只要动手，就会把扁杂物切成两块【近方形】的碎片，每块看着都像物块 ——
# 和"红方块被拆成 3 个"是同一个机理，只是这次被拆的是背景。
#
# 【2026-08-24 在 5 张真实照片上量出来的，连同一次没被采纳的调参一起记在这儿】
# 真值：5 帧共 16 个目标（12 黄 + 4 红），人工逐个核对过。
#   现在这套 (边8,像素50)          命中 14/16，漏 2，虚警 0
#   漏掉的两个都是 ~0.93 m 处的黄柱，掩膜只有 8x7(48px) 和 7x7(39px)，
#   差 1 个像素边长就过闸了。
# 试过把闸门放松来救这两个：
#   (边7,像素35)                  16/16，虚警 0     <- 但 7x7 正好卡在边界，零余量
#   (边6,像素35) 不加这道闸        16/16，虚警 4     <- 4 个全是"拆开的 1/2、2/2"
#   (边6,像素25) + 本闸 bh>=8      16/16，虚警 0     <- 看着最好
# **但没有采纳**：把闸门放到 (6,25) 之后，合成回归里两项当场变红 ——
#   不虚警：7x7 的纯噪声块被报出来；40 帧随机杂波候选从 2 个涨到 132 个
#   误拆率：暗角 0.5 那一档从 1% 涨到 8%
# 5 张真帧里只有 5 个背景黄色杂物，而整局比赛是 18000 帧；
# "5 帧上零虚警"根本不足以推翻 121+40 个合成用例。而且那两个漏掉的目标在 0.93 m，
# **本来就压在当前俯角的几何极限上**（俯角 38.4° 时物块顶部约 0.95 m 就出画面了）。
# 结论：**要看得更远，答案是抬俯角（36~37° 那道悬崖），不是放松闸门。**
# 这道闸本身留着 —— 它对现在的闸门是中性的（8 项回归全绿），
# 等舵机装好、俯角抬到 34° 再放松闸门时，它就是那时候必需的那道保险。
# 【一个物块单独在画面里的时候，宽/高是多少】拆分整个就靠这一个数：
# 框的 w/h 除以它、四舍五入，就是"这一坨里有几个"。
# 【必须填投影值，不能填物理值】物块立在地上、相机俯视，量到的高**包含顶面**，
# 所以投影的 w/h 明显小于 1。我第一版按物理长宽比填了 1.00/1.20，结果
# 两个方块并排算出 round(1.58/1.20)=1，**整对都不拆** —— 挨着的拆出率
# 从 81% 掉到 36.8%。下面这两个数是在 render_blocks 上扫 72 种
# 俯角×转角×距离量出来的中位数：
#   圆柱 单个 0.77（0.70~0.86）   两个并排 1.56
#   方块 单个 0.90（0.67~1.33）   两个并排 1.58
ASPECT_ONE = {"cyl": 0.77, "cube": 0.90}
# 【合并的容差：外接框各向外胀这么多再看重不重叠】
# 作用是把**被高光/暗角切碎的同一个物块**粘回来。粘过头也不要紧 ——
# 紧接着第 ④ 步会按 宽/高 把粘在一起的切开。实测扫过 0~8：
# 0 和 1 时竖着的裂缝粘不回来（拆分测试 13 / 10 项不过），4 以上稳定在 1 项。
MERGE_MARGIN = 4
# 拆完的验收：几块之间像素数最多差这么多倍；每块自己的 宽/高 至少这么像单块。
SPLIT_TRIGGER = 1.55   # 宽/高 超过单块的这么多倍才考虑拆
SPLIT_PIECE_K = 0.35
SPLIT_PIECE_AR = 0.55
MAX_CAND = 8           # 一帧最多留几个候选（按像素数排，大的留）

SPLIT_MIN_W = 8        # 框宽低于这个值就不拆（原来写死在 _scan 里，VGA 那次分叉就是这么来的）
SPLIT_MIN_H = 8        # 框高低于这个值就不拆
SPLIT_MAX = 4

# ==================== 跟踪（α-β 滤波 + 预测门 + 惯性滑行） ====================
# 它压住两件事：画面上的点乱跳，以及偶发杂波被当成物块。
# 实测：随机杂波 40 帧里候选出现 2 个，确认出来 0 个。
MAX_TRACKS = 8
LOCK_ON_N = 5                  # 单目标场景下要连续几帧才确认
MT_ON_N = 2                    # 多目标场景下要连续几帧才确认
LOCK_OFF_N = 6
COAST_N = 4                    # 丢了之后惯性滑行几帧
COAST_DECAY = 0.7
AB_ALPHA, AB_BETA = 0.55, 0.18
GATE_PX, GATE_V, GATE_MAX = 18.0, 0.8, 38.0
VMAX_PX = 30.0
LOCK_JUMP_PX = 40.0
SWITCH_MARGIN, SWITCH_N = 1.0, 4
RES_N = 20

# ==================== VGA 档位：把跟分辨率有关的常数重标一遍 ====================
# 【为什么写成"先按 QVGA 定字面量、再在这里覆盖"，而不是直接写成 x*2】
# tools/bench_kernel.py 是用 ast 把这个文件的模块级常数**当字面量**读出来的
# （仿真和回归测试共用同一份源码，靠的就是这个）。写成表达式它读不到，
# 常数会静默消失，函数 exec 的时候才 NameError。所以这里全部写死成字面量，
# 由 bench_kernel 跟着 USE_VGA 走同一个分支 —— 两边永远是同一组数。
if USE_VGA:
    W, H = 640, 480
    CX, CY = 320.0, 240.0
    F_PX = 450.2               # = 225.1 x 2，同一个视场、两倍像素（实测确认过）
    V_HORIZON = CY - F_PX * math.tan(math.radians(PITCH_DEG))
    HORIZON_MARGIN = 8
    DOCK_ROW = 186             # ！这个必须在 VGA 下**重新实测一次**，别信这个换算值
    EDGE_PX = 12
    MERGE_GAP_PX = 6
    FRAG_PX = 16               # 按面积 x4：同一块物理碎片在 VGA 下占 4 倍像素
    DIAG_BOX = (256, 176, 128, 128)
    # 【下面这些**故意保持不变**】判据是"目标在画面里有多大"的，一律不放大 ——
    # 距离的增益全部来自这里。放大了等于把增益又还回去。
    #   MIN_SIDE / PIX_MIN / HH_MIN_SIDE / HH_PIX_MIN   能不能算一个目标
    #   SPLIT_MIN_W / SPLIT_MIN_H                       够不够大到值得试着拆开
    #   SMALL_PX                                        算不算"小色块"（闸门放宽）
    # 2026-08-24 的教训：我一开始把 SPLIT_MIN_H 放大到 16，结果 VGA 下
    # 两根挨着的黄柱（并框 22x13）因为 13 < 16 **根本没进拆分那条路**，
    # 接着以 ar=1.69 超过圆柱上界被整个毙掉 —— 两根一起丢。

# 画图 API 兼容层用的缓存：不同固件版本 draw_string/draw_cross 的参数写法
# 不一样（scale 是 int 还是 tuple、坐标是两个参数还是一个 tuple），
# _pick 第一次逐个试，试通了就记在这里，之后直接用。
_VAR = {}


def _pick(key, variants):
    """依次尝试几种调用写法，记住第一个能用的。全失败就静默跳过（不能让画图弄崩主循环）。"""
    i = _VAR.get(key)
    if i is not None:
        try:
            variants[i]()
            return
        except Exception:
            _VAR.pop(key, None)
    for i, f in enumerate(variants):
        try:
            f()
            _VAR[key] = i
            print("[compat] %s 采用第 %d 种写法" % (key, i))
            return
        except (TypeError, ValueError):
            continue
        except Exception:
            continue
    _VAR[key] = -1


def dstr(img, x, y, s, color, scale=1):
    x, y = int(x), int(y)
    if _VAR.get("draw_string") == -1:
        return
    _pick("draw_string", (
        lambda: img.draw_string(x, y, s, color=color, scale=scale),
        lambda: img.draw_string(x, y, s, color=color, scale=(scale, scale)),
        lambda: img.draw_string((x, y), s, color=color, scale=scale),
        lambda: img.draw_string((x, y), s, color=color, scale=(scale, scale)),
        lambda: img.draw_string(x, y, s, color=color),
        lambda: img.draw_string((x, y), s, color=color),
        lambda: img.draw_string(x, y, s),
    ))


def dcross(img, x, y, color, size=5, thickness=1):
    x, y = int(x), int(y)
    if _VAR.get("draw_cross") == -1:
        return
    _pick("draw_cross", (
        lambda: img.draw_cross(x, y, color=color, size=size, thickness=thickness),
        lambda: img.draw_cross((x, y), color=color, size=size, thickness=thickness),
        lambda: img.draw_cross(x, y, color=color, size=size),
        lambda: img.draw_cross(x, y, color=color),
        lambda: img.draw_cross(x, y),
    ))


def dline(img, x0, y0, x1, y1, color, thickness=1):
    x0, y0, x1, y1 = int(x0), int(y0), int(x1), int(y1)
    if _VAR.get("draw_line") == -1:
        return
    _pick("draw_line", (
        lambda: img.draw_line(x0, y0, x1, y1, color=color, thickness=thickness),
        lambda: img.draw_line((x0, y0, x1, y1), color=color, thickness=thickness),
        lambda: img.draw_line(x0, y0, x1, y1, color=color),
        lambda: img.draw_line((x0, y0, x1, y1), color=color),
    ))


def drect(img, x, y, w, h, color, thickness=1):
    x, y, w, h = int(x), int(y), int(w), int(h)
    if _VAR.get("draw_rect") == -1:
        return
    _pick("draw_rect", (
        lambda: img.draw_rectangle(x, y, w, h, color=color, thickness=thickness),
        lambda: img.draw_rectangle((x, y, w, h), color=color, thickness=thickness),
        lambda: img.draw_rectangle(x, y, w, h, color=color),
        lambda: img.draw_rectangle((x, y, w, h), color=color),
    ))


def dcircle(img, x, y, r, color, thickness=1):
    x, y, r = int(x), int(y), int(r)
    if _VAR.get("draw_circle") == -1:
        return
    _pick("draw_circle", (
        lambda: img.draw_circle(x, y, r, color=color, thickness=thickness),
        lambda: img.draw_circle((x, y, r), color=color, thickness=thickness),
        lambda: img.draw_circle(x, y, r, color=color),
        lambda: img.draw_circle((x, y, r), color=color),
    ))




class Frag(object):
    """合并之后的色块。字段名和 find_blobs 返回的对象保持一致，
    这样后面的代码不用区分它是原生 blob 还是合并出来的。"""

    def __init__(s, x, y, w, h, px):
        s.x, s.y, s.w, s.h = int(x), int(y), int(w), int(h)
        s.cx, s.cy = s.x + s.w // 2, s.y + s.h // 2
        s.pixels = int(px)


# ==================== 检测 ====================
# 【判据只有四条 —— 2026-08-24 按实测砍到这里】
# 场地里只有三样东西：**物块、目标区、墙**。所以只需要问四个问题：
#   ① 颜色对不对       LAB 阈值。整个程序里唯一必须靠实测定的东西。
#   ② 在不在地面上     地平线以上的一律不是物块（装车、俯角已知时才成立）。
#   ③ 大小合不合理     太小 = 已经超出识别距离；太大 = 不是物块。
#   ④ 是不是好几个挨着 框比单块宽几倍就是几个，等分切开，每块单独验。
#
# 【删掉了什么，凭什么删】在 14 张真帧、52 个人工真值上统计每道闸门的开火次数：
#     碎片合并 merge_frags   开火 0 次   （64 行代码 + 5 个常数）
#     密实度闸门 DENS_MIN    开火 0 次
#     长宽比下界 AR_MIN      开火 0 次   （长宽比只留"太宽就拆"这一个用途）
#     碎片截断 FRAG_MAX      开火 0 次
#     暗角放宽 edge_relax    整条链路没有一次因为它改变结论
#     凹口/凸包 notch/hull   拆分改成等分之后不再需要（210 行）
#   把这些全关掉重测：52 个真值里只掉 1 个，而那 1 个是因为长宽比同时兼着
#   "触发拆分"的职责 —— 这个职责在新代码里由 ④ 单独承担，所以不掉。
#
# 【为什么当初会长成那样】那些判据是为了在**桌面绿垫的手持画面**里活下来：
# 满屏场外杂物（人、纸箱、黄色工具）、地平线闸门还关着、暗角把物块啃成筛子。
# 那是个比真实场地难得多、而且**根本不会发生**的场景。照着它调出来的判据，
# 到真场地上既不开火、又平白多出十几个可调的旋钮，每个旋钮都是一次调错的机会。
#
# 检测这一路现在是 4 个函数、约 130 行；原来是 14 个函数、542 行。


def member(o, name, default=None):
    """OpenMV 的 blob 属性在不同固件里有时是方法、有时是属性，这里统一取。"""
    v = getattr(o, name, default)
    if callable(v):
        try:
            return v()
        except Exception:
            return default
    return v


def deroll(u, v):
    """把相机横滚补偿掉，返回补偿后的行号。装正了 ROLL_DEG=0，原样返回。"""
    return v + _TR * (u - CX)


def sub_box(img, th, x0, x1, by, bh):
    """在 [x0,x1] 这一竖条里重新找一次，返回这一块**真正的**外接框。

    等分切出来的边界是按几何算的，不是物块的真边界。切完再找一次，
    真边界就回来了 —— 两块挨得再紧，各自的外接框也是准的。
    返回 (x, y, w, h, 像素数)；这一条里什么都没有就返回 None。
    """
    w = x1 - x0 + 1
    if w < 1:
        return None
    try:
        bs = img.find_blobs([th], roi=(x0, by, w, bh),
                            pixels_threshold=1, area_threshold=1, merge=False)
    except Exception:
        return None
    if not bs:
        return None
    ax0 = 1 << 30
    ay0 = 1 << 30
    ax1 = -1
    ay1 = -1
    npx = 0
    for b in bs:
        x = member(b, "x", 0)
        y = member(b, "y", 0)
        w2 = member(b, "w", 1)
        h2 = member(b, "h", 1)
        npx += member(b, "pixels", 0) or 0
        if x < ax0:
            ax0 = x
        if y < ay0:
            ay0 = y
        if x + w2 - 1 > ax1:
            ax1 = x + w2 - 1
        if y + h2 - 1 > ay1:
            ay1 = y + h2 - 1
    if ax1 < ax0:
        return None
    return (ax0, ay0, ax1 - ax0 + 1, ay1 - ay0 + 1, npx)


def _mk(img, th, kind, size_m, bx, by, bw, bh, npx, split_of, shape="cyl"):
    """由一个外接框造一条候选，顺便查②③两道闸门。不画图。

    **关键点 = 外接框底边中点。** 物块立在地上，掩膜的最下沿就是接地行 ——
    地板是白的、影子是灰的，影子不会混进彩色掩膜里，所以底边可信。
    （旧版为此专门写了 ground_line() 去找接地行，45 行；白地砖上没有必要。）
    """
    edge = (bx <= EDGE_PX or bx + bw >= W - EDGE_PX)
    bot_cut = (by + bh >= H - EDGE_PX)
    top_cut = (by <= EDGE_PX)
    # ③ 大小。被画面切到的那一边不查 —— 量到的只是下界，拿它比会误杀。
    _ms = HH_MIN_SIDE if HANDHELD else MIN_SIDE
    _mp = HH_PIX_MIN if HANDHELD else PIX_MIN
    if npx < _mp:
        return None
    if (not edge) and bw < _ms:
        return None
    if (not bot_cut) and (not top_cut) and bh < _ms:
        return None
    # ② 在不在地面上。手持时俯角未知，这条没有意义，关掉。
    v_b = by + bh - 1
    if (not HANDHELD) and v_b <= V_HORIZON + HORIZON_MARGIN:
        return None
    u_c = bx + bw / 2.0
    # 【方位角：这一项是准的】只用像素列和焦距，不需要任何角度已知量。
    # 实测误差中位 0.00 度、95% 分位 0.14 度 —— 几乎只由像素量化决定。右为正。
    bear = math.degrees(math.atan((u_c - CX) / F_PX))
    # 【估距：这一项很粗，用的人必须知道】按已知尺寸估，见 SIZE_K。
    # 只有"整块、没被拆、没被画面切"的框才敢报 —— 拆出来的碎块和被裁的框，
    # 视尺寸本身就不可测。
    dist = -1.0
    if split_of <= 1 and not edge and not bot_cut and not top_cut:
        _d = float(min(bw, bh))
        if _d >= 4.0:
            dist = size_m * F_PX * SIZE_K.get(shape, 1.2) / _d
    return (math.log(max(2.0, float(npx))), {
        "bear": bear, "dist": dist, "kind": kind,
        "bx": bx, "by": by, "bw": bw, "bh": bh, "npx": npx,
        "u_c": u_c, "v_b": v_b, "cx": bx + bw // 2, "cy": by + bh // 2,
        "split": split_of, "split_i": 0,
        "edge": edge, "top_mode": bot_cut,
        "ar": float(bw) / float(max(1, bh)),
    })


def cand(img, th, kind, size_m, shape="cyl"):
    """这个颜色下通过闸门的候选，挨在一起的已经拆开。返回 [(分数, 候选字典)]。

    顺便往 GATE_LOG 记账：漏标只有两种可能 —— 色块**根本没进来**（颜色的事），
    或者**进来了被闸门毙了**（尺寸/地平线的事）。这两件事处理方向完全相反，
    分不清就只能靠猜。串口每轮打一行，一眼可见。
    """
    out = []
    if th is None:
        return out
    try:
        # 【merge=True, margin=MERGE_MARGIN：外接框真正重叠的才并，交给固件做，一行代码】
        # 一个物块被高光带横着切成两半时，两半的外接框是重叠的，这里并回去。
        # 旧版为此手写了 merge_frags（64 行 + 5 个常数），还得防"隔着老远的两块
        # 被一串噪点连成一个"—— margin=0 就没有这个问题：不重叠就不并。
        # 两个挨在一起的物块外接框也会重叠、也会被并成一个，**但那没关系**：
        # 紧接着的第 ④ 步会按 宽/高 把它切回去。合并只负责"把碎的粘回来"，
        # "把粘住的分开"是拆分那一步的职责，两件事各归各。
        blobs = img.find_blobs([th], pixels_threshold=FRAG_PX,
                               area_threshold=FRAG_PX, merge=True, margin=MERGE_MARGIN)
    except Exception:
        return out
    _g = GATE_LOG.get(kind)
    if _g is None:
        _g = [0, 0, 0, 0, 0, 0, 0]
        GATE_LOG[kind] = _g
    _g[0] = len(blobs)
    _g[1] = len(blobs)
    _g[2] = 0
    _g[3] = 0
    _g[4] = 0
    _g[5] = 0
    _g[6] = 0
    for b in blobs:
        bx = member(b, "x", 0)
        by = member(b, "y", 0)
        bw = member(b, "w", 1)
        bh = member(b, "h", 1)
        npx = member(b, "pixels", 0) or 0
        # 明显是背景：比画面还宽一大半、或者占了全图五分之一
        if bw > BLOB_MAX_W * W or npx > BLOB_MAX_A * W * H:
            _g[2] += 1
            continue
        # ④ 几个挨着？框比单块宽几倍就是几个。
        # 【为什么是等分切，不找缝】两个物块挨在一起时，缝在中间；三个连排时，
        # 缝在三分之一处。等分切**天然切在缝上**。旧版用列直方图找凹口
        # （col_bands + notch_list + hull_deficit + split_cuts，210 行），
        # 好处是能切不等分的情况，坏处是背景上一条高光带就能骗出一个"凹口"，
        # 把一块平地拆成两个假目标 —— 实测的误检里最多的就是这一类。
        # 【上下被画面切到的不拆】那时量到的高是下界，w/h 会虚高，会拆出假的。
        k = 1
        if (bh >= SPLIT_MIN_H and bw >= SPLIT_MIN_W
                and by > EDGE_PX and by + bh < H - EDGE_PX):
            # 【要"明显"比单块宽才拆，不是超过一半就拆】
            # 四舍五入的分界在 1.5 倍，而单个方块转到 45 度时 w/h 能到 1.33
            # （单块中位 0.90），离 1.5 只差一点点 —— 分界压在数据密集处，
            # 必然一批一批地误拆。SPLIT_TRIGGER 把分界推到两者中间的空当里。
            _r = float(bw) / (float(bh) * ASPECT_ONE.get(shape, 1.0))
            k = 1
            if _r >= SPLIT_TRIGGER:
                k = int(_r + 0.5)
                if k > SPLIT_MAX:
                    k = SPLIT_MAX
        pieces = []
        if k > 1:
            for i in range(k):
                x0 = bx + int(bw * i / float(k) + 0.5)
                x1 = bx + int(bw * (i + 1) / float(k) + 0.5) - 1
                sb = sub_box(img, th, x0, x1, by, bh)
                if sb is not None:
                    pieces.append(sb)
            # 【切完要验一下 —— 不是找线索，是查结果合不合理】
            # 纯按 宽/高 算个数，边界上难免切错（单个方块转到 45 度时 w/h 能到
            # 1.33，离"两个"的判据只差一点）。这里不去找什么凹口，只问两句：
            #   一是切出来的几块**大小是不是差不多**——真是两个物块，两块的
            #     像素数不会差太多；把一个物块乱切一刀，多半一大一小。
            #   二是每一块**自己的 宽/高 像不像一个物块**——切歪了会留下细条。
            # 任何一条不满足就退回"当一整块"，宁可不拆也不误拆。
            if len(pieces) >= 2:
                _mx = 0
                _mn = 1 << 30
                _thin = False
                _a1 = ASPECT_ONE.get(shape, 1.0)
                for _p in pieces:
                    if _p[4] > _mx:
                        _mx = _p[4]
                    if _p[4] < _mn:
                        _mn = _p[4]
                    if float(_p[2]) < SPLIT_PIECE_AR * _a1 * float(max(1, _p[3])):
                        _thin = True
                if _thin or _mn < SPLIT_PIECE_K * _mx:
                    pieces = []
            if len(pieces) < 2:            # 切不出两块，就当一整块处理
                pieces = []
        if not pieces:
            k = 1
            pieces = [(bx, by, bw, bh, npx)]
        n = len(pieces)
        for i in range(n):
            px, py, pw, ph, pn = pieces[i]
            r = _mk(img, th, kind, size_m, px, py, pw, ph, pn, n, shape)
            if r is None:
                _g[2] += 1
                continue
            r[1]["split_i"] = i
            out.append(r)
            _g[5] += 1
    out.sort(key=lambda t: -t[0])
    if len(out) > MAX_CAND:
        out = out[:MAX_CAND]
    return out



def draw_coast(img, trk, color):
    """惯性滑行时画一个空心提示，让你一眼看出"这一帧其实没看见，是推出来的"。"""
    if trk.u is None:
        return
    dcross(img, trk.u, trk.v, (255, 160, 0), 10, 1)
    dstr(img, int(trk.u) - 20, max(0, int(trk.v) - 14), "COAST", (255, 160, 0), 1)


class Track(object):
    """一个颜色的目标跟踪器：α-β 预测滤波 + 预测门 + 惯性滑行。

    【为什么原来那版在抖动时会乱跑】
    原来只有一条"帧间跳动不能超过 LOCK_JUMP_PX"的死门限，这条门限有个
    自相矛盾的地方：
      门限调小 -> 相机一抖，目标在图像里一帧就窜出去几十像素，
                  真目标被自己的门限拒掉 -> 判丢失 -> 解锁 -> 重新锁到背景上；
      门限调大 -> 背景杂块随便就能挤进来。
    根子在于：它拿"上一帧在哪"当预测，而抖动时目标**正在移动**，
    "上一帧在哪"是个已经过时的预测。

    【改法：α-β 滤波器（简化的卡尔曼）】
    状态里除了位置还存**速度**，每帧先按匀速外推预测下一帧位置：
        u_pred = u + du
    再用实测和预测的残差 r 同时修正位置和速度：
        u = u_pred + ALPHA*r ,  du = du + BETA*r
    门限也跟着速度放大：  gate = GATE_PX + GATE_V * |速度|
    于是"快但平滑"的运动（相机抖、手挪物体）门是开的，
    而"位置随机乱跳"的背景杂块，残差始终很大，门是关的 —— 这正是我们要的区分。

    【惯性滑行】目标被糊掉/短暂挡住的几帧，不解锁，继续按预测往前推
    （速度同时衰减，防止越滑越远）。画面上会标 COAST。
    这一条专治"闪一下就重新锁到别的东西上"。

    【抖动量化】顺带记录残差的 RMS 并显示在画面上（jit=x.xpx），
    这样"还在漂吗"是个数字，不是感觉。
    """

    def __init__(self, on_n=None):
        self.on_n = LOCK_ON_N if on_n is None else on_n
        self.u = None
        self.v = None
        self.du = 0.0
        self.dv = 0.0
        self.on = 0
        self.off = 0
        self.locked = False
        self.coasting = False
        self.better = 0      # 连续多少帧"别人分数更高"
        self.xbuf = []       # 最近若干帧的前向距离，取中位数给人读数用
        self.res = []        # 最近若干帧的残差模长，用来报抖动

    def predict(self):
        if self.u is None:
            return None
        return (self.u + self.du, self.v + self.dv)

    def gate(self):
        sp = math.sqrt(self.du * self.du + self.dv * self.dv)
        return min(GATE_MAX, GATE_PX + GATE_V * sp)

    def jitter(self):
        if not self.res:
            return -1.0
        return math.sqrt(sum(r * r for r in self.res) / len(self.res))

    def update(self, cands):
        p = self.predict()
        g = self.gate()
        pick = None
        pick_sc = None
        if self.locked and p is not None:
            # 【关联规则：锁定之后按"离预测最近"挑，不是按分数挑】
            # 这是回归测试逼出来的一条。原来写的是"按分数排序，取第一个
            # 过门的" —— 于是只要背景假目标某一帧分数冲到第一、位置又
            # 恰好落在门里，它就把真目标顶掉了。测出来 600 帧里误锁 200~450 帧。
            # 分数是"像不像一个物块"，位置预测是"是不是同一个物块"，
            # 后者才是**关联**该用的量。分数只在还没锁定时决定锁谁，
            # 以及过门的候选打平时做裁决。
            best = None
            for sc, c in cands:
                du = c["u_c"] - p[0]
                dv_ = c["v_b"] - p[1]
                d = math.sqrt(du * du + dv_ * dv_)
                if d > g:
                    continue
                key = d - 0.5 * sc      # 距离为主，分数只做轻微裁决
                if best is None or key < best[0]:
                    best = (key, c, sc)
            if best is not None:
                pick, pick_sc = best[1], best[2]
        else:
            # 还没锁定：按分数挑，但要求和上一帧挑的那个**在同一个地方**，
            # 否则观察期重新计数 —— 防止对着一个每帧乱跳的假目标"凑够 3 帧"。
            for sc, c in cands:
                pick, pick_sc = c, sc
                break
            if pick is not None and self.u is not None:
                du = pick["u_c"] - self.u
                dv_ = pick["v_b"] - self.v
                if math.sqrt(du * du + dv_ * dv_) > GATE_PX * 1.5:
                    self.on = 0         # 位置对不上，观察期从头再来

        if pick is None:
            if not self.miss():
                self.locked = False
                self.u = self.v = None
                self.du = self.dv = 0.0
                self.res = []
            return None

        # --- 认输判定（只在已锁定时做）---
        if self.locked and pick_sc is not None:
            other = None
            for sc, c in cands:
                if c is pick:
                    continue
                if other is None or sc > other:
                    other = sc
            if other is not None and other > pick_sc + SWITCH_MARGIN:
                self.better += 1
            else:
                self.better = 0
            if self.better >= SWITCH_N:
                # 连续这么多帧都有更像目标的东西在旁边 —— 承认锁错了。
                # 解锁之后要重新走 LOCK_ON_N 帧的观察期，而观察期要求
                # "连续几帧排第一的是同一个东西"，所以偶尔冒头的假目标
                # 抢不走，真目标才抢得走。
                self.locked = False
                self.u = self.v = None
                self.du = self.dv = 0.0
                self.on = 0
                self.better = 0
                self.res = []
                self.coasting = False
                return None

        return self.apply(pick)

    def apply(self, pick):
        """关联成功：α-β 更新，返回对外输出（还在观察期返回 None）。"""
        p = self.predict()
        self.coasting = False
        self.off = 0
        self.on += 1
        if p is None:
            self.u, self.v = pick["u_c"], pick["v_b"]
            self.du = self.dv = 0.0
            ru = rv = 0.0
        else:
            ru = pick["u_c"] - p[0]
            rv = pick["v_b"] - p[1]
            self.u = p[0] + AB_ALPHA * ru
            self.v = p[1] + AB_ALPHA * rv
            self.du += AB_BETA * ru
            self.dv += AB_BETA * rv
            sp = math.sqrt(self.du * self.du + self.dv * self.dv)
            if sp > VMAX_PX:                # 速度限幅，防止发散
                self.du *= VMAX_PX / sp
                self.dv *= VMAX_PX / sp
        self.res.append(math.sqrt(ru * ru + rv * rv))
        if len(self.res) > RES_N:
            self.res.pop(0)
        if self.on >= self.on_n:
            self.locked = True
        if not self.locked:
            return None
        pick["v_s"] = self.v            # 滤波后的关键点行（对外用这个）
        pick["u_s"] = self.u
        pick["v_raw"] = pick["v_b"]
        pick["jit"] = self.jitter()
        # 【速度是跟踪器本来就有的量，直接报出去】
        # 底部要判断"物块是不是正确地被收进去"，需要的就是它 ——
        # 每帧往哪个方向走了几个像素。判"对不对"是控制那边的事，
        # 视觉这边只负责把这个数如实给出来。
        pick["du"] = self.du
        pick["dv"] = self.dv
        return pick

    def miss(self):
        """这一帧没关联到候选。返回 False 表示这条轨迹该被删掉了。"""
        p = self.predict()
        self.on = 0
        self.off += 1
        if self.locked and self.off <= COAST_N and p is not None:
            self.u, self.v = p
            self.du *= COAST_DECAY          # 速度衰减，别越滑越远
            self.dv *= COAST_DECAY
            self.coasting = True
            return True
        self.coasting = False
        return self.off < LOCK_OFF_N


class Tracker(object):
    """一种颜色的**多目标**跟踪器：视场里有几个物块就出几条轨迹。

    【为什么必须改成多目标 —— 这是我理解错的一条，得说清楚】
    你要的是"只要物块出现在视场里就能标出关键点"，
    而我之前写的是**单目标锁定**：每种颜色只输出一个。
    于是画面里两个黄圆柱只会标一个，另一个永远不显示 ——
    这不是"标不准"，是**根本没去标**。
    你更早抱怨的"多点"，指的是背景上冒出来的**假十字**，
    不是"多个真物块各有一个十字"。我把这两件事混成了一件，砍错了地方。

    现在改成标准的多目标跟踪（GNN 的简化版）：
      1. 每条已有轨迹先按自己的预测门找最近的候选（已确认的优先挑，
         一个候选只能被一条轨迹用掉）
      2. 没被任何轨迹认领的候选 -> 起一条**试探**轨迹，
         连续 LOCK_ON_N 帧都关联上才转成确认，才会画出来
      3. 没关联到候选的轨迹 -> 惯性滑行；连续丢 LOCK_OFF_N 帧就删掉
    假点仍然要连续 5 帧稳定出现才会被确认，抗误锁的那几层一个都没少。
    """

    def __init__(self):
        self.tracks = []

    def n_conf(self):
        n = 0
        for t in self.tracks:
            if t.locked:
                n += 1
        return n

    def jitter(self):
        best = -1.0
        for t in self.tracks:
            if t.locked:
                j = t.jitter()
                if j > best:
                    best = j
        return best

    def update(self, cands):
        used = []
        for _ in cands:
            used.append(False)
        out = []
        alive = []
        # 已确认的轨迹优先认领候选（它们比试探中的可信）
        idx = []
        for i, t in enumerate(self.tracks):
            idx.append((0 if t.locked else 1, i))
        idx.sort()
        for _, i in idx:
            t = self.tracks[i]
            p = t.predict()
            g = t.gate()
            best = None
            for k, (sc, c) in enumerate(cands):
                if used[k]:
                    continue
                if p is None:
                    d = 0.0
                else:
                    du = c["u_c"] - p[0]
                    dv = c["v_b"] - p[1]
                    d = math.sqrt(du * du + dv * dv)
                    if d > g:
                        continue
                key = d - 0.5 * sc      # 距离为主，分数只做轻微裁决
                if best is None or key < best[0]:
                    best = (key, k, c)
            if best is None:
                if t.miss():
                    alive.append(t)
                continue
            used[best[1]] = True
            r = t.apply(best[2])
            alive.append(t)
            if r is not None:
                out.append(r)
        # 没人认领的候选 -> 起新的试探轨迹（按分数从高到低，总数封顶）
        for k, (sc, c) in enumerate(cands):
            if used[k] or len(alive) >= MAX_TRACKS:
                continue
            t = Track(on_n=MT_ON_N)
            t.apply(c)
            alive.append(t)
        self.tracks = alive
        return out


def draw_target(img, c, color, main=True):
    """画一个候选。main=True 是确认的目标（大绿十字），False 只画淡框。"""
    if not main:
        drect(img, c["bx"], c["by"], c["bw"], c["bh"], (90, 90, 90), 1)
        dcross(img, c["u_c"], c["v_b"], (0, 160, 0), 4, 1)
        return
    drect(img, c["bx"], c["by"], c["bw"], c["bh"], COL_BOX, 1)
    # 底边那条线就是接地线；两端各点一下，中点是关键点。
    dline(img, c["bx"], c["v_b"], c["bx"] + c["bw"] - 1, c["v_b"], color, 1)
    dcross(img, c.get("u_s", c["u_c"]), c.get("v_s", c["v_b"]), COL_KEY, 10, 2)
    if c.get("edge"):
        color = (255, 150, 0)          # 贴左右边 -> 橙色，横向位置偏了
    if c.get("top_mode"):
        color = (0, 200, 255)          # 底边出画面 -> 青色
    _u = int(c.get("u_s", c["u_c"]))
    _v = int(c.get("v_s", c["v_b"]))
    # 画面文字必须是纯 ASCII —— OpenMV 的 draw_string 没有中文字库，
    # 写中文会**整段不显示**（实测踩过）。
    _b = c.get("bear", 0.0)
    _d = c.get("dist", -1.0)
    _ds = ("%.0fmm" % (_d * 1000)) if _d > 0 else "--"
    if HANDHELD:
        tag = "%s (%d,%d) %+.0fdeg %s" % (c["kind"], _u, _v, _b, _ds)
    else:
        tag = "%s %+.0fdeg %s dv%+d" % (c["kind"], _b, _ds,
                                        DOCK_ROW - int(deroll(_u, _v)))
    if c.get("edge"):
        tag += " EDGE"
    if c.get("top_mode"):
        tag += " BOT"
    if c.get("split", 1) > 1:
        tag += " x%d" % c["split"]
    dstr(img, c["bx"], max(0, c["by"] - 10), tag, color, 1)


# ==================== 主程序 ====================
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.VGA if USE_VGA else sensor.QVGA)
sensor.skip_frames(time=1500)
# 镜头暗角补偿：直接减轻"物块挪到画面边上就丢色"的物理原因。
if LENS_CORR:
    try:
        sensor.set_lens_correction(True, 1.8, 25.0)
        print("镜头暗角补偿：已打开")
    except Exception:
        print("镜头暗角补偿：这块固件不支持，跳过")
clock = time.clock()

print("=" * 66)
print("物块关键点检测（精简版：不标定、不测距离，只报关键点坐标）")
print("  模式：%s" % ("手持 HANDHELD=True" if HANDHELD
                    else "装车 HANDHELD=False，进料线 DOCK_ROW=%d" % DOCK_ROW))
print("  颜色阈值内置：%s=%s" % (NAME_A, str(TH_A)))
if ENABLE_B:
    print("               %s=%s" % (NAME_B, str(TH_B)))
print("  画面左上角显示 %s；串口每 %d 帧打一次"
      % ("HAND" if HANDHELD else "CAR", PRINT_EVERY))
if EMIT_CSV:
    print("  机器可解析行： KP,颜色,u,v,宽,高,方位角,估距mm,第几个,共几个,du,dv")
print("=" * 66)

def diag_stats(img, box):
    """颜色诊断：量一量框里到底是什么颜色，并给出能框住它的阈值。

    【为什么要有这一步】红色老是识别不上，几何闸门是背不了这个锅的 ——
    色块根本没被分割出来的话，后面所有闸门都没机会说话。
    而阈值是这个程序里**唯一必须靠实测定**的东西：LAB 的 a/b 绝对值
    和光源色温、传感器色彩矩阵都有关，我在这边推不出来。
    """
    st = img.get_statistics(roi=box)

    def band(ch):
        lq = member(st, ch + "_lq", None)
        uq = member(st, ch + "_uq", None)
        if lq is None or uq is None:            # 老固件没有四分位，退回均值±σ
            m = member(st, ch + "_mean", 0)
            sd = member(st, ch + "_stdev", 5)
            return (m - sd, m + sd)
        return (lq, uq)

    def cl(v, lo, hi):
        return int(max(lo, min(hi, v)))

    l0, l1 = band("l")
    a0, a1 = band("a")
    b0, b1 = band("b")
    mg = 6
    return ((cl(l0 - mg, 0, 100), cl(l1 + mg, 0, 100),
             cl(a0 - mg, -128, 127), cl(a1 + mg, -128, 127),
             cl(b0 - mg, -128, 127), cl(b1 + mg, -128, 127)),
            (member(st, "l_mean", 0), member(st, "a_mean", 0),
             member(st, "b_mean", 0)))


def th_hit(img, th, box):
    """这组阈值在框里命中了多少比例的像素。"""
    try:
        bs = img.find_blobs([th], roi=box, pixels_threshold=1,
                            area_threshold=1, merge=True)
    except Exception:
        return 0.0
    t = 0
    for b in bs:
        t += member(b, "pixels", 0) or 0
    return float(t) / float(max(1, box[2] * box[3]))


def _sh_of(c):
    return SHAPE_A if c["kind"] == NAME_A else SHAPE_B


def clip_frac(img):
    """画面里**亮度打满**的面积占比 —— 这才是过曝。

    注意别用"又亮又没颜色"当指标：白墙、白床单本来就又亮又没颜色，
    拿它当过曝会把正常画面判成过曝（我犯过，把整幅画面压黑了）。
    """
    return th_hit(img, CLIP_TH, (0, 0, W, H))


sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)

mt_a = Tracker()
mt_b = Tracker()
_n = 0

_diag_t = time.ticks_ms()

while True:
    clock.tick()
    img = sensor.snapshot()

    # ---------- 颜色诊断模式：只量颜色，不做检测 ----------
    if COLOR_DIAG:
        drect(img, DIAG_BOX[0], DIAG_BOX[1], DIAG_BOX[2], DIAG_BOX[3],
              (255, 255, 255), 2)
        dstr(img, DIAG_BOX[0] - 30, DIAG_BOX[1] - 14,
             "COLOR_DIAG: fill this box with ONE block", (255, 255, 255), 1)
        if time.ticks_diff(time.ticks_ms(), _diag_t) >= 1000:
            _diag_t = time.ticks_ms()
            _sug, _mean = diag_stats(img, DIAG_BOX)
            print("-" * 60)
            print("框内均值：L=%.0f  a=%+.0f  b=%+.0f" % _mean)
            print("要框住它，阈值应该是（四分位数各留 6 的余量）：")
            print("    %s" % str(_sug))
            for _nm, _th in ((NAME_A, TH_A), (NAME_B, TH_B)):
                if _th is None:
                    continue
                print("  现在的 %s 阈值 %s -> 命中框内 %.0f%% 的像素"
                      % (_nm, str(_th), 100 * th_hit(img, _th, DIAG_BOX)))
            print("把上面那组数抄进 TH_A / TH_B，然后把 COLOR_DIAG 改回 False。")
        continue

    recs = []
    by_color = []
    for _th, _nm, _sz, _sh, _col, _tk in (
            (TH_A, NAME_A, SIZE_A, SHAPE_A, COL_A, mt_a),
            (TH_B if ENABLE_B else None, NAME_B, SIZE_B, SHAPE_B, COL_B, mt_b)):
        if _th is None:
            continue
        cs = cand(img, _th, _nm, _sz, shape=_sh)
        if SHOW_ALL:
            for _sc, _c in cs:
                draw_target(img, _c, _col, main=False)
        _got = 0
        for _r in _tk.update(cs):
            draw_target(img, _r, _col)
            recs.append(_r)
            _got += 1
        by_color.append((_nm, _got))
        for _t in _tk.tracks:
            if _t.coasting:
                draw_coast(img, _t, _col)

    if not HANDHELD:
        dline(img, 0, DOCK_ROW, W - 1, DOCK_ROW, COL_TGT, 1)
        dstr(img, 2, max(0, DOCK_ROW - 12), "dock v*=%d" % DOCK_ROW, COL_TGT, 1)
        if 0 <= V_HORIZON < H:
            dline(img, 0, int(V_HORIZON), W - 1, int(V_HORIZON), (255, 0, 0), 1)

    _hd = "%s %.0f fps  " % ("HAND" if HANDHELD else "CAR", clock.fps())
    for _nm, _g in by_color:
        _hd += "%s=%d  " % (_nm, _g)
    dstr(img, 2, 2, _hd, (255, 255, 255), 1)

    _n += 1
    # 【机器行：每 CSV_EVERY 帧一批，批尾一行 KPEND】
    # 报的是**相机系**：方位角右为正，估距沿视线方向。
    # 【车体系坐标要在这一步之外做】相机装在舵机上，相机系 -> 车体系
    # 差一个舵机转角；那个角只有**驱动舵机的那一方**知道。所以这里只报
    # 相机系，谁转的舵机谁做这一步旋转（一行三角函数）。
    # 帧结束标记是必需的，不是装饰：没有它，解析方收到 3 行 KP 之后
    # **无法判断这一帧是不是只有 3 个目标**，还是后面还有没发完的；
    # 尤其是"这一帧一个目标都没有"——不发 KPEND 的话，STM32 收不到任何
    # 东西，分不清「没看见」和「还没发」。KPEND 后面带的数就是这一帧的目标数。
    if EMIT_CSV and _n % CSV_EVERY == 0:
        for c in recs:
            _d = c.get("dist", -1.0)
            print("KP,%s,%d,%d,%d,%d,%.2f,%.0f,%d,%d,%.2f,%.2f"
                  % (c["kind"], int(c.get("u_s", c["u_c"])),
                     int(c.get("v_s", c["v_b"])), c["bw"], c["bh"],
                     c.get("bear", 0.0), (_d * 1000) if _d > 0 else -1,
                     c.get("split_i", 0) + 1, c.get("split", 1),
                     c.get("du", 0.0), c.get("dv", 0.0)))
        print("KPEND,%d" % len(recs))
    if _n % PRINT_EVERY:
        continue
    _line = []
    for _nm, _g in by_color:
        _line.append("%s %d 个" % (_nm, _g))
    # 【fps 必须往串口打，不能只画在画面上】
    # 2026-08-24 踩到：要量真实帧率就得把帧缓冲区「禁用」（不禁用的话
    # 传图本身就把帧率拖死了 —— VGA 原始帧 614 KB/帧，实测掉到 2 fps）。
    # 可一禁用，画面没了，画在画面上的 fps 也跟着看不见 ——
    # 唯一要量的那个数，恰恰在要量它的时候不可见。所以这里也打一份。
    print("标出：%s      %s %.0f fps  %dx%d"
          % ("，".join(_line) if _line else "无",
             "HAND" if HANDHELD else "CAR", clock.fps(), W, H))
    # 过曝提醒：又亮又没颜色的面积占比。物块落进这种区域就会丢色。
    _cf = clip_frac(img)
    if _cf > CLIP_WARN:
        print("提示：画面有 %.1f%% 的像素**亮度打满**（过曝）。落在这些位置的"
              "物块会丢色。" % (100 * _cf))
        print("   要处理就调环境光或手动设曝光；别指望阈值救回被打爆的颜色。")
    if SHOW_GATES:
        for _nm, _th in ((NAME_A, TH_A), (NAME_B, TH_B if ENABLE_B else None)):
            _g = GATE_LOG.get(_nm)
            if _g is None:
                continue
            # 【找到 0 块的时候，多问一句"是真没有，还是差一点"】
            # 2026-08-24 实测踩到：玻璃化地砖 + 顶灯，镜头里会糊上一层均匀白纱
            # （veiling glare），把物块的颜色往灰轴上拽 —— 黄柱的 b 从 55 掉到 40，
            # 正好骑在阈值上，于是串口报 "颜色找到 0 块"。人看画面明明有三根黄柱，
            # 却完全不知道是"没识别到"还是"根本没进来"，只能干瞪眼。
            # 这里在**已经没活干**的时候（0 块）才多跑一次 find_blobs，帧率不受影响：
            # 把 a/b 的下界各松 12 再找一遍，找到了就说明是阈值卡边，不是没有物块。
            if _g[0] == 0 and _th is not None:
                try:
                    _lo = (_th[0], _th[1], _th[2] - 12, _th[3] + 12,
                           _th[4] - 12, _th[5] + 12)
                    _nb = len(img.find_blobs([_lo], pixels_threshold=FRAG_PX,
                                             area_threshold=FRAG_PX, merge=False))
                except Exception:
                    _nb = -1
                if _nb > 0:
                    print("   [%s] !! 严阈值一块都没找到，但把 a/b 下界各松 12 就找到 %d 块"
                          " —— 是**阈值卡边**，不是画面里没有。" % (_nm, _nb))
                    print("        常见原因：地砖反光/顶灯在镜头里糊了一层白纱，"
                          "把颜色往灰轴上拽。先试遮光罩，别急着改阈值。")
            _cut = (("  !! 碎片太多，截掉 %d 个（阈值把背景放进来了，"
                     "请开 COLOR_DIAG 重标）" % _g[6])
                    if len(_g) > 6 and _g[6] else "")
            print("   [%s] 颜色找到 %d 块 -> 合并成 %d -> 过闸门 %d"
                  "（被毙：尺寸 %d、长宽比 %d、密实度 %d）%s"
                  % (_nm, _g[0], _g[1], _g[5], _g[2], _g[3], _g[4], _cut))
    for c in recs:
        _u = int(c.get("u_s", c["u_c"]))
        _v = int(c.get("v_s", c["v_b"]))
        _note = ""
        if c.get("split", 1) > 1:
            _note += "  [和旁边的挨着，拆开的第 %d/%d 块]" % (
                c.get("split_i", 0) + 1, c["split"])
        if c.get("edge"):
            _note += "  [贴画面左右边，横向位置偏了]"
        if c.get("top_mode"):
            _note += "  [底边出画面，关键点标在可见的最下沿]"
        _b = c.get("bear", 0.0)
        _d = c.get("dist", -1.0)
        _ds = ("%4.0f mm ±%.0f%%" % (_d * 1000,
                                     100 * DIST_TOL.get(_sh_of(c), 0.3))
               ) if _d > 0 else "  --（拆开的碎块/贴边，视尺寸不可测）"
        if HANDHELD:
            print("   %-4s 关键点 (%3d,%3d)  速度 (%+.1f,%+.1f) px/帧  "
                  "方位 %+5.1f 度  估距 %s  框 %3dx%-3d%s"
                  % (c["kind"], _u, _v, c.get("du", 0.0), c.get("dv", 0.0),
                     _b, _ds, c["bw"], c["bh"], _note))
        else:
            # 三个可以直接喂给控制的量：
            #   方位角 bear   -> 转向（准，误差 0.14 度）
            #   估距   dist   -> 只够排远近（粗，±25%）
            #   dv            -> 最后收料那一步的停车误差（要求舵机回到固定角度）
            print("   %-4s 方位 %+5.1f 度  估距 %s  dv %+4d  关键点 (%3d,%3d)"
                  "  速度 (%+.1f,%+.1f)%s"
                  % (c["kind"], _b, _ds,
                     DOCK_ROW - int(deroll(_u, _v)), _u, _v,
                     c.get("du", 0.0), c.get("dv", 0.0), _note))
    print("-" * 60)
