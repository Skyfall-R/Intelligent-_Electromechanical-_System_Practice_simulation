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
# 单个物块在图像里宽/高的**几何硬上界**（e = 视线仰角）：
#   圆柱 Ø30x30： 1/(cos e + sin e)              <= 1.00
#   方块 25    ： s/(cos e + s sin e), s∈[1,√2]  <= 1.414
SHAPE_HI = {"cyl": 1.00, "cube": 1.415}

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
SMALL_PX = 60                  # 少于这么多像素算"小色块"，闸门放宽
EDGE_PX = 6                    # 离画面边缘小于这么多像素 -> 认为被裁切
BLOB_MAX_W = 0.55              # 宽度超过画面这个比例一定是背景
BLOB_MAX_A = 0.20              # 面积超过全图这个比例一定是背景
DENS_MIN = 0.42                # blob.pixels / 外接框面积 的下限（画面中心处）
# 【密实度和最小像素数必须跟着"离画面中心多远"放宽】
# 暗角不是把物块边缘削掉，而是把像素从**物块内部**随机啃掉 ——
# 于是同一个物块挪到画面边角，密实度会从 0.9 掉到 0.3 出头。
# 实测（暗角模型全开、物块摆在最边上）：漏标 47%，其中一多半死在这两道闸门。
# 放宽的量按半径给：中心不放宽，画面角上放宽到 EDGE_RELAX 倍。
# 这不是"把闸门调松"，是把一个**已知的物理效应**补偿掉 ——
# 代价（边角上的杂波更容易混进来）由"不虚警"那组回归测试盯着。
EDGE_RELAX = 0.45              # 画面角上，密实度/像素数门限乘这个系数
MAX_CAND = 8                   # 每种颜色每帧最多留几个候选

# 【长宽比该由几何定，不是拍脑袋定】
# 单个物块的宽/高有硬区间：下界两种形状都是 1/√2 = 0.707，
# 上界分形状（就是 SPLIT_AR_HARD）。原来那个 0.40~2.40 是早期拍的，
# 宽得能装下一堆噪声 —— 实测里 5x21(0.24)、9x23(0.39)、6x3(2.00)
# 这些地面碎块全是从那里混进来的。
AR_MIN = 0.55                  # = 1/√2 再留一点量化余量
AR_HI = 2.40                   # 只在没有形状信息时兜底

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

# 接地行的找法（见 ground_line）
STRIP_H = 6
CONTACT_STEPS = 4
CONTACT_FILL = 0.35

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
# 【合并前的硬性封顶 —— 这一条是保命的，不是调优】
# merge_frags 是"合并一次就从头再扫一遍"的贪心算法，复杂度 O(n^3)。
# 实测这条曲线（PC 上跑，板子约慢 30~100 倍）：
#     碎片  5 -> 0.05 ms      20 -> 0.27 ms      40 -> 2.1 ms
#          90 -> 17 ms       124 -> 94 ms      200 -> 408 ms
# 也就是 124 个碎片在板子上就是 **3~9 秒一帧**，FPS 直接掉到 0。
# 2026-08-22 实验室那块绿色切割垫就把它打到了 124：我把黄色阈值放宽之后，
# 垫子和背景杂物零零星星漏进来 323 个连通域，其中 124 个 >= 4 px。
# 【为什么必须封顶而不是"把阈值调准"】阈值调准是应该做的，但它挡不住意外：
# 换个场地、一道阳光、背景里一个黄本子，都能再把碎片数顶上去。
# 一个要装到车上、当天不再改的模块，**每帧耗时必须有上界**。
# 真物块的碎片一定是最大的那几个（噪声碎片就 4~8 px），所以按像素数取前
# FRAG_MAX 个，丢掉的必然是噪声。20 个的最坏情况在板子上约 8~27 ms，可以接受。
FRAG_MAX = 20          # 参与合并的碎片上限；超了只留最大的这些（并在串口报数）
MERGE_GAP_PX = 3       # 碎片之间的水平缝小于这么多就合并
MERGE_UNION_AR = 1.7   # 或者：并起来的宽/高还落在"一个物块"的范围内也合并
MERGE_OV_K = 0.55      # 两块竖直方向要重叠到较高那块的这个比例才可能是同一块
MERGE_GAP_K = 0.5      # 且缝不超过较高那块高度的这个倍数（物块高=宽，缝再大就不是同一块）
# 【合并的最后一道闸：并完不能变"空"】2026-08-22 抓到的漏检真凶。
# 现场：三个黄柱，其中两个在画面里【斜着挨着】——
#     A x=25 y=128 12x19 (169 px, 密实度 0.74)
#     B x=37 y=148 18x25 (289 px, 密实度 0.64)
# 横向缝 gx=0、纵向缝 gy=1，都 <=2，于是"两个方向都几乎贴着就并"这条规则生效，
# 把两个【不同的物块】并成了一块 30x45。并起来的长宽比 0.67 还落在
# MERGE_UNION_AR 里，所以那道闸也没拦住。结果这一块的密实度只有
#     458 / (30*45) = 0.34  <  DENS_MIN 0.42
# 被密实度闸门毙掉 —— **两个物块一起消失**。用户那句"绝对不能漏物块"就栽在这儿。
#
# 【判据】把一个物体被啃开的两半粘回去，密实度基本不变（都是同一块实心料）；
# 把两个不同的物体粘一起，中间那片空白会让密实度断崖式下跌。
# 所以：并完的密实度不能比并之前【较差的那一半】还差太多。
# 上面那个例子：min(0.74,0.64)=0.64，并完 0.34，0.34 < 0.7*0.64=0.45 -> 拒绝合并。
# 而"圆柱腰上被高光啃出一条缝"那种：两半各 0.7，并完 0.65，0.65 > 0.49 -> 照常合并。
MERGE_FILL_K = 0.70    # 并完的密实度至少要有并之前较差那半的这个比例
BLOB_MERGE_MARGIN = 3  # 只剩 ground_line/col_bands 里的小 ROI 还用它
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
SPLIT_MIN_W = 8        # 框宽低于这个值就不拆（原来写死在 _scan 里，VGA 那次分叉就是这么来的）
SPLIT_MIN_H = 8        # 框高低于这个值就不拆
SPLIT_MAX = 4
SPLIT_BINS = 10                # 竖带数：越多越容易被噪声假装出凹口（20 条时误拆 8~46%）
SPLIT_VALLEY = 0.62
SPLIT_AR_HARD = {"cyl": 1.20, "cube": 1.50}
SPLIT_AR_SOFT = {"cyl": 1.10, "cube": 1.30}
NOTCH_S_PX, NOTCH_S_K = 2.5, 0.14      # 强凹口 >= max(2.5 px, 0.14*框高)
NOTCH_W_PX, NOTCH_W_K = 1.8, 0.10      # 弱凹口 >= max(1.8 px, 0.10*框高)
PIECE_AR_LO, PIECE_AR_HI = 0.55, 1.60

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


def member(obj, name, default=None):
    """兼容固件差异：成员在老固件是方法 blob.cx()，新固件是属性 blob.cx。"""
    if not hasattr(obj, name):
        return default
    a = getattr(obj, name)
    try:
        return a() if callable(a) else a
    except Exception:
        return default


# ######################################################################
# 【已验证 · 冻结】相机几何 + 外参求解
#   覆盖测试：sim/tmp/test_ransac.py
#     - 无噪声数据解回真值，误差 < 1e-13
#     - 50%% 坏点污染：俯角误差 0.2 度 / 高度 1.8 mm
#     - 67%% 坏点污染：俯角误差 1.0 度 / 高度 6 mm
#     - 89%% 坏点污染：拒绝出解并说明原因
#     - 安装姿态 0 度/50 mm ~ 55 度/250 mm 全部能解
#   改这一段之前必须先看测试；改完必须重跑测试。
# ######################################################################

def deroll(u, v):
    """把横滚去掉：右边显得更靠下 -> 把右边的行号往回减。

    横滚是绕光轴的转动，严格地说 u 和 v 都要转。但横滚角很小（几度），
    对 u 的修正是二阶量（cos φ ≈ 1），对 v 的修正才是一阶量，
    所以只改 v 就够了：v' = v - (u - CX) * tan(φ)。
    """
    return v - (u - CX) * _TR


def ground_line(img, th, bx, by, bw, bh):
    """求【接地行】和接地线左右端点。返回 (u_l, u_r, v_contact)。

    【为什么不能直接用外接框底边 by+bh-1 —— 这是漂移的主要来源】
    外接框底边是"整个掩膜里最靠下的那一个像素"，是个**极值统计量**。
    极值对噪声毫无抵抗力：掩膜下面多出一个杂散像素（阴影边、桌面反光、
    运动模糊拖出来的尾巴），底边就整体下移，关键点跟着往下跳。
    而且我上一版加了 merge margin=3，本意是把碎片并回来，副作用正是
    "6 px 以内的杂散小块也会被并进来，把外接框往下扯" —— 我自己引入的漂移源。

    改成【按行扫，找第一条"真的有东西"的行】：
    从框底往上，每次取 STRIP_H 行做一次 find_blobs，量这一条里最宽的子色块。
    宽度达到外接框宽的 CONTACT_FILL 倍才认，否则继续往上。
    一两个杂散像素凑不出这个宽度，所以自然被跳过；而真正的接地边
    一定是"整条都有料"的。这是**中位数式**的判据，不是极值判据。

    代价：多几次 find_blobs（都是几行高的小 ROI，很便宜），而且绝大多数
    情况第一条就通过，一次就返回。
    """
    v_bot = by + bh - 1
    need = max(2.0, CONTACT_FILL * bw)
    best = None
    for k in range(CONTACT_STEPS):
        b1 = v_bot - k * STRIP_H
        b0 = max(by, b1 - STRIP_H + 1)
        if b1 < by:
            break
        try:
            subs = img.find_blobs([th], roi=(bx, b0, bw, b1 - b0 + 1),
                                  pixels_threshold=1, area_threshold=1,
                                  merge=True, margin=BLOB_MERGE_MARGIN)
        except Exception:
            subs = []
        if not subs:
            continue
        q = max(subs, key=lambda z: member(z, "w", 0) or 0)
        qw = member(q, "w", 0) or 0
        if best is None:
            best = (member(q, "x", bx), qw, b1)     # 兜底：最靠下的那条
        if qw >= need:
            qx = member(q, "x", bx)
            return (qx, qx + qw - 1, b1)
    if best is not None:
        return (best[0], best[0] + best[1] - 1, best[2])
    return (bx, bx + bw - 1, v_bot)


MERGE_CUT = [0]        # 上一次合并截掉了多少碎片（0 = 没截）。串口据此提醒阈值不对


class Frag(object):
    """合并之后的色块。字段名和 find_blobs 返回的对象保持一致，
    这样后面的代码不用区分它是原生 blob 还是合并出来的。"""

    def __init__(s, x, y, w, h, px):
        s.x, s.y, s.w, s.h = int(x), int(y), int(w), int(h)
        s.cx, s.cy = s.x + s.w // 2, s.y + s.h // 2
        s.pixels = int(px)


def edge_relax(u, v):
    """离画面中心越远，密实度/像素数的门限乘的系数越小（越宽松）。

    补偿的是镜头暗角 + 边缘色彩衰减：同一个物块挪到画面角上，
    颜色阈值只能框住它的一部分，掩膜从"实心一块"变成"筛子"。
    中心处返回 1.0（不放宽），画面角上返回 EDGE_RELAX。
    """
    du = (u - CX) / CX
    dv = (v - CY) / CY
    r = math.sqrt(du * du + dv * dv) / 1.4143
    if r < 0.45:
        return 1.0
    t = (r - 0.45) / 0.55
    if t > 1.0:
        t = 1.0
    return 1.0 - (1.0 - EDGE_RELAX) * t

def merge_frags(bs):
    """把**同一个物体被暗角/阴影/高光啃碎**的碎片并回去，别的一律不并。

    【上一版这里有个明确的回归，必须记着】
    我只判了"左右并排的碎条"，忘了掩膜也会被**横向**啃开：
    圆柱腰上一条高光、或者上下明暗分层，掩膜就断成上下两块。
    这种碎片竖直方向根本不重叠，于是永远并不回去 ——
    一个圆柱被报成 2~4 个目标。实测：横向缝 2~5 px，报出 2~4 个。
    （更早那版用 find_blobs(merge=True)，它按外接框相交合并，
      上下左右都管，所以没这个毛病；是我换成自己合并时漏掉了一半。）

    现在两个方向对称处理：
      · 竖直方向对齐（重叠 >= 较高那块的 MERGE_OV_K）+ 水平缝够小  -> 并
      · 水平方向对齐（重叠 >= 较宽那块的 MERGE_OV_K）+ 竖直缝够小  -> 并
      · 两个方向都几乎贴着（缝 <= 2 px）                          -> 并
    再加一道总闸：**并起来的宽/高必须还像一个物块**，
    这条挡住"顺着噪点一路串下去"（隔老远的两个物块并起来宽/高会到 3 以上）。
    """
    out = []
    for b in bs:
        out.append(Frag(member(b, "x", 0), member(b, "y", 0),
                        member(b, "w", 1), member(b, "h", 1),
                        member(b, "pixels", 0) or 0))
    # 【封顶】见 FRAG_MAX 那段：这里的复杂度是 O(n^3)，不封顶就会有"某一帧
    # 卡死好几秒"的可能。截掉的都是像素最少的，真物块不会在里面。
    MERGE_CUT[0] = 0
    if len(out) > FRAG_MAX:
        MERGE_CUT[0] = len(out) - FRAG_MAX
        out.sort(key=lambda q: -q.pixels)
        out = out[:FRAG_MAX]
    changed = True
    while changed and len(out) > 1:
        changed = False
        n = len(out)
        for i in range(n):
            for j in range(i + 1, n):
                a, b = out[i], out[j]
                ox = min(a.x + a.w, b.x + b.w) - max(a.x, b.x)
                oy = min(a.y + a.h, b.y + b.h) - max(a.y, b.y)
                gx = -ox if ox < 0 else 0
                gy = -oy if oy < 0 else 0
                near_x = gx <= max(MERGE_GAP_PX, MERGE_GAP_K * max(a.h, b.h))
                near_y = gy <= max(MERGE_GAP_PX, MERGE_GAP_K * max(a.w, b.w))
                _ov_y = (oy >= MERGE_OV_K * max(a.h, b.h) and gy == 0 and near_x)
                _ov_x = (ox >= MERGE_OV_K * max(a.w, b.w) and gx == 0 and near_y)
                _corner = (gx <= 2 and gy <= 2)
                if not (_ov_y or _ov_x or _corner):
                    continue
                x0 = min(a.x, b.x)
                y0 = min(a.y, b.y)
                x1 = max(a.x + a.w, b.x + b.w)
                y1 = max(a.y + a.h, b.y + b.h)
                uar = float(x1 - x0) / float(max(1, y1 - y0))
                if uar > MERGE_UNION_AR or uar < 1.0 / MERGE_UNION_AR:
                    continue
                # 并完不能变"空" —— 见 MERGE_FILL_K 那段。
                # 【只查"斜角相邻"这一条分支】，理由是它最松：另外两条分支要求
                # 某一个方向上大幅重叠（那是"同一个物体被啃开"的特征），
                # 而且已经有 MERGE_UNION_AR 兜着；只有"两个方向都只差一两像素"
                # 这一条会把【斜着挨着的两个不同物块】粘起来。
                # ⚠ 不能对三条分支都查：暗角把一个圆柱啃成 3 条竖条时，
                # 贪心算法会先试着把【最左和最右】两条并起来（中间那条还没并进来），
                # 这一步的并集本来就是空的（实测密实度 0.48），一查就被拦下，
                # 于是三条竖条一条都并不回去 —— 回归用例 ④ 当场变红。
                if _corner:
                    _fa = float(a.pixels) / float(max(1, a.w * a.h))
                    _fb = float(b.pixels) / float(max(1, b.w * b.h))
                    _fu = float(a.pixels + b.pixels) / float(max(1, (x1 - x0) * (y1 - y0)))
                    if _fu < MERGE_FILL_K * min(_fa, _fb):
                        continue
                out = ([q for k, q in enumerate(out) if k not in (i, j)]
                       + [Frag(x0, y0, x1 - x0, y1 - y0, a.pixels + b.pixels)])
                changed = True
                break
            if changed:
                break
    return out



def col_bands(img, th, bx, by, bw, bh, nb):
    """把外接框切成 nb 条**等宽**竖带，每条返回 (像素数, 顶行, 底行)；空带给 None。

    这是相机上唯一能负担得起的"逐列扫描"：MicroPython 里逐像素读图太慢，
    所以每条竖带丢给 find_blobs 去数，一帧只多 nb 次很小的 ROI 调用，
    而且只对**怀疑是并排**的框才做。

    【等宽这件事上一版写错了，而且错得很隐蔽】
    原来写的是 `w = bw // nb`（最后一条吃余数）。bw=37、nb=20 时
    bw//nb = 1，于是前 19 条各 1 px、最后一条 18 px ——
    最后那条又宽又靠边，像素数反而可能比真正的缝还少，
    于是"谷"被找到画面最右边去了，切出来一条 2 px 宽的碎片，
    再被长宽比闸门毙掉 -> 两个物块只报出一个。
    实测就栽在 350 mm / 缝 1 px 这一组上。
    改成按比例取边界，每条宽度只差 1 px 以内。
    """
    out = []
    for i in range(nb):
        x0 = bx + (i * bw) // nb
        x1 = bx + ((i + 1) * bw) // nb
        w = max(1, x1 - x0)
        try:
            sub = img.find_blobs([th], roi=(x0, by, w, bh),
                                 pixels_threshold=1, area_threshold=1,
                                 merge=True)
        except Exception:
            sub = []
        if not sub:
            out.append(None)
            continue
        t = 0
        top = 1 << 30
        bot = -1
        for q in sub:
            t += member(q, "pixels", 0) or 0
            qy = member(q, "y", 0)
            qh = member(q, "h", 1)
            if qy < top:
                top = qy
            if qy + qh - 1 > bot:
                bot = qy + qh - 1
        out.append((t, top, bot))
    return out


def col_profile(img, th, bx, by, bw, bh, nb):
    """只要每条竖带的像素数（找"缝"的老判据）。"""
    return [0 if b is None else b[0] for b in col_bands(img, th, bx, by, bw, bh, nb)]

def hull_deficit(xs, ys, upper):
    """ys 相对它自己凸包的亏损，**逐点**返回一个列表（和 xs 等长）。

    upper=True 表示这是上边界（行号越小越靠外）。
    单个凸物体的侧影上下边界都贴着自己的凸包走，亏损处处 ~0；
    两个挨着的并集在接缝处会掉下去，那一点的亏损就是台阶的深度。

    【为什么改成逐点返回】原来只返回最大值和它的位置，于是没法回答
    "上边界和下边界是不是在**同一列**塌下去的"。而这正是区分
    "真接缝"和"光照把一个面啃掉"的关键：
      真接缝 —— 上下轮廓在同一列同时塌
      光照   —— 只塌一边（顶面被高光冲掉就只塌上边）
    实测：只看单边时立方体顶面掉色会造成 26% 的误拆；
          要求上下同列都塌之后，误拆降到 0。
    """
    n = len(xs)
    out = []
    for _ in range(n):
        out.append(0.0)
    if n < 5:
        return out
    sgn = -1.0 if upper else 1.0
    px = []
    for i in range(n):
        px.append((float(xs[i]), sgn * float(ys[i])))
    hull = []
    for q in px:
        while len(hull) >= 2:
            x1, y1 = hull[-2]
            x2, y2 = hull[-1]
            if (x2 - x1) * (q[1] - y1) - (y2 - y1) * (q[0] - x1) >= 0:
                hull.pop()
            else:
                break
        hull.append(q)
    hi = 0
    for k in range(n):
        x, y = px[k]
        while hi + 1 < len(hull) and hull[hi + 1][0] < x:
            hi += 1
        if hi + 1 >= len(hull):
            break
        x1, y1 = hull[hi]
        x2, y2 = hull[hi + 1]
        if x2 == x1:
            continue
        yl = y1 + (y2 - y1) * (x - x1) / (x2 - x1)
        if yl - y > 0:
            out[k] = yl - y
    return out

def notch_list(bands, bh, min_gap):
    """找接缝：返回按强度从大到小排的 [(强度px, 竖带序号)]。

    一处凹口的强度 = min(上边界在这一列的亏损, 下边界在这一列的亏损)。
    取 min 而不是 max 是这一版最重要的改动，理由见 hull_deficit 的说明：
    光照造成的掩膜缺陷只塌一边，真接缝上下同时塌。
    """
    idx = []
    for i in range(len(bands)):
        if bands[i] is not None:
            idx.append(i)
    if len(idx) < 5:
        return []
    dt = hull_deficit(idx, [bands[i][1] for i in idx], True)
    db = hull_deficit(idx, [bands[i][2] for i in idx], False)
    st = []
    for k in range(len(idx)):
        st.append((min(dt[k], db[k]), idx[k]))
    st.sort()
    st.reverse()
    out = []
    used = []
    for d, i in st:
        if d <= 0.0 or len(out) >= SPLIT_MAX - 1:
            break
        if any(abs(i - u) < min_gap for u in used):
            continue
        used.append(i)
        out.append((d, i))
    return out



def split_cuts(img, th, bx, by, bw, bh, k, bands=None, notches=None):
    """把一个框拆成 k 段，返回 k-1 个切割列（像素 x）。

    切在哪里，按证据强弱依次取：
      ① **凹口**处 —— 侧影上下边界的台阶，最可靠（两个圆柱、两个转了角的方块）
      ② **像素谷**处 —— 竖带像素数明显少的地方（有缝的时候很明显）
      ③ 都没有就**等分** —— 走到这一步说明是"严丝合缝且朝向相同"，
         这时候等分反而是最优解：我们已经知道有 k 个、且每个一样宽。

    候选切点必须**离两侧边界足够远**：靠边的竖条本来像素就少，
    不排除的话谷会被找到边上去，切出一条几像素宽的碎片。
    """
    nb = min(SPLIT_BINS, max(6, bw))
    if bands is None:
        bands = col_bands(img, th, bx, by, bw, bh, nb)
    nb = len(bands)
    if not bands:
        return [bx + bw * i // k for i in range(1, k)]
    binw = float(bw) / float(nb)
    seg = bw / float(k)
    min_gap = max(2, int(0.6 * seg / binw))
    lo = min_gap
    hi = nb - 1 - min_gap
    cuts = []
    used = []

    def take(i):
        if i < lo or i > hi:
            return False
        for u in used:
            if abs(i - u) < min_gap:
                return False
        used.append(i)
        cuts.append(int(bx + (i + 0.5) * binw))
        return True

    if notches is None:
        notches = notch_list(bands, bh, min_gap)
    for d, i in notches:
        if len(cuts) >= k - 1:
            break
        take(i)

    if len(cuts) < k - 1:                      # ② 像素谷
        prof = [0 if b is None else b[0] for b in bands]
        srt = sorted(prof)
        med = srt[len(srt) // 2]
        order = sorted(range(max(1, lo), min(nb - 1, hi + 1)),
                       key=lambda i: prof[i])
        for i in order:
            if len(cuts) >= k - 1:
                break
            if med > 0 and prof[i] > SPLIT_VALLEY * med:
                continue                       # 谷太浅，不是真缝
            take(i)

    if len(cuts) < k - 1:                      # ③ 等分
        return [bx + bw * i // k for i in range(1, k)]
    cuts.sort()
    return cuts


def sub_box(img, th, x0, x1, by, bh):
    """在给定列区间里重新找一次色块，拿到这一个物块自己的框。"""
    w = max(1, x1 - x0 + 1)
    try:
        subs = img.find_blobs([th], roi=(x0, by, w, bh),
                              pixels_threshold=PIX_MIN, area_threshold=PIX_MIN,
                              merge=True)
    except Exception:
        subs = []
    if not subs:
        return None
    q = max(subs, key=lambda z: member(z, "pixels", 0) or 0)
    return (member(q, "x", x0), member(q, "y", by),
            member(q, "w", w), member(q, "h", bh),
            member(q, "pixels", 0) or 0)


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


def cand(img, th, kind, size_m, shape="cyl"):
    """找出这个颜色下通过硬闸门的候选，并顺便记账"每道闸门毙了几个"。

    【为什么值得留这个账】漏标只有两种可能：色块**根本没进来**（颜色阈值的事），
    或者**进来了被闸门毙了**（几何判据的事）。这两件事的处理方向完全相反，
    分不清就只能靠猜，来回改都是白费时间。串口每轮打一行，一眼可见。
    挨在一起的会在这里被拆开；返回 [(分数, 候选字典)]。
    """
    out = []
    if th is None:
        return out
    try:
        # 【自己合并碎片，不用 find_blobs 的 merge=True —— 实测栽在这条上】
        # merge=True 的语义是"外接框（膨胀 margin 后）相交就合并"，而且是
        # **传递**的：A 并 B、B 并 C，于是 A 和 C 也并到一起。
        # 后果：画面里两个隔着老远的圆柱，只要中间有几个黄色噪点连成一串，
        # 就会被串成一个色块，再被拆分器当成"挨在一起的两个"拆开。
        # 你那张图里就是这样 —— 两个圆柱中间隔着一个红方块，却报成了
        # "拆开的第 1/2 块 / 第 2/2 块"。
        # 现在改成自己合并，只并**明显属于同一个物体**的碎片：
        #   竖直方向大幅重叠（暗角啃出来的是竖条，行范围几乎相同）
        #   且水平缝很小（<= MERGE_GAP_PX，或不超过较宽那块的 15%）
        # 隔着几十像素的两个物体永远不会被并到一起。
        frags = img.find_blobs([th], pixels_threshold=FRAG_PX,
                               area_threshold=FRAG_PX, merge=False)
    except Exception:
        return out
    # 【合并放在 try 外面】刚才顺手写在 try 里，结果测试环境少 exec 了一个
    # 函数，NameError 被 except 吞掉、cand 静默返回空 —— 所有用例报 0 个，
    # 却一句报错都看不见。try 只该包住"硬件可能抛异常"的那一句。
    blobs = merge_frags(frags)
    _g = GATE_LOG.get(kind)
    if _g is None:
        _g = [0, 0, 0, 0, 0, 0, 0]
        GATE_LOG[kind] = _g
    while len(_g) < 7:
        _g.append(0)
    _g[0] = len(frags)          # 颜色阈值找到的原始碎片
    _g[1] = len(blobs)          # 合并之后的色块
    _g[6] = MERGE_CUT[0]        # 因为封顶被丢掉的碎片数（不是 0 就说明阈值不对）
    _g[2] = 0                   # 被尺寸类闸门毙掉
    _g[3] = 0                   # 被长宽比毙掉
    _g[4] = 0                   # 被密实度毙掉
    _g[5] = 0                   # 过闸门
    # 【封顶的顺序我写反了 —— 这一条直接造成"远处的物块被漏掉"】
    # 原来是：先按像素数从大到小排、砍掉前 6 个之外的，**然后**才过闸门。
    # 后果很致命：背景里一堆又大又不像物块的色块（桌沿、纸箱、反光）
    # 排在前面，把名额占满，而**远处真正的小物块像素最少、第一个被砍掉** ——
    # 恰恰是最该保住的那些。等于我一边说"要不漏"，一边先把远处扔了。
    # 正确顺序：先用**不花 find_blobs 的那几道闸门**（尺寸荒谬/贴边/长宽比/
    # 密实度）把明显不是物块的滤掉，剩下的才按大小排序封顶。
    # 这样名额留给"看起来像物块"的，而不是"看起来大"的。
    plaus = []
    for b in blobs:
        bx = member(b, "x", 0)
        by = member(b, "y", 0)
        bw = member(b, "w", 1)
        bh = member(b, "h", 1)
        npx = member(b, "pixels", 0) or 0
        if bw > BLOB_MAX_W * W or npx > BLOB_MAX_A * W * H:
            _g[2] += 1
            continue                       # 明显是背景
        bottom_cut = (by + bh >= H - EDGE_PX)
        # 【手持时不能因为"没标外参"就把贴下沿的物块扔掉】
        # 原来的理由是：接地点出画面，只能靠顶边反解距离，而反解要外参。
        # 但手持根本不报距离 —— 为了一个不输出的量，把**物块本身**丢了，
        # 这就是你说的"物块太近也会标不出来"。手持时照常标点，只是把
        # 关键点标在看得见的最下沿，并注明"底边出画面"。
        if bottom_cut and by <= EDGE_PX:
            _g[2] += 1
            continue        # 上下两边都被切光了，这块无从下手
        # 【尺寸下限：被切的那一边不查】
        # 左右被切时量到的宽是**下界**，拿它去比最小宽度会误杀真物块
        # （"只露出一部分"那条回归测试就卡在这里）；上下同理。
        _hc = (bx <= EDGE_PX or bx + bw >= W - EDGE_PX)
        _vc = (by <= EDGE_PX or bottom_cut)
        _ms = HH_MIN_SIDE if HANDHELD else MIN_SIDE
        _mp = HH_PIX_MIN if HANDHELD else PIX_MIN
        _rx = edge_relax(bx + bw / 2.0, by + bh / 2.0)
        if npx < _mp * _rx:
            _g[2] += 1
            continue
        if (not _hc and bw < _ms) or (not _vc and bh < _ms):
            _g[2] += 1
            continue
        ar = float(bw) / float(max(1, bh))
        dens = float(npx) / float(max(1, bw * bh))
        # 【小色块的长宽比和密实度本来就不准，闸门要跟着放宽】
        # 一个 5x4 px 的блок，量化误差就占 20%，拿正常门限去卡它必然误杀。
        # 远处的物块就是这么被漏掉的。按像素数分档放宽，而不是一刀切。
        # 【预筛的长宽比上界必须放到 AR_HI * SPLIT_MAX】
        # 这一条是回归测试当场抓到的：闸门提前之后，**挨在一起的 3 个物块**
        # 并成一个长条，长宽比约 3.0 > AR_HI(2.4)，在预筛就被毙了，
        # 根本走不到拆分那一步 —— 3 个连排的用例全部报 0。
        # 预筛只负责"明显不可能是物块（哪怕是一排）"，严格的长宽比留给
        # 拆分之后的 _mk 去卡。
        if npx < SMALL_PX:
            lo, hi_ar, dmin = AR_MIN * 0.7, AR_HI * SPLIT_MAX * 1.4, DENS_MIN * 0.75
        else:
            lo, hi_ar, dmin = AR_MIN, AR_HI * SPLIT_MAX, DENS_MIN
        # 【被画面切掉一半的物块，长宽比这一关必须按"哪一边被切"来放】
        # 你截图里"只露出一部分的物块没标出关键点"，根子就在这条闸门：
        #   左右被切 -> 量到的**宽偏小** -> 长宽比偏小 -> 撞下界 AR_LO 被毙
        #   上下被切 -> 量到的**高偏小** -> 长宽比偏大 -> 撞上界 AR_HI 被毙
        # 而这两种情况下量到的长宽比都只是**单边的界**，不是真值：
        #   左右被切时真值 >= 量到的 -> 只该查上界，下界无效
        #   上下被切时真值 <= 量到的 -> 只该查下界，上界无效
        # 拿一个只有单边意义的量去做双边判定，等于凭空多毙一半贴边的物块。
        if bx <= EDGE_PX or bx + bw >= W - EDGE_PX:
            lo = 0.0                      # 宽被截了，下界无意义
        if by <= EDGE_PX or bottom_cut:
            hi_ar = 1e9                   # 高被截了，上界无意义
        if dens < dmin * _rx:
            _g[4] += 1
            continue
        if ar < lo or ar > hi_ar:
            _g[3] += 1
            continue
        _g[5] += 1
        plaus.append((npx, b, bx, by, bw, bh, bottom_cut))
    try:
        plaus.sort(key=lambda q: -q[0])
    except Exception:
        pass
    plaus = plaus[:MAX_CAND]

    for npx, b, bx, by, bw, bh, bottom_cut in plaus:
        # 闸门②：贴边 —— 这一条我之前做过头了，你指出来是对的
        # 【原来】只要碰到画面任何一条边就整块丢掉 -> 靠边的物块**根本不标**。
        # 【问题】丢掉的信息量太大了：车要知道"边上还有一个"，哪怕距离没那么准。
        # 【现在】按被裁的是哪条边分开处理：
        #   碰到**底边**   -> 接地点根本不在画面里，这时候距离无从谈起，必须丢
        #   碰到**顶边**   -> 只是顶上被切，接地点和宽度都完好，正常收
        #   碰到**左/右边** -> 接地行仍然可信（底边完整），但宽度被截、
        #                     横向中心也偏了 -> **照常标关键点**，但打上
        #                     edge 标记：画面画成橙色、不参与标定、
        #                     串口标注"靠边"。信息保留，可信度如实标出来。
        edge = (bx <= EDGE_PX or bx + bw >= W - EDGE_PX)

        # ---- 挨在一起的拆开 ----
        # 【两条判据，都不需要标定；细节和实测数字见文件开头 SPLIT_AR_HARD 那段】
        #   ① 宽/高 —— 单个物块有几何硬上界（圆柱 1.00、方块 1.414）
        #   ② 侧影凹口 —— 单个凸物体的侧影是凸的，两个挨着的接缝处会塌一块
        # ② 是主力，① 兜底；两条都不用知道俯角和高度，手持/装车都成立。
        k = 1
        ar_blob = float(bw) / float(max(1, bh))
        ar_hard = SPLIT_AR_HARD.get(shape, 1.45)
        ar_soft = SPLIT_AR_SOFT.get(shape, 1.25)
        nlist = []
        _bands = None            # 没扫过竖带就是 None，下面 split_cuts 自己会扫
        # 【上下贴边时"高"不是物块的高，宽/高这条判据失效】
        v_clip = (by <= EDGE_PX) or bottom_cut
        _scan = (bw >= SPLIT_MIN_W and bh >= SPLIT_MIN_H
                 and (v_clip or ar_blob >= ar_soft * 0.85))
        if bottom_cut and not HANDHELD:
            _scan = False          # 装车时贴下沿的走顶边兜底那条路，不拆
        if _scan:
            # 只有"看着可能是并排"的框才去扫竖带 —— 这一步要花 nb 次
            # 小 ROI 的 find_blobs，不能每个色块都做。
            nb = min(SPLIT_BINS, max(6, bw))
            _bands = col_bands(img, th, bx, by, bw, bh, nb)
            _gap = max(2, int(0.6 * (bw / 2.0) / max(1.0, float(bw) / nb)))
            nlist = notch_list(_bands, bh, _gap)
            nd = nlist[0][0] if nlist else 0.0
            strong = nd >= max(NOTCH_S_PX, NOTCH_S_K * bh)
            weak = nd >= max(NOTCH_W_PX, NOTCH_W_K * bh)
            n_strong = 0
            for d, _i in nlist:
                if d >= max(NOTCH_S_PX, NOTCH_S_K * bh):
                    n_strong += 1
            ar_ok = not v_clip          # 上下被切时不看宽/高，只认凹口
            if strong or (ar_ok and (ar_blob >= ar_hard
                                     or (ar_blob >= ar_soft and weak))):
                # 几个？凹口数 +1 和 宽/高 四舍五入，取大的那个。
                # （仰角大的时候三个并排的宽/高才 2.1，光看宽/高会少数一个；
                #   反过来严丝合缝时一个凹口都没有，光看凹口也会少数。）
                k_ar = int(ar_blob + 0.5) if (ar_ok and ar_blob >= 1.5) else 2
                k = min(SPLIT_MAX, max(2, n_strong + 1, k_ar))
        if k > 1:
            cuts = split_cuts(img, th, bx, by, bw, bh, k,
                              bands=_bands, notches=nlist if nlist else None)
            edges = [bx] + list(cuts) + [bx + bw - 1]
            pieces = []
            for i in range(len(edges) - 1):
                x0 = edges[i] if i == 0 else edges[i] + 1
                sb = sub_box(img, th, x0, edges[i + 1], by, bh)
                if sb is None:
                    continue
                pieces.append(sb)
            # 【拆完还太宽的，继续拆 —— "几个"这个数不能只算一次】
            # 并排 n 个的宽/高是 n/(cos e + sin e)，仰角大时会被压缩：
            # 三个并排实测只有 2.12~2.29，四舍五入成 2，于是只拆一刀，
            # 剩下那块宽/高 1.56 —— 它既通不过"单个物块"的上界，
            # 又不会再被拆，最后整块被丢掉，三个连排只报出 1 个。
            # 正确的不变量是：**每一块都要像一个物块**。所以改成迭代：
            # 谁还超过单个物块的宽/高上界，谁就再挨一刀，直到都合格或到上限。
            _ms2 = HH_MIN_SIDE if HANDHELD else MIN_SIDE
            todo = pieces
            pieces = []
            _guard = 0
            while todo and _guard < 2 * SPLIT_MAX:
                _guard += 1
                sb = todo[0]
                todo = todo[1:]
                par = float(sb[2]) / float(max(1, sb[3]))
                if (par > ar_hard and sb[2] >= 2 * _ms2
                        and len(pieces) + len(todo) + 2 <= SPLIT_MAX):
                    c2 = split_cuts(img, th, sb[0], sb[1], sb[2], sb[3], 2)
                    e2 = [sb[0]] + list(c2) + [sb[0] + sb[2] - 1]
                    sub = []
                    for i in range(len(e2) - 1):
                        x0 = e2[i] if i == 0 else e2[i] + 1
                        q = sub_box(img, th, x0, e2[i + 1], sb[1], sb[3])
                        if q is not None:
                            sub.append(q)
                    if len(sub) >= 2:
                        todo = sub + todo
                        continue
                pieces.append(sb)
            # 【拆完再验一次每一块的宽/高】
            # 这一道只能挡住"切得离谱"（切出一条几像素宽的碎片）那类错，
            # **挡不住"等分一个长方块"** —— 等分出来的两半宽/高永远在 1 附近，
            # 看起来完全合理。所以真正防误拆的是上面的凹口判据，
            # 这一道只是收尾。说清楚免得以后又指望它。
            # 通不过的块数超过一半，就承认拆错了、按一个整体处理。
            good_pieces = 0
            for sb in pieces:
                par = float(sb[2]) / float(max(1, sb[3]))
                if PIECE_AR_LO <= par <= PIECE_AR_HI:
                    good_pieces += 1
            # 【拆出来的几块必须"像一排同样的物块"】
            # 并排摆在桌上的同种物块：高度差不多、接地行也差不多。
            # 而"一个物块被光照啃碎、再被 merge 粘起来"拆出来的碎块，
            # 高度会差好几倍 —— 实测那张图里一个黄圆柱被拆成
            # 29x53 / 13x13 / 10x11，高度比 4.8 倍，一眼就不是一排物块。
            # ⚠ 【空列表会炸】pieces 有可能是空的：拆完之后每一块都被 sub_box
            # 按当前模式的像素门限毙掉，就一块都不剩。旧代码只给 _hs 加了
            # "if _hs else 1"，却漏了下面那行的 max(_bt)/min(_bt) ——
            # 空序列直接 ValueError，在板子上就是整个程序当场挂掉。
            # 2026-08-22 用严闸门跑随机杂波时当场炸出来。整段挪进 >=2 的分支里。
            _same = False
            if len(pieces) >= 2:
                _hs = [sb[3] for sb in pieces]
                _bt = [sb[1] + sb[3] for sb in pieces]
                _hmax, _hmin = max(_hs), min(_hs)
                _same = (_hmax <= 2.0 * max(1, _hmin)
                         and (max(_bt) - min(_bt)) <= 0.6 * _hmax)
            if len(pieces) >= 2 and good_pieces * 2 >= len(pieces) and _same:
                for _pi in range(len(pieces)):
                    sb = pieces[_pi]
                    c = _mk(img, th, kind, size_m, sb[0], sb[1], sb[2],
                            sb[3], sb[4], len(pieces), edge, bottom_cut, shape)
                    if c is not None:
                        c[1]["split_i"] = _pi      # 这是拆出来的第几块
                        out.append(c)
                continue
            # 验证没过：撤销拆分，当成一个整体往下走
            k = 1

        c = _mk(img, th, kind, size_m, bx, by, bw, bh, npx, 1, edge,
                bottom_cut, shape)
        if c is not None:
            out.append(c)
    out.sort(key=lambda q: -q[0])
    return out


def _mk(img, th, kind, size_m, bx, by, bw, bh, npx, split_of, edge=False,
        bottom_cut=False, shape="cyl"):
    """由一个（可能是拆出来的）外接框造一条候选。不画图。

    输出的关键点 = **外接框底边中点**，不是接地线子色块的中点 ——
    底边那几行阴影最重、掩膜最残缺，用它定横向中心会跟着抖。
    """
    ar = float(bw) / float(max(1, bh))
    dens = float(npx) / float(max(1, bw * bh))
    # 【长宽比闸门：上界按形状（几何硬上界），下界两种形状都是 1/√2】
    # 被画面切到的那一边，量到的长宽比只剩单边意义：
    #   左右被切 -> 宽是下界 -> 量到的偏小 -> **只查上界**
    #   上下被切 -> 高是下界 -> 量到的偏大 -> **只查下界**
    # 早先这里写成"底边被切就整个不查长宽比"，等于给地面碎片开了后门，
    # 实测那些 5x21(0.24)、9x23(0.39) 的假目标就是从那儿进来的。
    _lo_ok = not (bx <= EDGE_PX or bx + bw >= W - EDGE_PX)
    _hi_ok = not (bottom_cut or by <= EDGE_PX)
    # 尺寸下限这里要再查一遍：预筛只看整块，拆出来的碎块可能只有几像素。
    _ms = HH_MIN_SIDE if HANDHELD else MIN_SIDE
    if (_lo_ok and bw < _ms) or (_hi_ok and bh < _ms):
        return None
    _q = 1.0 + 1.5 / max(4.0, float(min(bw, bh)))     # 小色块的量化余量
    _dmin = DENS_MIN * (0.75 if (bottom_cut or npx < SMALL_PX) else 1.0)
    if dens < _dmin * edge_relax(bx + bw / 2.0, by + bh / 2.0):
        return None
    if ((_lo_ok and ar < AR_MIN / _q)
            or (_hi_ok and ar > SPLIT_AR_HARD.get(shape, AR_HI) * _q)):
        return None

    if bottom_cut:
        # 接地点已经不在画面里了。不去反解它（那要俯角和高度），
        # 关键点就标在**看得见的最下沿**，并一路带着 bottom_cut 标记，
        # 让用的人知道这个点不是真正的接地点。
        v_b = by + bh - 1
        u_l, u_r = bx, bx + bw - 1
    else:
        u_l, u_r, v_b = ground_line(img, th, bx, by, bw, bh)
        # 地平线闸门：地平线以上不可能是地上的物块。
        # 手持时俯角未知，这条闸门没有意义，关掉。
        if not HANDHELD and v_b <= V_HORIZON + HORIZON_MARGIN:
            return None
    u_c = bx + bw / 2.0
    # 【方位角：这一项是准的】只用像素列和焦距，不需要任何角度已知量。
    # 实测误差中位 0.00 度、95% 分位 0.14 度 —— 几乎只由像素量化决定。
    # 右为正，和画面看到的一致。
    bear = math.degrees(math.atan((u_c - CX) / F_PX))
    # 【距离：这一项很粗，用的人必须知道】按已知尺寸估，见 SIZE_K 那段。
    # 只有"整块、没被拆、没贴边"的框才敢报 —— 拆出来的碎块和被裁的框，
    # 视尺寸本身就不可测（实测同一对圆柱视宽在 16 和 22 px 之间来回跳）。
    dist = -1.0
    if split_of <= 1 and not edge and not bottom_cut:
        _d = float(min(bw, bh))
        if _d >= 4.0:
            dist = size_m * F_PX * SIZE_K.get(shape, 1.2) / _d
    # 分数只用来排序（候选封顶时留大的）。越大 = 越近 = 越该先处理。
    score = math.log(max(2.0, float(npx)))
    base_cut = 1.0 - float(u_r - u_l + 1) / float(max(1, bw))
    return (score, {
        "bear": bear, "dist": dist,
        "kind": kind, "bx": bx, "by": by, "bw": bw, "bh": bh,
        "npx": npx, "dens": dens, "ar": ar,
        "u_l": u_l, "u_r": u_r, "v_b": v_b, "u_c": u_c,
        "w_px": bw,
        "cx": bx + bw // 2, "cy": by + bh // 2,
        "base_cut": base_cut, "split": split_of, "edge": edge,
        "top_mode": bottom_cut,
    })


def draw_target(img, c, color, main=True):
    """画一个候选。main=True 是确认的目标（大绿十字），False 只画淡框。"""
    if not main:
        drect(img, c["bx"], c["by"], c["bw"], c["bh"], (90, 90, 90), 1)
        dcross(img, c["u_c"], c["v_b"], (0, 160, 0), 4, 1)
        return
    drect(img, c["bx"], c["by"], c["bw"], c["bh"], COL_BOX, 1)
    dline(img, c["u_l"], c["v_b"], c["u_r"], c["v_b"], color, 1)
    dcross(img, c["u_l"], c["v_b"], COL_END, 3, 1)
    dcross(img, c["u_r"], c["v_b"], COL_END, 3, 1)
    dcircle(img, c["cx"], c["cy"], 3, (255, 0, 255), 1)   # 质心，仅作对比
    dcross(img, c.get("u_s", c["u_c"]), c.get("v_s", c["v_b"]), COL_KEY, 10, 2)
    dcross(img, c["u_c"], c["v_b"], (200, 0, 200), 3, 1)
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
