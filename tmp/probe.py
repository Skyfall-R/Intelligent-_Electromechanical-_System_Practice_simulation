# ==================================================================== 开环探针
class Probe:
    """只回答一个问题：**指令让车往哪走，车实际往哪走。**

    为什么要单独做这个模式：上一轮的排查全是隔着好几层看的 —— 视觉、EKF、
    状态机、速度环、麦轮摩擦叠在一起，底下哪一层坏了都表现成"车不动"。
    这个模式把上面几层全关掉：不用相机、不用 EKF、不做布场、不闭速度环，
    直接开环发指令，真值由裁判写 results/truth.csv，事后用 analyze_probe.py 对。

    两组测试：
      A. 整车六个基本动作（前后 / 左右横移 / 左右自转）—— 看逆解方向对不对；
      B. 单轮八段（四个轮 x 正反）—— 每次只驱动一个轮，车被推的方向
         就是那个轮【高摩擦方向 n】的方向。这一条直接量出 frictionRotation
         该给多少，不用再推公式、不用再猜符号。
    """
    DUR, GAP = 2.0, 1.2
    D1 = 0.55                       # 单轮测试的占空比
    SEGS = ([("整车 前进 vx+0.15", "drive", (0.15, 0.0, 0.0)),
             ("整车 后退 vx-0.15", "drive", (-0.15, 0.0, 0.0)),
             ("整车 左移 vy+0.15", "drive", (0.0, 0.15, 0.0)),
             ("整车 右移 vy-0.15", "drive", (0.0, -0.15, 0.0)),
             ("整车 左转 wz+0.60", "drive", (0.0, 0.0, 0.60)),
             ("整车 右转 wz-0.60", "drive", (0.0, 0.0, -0.60))]
            + [("单轮 %s %s" % (w, sg), "duty", (w, D1 * (1 if sg == "正" else -1)))
               for w in ("front left", "front right", "rear left", "rear right")
               for sg in ("正", "反")])

    def __init__(self, hal):
        self.h = hal
        self.i = 0
        self.t0 = 0.0
        self.st = "calib"
        self.entered = False
        self.marks = []

    def run(self):
        h, t = self.h, self.h.t
        if self.st == "calib":
            h.brake()
            if t > 2.0:
                self.st, self.t0 = "run", t
                log(t, "开环探针开始：%d 段（每段 %.1f s + %.1f s 停）。"
                       "真值在 results/truth.csv，跑完用 python analyze_probe.py 出结论"
                    % (len(self.SEGS), self.DUR, self.GAP))
            return True
        if self.i >= len(self.SEGS):
            h.brake()
            if not self.entered:
                self.entered = True
                self.st = "done"
                self._dump()
                log(t, "探针跑完。**不退出**，原地待命到整局结束。")
            return True
        name, kind, arg = self.SEGS[self.i]
        el = t - self.t0
        if el < self.DUR:
            if not self.entered:
                self.entered = True
                self.mark_t0 = t
                log(t, "[%02d/%d] %s" % (self.i + 1, len(self.SEGS), name))
            if kind == "drive":
                h.drive(*arg)
            else:
                h.set_wheel_duty({arg[0]: arg[1]})
        elif el < self.DUR + self.GAP:
            if self.entered:
                self.entered = False
                self.marks.append((name, kind, self.mark_t0, t))
                self._dump()
            h.brake()
        else:
            self.i += 1
            self.t0 = t
            self.entered = False
        return True

    def _dump(self):
        try:
            with open(os.path.join(RESULTS, "probe_marks.csv"), "w", encoding="utf-8") as fp:
                fp.write("name,kind,t0,t1\n")
                for n, k, a, b in self.marks:
                    fp.write("%s,%s,%.3f,%.3f\n" % (n, k, a, b))
        except Exception as e:
            log(self.h.t, "写 probe_marks.csv 失败：%s" % e)
