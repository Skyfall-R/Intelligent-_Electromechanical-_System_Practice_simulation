# 物块收集任务二维路线算法测试平台

这是独立新增的实验工程。上级目录中的 SolidWorks 模型、课件、报告、固件和视觉
代码没有被修改。

## 这里测试的“循迹”是什么

不是沿黑线走。完整任务链是：

1. 从目标区外的安全出发位开始；
2. 在物块坐标起初未知时覆盖搜索场地；
3. 相机逐步发现红色方块和黄色圆柱；
4. 路线算法决定何时中断搜索、先收哪个；
5. 车头 90 mm 窄入口对准后才能算收集；
6. 装满后斜向返回左下角目标区卸料；
7. 离开目标区继续任务，直到全部物块完成或超时。

## 二维车模保留了什么

参数以 `../新构型数值表.md` 为准：车长 379 mm、车宽 340 mm、轮距 310 mm、
轴距 110 mm、进料口 90 mm、相机前移 121 mm、高 243 mm、俯角 35°。仿真中的
车辆碰撞体是379×340 mm可旋转矩形，不是无尺寸质点；四个轮胎在俯视图中按
65×30 mm矩形表示。收集判据使用车头窄入口，不是“车中心经过物块”。

未收集物块是实体障碍：局部A*会用车体外接范围绕开它们；如果车身、车轮、侧面
或后部仍接触物块，平台记录 `non_intake_contact` 并判失败。只有物块完整进入车头
亮绿色90 mm捕获区才会消失。回放运动被拆成“原地转向→航向固定直行”，禁止一边
改变航向一边横向漂移。

Webots 车模用白色车体、四个黑色车轮、绿色入口导轨、蓝色拨轮和紫色相机桅杆
表示当前结构。Webots 层是四轮滑移转向多体模型：车体只由四个轮电机驱动，物块
有质量和碰撞体，低速限矩拨轮会先把物块真实扫入；只有物块完整进入绿色入口后才
计为收集。二维平台仍只用于路线算法比较，不能代替 Webots 的接触物理结果。

详细来源和边界见 `平台参数与假设.md`。

## 最简单的使用方法

双击：

- `启动Webots演示.bat`：用 `D:\Webots` 打开可视化演示；
- `运行算法对比.bat`：用 100 个相同随机场景比较全部算法。
无头（不开窗口、fast 模式）跑物理层，日志写到 `results/headless/`：

```powershell
.\run_probes.ps1                                     # 全套物理体检 + 汇总
.\run_headless.ps1 -Mode pickup_probe                # 单项体检
.\run_headless.ps1 -Mode route -Algorithm adaptive_batch -Seed 3
python check_intake_geometry.py                       # 进料几何自检，不用开 Webots
```

`run_headless.ps1` 通过环境变量 `ROUTE_ARGS` 覆盖世界文件里的 `controllerArgs`，
换算法、换 seed、换体检项目都不必改 `.wbt`。它不自带超时，卡住时用
`Get-Process webots,webots-bin | Stop-Process -Force` 收尾。

打开 Webots 后点击上方三角形运行按钮即可。世界默认是正式 `route` 模式和
`adaptive_batch` 策略（seed=0、10 块、容量 4、行距 1.0 m）。物块越过仓口后仍以
带质量和碰撞体的实体留在 90 mm 收纳仓中；卸料时后推板沿车身前后方向推出物块。
绿色窄框只是仓口光电计数线，不会删除、吸附或瞬移物块。

也可以在本目录的 PowerShell 中运行：

```powershell
# 查看已有算法
python platform_cli.py list

# 运行一局并生成 results/latest_route.svg
python platform_cli.py single --algorithm sweep_then_2opt --seed 0

# 同场景批量比较
python platform_cli.py batch --algorithm all --seeds 200

# 扫描行距，寻找时间与成功率折中
python platform_cli.py sensitivity --row-pitches 0.6,0.7,0.8,0.9,1.0 --seeds 200
```

常用可调项：

- `--targets 10`：物块总数；
- `--capacity 4`：容量；
- `--row-pitch 0.8`：覆盖行距，单位 m；
- `--sensor-range 1.1`：可靠识别距离；
- `--detection-probability 1.0`：可见时单次检出概率；
- `--target-wall-clearance 0.26`：标称物块离墙安全带；设为 `0.035` 做贴墙压力测试；
- `--time-limit 600`：技术挑战赛限时，单位 s。

## 怎样加入一个新算法

在 `algorithms/` 新建一个 `.py` 文件，照着 `score_first.py` 或该目录的 README 写。
用 `@register_algorithm("算法名")` 注册后，`list`、`single`、`batch` 和 Webots
控制器都能加载它，不需要改仿真内核。

普通算法只能依据 `session.known_targets()` 做决定。`session.targets` 和
`session.remaining` 是仿真真值，读取它们相当于提前知道全部物块坐标，只允许
`oracle_2opt` 这种理想下界使用。

## 当前算法

- `online_nearest`：一发现目标便中断搜索，收最近目标；
- `row_end_greedy`：走完当前覆盖行，再按最近邻收集；
- `sweep_then_2opt`：先完整覆盖，再做最近邻加 2-opt；
- `adaptive_batch`：每行结束批量收集已发现目标，满仓即卸料且不空驶回旧行端点（当前默认）；
- `hybrid_2opt`：行末分批进行 2-opt；
- `score_first`：示例插件，优先收 3 分红块；
- `oracle_2opt`：开局知道全部真值，只作为不可部署下界。

## 已完成的验证

- 前入口物理守门、车体绕障和非漂移动作共7条自动化契约测试通过；
- Webots R2025a 当前 seed=0 全路线已观察到 `10/10` 实体入仓，仿真约 335 s；
  底盘探针通过（车高峰峰值约 6.4 µm、横漂近零、四轮角位移一致）。卸料落点仍需
  结合目标区边界逐物块检查，不能把“推过车头开口”直接等同于竞赛成功。
- 修正后的20 seeds冒烟测试中，全知下界20/20完成；其余算法18/20完成。两个失败
  场景被保守的整车外接圆膨胀判为不可通行，平台现在会报告失败，不再允许穿物块
  来伪造100%完成率。

结果保存在 `results/`。每一局保留 seed，任何失败都能原样复现。

## 结论边界

二维平台适合比较“搜索覆盖与收集访问顺序”；Webots 层用于验证轮式运动和收集
接触，但仍不能替代：

- 实车轮胎参数辨识和各轮编码器 PID；
- 编码器/IMU 漂移与碰壁重定位；
- OpenMV 实际漏检、误检和测距误差；
- 柔性拨片的真实材料参数（当前扭簧 0.02 N·m/rad、拨轮扭矩 0.12 N·m 是仿真调出来的）；
- 角落 ToF/颜色传感器对接与真实卸料散布。

这些应作为后续逐层加入的扰动模型，不能把当前理想二维结果直接当成实车成绩。
