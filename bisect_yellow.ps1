# 黄柱回归二分：把 08-14 相对 08-13 改过的、且 DRIVE_OPEN_LOOP 关不掉的
# 每一个量单独还原成旧值，跑黄柱 4 姿态，看哪个能把 gap 从 +5.x 拉回 −5.x。
#
#   .\bisect_yellow.ps1
#
# 结果逐条写入 results\bisect_yellow.txt（跑到哪写到哪，中断不丢数据）。
# 全程约 25~35 分钟，无人值守。
#
# 【已经排掉的，不要再测】（都做过 4 姿态对照，gap 全是 +5.2~5.9）：
#   拨板形状 V形中空 / 实心整板
#   DRIVE_OPEN_LOOP=1（前馈 + 陀螺闭环全关）
#   收纳段位移上限 + 无进展就停（STOW_ADV_MAX / STOW_STALL_S）
#   舵机起扫到位判据（SERVO_ARM_TOL）
#   地面摩擦 0.45 / 0.55 / 0.70
#   前铲倾角（前缘 5.5 / 7.2 / 8.5 / 10.0 mm）
#   起扫时机 158 / 166 / 172 / 178 mm
#
# 【基准】08-13 23:00 rv_yel.log: passed=1, gap=-5.1mm,
#         entered=4.524s, stowed=9.576s, 车只走了 116 mm, final_local=(0.1274,-0.0066)
# 【现状】08-14: passed=0, gap=+5.8mm,
#         entered=5.316s, stowed=None, 车走了 729 mm, final_local=(0.1383,+0.0012)
# 关键差异：物块最终位置差 11 mm；今天入场晚 0.8 s、车多走 613 mm。
# 说明问题在【接近过程】，不在机构。

$ErrorActionPreference = 'Continue'
$root  = $PSScriptRoot
$out   = Join-Path $root 'results\bisect_yellow.txt'
$poses = @(@(0,0), @(18,0), @(-18,25), @(10,45))

# 每一项 = @(说明, 环境变量名, 旧值)
# 这些常量必须先在 route_supervisor.py 里做成 os.environ.get 才能生效；
# 没做的会跑出和基线一样的结果 —— 那本身就是"这一项没被测到"的信号，
# 不要当成"这一项无关"。
$cases = @(
  @('对照组（什么都不改）',        $null,               $null),
  @('前进上限还原 0.50->0.45',     'MAX_LIN',           '0.45'),
  @('偏航上限还原 1.20->0.60',     'MAX_ANG',           '0.60'),
  @('横移上限还原 0.235->0.40',    'STRAFE_CAP',        '0.40'),
  @('全向总速闸口关掉',            'HOLO_CAP',          '99'),
  @('边界保护关掉',                'BOUNDARY_OFF',      '1'),
  @('进料偏航增益还原 +1.5->-1.5', 'INTAKE_YAW_GAIN',   '-1.5'),
  @('推土上限还原 0.25->0.35',     'BULLDOZE_LIMIT',    '0.35'),
  @('堵转等待还原 0.30->0.45s',    'STALL_WAIT_S',      '0.45'),
  @('堵转等待放到 0.80s',          'STALL_WAIT_S',      '0.80')
)

function Log($s) { Write-Output $s; Add-Content -LiteralPath $out -Value $s -Encoding UTF8 }

Log ""
Log "============ $(Get-Date -Format 'MM-dd HH:mm') 黄柱回归二分 ============"
Log "目标：找回 gap = -5.1mm（08-13 rv_yel）。现状 gap = +5.8mm。"

foreach ($c in $cases) {
    if ($c[1]) { Set-Item -Path "Env:$($c[1])" -Value $c[2] }
    $ok = 0; $g = @()
    for ($i = 0; $i -lt 4; $i++) {
        $env:PROBE_LATERAL_MM = "$($poses[$i][0])"
        $env:PROBE_YAW_DEG    = "$($poses[$i][1])"
        $tag = "bis_$($c[1])_$i" -replace '[^A-Za-z0-9_]', ''
        & (Join-Path $root 'run_headless.ps1') -Mode pickup_probe_yellow -Tag $tag -TimeoutSec 95 | Out-Null
        $log = Join-Path $root "results\headless\$tag.log"
        $l = if (Test-Path $log) { (Get-Content $log -Encoding UTF8 | Select-String 'PICKUP_PROBE').Line } else { '' }
        if ($l -match 'passed=1') { $ok++ }
        if ($l -match 'stow_gap_mm=(-?[0-9.]+)') { $g += $Matches[1] }
    }
    if ($c[1]) { Remove-Item "Env:$($c[1])" -ErrorAction SilentlyContinue }
    $hit = if ($ok -gt 0) { '   <<<<<< 找到了' } else { '' }
    Log ("  {0,-28} {1}/4   gap = {2} mm{3}" -f $c[0], $ok, ($g -join ', '), $hit)
}
Remove-Item Env:PROBE_LATERAL_MM, Env:PROBE_YAW_DEG -ErrorAction SilentlyContinue
Log "============ $(Get-Date -Format 'HH:mm') 结束 ============"
Log "若全部 0/4：说明回归不在这批常量里，下一步查 platform2d/core.py 的"
Log "接近位姿计算（_collection_pose），以及 run_pickup_probe 自身的初始条件。"
