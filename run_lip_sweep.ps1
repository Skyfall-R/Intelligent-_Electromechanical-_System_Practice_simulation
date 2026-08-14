# 前铲前缘高度扫描：同一套控制器、同一个物块，只改前缘离地高度，
# 看物块最后能收到多深。判据是 stow_gap_mm —— 物块前脸离闸门线还差多少毫米，
# <=0 才算真正收纳好（叶片能落下来当闸门）。
#
#   .\run_lip_sweep.ps1                  # 默认扫 1.5 / 2.5 / 3.5 / 4.5 / 5.5 mm
#   .\run_lip_sweep.ps1 -Lips 1.5,5.5    # 只比两个
param(
  [double[]]$Lips = @(1.5, 2.5, 3.5, 4.5, 5.5),
  [int]$TimeoutSec = 120
)
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $root
$rows = @()
foreach ($lip in $Lips) {
  $tag = "lip{0:00}" -f ($lip * 10)
  python set_scoop_lip.py $lip | Out-Null
  foreach ($m in @("pickup_probe", "pickup_probe_yellow")) {
    $kind = if ($m -eq "pickup_probe") { "red" } else { "yellow" }
    & "$root\run_headless.ps1" -Mode $m -Tag "${tag}_$kind" -TimeoutSec $TimeoutSec | Out-Null
    $log = Join-Path $root "results\headless\${tag}_$kind.log"
    $line = (Select-String -Path $log -Pattern "PICKUP_PROBE" | Select-Object -First 1).Line
    if (-not $line) { $line = "(没跑出结果，看 $log)" }
    $rows += [pscustomobject]@{ lip_mm = $lip; kind = $kind; result = $line }
  }
}
""
"==== 前铲前缘高度扫描 ===="
foreach ($r in $rows) {
  $gap = if ($r.result -match "stow_gap_mm=(-?[0-9.]+)") { [double]$Matches[1] } else { $null }
  $stow = if ($r.result -match "stowed_at_s=([0-9.]+)") { $Matches[1] + " s" } else { "未收纳" }
  $verdict = if ($gap -ne $null -and $gap -le 0) { "OK  " } else { "差   " }
  "{0,5} mm  {1,-7} {2} 收纳={3,-8} 距闸门线 {4,6} mm" -f $r.lip_mm, $r.kind, $verdict, $stow, $gap
}
""
"注：前缘 <= 4.3 mm 时碰撞体前下角低于目标区 4 mm 台面，卸货时开不上台面。"
"    这两条约束是对冲的，要你们在 CAD 上定；扫描只负责给出代价有多大。"
