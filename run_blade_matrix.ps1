# 拨板方案完整测试矩阵。结果逐条追加到 results\blade_matrix.txt，
# 跑到哪写到哪 —— 这样中途被打断也不会丢数据，也能随时看进度。
#
#   .\run_blade_matrix.ps1
#
# 每个方案都跑：整局 3 / 6 / 10 物块 + 红块 4 姿态 + 黄柱 4 姿态。
# 只跑一次整局就下结论是不行的：物块位置随种子变，单局成败噪声很大。

$ErrorActionPreference = 'Continue'
$root = $PSScriptRoot
$out  = Join-Path $root 'results\blade_matrix.txt'
$poses = @(@(0,0), @(18,0), @(-18,25), @(10,45))

function Log($s) {
    Write-Output $s
    Add-Content -LiteralPath $out -Value $s -Encoding UTF8
}

function RouteRun($tag, $targets) {
    & (Join-Path $root 'run_headless.ps1') -Mode route -Capacity 999 -RowPitch 0.8 `
        -Targets $targets -Tag $tag -TimeoutSec 200 | Out-Null
    $log = Join-Path $root "results\headless\$tag.log"
    if (-not (Test-Path $log)) { return "  $targets 物块整局: 没产生日志" }
    $l  = Get-Content $log -Encoding UTF8
    $st = @($l | Select-String 'STOW_TIMEOUT').Count
    $ab = @($l | Select-String 'TARGET_ABANDONED').Count
    $r  = ($l | Select-String 'PHYSICS_RESULT|PHYSICS_FAILURE').Line
    if (-not $r) { $r = '(无结果行，可能被看门狗杀掉)' }
    return "  $targets 物块整局: 卡料=$st 放弃=$ab | $r"
}

function ProbeRun($tag, $mode) {
    $ok = 0; $gaps = @()
    for ($i = 0; $i -lt $poses.Count; $i++) {
        $env:PROBE_LATERAL_MM = "$($poses[$i][0])"
        $env:PROBE_YAW_DEG    = "$($poses[$i][1])"
        & (Join-Path $root 'run_headless.ps1') -Mode $mode -Tag "${tag}_$i" -TimeoutSec 110 | Out-Null
        $log = Join-Path $root "results\headless\${tag}_$i.log"
        $line = if (Test-Path $log) { (Get-Content $log -Encoding UTF8 | Select-String 'PICKUP_PROBE').Line } else { '' }
        if ($line -match 'passed=1') { $ok++ }
        if ($line -match 'stow_gap_mm=(-?[0-9.]+)') { $gaps += $Matches[1] }
    }
    Remove-Item Env:PROBE_LATERAL_MM, Env:PROBE_YAW_DEG -ErrorAction SilentlyContinue
    return "  $mode : $ok/4 通过，gap = $($gaps -join ', ') mm"
}

Log ""
Log "==================== $(Get-Date -Format 'HH:mm:ss') 开始 ===================="
Log "方案：实心整板 140mm + 扭簧柔性铰链（只改形状，刚度不动）"
Log (RouteRun 'bm_t3'  3)
Log (RouteRun 'bm_t6'  6)
Log (RouteRun 'bm_t10' 10)
Log (ProbeRun 'bm_red' 'pickup_probe')
Log (ProbeRun 'bm_yel' 'pickup_probe_yellow')
Log "==================== $(Get-Date -Format 'HH:mm:ss') 结束 ===================="
