# 无头运行 Webots，日志写到 results\headless\<Tag>.log（UTF-8）。
# 用法：
#   .\run_headless.ps1 -Mode probe -Blocks 0      # 【先跑这个】开环探针：只测"指令 vs 真实运动"
#   .\run_headless.ps1 -Mode rig                  # 机构工装
#   .\run_headless.ps1 -Mode drivecal             # 底盘标定（要底盘先能走）
#   .\run_headless.ps1 -Mode rig -Scenario random -Blocks 6 -Seed 3
#
# ⚠ 相机：--no-rendering 下 Camera 可能拿不到图。要验证视觉那一路请去掉 -Headless
#    （开窗口跑），或者用 启动Webots演示.bat。rig / drivecal 不用相机，无所谓。
param(
    [string]$Mode     = "auto",      # auto | probe | patrol | rig | drivecal
    [string]$Scenario = "random",    # random（10 个随机投放）| rig（车头前定点摆料）
    [int]$Blocks      = 10,
    [int]$Cycles      = 10,
    [int]$Seed        = 1,
    [double]$BudgetS  = 600,      # 技术挑战赛就是 10 min，不许更短
    [string]$Tag      = "",
    [int]$TimeoutSec  = 3600,        # 墙钟看门狗，【只防进程挂死】，不是收局手段。
                                 # 仿真 600 s 在慢机器上可能跑十几分钟墙钟，别拿它当闸口。
    [switch]$Headless
)

$ErrorActionPreference = 'Continue'
$webots = 'D:\Webots\msys64\mingw64\bin\webots.exe'
$world  = Join-Path $PSScriptRoot 'worlds\collection_route_study.wbt'
$outDir = Join-Path $PSScriptRoot 'results\headless'
New-Item -ItemType Directory -Force -Path $outDir | Out-Null
if ([string]::IsNullOrEmpty($Tag)) { $Tag = "${Mode}_${Scenario}_s${Seed}" }
$log = "$outDir\$($Tag).log"
Remove-Item -LiteralPath $log -ErrorAction SilentlyContinue

# 先跑一次生成器：世界文件是 car_params.py 的产物，跑之前必须是最新的。
# 「我以为改了、其实没改」这个坑本工程踩过三次，这一行就是防它的。
Push-Location $PSScriptRoot
# 先 import 冒烟测试。语法对但一 import 就炸（作用域、拼错的常量）的错误，
# 会让整局 600 s 全部白跑 —— 2026-08-17 就这么废掉一次。这一步只要几百毫秒。
python tests\test_import.py
if ($LASTEXITCODE -ne 0) {
    Write-Output "!! 控制器 import 就失败了，先修好再跑，别浪费一整局。"
    Pop-Location
    exit 1
}
python build_world.py
Pop-Location

$env:MODE      = $Mode
$env:SCENARIO  = $Scenario
$env:N_BLOCKS  = "$Blocks"
$env:N_CYCLES  = "$Cycles"
$env:SEED      = "$Seed"
$env:BUDGET_S  = $BudgetS.ToString([System.Globalization.CultureInfo]::InvariantCulture)

Remove-Item -LiteralPath (Join-Path $PSScriptRoot 'results\route_progress.txt') -ErrorAction SilentlyContinue
$sw = [System.Diagnostics.Stopwatch]::StartNew()
if ($TimeoutSec -gt 0) {
    Start-Job -ScriptBlock {
        param($sec)
        Start-Sleep -Seconds $sec
        Get-Process webots, webots-bin -ErrorAction SilentlyContinue | Stop-Process -Force
    } -ArgumentList $TimeoutSec | Out-Null
}
# 说明保留自上一版：Start-Process 拿不到 stdout（真正打印的是子进程 webots-bin.exe）；
# 让 cmd 做重定向可以拿到，但本工程路径含中文，cmd 重定向到中文路径会报语法错误。
# 所以用调用操作符 & 收进变量、跑完再落盘。代价是跑完之前看不到日志。
Push-Location 'D:\Webots'
if ($Headless) {
    $out = & $webots --batch --minimize --no-rendering --stdout --stderr --mode=fast $world 2>&1
} else {
    $out = & $webots --batch --stdout --stderr --mode=fast $world 2>&1
}
$exit = $LASTEXITCODE
Pop-Location
$sw.Stop()

@($out) | ForEach-Object { $_.ToString() } | Out-File -LiteralPath $log -Encoding utf8
Get-Job | Remove-Job -Force -ErrorAction SilentlyContinue
$prog = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'results\route_progress.txt') -ErrorAction SilentlyContinue
if ($prog) { Write-Output ("--- 进度 ---`n" + ($prog -join "`n")) }
Write-Output "=== RUN $Tag exit=$exit wall=$([math]::Round($sw.Elapsed.TotalSeconds,1))s lines=$(@($out).Count) ==="
Write-Output "日志：$log"
