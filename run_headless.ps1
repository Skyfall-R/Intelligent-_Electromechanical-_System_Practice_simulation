# 无头运行 Webots 仿真，日志写到 results/headless/<Tag>.log（UTF-8）。
# 用法：
#   .\run_headless.ps1 -Mode probe
#   .\run_headless.ps1 -Mode route -Algorithm adaptive_batch -Seed 3
# 运行模式：route / probe / pickup_probe / pickup_probe_yellow / rear_probe / side_probe / unload_probe
#
# 本脚本不自带超时：调用方负责超时后 kill。停掉残留进程用
#   Get-Process webots,webots-bin -ErrorAction SilentlyContinue | Stop-Process -Force
param(
    [string]$Mode      = "route",
    [string]$Algorithm = "adaptive_batch",
    [int]$Seed         = 0,
    [int]$Targets      = 10,
    [int]$Capacity     = 1,
    [double]$RowPitch  = 0.8,
    [string]$Tag       = "",
    [int]$TimeoutSec   = 600,       # 墙钟看门狗（秒）。控制器内部还有一层
                                # EPISODE_BUDGET_S 仿真时间闸口，那层会打印原因，
                                # 这层只是兜底防止进程挂死。
    [string]$Diag      = ""         # 传给控制器的诊断开关，见 route_supervisor.py 的 DIAG
)

$ErrorActionPreference = 'Continue'
$webots = 'D:\Webots\msys64\mingw64\bin\webots.exe'
$world  = Join-Path $PSScriptRoot 'worlds\collection_route_study.wbt'
$outDir = Join-Path $PSScriptRoot 'results\headless'
New-Item -ItemType Directory -Force -Path $outDir | Out-Null

if ([string]::IsNullOrEmpty($Tag)) { $Tag = "${Mode}_${Algorithm}_s${Seed}" }
$log    = "$outDir\$($Tag).log"

Remove-Item -LiteralPath $log -ErrorAction SilentlyContinue

$rowPitchText = $RowPitch.ToString([System.Globalization.CultureInfo]::InvariantCulture)
$env:ROUTE_ARGS = "$Algorithm $Seed $Targets $Capacity $rowPitchText $Mode"
$env:DIAG = $Diag
# 仿真时间闸口（秒）。整局跑到这个仿真时间还没结束就主动 fail 并打印原因，
# 比外面用秒表杀进程有用得多 —— 杀进程什么线索都留不下。
$env:EPISODE_BUDGET_S = "600"
$env:SERVO_RATED_NM = "0.47"
$env:INTAKE_EVENT_TIMEOUT_S = "180"

# 说明：这里必须用调用操作符 & 把输出先收进变量，跑完再落盘。试过的两条路都不行：
#   1) Start-Process 直接重定向 webots.exe 的 stdout 拿不到内容 —— 真正打印的是它
#      拉起的子进程 webots-bin.exe；
#   2) 让 cmd 做重定向可以拿到，但本工程路径里有中文，cmd 的重定向目标是中文路径时
#      会报"文件名、目录名或卷标语法不正确"。
# 代价是整局 route（十几分钟）跑完之前看不到日志。想看实时进度就别加 --minimize，
# 或者直接双击 启动Webots演示.bat 开窗口跑。
Remove-Item -LiteralPath (Join-Path $PSScriptRoot 'results\route_progress.txt') -ErrorAction SilentlyContinue
$sw = [System.Diagnostics.Stopwatch]::StartNew()
if ($TimeoutSec -gt 0) {
    # 后台看门狗：到点杀掉 Webots。用于"这个改动让仿真快了还是慢了"的快速判断 ——
    # 跑完看 results/route_progress.txt 里推进到了多少仿真秒即可。
    Start-Job -ScriptBlock {
        param($sec)
        Start-Sleep -Seconds $sec
        Get-Process webots, webots-bin -ErrorAction SilentlyContinue | Stop-Process -Force
    } -ArgumentList $TimeoutSec | Out-Null
}
Push-Location 'D:\Webots'
$out  = & $webots --batch --minimize --no-rendering --stdout --stderr --mode=fast $world 2>&1
$exit = $LASTEXITCODE
Pop-Location
$sw.Stop()

@($out) | ForEach-Object { $_.ToString() } | Out-File -LiteralPath $log -Encoding utf8
$lines = @($out).Count

Get-Job | Remove-Job -Force -ErrorAction SilentlyContinue
$prog = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'results\route_progress.txt') -ErrorAction SilentlyContinue
if ($prog) { Write-Output ("--- 进度 ---`n" + ($prog -join "`n")) }
Write-Output "=== RUN $Tag exit=$exit wall=$([math]::Round($sw.Elapsed.TotalSeconds,1))s lines=$lines ==="
