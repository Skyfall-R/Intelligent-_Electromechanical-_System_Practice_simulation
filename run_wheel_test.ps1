# 只有地面和三个轮子的极小世界，10 秒判定轮子碰撞体成不成立。
#   .\run_wheel_test.ps1
$ErrorActionPreference = 'Continue'
$webots = 'D:\Webots\msys64\mingw64\bin\webots.exe'
Push-Location $PSScriptRoot
python make_wheel_test.py
Pop-Location
$world = Join-Path $PSScriptRoot 'worlds\wheel_only.wbt'
Push-Location 'D:\Webots'
$out = & $webots --batch --minimize --no-rendering --stdout --stderr --mode=fast $world 2>&1
Pop-Location
@($out) | ForEach-Object { $_.ToString() } | Write-Output
