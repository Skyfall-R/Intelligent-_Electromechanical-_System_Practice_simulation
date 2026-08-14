# 依次跑全部物理体检项，并把结论行汇总打印。
# 用法： .\run_probes.ps1
$modes = @('probe', 'pickup_probe', 'pickup_probe_yellow', 'rear_probe', 'side_probe', 'unload_probe')
foreach ($m in $modes) {
    & "$PSScriptRoot\run_headless.ps1" -Mode $m | Out-Null
}
Write-Output ''
Write-Output '================ 体检汇总 ================'
foreach ($m in $modes) {
    $log = Join-Path $PSScriptRoot "results\headless\${m}_adaptive_batch_s0.log"
    $line = Get-Content -LiteralPath $log -ErrorAction SilentlyContinue |
        Select-String -Pattern 'PROBE passed=' | Select-Object -Last 1
    if ($null -eq $line) { $line = '(无结论行)' }
    Write-Output ("{0,-22} {1}" -f $m, $line)
}
