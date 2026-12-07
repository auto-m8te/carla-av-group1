# Re-run Run E2 route_obstacle after fixing the red-light stop bug (waiting_at_light).
# The first E2 route_obstacle runs ended early while waiting at red lights; they are kept in
# results_nav_lights_full_bug/ for the record.
Set-Location $PSScriptRoot
$env:PYTHONPATH = "$PSScriptRoot\.venv\Lib\site-packages"
$py = "$env:APPDATA\uv\python\cpython-3.11.15-windows-x86_64-none\python.exe"
$towns = "Town01", "Town02_Opt", "Town03_Opt", "Town04", "Town05_Opt", "Town10HD"
$out = "results_nav_lights_full"

while (-not (Select-String -Path "final_eval.log" -Pattern "ALL DONE" -Quiet)) { Start-Sleep -Seconds 20 }

foreach ($t in $towns) {
    New-Item -ItemType Directory -Force "results_nav_lights_full_bug\$t" | Out-Null
    Get-ChildItem "$out\$t\route_obstacle_run*" -ErrorAction SilentlyContinue | Move-Item -Destination "results_nav_lights_full_bug\$t" -Force
}

function Test-Carla {
    & $py -c "import carla; c=carla.Client('localhost',2000); c.set_timeout(10); c.get_world()" 2>$null
    return ($LASTEXITCODE -eq 0)
}
function Start-Carla {
    if (Test-Carla) { return }
    Get-Process CarlaUE4* -ErrorAction SilentlyContinue | Stop-Process -Force -Confirm:$false
    Start-Sleep -Seconds 5
    Start-Process -FilePath "C:\CARLA\CarlaUE4.exe" -ArgumentList "-quality-level=Low"
    for ($i = 0; $i -lt 36; $i++) { Start-Sleep -Seconds 5; if (Test-Carla) { return } }
}
foreach ($t in $towns) {
    for ($a = 1; $a -le 3; $a++) {
        $done = $true
        foreach ($r in 1..5) { if (-not (Test-Path "$out\$t\route_obstacle_run$r.csv")) { $done = $false } }
        if ($done) { break }
        Start-Carla
        Write-Host "=== E2 obstacle rerun $t attempt $a $(Get-Date -Format HH:mm:ss)"
        $argv = @("-m", "scenarios.run_scenarios", "--scenario", "route_obstacle", "--towns", $t, "--runs", "5",
                  "--obstacle", "lidar", "--adjacent", "lidar", "--out", $out, "--resume", "--timeout", "120")
        $proc = Start-Process -FilePath $py -PassThru -NoNewWindow -ArgumentList $argv
        if (-not $proc.WaitForExit(25 * 60 * 1000)) { $proc.Kill(); Write-Host "TIMEOUT $t" }
        if (-not (Test-Carla)) { Get-Process CarlaUE4* -ErrorAction SilentlyContinue | Stop-Process -Force -Confirm:$false }
    }
}
& $py -m analysis.analyze_results --results $out
Write-Host "RERUN DONE $(Get-Date -Format HH:mm:ss)"
