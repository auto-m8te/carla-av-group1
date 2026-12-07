# Record the final demo clips (chase camera + HUD) of the integrated car, then join them into a reel.
Set-Location $PSScriptRoot
$env:PYTHONPATH = "$PSScriptRoot\.venv\Lib\site-packages"
$py = "$env:APPDATA\uv\python\cpython-3.11.15-windows-x86_64-none\python.exe"
$video = "..\report\video\final"
New-Item -ItemType Directory -Force $video | Out-Null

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

# town, scenario, run (seed), label
$clips = @(
    @("Town01", "route_obstacle", 3, "1 red light, then obstacle on the route"),
    @("Town03_Opt", "pedestrian_crossing", 1, "2 pedestrian crossing"),
    @("Town03_Opt", "emergency_vehicle", 1, "3 ambulance: yield"),
    @("Town04", "obstacle_avoid", 1, "4 overtake a parked car"),
    @("Town01", "oncoming_overtake", 1, "5 wait for oncoming traffic, then overtake")
)
foreach ($c in $clips) {
    $file = "$video\$($c[0])_$($c[1])_run$($c[2]).mp4"
    for ($a = 1; $a -le 3; $a++) {
        if (Test-Path $file) { break }
        Start-Carla
        Write-Host "=== clip $($c[3]) attempt $a $(Get-Date -Format HH:mm:ss)"
        $argv = @("-m", "scenarios.run_scenarios", "--scenario", $c[1], "--towns", $c[0], "--runs", "$($c[2])",
                  "--first-run", "$($c[2])", "--obstacle", "lidar", "--adjacent", "lidar",
                  "--out", "results_demo_final", "--record-video", $video, "--timeout", "120")
        $proc = Start-Process -FilePath $py -PassThru -NoNewWindow -ArgumentList $argv
        if (-not $proc.WaitForExit(15 * 60 * 1000)) { $proc.Kill(); Write-Host "TIMEOUT" }
        if (-not (Test-Path $file)) { Get-Process CarlaUE4* -ErrorAction SilentlyContinue | Stop-Process -Force -Confirm:$false }
    }
}
Write-Host "RECORD DONE $(Get-Date -Format HH:mm:ss)"
