# Final evaluation of Prithiv's ideas (same seeds as Run D, 6 towns, 5 runs each).
#   Run E1: navigation, Stanley steering, lights ignored  -> steering effect only (vs Run D)
#   Run E2: navigation, Stanley steering + traffic lights -> full integrated car
#   Run F : city scenarios (pedestrian crossing, emergency vehicle) on 6 towns
# CARLA's renderer sometimes crashes on a map load: each town is retried with a fresh CARLA
# (runs already written are skipped by --resume).
Set-Location $PSScriptRoot
$env:PYTHONPATH = "$PSScriptRoot\.venv\Lib\site-packages"
$py = "$env:APPDATA\uv\python\cpython-3.11.15-windows-x86_64-none\python.exe"
$towns = "Town01", "Town02_Opt", "Town03_Opt", "Town04", "Town05_Opt", "Town10HD"
$maxAttempts = 3

function Test-Carla {
    & $py -c "import carla; c=carla.Client('localhost',2000); c.set_timeout(10); c.get_world()" 2>$null
    return ($LASTEXITCODE -eq 0)
}

function Start-Carla {
    if (Test-Carla) { return }
    Get-Process CarlaUE4* -ErrorAction SilentlyContinue | Stop-Process -Force -Confirm:$false
    Start-Sleep -Seconds 5
    Start-Process -FilePath "C:\CARLA\CarlaUE4.exe" -ArgumentList "-quality-level=Low"
    for ($i = 0; $i -lt 36; $i++) {
        Start-Sleep -Seconds 5
        if (Test-Carla) { return }
    }
    Write-Host "WARNING: CARLA did not come up"
}

function Test-TownDone($out, $town, $scen) {
    $names = if ($scen -eq "navigation") { "route", "route_obstacle" } else { "pedestrian_crossing", "emergency_vehicle" }
    foreach ($n in $names) {
        foreach ($r in 1..5) { if (-not (Test-Path "$out\$town\$($n)_run$r.csv")) { return $false } }
    }
    return $true
}

$jobs = @(
    @{ out = "results_nav_stanley_full"; scen = "navigation"; extra = @("--ignore-lights") },
    @{ out = "results_nav_lights_full";  scen = "navigation"; extra = @() },
    @{ out = "results_city";             scen = "city";       extra = @() }
)
foreach ($j in $jobs) {
    foreach ($t in $towns) {
        for ($a = 1; $a -le $maxAttempts; $a++) {
            if (Test-TownDone $j.out $t $j.scen) { break }
            Start-Carla
            Write-Host "=== $($j.out) $t attempt $a $(Get-Date -Format HH:mm:ss)"
            $argv = @(
                "-m", "scenarios.run_scenarios", "--scenario", $j.scen, "--towns", $t, "--runs", "5",
                "--obstacle", "lidar", "--adjacent", "lidar", "--out", $j.out, "--resume", "--timeout", "120") + $j.extra
            $proc = Start-Process -FilePath $py -PassThru -NoNewWindow -ArgumentList $argv
            # a whole town takes ~5 min; anything over 25 min means CARLA hung
            if (-not $proc.WaitForExit(25 * 60 * 1000)) { $proc.Kill(); Write-Host "TIMEOUT $t" }
            if (-not (Test-Carla)) { Get-Process CarlaUE4* -ErrorAction SilentlyContinue | Stop-Process -Force -Confirm:$false }
        }
    }
    & $py -m analysis.analyze_results --results $j.out
}
Write-Host "ALL DONE $(Get-Date -Format HH:mm:ss)"

