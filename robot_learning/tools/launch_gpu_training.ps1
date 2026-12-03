$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$gpuPython = Join-Path $root '.runtime\gpu-env\Scripts\python.exe'
$viewerPython = Join-Path $root '.runtime\sim-rl-env\Scripts\python.exe'
$activeFile = Join-Path $root '.runtime\active-meta1-gpu-run.txt'

foreach ($python in @($gpuPython, $viewerPython)) {
    if (-not (Test-Path -LiteralPath $python)) { throw "Python ortamı bulunamadı: $python" }
}

$processes = Get-CimInstance Win32_Process -Filter "Name = 'python.exe'"
$run = if (Test-Path -LiteralPath $activeFile) { (Get-Content -LiteralPath $activeFile -Raw).Trim() }
$active = $null
if ($run -match '^rl-[a-zA-Z0-9-]+$') {
    $active = $processes | Where-Object {
        $_.CommandLine -match ('gpu_train\.py"?\s+--run\s+"?' + [regex]::Escape($run) + '(?:"|\s|$)')
    } | Select-Object -First 1
}
if (-not $active) {
    $run = 'rl-fixed-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff')
    $output = Join-Path $root "robot_learning\runs\gpu\$run"
    New-Item -ItemType Directory -Path $output | Out-Null
    Start-Process -FilePath $gpuPython -ArgumentList @(
        '-u', 'robot_learning\tools\gpu_train.py', '--run', $run, '--nworld', '4096'
    ) -WorkingDirectory $root -WindowStyle Hidden -RedirectStandardOutput (Join-Path $output 'train.stdout.log') `
        -RedirectStandardError (Join-Path $output 'train.stderr.log')
    Set-Content -LiteralPath $activeFile -Value $run
}

$output = Join-Path $root "robot_learning\runs\gpu\$run"
$stage = "robot_learning\runs\gpu\$run\live"
$viewer = $processes | Where-Object {
    $_.CommandLine -match 'flight16_watch\.py' -and $_.CommandLine -like "*$run*"
} | Select-Object -First 1
if (-not $viewer) {
    $env:APEX_HW = '2026-12'
    Start-Process -FilePath $viewerPython -ArgumentList @(
        '-u', 'robot_learning\tools\flight16_watch.py', '--stage', $stage
    ) -WorkingDirectory $root -WindowStyle Maximized -RedirectStandardOutput (Join-Path $output 'viewer.stdout.log') `
        -RedirectStandardError (Join-Path $output 'viewer.stderr.log')
} else {
    Write-Host "Canlı izleyici zaten açık: $run"
}
Write-Host "Eğitim günlüğü $output\log.jsonl"
