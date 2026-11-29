# Install the 16 cm stair sequences and their player on the Pi (META-1).
#
#   powershell -ExecutionPolicy Bypass -File tools\deploy_stairs.ps1
#
# Copies tools\apex_stair_sequence_player.py and deploy\stairs\flight16-*.json
# to /opt/apex/stairs on the Pi, compiles the player and runs its offline
# self-check (--dry-run of each sequence). Nothing moves; the ESP is not
# touched. Asks for the Pi password (ssh/scp) and once for sudo.
param(
    [string]$PiHost = "apex.local",
    [string]$User = "perseverance"
)
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
$files = @((Join-Path $root "tools\apex_stair_sequence_player.py"))
# Sequences are installed only once they exist and are validated. 2026-11-30:
# the 2026-11-29 ascent was trained on 18 mm ball feet and straight legs and is
# withdrawn (deploy\stairs\obsolete); the installed copies on the Pi are removed.
foreach ($name in @("flight16-up.json", "flight16-back.json")) {
    $p = Join-Path $root "deploy\stairs\$name"
    if (Test-Path $p) { $files += $p } else { Write-Host "yok (kurulmayacak): $name" }
}
foreach ($f in $files) {
    if (-not (Test-Path $f)) { throw "eksik dosya: $f" }
    Write-Host ("{0}  {1}" -f (Get-FileHash -Algorithm SHA256 $f).Hash.Substring(0, 16), $f)
}
$target = "$User@$PiHost"
ssh $target "mkdir -p /tmp/apex_stage/stairs"
if ($LASTEXITCODE -ne 0) { throw "ssh başarısız" }
scp @files "${target}:/tmp/apex_stage/stairs/"
if ($LASTEXITCODE -ne 0) { throw "scp başarısız" }
$remote = @(
    "set -e",
    "sudo install -d -o $User -g $User /opt/apex/stairs",
    "install -m 755 /tmp/apex_stage/stairs/apex_stair_sequence_player.py /opt/apex/stairs/",
    "rm -f /opt/apex/stairs/flight16-*.json",
    "for f in /tmp/apex_stage/stairs/flight16-*.json; do [ -e `$f ] && install -m 644 `$f /opt/apex/stairs/; done; true",
    "rm -f /tmp/apex_stage/stairs/flight16-*.json",
    "python3 -m py_compile /opt/apex/stairs/apex_stair_sequence_player.py",
    "cd /opt/apex/stairs",
    "sha256sum apex_stair_sequence_player.py | cut -c1-16,65-",
    "for f in flight16-*.json; do [ -e `$f ] && python3 apex_stair_sequence_player.py `$f --dry-run --fast | tail -n 1; done; true",
    "echo STAIRS_INSTALLED"
) -join " && "
ssh -t $target $remote
if ($LASTEXITCODE -ne 0) { throw "kurulum başarısız" }
Write-Host "Kurulum tamam: /opt/apex/stairs"
