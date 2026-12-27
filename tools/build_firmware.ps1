#Requires -Version 5.1
<#
.SYNOPSIS
    Sync esp32/ to a pure-ASCII build directory and compile (or just run native tests).

.DESCRIPTION
    The repo lives under a Chinese path (D:\school\...), where the xtensa linker fails with
    "cannot open map file". This script mirrors esp32/ into an ASCII path and builds there.

    The build directory is a DERIVATIVE. Never edit code there - it gets overwritten.

.PARAMETER Test
    Run `pio test -e native` in place (works fine under a Chinese path, no sync needed).

.PARAMETER Upload
    Compile and flash to the board.

.PARAMETER Port
    Serial port for flashing. Default COM3.

.PARAMETER BuildDir
    ASCII build directory. Default D:\Embedded\lianghua.

.EXAMPLE
    .\tools\build_firmware.ps1
    .\tools\build_firmware.ps1 -Upload -Port COM10
    .\tools\build_firmware.ps1 -Test
#>
[CmdletBinding()]
param(
    [switch]$Test,
    [switch]$Upload,
    [string]$Port = "COM3",
    [string]$BuildDir = "D:\Embedded\lianghua"
)

$ErrorActionPreference = "Stop"

$repo = Split-Path -Parent $PSScriptRoot
$src  = Join-Path $repo "esp32"

if (-not (Test-Path (Join-Path $src "platformio.ini"))) {
    throw "esp32/platformio.ini not found under $repo"
}

if (-not (Get-Command pio -ErrorAction SilentlyContinue)) {
    throw "PlatformIO (pio) not found in PATH. Install it: pip install platformio"
}

# --- native tests: no sync needed, Chinese path is fine for gcc ---
if ($Test) {
    Write-Host "[test] pio test -e native (in place)" -ForegroundColor Cyan
    Push-Location $src
    try {
        pio test -e native
        exit $LASTEXITCODE
    }
    finally { Pop-Location }
}

# --- mirror to ASCII path ---
Write-Host "[sync] $src" -ForegroundColor Cyan
Write-Host "    -> $BuildDir"
New-Item -ItemType Directory -Path $BuildDir -Force | Out-Null

# /MIR mirrors and deletes extras.
# Excluded: build artifacts (.pio/.vscode), VCS (.git), and tools/ (the dev copy keeps
#           the camera scripts there; they are not needed for compiling).
# README.md is excluded so the delivery snapshot text does not overwrite the dev one.
# _BUILD_DIR.txt is excluded so the warning file survives mirroring.
robocopy $src $BuildDir /MIR /XD ".pio" ".vscode" ".git" "tools" /XF "README.md" "_BUILD_DIR.txt" /NFL /NDL /NJH /NJS /NP | Out-Null

# robocopy: 0-7 = success (bit flags), >=8 = real failure
if ($LASTEXITCODE -ge 8) {
    throw "robocopy failed with code $LASTEXITCODE"
}

# Leave a warning in the build dir so nobody edits source there by mistake.
$warning = @"
============================================================
  BUILD DIRECTORY - DO NOT EDIT SOURCE HERE
============================================================

This folder is a MIRROR of:

    $src

Every file here (except .pio/ and tools/) is overwritten on
the next sync. If you edit code here, your changes are lost.

Edit the source in the repo instead, then run:

    .\tools\build_firmware.ps1

============================================================
"@
Set-Content -Path (Join-Path $BuildDir "_BUILD_DIR.txt") -Value $warning -Encoding UTF8

# --- build ---
Push-Location $BuildDir
try {
    # pio 会把进度/尺寸等写到 stderr，PS 5.1 在 ErrorActionPreference=Stop 下会把
    # NativeCommandError 当异常，导致编译完就中断（upload 没执行）。改看退出码。
    $ErrorActionPreference = "Continue"
    if ($Upload) {
        Write-Host "[build] pio run -e esp32dev -t upload --upload-port $Port" -ForegroundColor Cyan
        Write-Host "        (make sure no serial monitor is holding the port)" -ForegroundColor DarkGray
        pio run -e esp32dev -t upload --upload-port $Port
    }
    else {
        Write-Host "[build] pio run -e esp32dev" -ForegroundColor Cyan
        pio run -e esp32dev
    }
    $code = $LASTEXITCODE
    if ($code -ne 0) { throw "pio failed with exit code $code" }
    exit 0
}
finally { Pop-Location }
