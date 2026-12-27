param(
    [string]$DownloadDir = (Join-Path $PSScriptRoot '..\host\runs\astra-pro-deps'),
    [string]$Proxy
)
$ErrorActionPreference = 'Stop'
$hostDir = (Resolve-Path (Join-Path $PSScriptRoot '..\host')).Path
$DownloadDir = [IO.Path]::GetFullPath($DownloadDir)
New-Item -ItemType Directory -Force -Path $DownloadDir | Out-Null

function Save-Download([string]$Url, [string]$Destination) {
    if (Test-Path -LiteralPath $Destination -PathType Leaf) {
        Write-Host "Using $Destination"
        return
    }
    $curlArgs = @('--fail', '--location', '--silent', '--show-error',
                  '--retry', '2', '--connect-timeout', '15', '--max-time', '180',
                  '--output', "$Destination.part")
    if ($Proxy) { $curlArgs += @('--proxy', $Proxy) }
    Write-Host "Downloading $Url"
    & curl.exe @curlArgs $Url
    if ($LASTEXITCODE -ne 0) { throw "Download failed: $Url" }
    Move-Item -LiteralPath "$Destination.part" -Destination $Destination
}

$sdkZip = Join-Path $DownloadDir 'Orbbec_OpenNI_v2.3.0.86-beta6_windows_release.zip'
$driverZip = Join-Path $DownloadDir 'astra-win32-driver-4.3.0.22.zip'
$sdkDir = Join-Path $DownloadDir 'openni-sdk'
$driverDir = Join-Path $DownloadDir 'astra-driver'
Save-Download 'https://dl.orbbec3d.com/dist/openni2/v2.3.0.86-beta6/Orbbec_OpenNI_v2.3.0.86-beta6_windows_release.zip' $sdkZip
Save-Download 'https://dl.orbbec3d.com/dist/drivers/win32/astra-win32-driver-4.3.0.22.zip' $driverZip
Expand-Archive -LiteralPath $sdkZip -DestinationPath $sdkDir -Force
Expand-Archive -LiteralPath $driverZip -DestinationPath $driverDir -Force
# Orbbec 的 release zip 内还套了一层同名 zip，需要再解一层
Get-ChildItem -LiteralPath $sdkDir -Recurse -Filter *.zip -File | ForEach-Object {
    Expand-Archive -LiteralPath $_.FullName -DestinationPath $sdkDir -Force
}

$sdkDll = Get-ChildItem -LiteralPath $sdkDir -Recurse -Filter OpenNI2.dll -File |
    Where-Object { $_.DirectoryName -match '\\Win64-Release\\sdk\\libs$' } | Select-Object -First 1
$driver = Get-ChildItem -LiteralPath $driverDir -Recurse -Filter SensorDriver_V4.3.0.22.exe -File |
    Select-Object -First 1
if (-not $sdkDll -or -not $driver) { throw 'The expected Windows x64 runtime or driver installer is missing.' }
$drivers = Join-Path $sdkDll.DirectoryName 'OpenNI2\Drivers'
if (-not (Test-Path -LiteralPath (Join-Path $drivers 'orbbec.dll'))) {
    throw 'The SDK runtime is missing orbbec.dll.'
}

foreach ($name in @('yolo11n.pt', 'yolo11n-pose.pt')) {
    Save-Download "https://github.com/ultralytics/assets/releases/download/v8.3.0/$name" (Join-Path $hostDir $name)
}

Write-Host "Driver installer: $($driver.FullName)"
Write-Host "OPENNI2_REDIST: $($sdkDll.DirectoryName)"
Write-Host "OPENNI2_DRIVERS: $drivers"
Write-Host "Models: $hostDir"
Write-Host 'Run the driver installer and use the printed SDK directory with --dll-dir.'
