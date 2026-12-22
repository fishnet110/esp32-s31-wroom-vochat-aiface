# Local flash helper for ESP32-S31-VoCat (replaces the author's esptool_flash.ps1,
# which hardcodes H:\ paths and COM12).
#
# Usage:
#   .\flash_local.ps1 -Port COM5
#   .\flash_local.ps1 -Port COM5 -Baud 921600
#
# Flashes bootloader + partition table + ota_data + srmodels + app + emote assets.
# (Assets image is built separately; see README note / build/emote_assets.bin.)

param(
    [string]$Port = 'COM12',
    [int]$Baud = 921600
)

$ErrorActionPreference = 'Stop'
$proj = $PSScriptRoot
$toolsRoot = 'C:\Espressif'

$pyEnvDir = Get-ChildItem (Join-Path $toolsRoot 'python_env') -Directory -Filter 'idf6.2*_env' -ErrorAction SilentlyContinue |
            Sort-Object LastWriteTime -Descending | Select-Object -First 1
if (-not $pyEnvDir) {
    $pyEnvDir = Get-ChildItem (Join-Path $toolsRoot 'python_env') -Directory -Filter 'idf*_env' | Sort-Object LastWriteTime -Descending | Select-Object -First 1
}
$pyExe = Join-Path $pyEnvDir.FullName 'Scripts\python.exe'

$files = @(
    @('0x2000',   'build\bootloader\bootloader.bin'),
    @('0x8000',   'build\partition_table\partition-table.bin'),
    @('0x19000',  'build\ota_data_initial.bin'),
    @('0x1c000',  'build\srmodels\srmodels.bin'),
    @('0x100000', 'build\xiaozhi_chat.bin'),
    @('0x840000', 'build\emote_assets.bin')
)

$args = @('-m', 'esptool', '--chip', 'esp32s31', '-p', $Port, '-b', $Baud,
          '--before', 'default_reset', '--after', 'hard_reset', '--no-stub',
          'write_flash', '--flash-mode', 'dio', '--flash-size', '16MB', '--flash-freq', '80m')

foreach ($f in $files) {
    $path = Join-Path $proj $f[1]
    if (-not (Test-Path $path)) {
        Write-Warning "missing $($f[1]) — skipping (build first, and build/emote_assets.bin if needed)"
        continue
    }
    $args += @($f[0], $path)
}

Set-Location $proj
Write-Output "Flashing to $Port at $Baud baud..."
& $pyExe @args
Write-Output "FLASH EXIT: $LASTEXITCODE"
exit $LASTEXITCODE
