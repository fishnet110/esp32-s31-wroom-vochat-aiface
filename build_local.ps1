# Local build helper for ESP32-S31-VoCat on this machine.
# Adapted from the repo's build_only.ps1 (author's H:\espwork paths removed).
#
# Usage:
#   .\build_local.ps1 -Init            # first time: set-target + reconfigure + gen-bmgr-config
#   .\build_local.ps1                   # apply patches + build
#   .\build_local.ps1 -p COM5 flash     # apply patches + build + flash
#   .\build_local.ps1 -p COM5 monitor   # serial monitor
#   .\build_local.ps1 reconfigure       # re-fetch managed_components (then re-run patches)
#
# Everything after the script name (except -Init) is passed straight to idf.py.

param(
    [switch]$Init,
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$IdfArgs
)

$ErrorActionPreference = 'Continue'

$proj      = $PSScriptRoot
$idfPath   = if ($env:IDF_PATH) { $env:IDF_PATH } else { 'C:\esp-idf-master' }
$toolsRoot = if ($env:IDF_TOOLS_PATH) { $env:IDF_TOOLS_PATH } else { 'C:\Espressif' }

if (-not (Test-Path (Join-Path $idfPath 'tools\idf.py'))) {
    Write-Error "ESP-IDF not found at $idfPath (expected tools\idf.py)."
    exit 1
}

# --- locate the python env matching this IDF version (e.g. idf6.2_py3.14_env) ---
$idfVer = '6.2'
$verFile = Join-Path $idfPath 'tools\cmake\version.cmake'
if (Test-Path $verFile) {
    $maj = (Select-String -Path $verFile -Pattern 'IDF_VERSION_MAJOR\s+(\d+)').Matches[0].Groups[1].Value
    $min = (Select-String -Path $verFile -Pattern 'IDF_VERSION_MINOR\s+(\d+)').Matches[0].Groups[1].Value
    $idfVer = "$maj.$min"
}
$pyEnvDir = Get-ChildItem (Join-Path $toolsRoot 'python_env') -Directory -Filter "idf$idfVer*_env" -ErrorAction SilentlyContinue |
            Sort-Object LastWriteTime -Descending | Select-Object -First 1
if (-not $pyEnvDir) {
    $pyEnvDir = Get-ChildItem (Join-Path $toolsRoot 'python_env') -Directory -Filter 'idf*_env' -ErrorAction SilentlyContinue |
                Sort-Object LastWriteTime -Descending | Select-Object -First 1
}
if (-not $pyEnvDir) {
    Write-Error "No ESP-IDF python env under $toolsRoot\python_env. Run install first."
    exit 1
}
$pyExe = Join-Path $pyEnvDir.FullName 'Scripts\python.exe'

# --- locate toolchain / cmake / ninja ---
$toolBin = $null
foreach ($d in Get-ChildItem (Join-Path $toolsRoot 'tools\riscv32-esp-elf\*\riscv32-esp-elf\bin') -Directory -ErrorAction SilentlyContinue) {
    if (Test-Path (Join-Path $d.FullName 'riscv32-esp-elf-gcc.exe')) { $toolBin = $d.FullName; break }
}
if (-not $toolBin) { Write-Error "riscv32-esp-elf toolchain not found under $toolsRoot\tools"; exit 1 }
$cmakeBin = (Get-ChildItem (Join-Path $toolsRoot 'tools\cmake\*\bin') -Directory -ErrorAction SilentlyContinue | Sort-Object FullName -Descending | Select-Object -First 1).FullName
$ninjaBin = (Get-ChildItem (Join-Path $toolsRoot 'tools\ninja\*') -Directory -ErrorAction SilentlyContinue | Sort-Object Name -Descending | Select-Object -First 1).FullName

$env:IDF_PATH              = $idfPath
$env:IDF_TOOLS_PATH        = $toolsRoot
$env:IDF_PYTHON_ENV_PATH   = $pyEnvDir.FullName
$env:IDF_COMPONENT_MANAGER = '1'
$env:ESP_IDF_VERSION       = "$idfVer.0"
$env:PYTHONUTF8            = '1'
# Toolchain version check is downgraded to a warning (see repo README).
$env:IDF_MAINTAINER        = '1'

$bmgrDefaults = Join-Path $proj 'components\gen_bmgr_codes\board_manager.defaults'
if (Test-Path $bmgrDefaults) {
    $env:SDKCONFIG_DEFAULTS = "$proj\sdkconfig.defaults;$bmgrDefaults"
} else {
    $env:SDKCONFIG_DEFAULTS = "$proj\sdkconfig.defaults"
}

# Extra tool dirs: git (cmake submodule check), configdep, idf-exe.
$romElf = Get-ChildItem (Join-Path $toolsRoot 'tools\esp-rom-elfs\*') -Directory -ErrorAction SilentlyContinue | Sort-Object Name -Descending | Select-Object -First 1
if ($romElf) { $env:ESP_ROM_ELF_DIR = $romElf.FullName }

$extraDirs = @()
foreach ($d in @(
    'C:\Users\fishn\.workbuddy\binaries\PortableGit\versions\1.3.0\cmd',
    (Join-Path $toolsRoot 'tools\esp-idf-configdep\0.2.3'),
    (Join-Path $toolsRoot 'tools\idf-exe\1.0.3')
)) { if (Test-Path $d) { $extraDirs += $d } }

$env:PATH = (@($toolBin, $cmakeBin, $ninjaBin, (Join-Path $pyEnvDir.FullName 'Scripts')) + $extraDirs + @($env:PATH)) -join ';'
Set-Location $proj

function Invoke-Idf {
    param([string[]]$IdfArgs)
    & $pyExe (Join-Path $idfPath 'tools\idf.py') @IdfArgs 2>&1 | Out-Host
    return $LASTEXITCODE
}

function Apply-CopyPatch {
    param([string]$PatchRel, [string]$DstRel)
    $src = Join-Path $proj $PatchRel
    $dst = Join-Path $proj $DstRel
    if (-not (Test-Path $src)) { return }
    if (-not (Test-Path $dst)) {
        $parent = Split-Path -Parent $dst
        if (-not (Test-Path $parent)) { return }   # component not fetched yet
    }
    if (-not (Test-Path $dst) -or ((Get-FileHash $src).Hash -ne (Get-FileHash $dst).Hash)) {
        Copy-Item -Path $src -Destination $dst -Force
        Write-Output "[patch] updated $DstRel"
    }
}

# The board definition lives in managed_components/espressif__esp_board_manager/boards/<board>/
# (that is the only place gen-bmgr-config scans). The repo keeps board_info.yaml +
# setup_device.c in boards/, and the newest board_devices/board_peripherals YAMLs in patches/.
function Sync-BoardDir {
    $boardSrc = Join-Path $proj 'boards\esp_vocat_s31_board'
    $boardDst = Join-Path $proj 'managed_components\espressif__esp_board_manager\boards\esp_vocat_s31_board'
    if (-not (Test-Path (Join-Path $proj 'managed_components\espressif__esp_board_manager'))) { return }
    New-Item -ItemType Directory -Path $boardDst -Force | Out-Null
    foreach ($f in @('board_info.yaml', 'setup_device.c')) {
        $s = Join-Path $boardSrc $f; $d = Join-Path $boardDst $f
        if ((Test-Path $s) -and (-not (Test-Path $d) -or ((Get-FileHash $s).Hash -ne (Get-FileHash $d).Hash))) {
            Copy-Item -Path $s -Destination $d -Force
            Write-Output "[board] synced $f"
        }
    }
    foreach ($f in @('board_peripherals.yaml', 'board_devices.yaml')) {
        $s = Join-Path $proj "patches\espressif__esp_board_manager\boards\esp_vocat_s31_board\$f"
        $d = Join-Path $boardDst $f
        if ((Test-Path $s) -and (-not (Test-Path $d) -or ((Get-FileHash $s).Hash -ne (Get-FileHash $d).Hash))) {
            Copy-Item -Path $s -Destination $d -Force
            Write-Output "[board] synced $f (patched)"
        }
    }
}

function Invoke-GenBmgr {
    $gen = Join-Path $proj 'managed_components\espressif__esp_board_manager\gen_bmgr_config_codes.py'
    if (-not (Test-Path $gen)) { Write-Error "board manager generator not found: $gen"; return 1 }
    & $pyExe $gen -b 'esp_vocat_s31_board' --project-dir $proj 2>&1 | Out-Host
    return $LASTEXITCODE
}

# --- apply managed-component patches (idempotent) -------------------------
# av_processor: inline patches (playback DSP hook + AFE output tuning + AEC off).
$avSrc = Join-Path $proj 'managed_components\jason-mao__av_processor\src\audio_processor.c'
if (Test-Path $avSrc) {
    $c = Get-Content -Path $avSrc -Raw -Encoding UTF8
    if ($c -notmatch 'app_audio_dsp_playback_run') {
        $c = $c.Replace('#include "audio_processor.h"',
            "#include ""audio_processor.h""`n/* Patched by build_local.ps1: playback DSP hook */`nextern void app_audio_dsp_playback_run(uint8_t *data, int len);")
        $c = $c.Replace('        esp_codec_dev_write(audio_manager.config.play_dev, blk->buf, blk->valid_size);',
            "        app_audio_dsp_playback_run((uint8_t *)blk->buf, blk->valid_size);`n        esp_codec_dev_write(audio_manager.config.play_dev, blk->buf, blk->valid_size);")
        Set-Content -Path $avSrc -Value $c -Encoding UTF8 -NoNewline
        Write-Output "[patch] av_processor: playback DSP hook applied"
    }
    $c2 = Get-Content -Path $avSrc -Raw -Encoding UTF8
    if ($c2 -notmatch 'VoCat-S31 AFE output tuning') {
        $c2 = $c2.Replace(
            "    audio_recorder.afe_cfg->wakenet_init = cfg ? cfg->ai_mode_wakeup : false;",
            "    audio_recorder.afe_cfg->wakenet_init = cfg ? cfg->ai_mode_wakeup : false;`n`n    /* VoCat-S31 AFE output tuning: AGC/linear gain run AFTER WakeNet, so they only shape ASR upload audio, not the wake-word input. Use sane ASR values. */`n    audio_recorder.afe_cfg->afe_linear_gain = 1.0f;`n    audio_recorder.afe_cfg->agc_target_level_dbfs = -12;`n    audio_recorder.afe_cfg->agc_compression_gain_db = 12;`n    ESP_LOGI(TAG, `"[AFE_GAIN] linear_gain=%.1f agc_target_dbfs=%d agc_compression_db=%d wakenet_init=%d afe_type=%d`",`n             audio_recorder.afe_cfg->afe_linear_gain,`n             audio_recorder.afe_cfg->agc_target_level_dbfs,`n             audio_recorder.afe_cfg->agc_compression_gain_db,`n             audio_recorder.afe_cfg->wakenet_init,`n             audio_recorder.afe_cfg->afe_type);")
        Set-Content -Path $avSrc -Value $c2 -Encoding UTF8 -NoNewline
        Write-Output "[patch] av_processor: AFE output tuning applied"
    }
    $c3 = Get-Content -Path $avSrc -Raw -Encoding UTF8
    if ($c3 -notmatch 'VoCat-S31 has no AEC reference loop') {
        $c3 = $c3.Replace(
            "    audio_recorder.afe_cfg->aec_init = (strchr(audio_manager.config.mic_layout, 'R') != NULL);",
            "    audio_recorder.afe_cfg->aec_init = false; /* VoCat-S31 has no AEC reference loop (ch1 is a 2nd real mic) */`n    if (!audio_recorder.afe_cfg->aec_init) {`n        ESP_LOGI(TAG, `"AEC disabled: VoCat-S31 has no AEC reference loop (ch1 is a 2nd real mic)`");`n    }")
        Set-Content -Path $avSrc -Value $c3 -Encoding UTF8 -NoNewline
        Write-Output "[patch] av_processor: AEC force-off applied"
    }
}

# File-copy patches from patches/ into managed_components/.
$copyPatches = @(
    @('patches\esp_codec_dev\device\es8389\es8389.c',            'managed_components\espressif__esp_codec_dev\device\es8389\es8389.c'),
    @('patches\es_codec_dev\device\es8389\es8389_reg.h',         'managed_components\espressif__esp_codec_dev\device\es8389\es8389_reg.h'),
    @('patches\espressif2022__esp_emote_expression\src\emote_op.c',    'managed_components\espressif2022__esp_emote_expression\src\emote_op.c'),
    @('patches\espressif2022__esp_emote_expression\src\emote_setup.c', 'managed_components\espressif2022__esp_emote_expression\src\emote_setup.c'),
    @('patches\espressif2022__esp_emote_expression\idf_component.yml', 'managed_components\espressif2022__esp_emote_expression\idf_component.yml'),
    @('patches\espressif__esp_cam_sensor\sensors\sc101iot\sc101iot.c', 'managed_components\espressif__esp_cam_sensor\sensors\sc101iot\sc101iot.c'),
    @('patches\espressif__esp_video\src\esp_video_init.c',            'managed_components\espressif__esp_video\src\esp_video_init.c'),
    @('patches\jason-mao__av_processor\CMakeLists.txt',               'managed_components\jason-mao__av_processor\CMakeLists.txt')
)
Sync-BoardDir
foreach ($p in $copyPatches) { Apply-CopyPatch -PatchRel $p[0] -DstRel $p[1] }
# --------------------------------------------------------------------------

if ($Init) {
    # gen-bmgr-config needs managed_components/ (fetched by the component manager on
    # configure), and configure needs components/gen_bmgr_codes/ — a chicken-and-egg
    # on a fresh clone. Fetch components first (cmake may fail on the first pass),
    # then sync the board + generate, then configure for real.
    if (-not (Test-Path (Join-Path $proj 'managed_components\espressif__esp_board_manager'))) {
        Write-Output "===== [$(Get-Date)] INIT: fetching managed_components (first pass may fail on missing gen_bmgr_codes) ====="
        $rc = Invoke-Idf @('reconfigure')
        Sync-BoardDir
    }
    if (-not (Test-Path (Join-Path $proj 'components\gen_bmgr_codes\CMakeLists.txt'))) {
        Write-Output "===== [$(Get-Date)] INIT: gen-bmgr-config ====="
        $rc = Invoke-GenBmgr; if ($rc -ne 0) { exit $rc }
    }
    Write-Output "===== [$(Get-Date)] INIT: set-target esp32s31 ====="
    $rc = Invoke-Idf @('set-target', 'esp32s31'); if ($rc -ne 0) { exit $rc }
    Write-Output "===== [$(Get-Date)] INIT: reconfigure ====="
    $rc = Invoke-Idf @('reconfigure'); if ($rc -ne 0) { exit $rc }
    # Patches must be re-applied after the component manager populates managed_components/.
    Sync-BoardDir
    foreach ($p in $copyPatches) { Apply-CopyPatch -PatchRel $p[0] -DstRel $p[1] }
    Write-Output "===== [$(Get-Date)] INIT: gen-bmgr-config (final) ====="
    $rc = Invoke-GenBmgr; if ($rc -ne 0) { exit $rc }
    Write-Output "Init done. Now run: .\build_local.ps1"
    exit 0
}

if (-not $IdfArgs -or $IdfArgs.Count -eq 0) { $IdfArgs = @('build') }

Write-Output "===== [$(Get-Date)] idf.py $($IdfArgs -join ' ') ====="
$rc = Invoke-Idf $IdfArgs
Write-Output "IDF EXIT: $rc"
exit $rc
