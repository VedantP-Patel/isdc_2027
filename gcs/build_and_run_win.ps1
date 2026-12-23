param(
    [switch]$TestOnly,
    [switch]$BuildOnly,
    [switch]$BenchMode
)

$ErrorActionPreference = "Stop"
$SrcDir = Split-Path -Parent $MyInvocation.MyCommand.Path

# Portable Cargo detection (supports rustup default, custom toolchains, and PATH)
$Cargo = $null
$cargoCmd = Get-Command cargo.exe -ErrorAction SilentlyContinue
if ($cargoCmd) {
    $Cargo = $cargoCmd.Source
} else {
    foreach ($cand in @(
        (Join-Path $env:USERPROFILE ".cargo\bin\cargo.exe"),
        "C:\toolchains\cargo\bin\cargo.exe"
    )) {
        if (Test-Path $cand) { $Cargo = $cand; break }
    }
}
if (-not $Cargo) {
    Write-Host "[ERR] Rust/Cargo not found. Install from https://rustup.rs and re-run." -ForegroundColor Red
    exit 1
}

# Build natively in place on Windows NTFS clones; mirror from WSL UNC paths for fast builds
if ($SrcDir -like "\\*") {
    $LegacyStage = "C:\D Folder\Projects\isdc_2027_win"
    $WorkDir = if (Test-Path $LegacyStage) { $LegacyStage } else { Join-Path $env:LOCALAPPDATA "isdc_2027_win" }
    Write-Host "Syncing GCS workspace -> $WorkDir ..." -ForegroundColor Cyan
    New-Item -ItemType Directory -Force -Path $WorkDir | Out-Null
    robocopy "$SrcDir\crates" "$WorkDir\crates" /MIR /NJH /NJS /NDL /NP | Out-Null
    if (Test-Path "$SrcDir\map_cache") {
        robocopy "$SrcDir\map_cache" "$WorkDir\isdc_map_cache" /E /NJH /NJS /NDL /NP | Out-Null
    }
    Copy-Item "$SrcDir\Cargo.toml" "$WorkDir\Cargo.toml" -Force
    if (Test-Path "$SrcDir\Cargo.lock") {
        Copy-Item "$SrcDir\Cargo.lock" "$WorkDir\Cargo.lock" -Force
    }
} else {
    $WorkDir = $SrcDir
}

Push-Location $WorkDir
try {
    if (Test-Path "C:\toolchains\cargo\bin") {
        $env:PATH = "C:\toolchains\cargo\bin;C:\msys64\mingw64\bin;" + $env:PATH
    }
    if ($TestOnly) {
        & $Cargo test --workspace
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        exit 0
    }
    Write-Host "Building isdc-gcs (release)..." -ForegroundColor Cyan
    & $Cargo build --release --bin isdc-gcs
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    if ($BuildOnly) { exit 0 }

    $ArgsList = @("--power-profile", "max")
    if ($BenchMode) { $ArgsList += "--bench-mode" }
    & (Join-Path $WorkDir "target\release\isdc-gcs.exe") @ArgsList
} finally {
    Pop-Location
}
