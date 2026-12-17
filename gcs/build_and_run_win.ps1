param(
    [switch]$TestOnly,
    [switch]$BuildOnly,
    [switch]$BenchMode
)

$ErrorActionPreference = "Stop"
$WslSrc = Split-Path -Parent $MyInvocation.MyCommand.Path
$WinStage = "C:\D Folder\Projects\isdc_2027_win"
$Cargo = "C:\toolchains\cargo\bin\cargo.exe"

Write-Host "Syncing clean GCS workspace -> $WinStage ..." -ForegroundColor Cyan
New-Item -ItemType Directory -Force -Path $WinStage | Out-Null
# Mirror crates & configs cleanly (preserve Cargo target/ cache on fast NTFS)
robocopy "$WslSrc\crates" "$WinStage\crates" /MIR /NJH /NJS /NDL /NP | Out-Null
robocopy "$WslSrc\map_cache" "$WinStage\isdc_map_cache" /E /NJH /NJS /NDL /NP | Out-Null
Copy-Item "$WslSrc\Cargo.toml" "$WinStage\Cargo.toml" -Force

Push-Location $WinStage
try {
    $env:PATH = "C:\toolchains\cargo\bin;C:\msys64\mingw64\bin;" + $env:PATH
    if ($TestOnly) {
        & $Cargo test --workspace
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        exit 0
    }
    & $Cargo build --release --bin isdc-gcs
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    if ($BuildOnly) { exit 0 }
    $ArgsList = @("--power-profile", "max")
    if ($BenchMode) { $ArgsList += "--bench-mode" }
    & "$WinStage\target\release\isdc-gcs.exe" @ArgsList
} finally {
    Pop-Location
}
