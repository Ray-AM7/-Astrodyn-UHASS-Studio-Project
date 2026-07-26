[CmdletBinding()]
param(
    [string]$Configuration = "Release",
    [string]$QtRoot = $env:QT_ROOT_DIR,
    [switch]$SkipTests
)

$ErrorActionPreference = "Stop"
Set-StrictMode -Version Latest

$Root = Split-Path -Parent $PSScriptRoot
$BuildDir = Join-Path $Root "build/windows"
$DistDir = Join-Path $Root "dist"

function Require-Command([string]$Name) {
    if (-not (Get-Command $Name -ErrorAction SilentlyContinue)) {
        throw "Required command '$Name' was not found in PATH."
    }
}

Require-Command "cmake"

$BuildTesting = if ($SkipTests) { "OFF" } else { "ON" }

$ConfigureArgs = @(
    "-S", $Root,
    "-B", $BuildDir,
    "-A", "x64",
    "-DBUILD_TESTING=$BuildTesting"
)

if ($QtRoot) {
    $ResolvedQtRoot = (Resolve-Path $QtRoot).Path
    $ConfigureArgs += "-DCMAKE_PREFIX_PATH=$ResolvedQtRoot"
}

Write-Host "Configuring Meridian..."
& cmake @ConfigureArgs
if ($LASTEXITCODE -ne 0) { throw "CMake configuration failed." }

Write-Host "Building Meridian ($Configuration)..."
& cmake --build $BuildDir --config $Configuration --parallel
if ($LASTEXITCODE -ne 0) { throw "Build failed." }

if (-not $SkipTests) {
    Write-Host "Running regression tests..."
    & ctest --test-dir $BuildDir -C $Configuration --output-on-failure
    if ($LASTEXITCODE -ne 0) { throw "Regression tests failed." }
}

New-Item -ItemType Directory -Force -Path $DistDir | Out-Null
Get-ChildItem $DistDir -Filter "Meridian-Windows-x64*" -ErrorAction SilentlyContinue |
    Remove-Item -Force -Recurse

Write-Host "Creating portable Windows ZIP..."
& cpack --config (Join-Path $BuildDir "CPackConfig.cmake") -C $Configuration -G ZIP -B $DistDir
if ($LASTEXITCODE -ne 0) { throw "Portable ZIP packaging failed." }

$Nsis = Get-Command "makensis.exe" -ErrorAction SilentlyContinue
if ($Nsis) {
    Write-Host "Creating one-file Windows installer..."
    & cpack --config (Join-Path $BuildDir "CPackConfig.cmake") -C $Configuration -G NSIS -B $DistDir
    if ($LASTEXITCODE -ne 0) { throw "NSIS installer packaging failed." }
} else {
    Write-Warning "NSIS was not found. The portable ZIP was created, but the installer EXE was skipped. Install NSIS and run this script again to create it."
}

Write-Host ""
Write-Host "Release files:"
Get-ChildItem $DistDir -Filter "Meridian-Windows-x64*" | ForEach-Object {
    Write-Host "  $($_.FullName)"
}
