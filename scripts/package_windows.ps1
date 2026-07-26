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
$InstallerName = "Meridian-Windows-x64.exe"
$InstallerPath = Join-Path $DistDir $InstallerName

function Require-Command([string]$Name) {
    $command = Get-Command $Name -ErrorAction SilentlyContinue
    if (-not $command) {
        throw "Required command '$Name' was not found in PATH."
    }
    return $command
}

function Find-MakeNsis {
    $command = Get-Command "makensis.exe" -ErrorAction SilentlyContinue
    if ($command) {
        return $command.Source
    }

    $candidates = @(
        "${env:ProgramFiles(x86)}\NSIS\makensis.exe",
        "${env:ProgramFiles}\NSIS\makensis.exe",
        "C:\ProgramData\chocolatey\bin\makensis.exe"
    )

    foreach ($candidate in $candidates) {
        if ($candidate -and (Test-Path $candidate)) {
            return (Resolve-Path $candidate).Path
        }
    }

    $searchRoots = @(
        "C:\Program Files (x86)\NSIS",
        "C:\Program Files\NSIS",
        "C:\ProgramData\chocolatey\lib"
    )

    foreach ($searchRoot in $searchRoots) {
        if (-not (Test-Path $searchRoot)) { continue }
        $match = Get-ChildItem $searchRoot -Filter "makensis.exe" -File -Recurse -ErrorAction SilentlyContinue |
            Select-Object -First 1
        if ($match) {
            return $match.FullName
        }
    }

    throw "NSIS was not found. Install NSIS 3.03 or newer before packaging Meridian."
}

Require-Command "cmake" | Out-Null
$MakeNsis = Find-MakeNsis
$NsisDirectory = Split-Path -Parent $MakeNsis
$env:PATH = "$NsisDirectory;$env:PATH"

Write-Host "Using NSIS: $MakeNsis"
& $MakeNsis /VERSION
if ($LASTEXITCODE -ne 0) { throw "NSIS validation failed." }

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

Write-Host "Creating the single-download Windows installer..."
& cpack --config (Join-Path $BuildDir "CPackConfig.cmake") `
    -C $Configuration -G NSIS -B $DistDir
if ($LASTEXITCODE -ne 0) { throw "NSIS installer packaging failed." }

if (-not (Test-Path $InstallerPath)) {
    $generatedInstaller = Get-ChildItem $DistDir -Filter "*.exe" -File |
        Select-Object -First 1
    if (-not $generatedInstaller) {
        throw "Packaging completed without producing an installer EXE."
    }
    Move-Item -Force $generatedInstaller.FullName $InstallerPath
}

Write-Host ""
Write-Host "Windows installer ready:"
Write-Host "  $InstallerPath"
