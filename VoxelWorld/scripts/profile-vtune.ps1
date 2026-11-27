[CmdletBinding()]
param(
    [ValidateSet('hotspots', 'uarch-exploration', 'memory-access', 'threading')]
    [string]$Analysis = 'hotspots',

    [ValidateSet('mesh', 'grid', 'dag', 'vdb')]
    [string]$Scheme = 'dag',

    [int]$Frames = 120,
    [int]$Queries = 16,
    [int]$Seed = 42,
    [int]$Bodies = 48,
    [int]$StreamEvery = 2,
    [int]$Warmup = 12,
    [switch]$Morton,
    [switch]$Global,
    [switch]$ShowGui,
    [string]$ResultRoot = (Join-Path $PSScriptRoot '..\vtune-results'),
    [string]$VTuneRoot = 'C:\Program Files (x86)\Intel\oneAPI\vtune\latest'
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$repo = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$buildDir = Join-Path $repo 'out\build\x64-RelWithDebInfo-VTune'
$executable = Join-Path $buildDir 'voxel_world.exe'
$cmake = 'C:\Program Files\Microsoft Visual Studio\18\Professional\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe'
$ninja = 'C:\Program Files\Microsoft Visual Studio\18\Professional\Common7\IDE\CommonExtensions\Microsoft\CMake\Ninja\ninja.exe'
$vtune = Join-Path $VTuneRoot 'bin64\vtune.exe'

if (!(Test-Path -LiteralPath $vtune)) {
    throw "VTune not found: $vtune. Set -VTuneRoot to the VTune installation directory."
}

if (!(Test-Path -LiteralPath $cmake)) {
    throw "CMake not found: $cmake. Install Visual Studio C++ CMake tools."
}

$configureArgs = @(
    '-S', $repo,
    '-B', $buildDir,
    '-G', 'Ninja',
    '-DCMAKE_BUILD_TYPE=RelWithDebInfo',
    "-DCMAKE_MAKE_PROGRAM=$ninja",
    '-DVOXEL_ENABLE_ITT=ON',
    "-DVOXEL_ITT_ROOT=$VTuneRoot",
    '-DVOXEL_OPENVDB_INSTALL_ROOT=G:/VoxelWorld/openvdb-14.0.0/out/install',
    "-DTBB_DIR=C:/Program Files (x86)/Intel/oneAPI/tbb/latest/lib/cmake/tbb"
)

& $cmake @configureArgs
if ($LASTEXITCODE -ne 0) { throw "CMake configure failed ($LASTEXITCODE)." }
& $cmake --build $buildDir --target voxel_world --parallel
if ($LASTEXITCODE -ne 0) { throw "Build failed ($LASTEXITCODE)." }

$timestamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$resultBase = if ([IO.Path]::IsPathRooted($ResultRoot)) { $ResultRoot } else { Join-Path $repo $ResultRoot }
$resultDir = [IO.Path]::GetFullPath((Join-Path $resultBase "$Analysis-$Scheme-$timestamp"))
$benchmarkOutput = Join-Path $repo "vtune-csv-$Scheme-$timestamp"
New-Item -ItemType Directory -Force -Path (Split-Path -Parent $resultDir) | Out-Null
New-Item -ItemType Directory -Force -Path $benchmarkOutput | Out-Null

$appArgs = @(
    '--scheme', $Scheme,
    '--frames', $Frames,
    '--queries', $Queries,
    '--seed', $Seed,
    '--bodies', $Bodies,
    '--stream-every', $StreamEvery,
    '--warmup', $Warmup,
    '--out', $benchmarkOutput
)
if ($Morton) { $appArgs += '--morton' }
if ($Global) { $appArgs += '--global' }

Write-Host "Collecting $Analysis for $Scheme..." -ForegroundColor Cyan
Write-Host "Result: $resultDir"
& $vtune '-collect' $Analysis '-result-dir' $resultDir '--' $executable @appArgs
if ($LASTEXITCODE -ne 0) { throw "VTune collection failed ($LASTEXITCODE)." }

$reportPath = Join-Path $resultDir 'top-down.csv'
& $vtune '-report' 'hotspots' '-r' $resultDir '-format' 'csv' '-report-output' $reportPath
if ($LASTEXITCODE -ne 0) { throw "VTune report failed ($LASTEXITCODE)." }

Write-Host "VTune result: $resultDir" -ForegroundColor Green
Write-Host "CSV summary: $reportPath" -ForegroundColor Green
Write-Host "Benchmark CSV: $benchmarkOutput" -ForegroundColor Green

if ($ShowGui) {
    & $vtune '-gui' $resultDir
}
