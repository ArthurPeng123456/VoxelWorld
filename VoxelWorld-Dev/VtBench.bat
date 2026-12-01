@echo off
setlocal EnableDelayedExpansion

:: ========= 默认值 =========
set "EXE=.\out\build\x64-RelWithDebInfo-VTune\voxel_world.exe"
set "VTUNE=C:\Program Files (x86)\Intel\oneAPI\vtune\latest\bin64\vtune.exe"
set "ANALYSIS=hotspots"
set FRAMES=120
set QUERIES=16
set SEED=42
set BODIES=48
set STREAM=2
set WARMUP=12
set OUT_BASE=.\vtune-results
set "EXTRA="

rem sweep test sampling for the --sweep-test path, independent of FRAMES/QUERIES above
set SWINV=8
set SWFRM=300
set SDENSITY=1
set "SWSTRESS="

:: ========= 生成唯一时间戳 =========
for /f %%I in ('powershell -NoProfile -Command "Get-Date -Format yyyyMMdd-HHmmss"') do set "STAMP=%%I"

:: ========= 解析第一个参数 =========
set "SCHEME=%~1"
if "%SCHEME%"=="" (
    echo Usage: VtuneBench.bat [dag^|grid^|grid-morton^|vdb^|bvh^|all^|sweep-mesh^|sweep-grid^|sweep-dag^|sweep-vdb^|sweep-all] [options]
    echo.
    echo Options:
    echo   --analysis ^<hotspots^|uarch-exploration^|memory-access^|threading^>
    echo   --exe ^<path^> --vtune ^<path^>
    echo   --frames ^<n^> --queries ^<n^> --seed ^<n^>
    echo   --bodies ^<n^> --stream-every ^<n^> --warmup ^<n^>
    echo   --out ^<dir^>
    echo.
    echo Sweep options, sweep-* schemes only:
    echo   --sweep-invokers ^<n^>  invokers in the cast list, default 8
    echo   --sweep-frames ^<n^>    measured frames, default 300
    echo   --density ^<m^>         LOD0 spacing in metres, default 1
    echo   --stress               use the capsule stress scenarios
    echo.
    echo NULL args for voxel_world.exe, for example --global --capsule-stress
    exit /b 1
)

shift
:parse_args
if "%~1"=="" goto done_args
if /I "%~1"=="--analysis"      set "ANALYSIS=%~2" & shift & shift & goto parse_args
if /I "%~1"=="--exe"           set "EXE=%~2" & shift & shift & goto parse_args
if /I "%~1"=="--vtune"         set "VTUNE=%~2" & shift & shift & goto parse_args
if /I "%~1"=="--frames"        set FRAMES=%~2 & shift & shift & goto parse_args
if /I "%~1"=="--queries"       set QUERIES=%~2 & shift & shift & goto parse_args
if /I "%~1"=="--seed"          set SEED=%~2 & shift & shift & goto parse_args
if /I "%~1"=="--bodies"        set BODIES=%~2 & shift & shift & goto parse_args
if /I "%~1"=="--stream-every"  set STREAM=%~2 & shift & shift & goto parse_args
if /I "%~1"=="--warmup"        set WARMUP=%~2 & shift & shift & goto parse_args
if /I "%~1"=="--out"           set "OUT_BASE=%~2" & shift & shift & goto parse_args
if /I "%~1"=="--sweep-invokers" set SWINV=%~2 & shift & shift & goto parse_args
if /I "%~1"=="--sweep-frames"  set SWFRM=%~2 & shift & shift & goto parse_args
if /I "%~1"=="--density"       set SDENSITY=%~2 & shift & shift & goto parse_args
if /I "%~1"=="--stress"        set "SWSTRESS=--sweep-stress" & shift & goto parse_args
set "EXTRA=!EXTRA! %~1"
shift
goto parse_args
:done_args

if not exist "%EXE%" goto missing_exe
if not exist "%VTUNE%" goto missing_vtune
goto paths_ok

:missing_exe
echo ERROR: executable not found: %EXE%
echo Build RelWithDebInfo with VOXEL_ENABLE_ITT=ON first, or pass --exe.
exit /b 1

:missing_vtune
echo ERROR: VTune not found: %VTUNE%
exit /b 1

:paths_ok
set "RUN_ROOT=%OUT_BASE%\%STAMP%"
if not exist "%RUN_ROOT%" mkdir "%RUN_ROOT%"
set FAILED=0

if /I "%SCHEME%"=="all" call :run bvh mesh ""
if /I "%SCHEME%"=="bvh" call :run bvh mesh ""

if /I "%SCHEME%"=="all" call :run grid grid ""
if /I "%SCHEME%"=="grid" call :run grid grid ""

if /I "%SCHEME%"=="all" call :run grid-morton grid "--morton"
if /I "%SCHEME%"=="grid-morton" call :run grid-morton grid "--morton"

if /I "%SCHEME%"=="all" call :run dag dag ""
if /I "%SCHEME%"=="dag" call :run dag dag ""

if /I "%SCHEME%"=="all" call :run vdb vdb ""
if /I "%SCHEME%"=="vdb" call :run vdb vdb ""

if /I "%SCHEME%"=="sweep-mesh" call :run_sweep mesh
if /I "%SCHEME%"=="sweep-grid" call :run_sweep grid
if /I "%SCHEME%"=="sweep-dag"  call :run_sweep dag
if /I "%SCHEME%"=="sweep-vdb"  call :run_sweep vdb
if /I "%SCHEME%"=="sweep-all" (
    call :run_sweep mesh
    call :run_sweep grid
    call :run_sweep dag
    call :run_sweep vdb
)

echo.
echo VTune results: %RUN_ROOT%
exit /b %FAILED%

:run
set "NAME=%~1"
set "SCHEME_ARG=%~2"
set "MORTON_ARG=%~3"
set "RESULT_DIR=%RUN_ROOT%\%NAME%"
set "CSV_DIR=%RUN_ROOT%\results-%NAME%"

if not exist "%CSV_DIR%" mkdir "%CSV_DIR%"

echo ========================================
echo VTune analysis: %ANALYSIS%
echo Scheme        : %NAME%
echo Result        : %RESULT_DIR%
echo Benchmark CSV : %CSV_DIR%
echo ========================================

"%VTUNE%" -collect %ANALYSIS% -result-dir "%RESULT_DIR%" -- "%EXE%" --scheme %SCHEME_ARG% %MORTON_ARG% --voxel-density %SDENSITY% --frames %FRAMES% --queries %QUERIES% --seed %SEED% --bodies %BODIES% --stream-every %STREAM% --warmup %WARMUP% --out "%CSV_DIR%" %EXTRA%
if errorlevel 1 (
    set FAILED=1
    exit /b
)

"%VTUNE%" -report hotspots -r "%RESULT_DIR%" -format csv -report-output "%RESULT_DIR%\hotspots.csv"
"%VTUNE%" -report summary -r "%RESULT_DIR%" -format text -report-output "%RESULT_DIR%\summary.txt"
exit /b

:run_sweep
set "SB=%~1"
set "RESULT_DIR=%RUN_ROOT%\sweep-%SB%"

echo ========================================
echo VTune sweep : %ANALYSIS%
echo Backend     : %SB%
echo Sample      : %SWINV% invokers x 21 casts x %SWFRM% frames, density %SDENSITY% m
echo Result      : %RESULT_DIR%
echo ========================================

"%VTUNE%" -collect %ANALYSIS% -result-dir "%RESULT_DIR%" -- "%EXE%" --sweep-backend %SB% --sweep-invokers %SWINV% --sweep-frames %SWFRM% --voxel-density %SDENSITY% %SWSTRESS% %EXTRA%
if errorlevel 1 (
    set FAILED=1
    exit /b
)

"%VTUNE%" -report hotspots -r "%RESULT_DIR%" -format csv -report-output "%RESULT_DIR%\hotspots.csv"
"%VTUNE%" -report summary -r "%RESULT_DIR%" -format text -report-output "%RESULT_DIR%\summary.txt"
exit /b
