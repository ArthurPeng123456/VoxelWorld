@echo off
setlocal EnableDelayedExpansion

:: ========= 默认值 =========
set "EXE=.\out\build\x64-Release\voxel_world.exe"
set FRAMES=120
set QUERIES=16
set SEED=42
set BODIES=48
set STREAM=2
set OUT_BASE=.\results
set "EXTRA="

:: ========= 解析第一个参数（scheme） =========
set SCHEME=%~1
if "%SCHEME%"=="" (
    echo Usage: RunBenchmarks.bat [dag^|grid^|grid-morton^|vdb^|bvh^|all] [options]
    echo.
    echo Options:
    echo   --exe ^<path^>  --frames ^<n^>  --queries ^<n^>
    echo   --seed ^<n^>  --bodies ^<n^>  --stream-every ^<n^>  --out ^<dir^>
    exit /b 1
)

:: ========= 解析可选参数 =========
shift
:parse_args
if "%~1"=="" goto done_args
if /I "%~1"=="--exe"          set "EXE=%~2" & shift & shift & goto parse_args
if /I "%~1"=="--frames"       set FRAMES=%~2 & shift & shift & goto parse_args
if /I "%~1"=="--queries"      set QUERIES=%~2 & shift & shift & goto parse_args
if /I "%~1"=="--seed"         set SEED=%~2 & shift & shift & goto parse_args
if /I "%~1"=="--bodies"       set BODIES=%~2 & shift & shift & goto parse_args
if /I "%~1"=="--stream-every" set STREAM=%~2 & shift & shift & goto parse_args
if /I "%~1"=="--out"          set OUT_BASE=%~2 & shift & shift & goto parse_args
set "EXTRA=!EXTRA! %~1"
shift
goto parse_args
:done_args

:: ========= 执行 =========
set FAILED=0

:: --- dag ---
if /I "%SCHEME%"=="all" call :run_dag
if /I "%SCHEME%"=="dag" call :run_dag

:: --- grid ---
if /I "%SCHEME%"=="all" call :run_grid
if /I "%SCHEME%"=="grid" call :run_grid

:: --- grid-morton ---
if /I "%SCHEME%"=="all" call :run_grid_morton
if /I "%SCHEME%"=="grid-morton" call :run_grid_morton

:: --- vdb ---
if /I "%SCHEME%"=="all" call :run_vdb
if /I "%SCHEME%"=="vdb" call :run_vdb

:: --- bvh ---
if /I "%SCHEME%"=="all" call :run_bvh
if /I "%SCHEME%"=="bvh" call :run_bvh

exit /b %FAILED%

:: ========= 子例程（用 call :label，不用 goto :label） =========

:run_dag
echo ========================================
echo Running: dag
echo Output : %OUT_BASE%\results-dag
echo ========================================
"%EXE%" --scheme dag --frames %FRAMES% --queries %QUERIES% --seed %SEED% --bodies %BODIES% --stream-every %STREAM% --out "%OUT_BASE%\results-dag" %EXTRA%
if errorlevel 1 set FAILED=1
exit /b

:run_grid
echo ========================================
echo Running: grid
echo Output : %OUT_BASE%\results-grid
echo ========================================
"%EXE%" --scheme grid --frames %FRAMES% --queries %QUERIES% --seed %SEED% --bodies %BODIES% --stream-every %STREAM% --out "%OUT_BASE%\results-grid" %EXTRA%
if errorlevel 1 set FAILED=1
exit /b

:run_grid_morton
echo ========================================
echo Running: grid-morton
echo Output : %OUT_BASE%\results-grid-morton
echo ========================================
"%EXE%" --scheme grid --morton --frames %FRAMES% --queries %QUERIES% --seed %SEED% --bodies %BODIES% --stream-every %STREAM% --out "%OUT_BASE%\results-grid-morton" %EXTRA%
if errorlevel 1 set FAILED=1
exit /b

:run_vdb
echo ========================================
echo Running: vdb
echo Output : %OUT_BASE%\results-vdb
echo ========================================
"%EXE%" --scheme vdb --frames %FRAMES% --queries %QUERIES% --seed %SEED% --bodies %BODIES% --stream-every %STREAM% --out "%OUT_BASE%\results-vdb" %EXTRA%
if errorlevel 1 set FAILED=1
exit /b

:run_bvh
echo ========================================
echo Running: bvh
echo Output : %OUT_BASE%\results-bvh
echo ========================================
"%EXE%" --scheme mesh --frames %FRAMES% --queries %QUERIES% --seed %SEED% --bodies %BODIES% --stream-every %STREAM% --out "%OUT_BASE%\results-bvh" %EXTRA%
if errorlevel 1 set FAILED=1
exit /b