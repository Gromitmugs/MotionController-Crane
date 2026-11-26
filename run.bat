@echo off
REM Configure (first time), build and run the CRANE-X7 motion controller.
setlocal

set PROJECT_DIR=%~dp0
set BUILD_DIR=%PROJECT_DIR%build

if not exist "%BUILD_DIR%\CMakeCache.txt" (
    cmake -S "%PROJECT_DIR%." -B "%BUILD_DIR%"
    if %ERRORLEVEL% NEQ 0 (
        echo CMake configure FAILED.
        pause
        exit /b 1
    )
)

cmake --build "%BUILD_DIR%" --config Release --target control
if %ERRORLEVEL% NEQ 0 (
    echo.
    echo Build FAILED. Not running -- fix the errors above first.
    pause
    exit /b 1
)

cd "%BUILD_DIR%\Release"
control.exe

echo.
echo Program exited.
pause
