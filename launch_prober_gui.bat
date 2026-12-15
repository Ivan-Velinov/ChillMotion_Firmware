@echo off
setlocal enabledelayedexpansion
cd /d "%~dp0"

set "VENV_PY=.venv\Scripts\python.exe"

if not exist "%VENV_PY%" (
    echo [ChillMotion] Creating virtual environment in .venv ...
    where uv >nul 2>&1
    if !errorlevel! equ 0 (
        uv venv .venv
    ) else (
        python -m venv .venv
    )
    if errorlevel 1 (
        echo [ChillMotion] ERROR: Failed to create .venv.
        pause
        exit /b 1
    )
)

"%VENV_PY%" -c "import PySide6.QtWidgets, serial, matplotlib, numpy" >nul 2>&1
if errorlevel 1 (
    echo [ChillMotion] Installing missing GUI dependencies from requirements.txt ...
    where uv >nul 2>&1
    if !errorlevel! equ 0 (
        uv pip install --python "%VENV_PY%" -r requirements.txt
    ) else (
        "%VENV_PY%" -m pip install -r requirements.txt
    )
    if errorlevel 1 (
        echo [ChillMotion] ERROR: Dependency installation failed.
        pause
        exit /b 1
    )
)

"%VENV_PY%" -c "import chillmotion" >nul 2>&1
if errorlevel 1 (
    echo [ChillMotion] Installing editable chillmotion package ...
    where uv >nul 2>&1
    if !errorlevel! equ 0 (
        uv pip install --python "%VENV_PY%" --no-deps -e .
    ) else (
        "%VENV_PY%" -m pip install --no-deps -e .
    )
    if errorlevel 1 (
        echo [ChillMotion] ERROR: Editable package installation failed.
        pause
        exit /b 1
    )
)

"%VENV_PY%" -m gui.prober_gui %*
set "EXIT_CODE=%errorlevel%"
if not "%EXIT_CODE%"=="0" (
    echo [ChillMotion] Application exited with error code %EXIT_CODE%.
    pause
)
exit /b %EXIT_CODE%
