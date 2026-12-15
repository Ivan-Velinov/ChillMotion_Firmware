#!/usr/bin/env bash
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR" || exit 1

# Include common macOS tool locations when launched by double-clicking in Finder
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:/opt/homebrew/bin:/usr/local/bin:$PATH"

pause_on_error() {
    if [ -t 0 ]; then
        read -r -p "Press Enter to close..."
    fi
}

VENV_PY=".venv/bin/python"

if [ ! -x "$VENV_PY" ]; then
    echo "[ChillMotion] Creating virtual environment in .venv ..."
    if command -v uv >/dev/null 2>&1; then
        uv venv --python ">=3.10" .venv
    else
        PYTHON_BIN=""
        for candidate in python3.13 python3.12 python3.11 python3.10 python3; do
            if command -v "$candidate" >/dev/null 2>&1; then
                PYTHON_BIN="$candidate"
                break
            fi
        done

        if [ -z "$PYTHON_BIN" ]; then
            echo "[ChillMotion] ERROR: Python 3.10+ not found. Please install Python 3 or uv."
            pause_on_error
            exit 1
        fi

        "$PYTHON_BIN" -m venv .venv
    fi

    if [ $? -ne 0 ] || [ ! -x "$VENV_PY" ]; then
        echo "[ChillMotion] ERROR: Failed to create .venv."
        pause_on_error
        exit 1
    fi
fi

if ! "$VENV_PY" -c "import PySide6.QtWidgets, serial, matplotlib, numpy" >/dev/null 2>&1; then
    echo "[ChillMotion] Installing missing GUI dependencies from requirements.txt ..."
    if command -v uv >/dev/null 2>&1; then
        uv pip install --python "$VENV_PY" -r requirements.txt
    else
        "$VENV_PY" -m pip install -r requirements.txt
    fi

    if [ $? -ne 0 ]; then
        echo "[ChillMotion] ERROR: Dependency installation failed."
        pause_on_error
        exit 1
    fi
fi

if ! "$VENV_PY" -c "import chillmotion" >/dev/null 2>&1; then
    echo "[ChillMotion] Installing editable chillmotion package ..."
    if command -v uv >/dev/null 2>&1; then
        uv pip install --python "$VENV_PY" --no-deps -e .
    else
        "$VENV_PY" -m pip install --no-deps -e .
    fi

    if [ $? -ne 0 ]; then
        echo "[ChillMotion] ERROR: Editable package installation failed."
        pause_on_error
        exit 1
    fi
fi

"$VENV_PY" -m gui.prober_gui "$@"
EXIT_CODE=$?
if [ "$EXIT_CODE" -ne 0 ]; then
    echo "[ChillMotion] Application exited with error code $EXIT_CODE."
    pause_on_error
fi
exit "$EXIT_CODE"
