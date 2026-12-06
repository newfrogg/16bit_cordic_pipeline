#!/usr/bin/env bash
# ==============================================================================
# run_demo_uart_win.sh : WSL -> Windows cmd.exe wrapper for demo_cordic_uart.py
#
# Executes demo_cordic_uart.py using Windows Python (for native COMx USB-UART
# access + GUI Matplotlib window) via Windows cmd.exe directly from WSL.
#
# Usage examples:
#   ./run_demo_uart_win.sh --port COM8
#   ./run_demo_uart_win.sh COM8
#   ./run_demo_uart_win.sh --mock
#   ./run_demo_uart_win.sh --install-deps
#   WIN_PYTHON="C:\Path\To\python.exe" ./run_demo_uart_win.sh COM8
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEFAULT_SCOOP_PY='C:\Users\GIAHINH\scoop\apps\python310\current\python.exe'

if ! command -v cmd.exe >/dev/null 2>&1; then
  echo "[WSL WRAPPER] ERROR: cmd.exe not found (WSL Windows interop unavailable)." >&2
  exit 1
fi

win_path_exists() {
  # Note: keep argv tokens unquoted to avoid WSL escaping embedded quotes in cmd.exe
  local res
  res="$(cd /mnt/c && cmd.exe /c if exist "$1" echo YES </dev/null 2>/dev/null | tr -d '\r\n')"
  [[ "$res" == "YES" ]]
}

# 1. Detect Windows Python executable
if [[ -n "${WIN_PYTHON:-}" ]]; then
  WIN_PY="$WIN_PYTHON"
elif win_path_exists "$DEFAULT_SCOOP_PY"; then
  WIN_PY="$DEFAULT_SCOOP_PY"
else
  WIN_PY="python"
fi

# 2. Map workspace directory to Windows drive (prefer Z: mapping; fallback to pushd UNC)
WIN_Z_DIR="Z:${SCRIPT_DIR//\//\\}"
USE_Z_DRIVE=0
if win_path_exists "${WIN_Z_DIR}\\demo_cordic_uart.py"; then
  USE_Z_DRIVE=1
  WIN_WORKDIR="$WIN_Z_DIR"
elif command -v wslpath >/dev/null 2>&1; then
  WIN_WORKDIR="$(wslpath -w "$SCRIPT_DIR")"
else
  echo "[WSL WRAPPER] ERROR: Neither Z:\\ drive mapping nor wslpath is available." >&2
  exit 1
fi

posix_to_win() {
  local p="$1"
  if [[ "$p" == /* ]]; then
    if [[ "$USE_Z_DRIVE" -eq 1 ]]; then
      printf 'Z:%s' "${p//\//\\}"
    else
      wslpath -w "$p"
    fi
  else
    printf '%s' "$p"
  fi
}

# 3. Handle --install-deps or forward arguments cleanly to demo_cordic_uart.py
INSTALL_DEPS=0
if [[ "${1:-}" == "--install-deps" ]]; then
  INSTALL_DEPS=1
  shift
fi

FWD_ARGS=()
EXPECT_LOG_DIR=0
NEXT_IS_PORT=0
for arg in "$@"; do
  if [[ "$EXPECT_LOG_DIR" -eq 1 ]]; then
    FWD_ARGS+=("$(posix_to_win "$arg")")
    EXPECT_LOG_DIR=0
  elif [[ "$NEXT_IS_PORT" -eq 1 ]]; then
    FWD_ARGS+=("$arg")
    NEXT_IS_PORT=0
  elif [[ "$arg" == "--port" ]]; then
    NEXT_IS_PORT=1
  elif [[ "$arg" == --port=* ]]; then
    FWD_ARGS+=("${arg#--port=}")
  elif [[ "$arg" == "--log-dir" ]]; then
    FWD_ARGS+=("$arg")
    EXPECT_LOG_DIR=1
  elif [[ "$arg" == --log-dir=* ]]; then
    val="${arg#--log-dir=}"
    FWD_ARGS+=("--log-dir=$(posix_to_win "$val")")
  else
    FWD_ARGS+=("$arg")
  fi
done

# 4. Generate an ephemeral CRLF .cmd launcher (zero CreateProcess quote-mangling)
TMP_CMD=""
cleanup() {
  if [[ -n "$TMP_CMD" && -f "$TMP_CMD" ]]; then
    rm -f "$TMP_CMD"
  fi
}
trap cleanup EXIT

if [[ "$USE_Z_DRIVE" -eq 1 ]]; then
  TMP_CMD="$(mktemp /tmp/cordic_win_XXXXXX.cmd)"
  TMP_CMD_WIN="Z:${TMP_CMD//\//\\}"
else
  WIN_TMP_DIR="$(cd /mnt/c && cmd.exe /c echo %TEMP% </dev/null 2>/dev/null | tr -d '\r\n')"
  POSIX_TMP_DIR="$(wslpath -u "$WIN_TMP_DIR")"
  TMP_CMD="$(mktemp "${POSIX_TMP_DIR}/cordic_win_XXXXXX.cmd")"
  TMP_CMD_WIN="$(wslpath -w "$TMP_CMD")"
fi

if [[ "$USE_Z_DRIVE" -eq 1 ]]; then
  DIR_ENTER="cd /d \"${WIN_WORKDIR}\""
  DIR_LEAVE=""
else
  DIR_ENTER="pushd \"${WIN_WORKDIR}\""
  DIR_LEAVE="popd"
fi

if [[ "$INSTALL_DEPS" -eq 1 ]]; then
  echo "[WSL WRAPPER] Installing pyserial & matplotlib using Windows Python: $WIN_PY"
  printf '%s\r\n' \
    "@echo off" \
    "$DIR_ENTER" \
    "\"${WIN_PY}\" -m pip install pyserial matplotlib %*" \
    "set RC=%ERRORLEVEL%" \
    ${DIR_LEAVE:+"$DIR_LEAVE"} \
    "exit /b %RC%" > "$TMP_CMD"
else
  printf '%s\r\n' \
    "@echo off" \
    "set PYTHONUTF8=1" \
    "set PYTHONIOENCODING=utf-8" \
    "$DIR_ENTER" \
    "\"${WIN_PY}\" -u demo_cordic_uart.py %*" \
    "set RC=%ERRORLEVEL%" \
    ${DIR_LEAVE:+"$DIR_LEAVE"} \
    "exit /b %RC%" > "$TMP_CMD"
fi

if [[ "$INSTALL_DEPS" -eq 1 ]]; then
  # Redirect stdin from /dev/null so pip install never hangs under WSL PTY
  (cd /mnt/c && cmd.exe /c "$TMP_CMD_WIN" ${FWD_ARGS[@]+"${FWD_ARGS[@]}"} </dev/null)
else
  # Keep interactive TTY stdin/stdout attached for Mode 1/2 prompts & Ctrl+C
  (cd /mnt/c && cmd.exe /c "$TMP_CMD_WIN" ${FWD_ARGS[@]+"${FWD_ARGS[@]}"})
fi
