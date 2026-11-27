#!/usr/bin/env bash
# Configure (first time), build and run the CRANE-X7 motion controller on Linux.
#   ./run.sh                        sets the USB latency timer of every
#                                   /dev/ttyUSB* to 1 ms, then runs
#   NO_SUDO=1 ./run.sh              run without sudo (normal priority)
# Each arm's port is set in config/arm1.json and config/arm2.json.
set -e

PROJECT_DIR="$(cd "$(dirname "$0")" && pwd)"
BUILD_DIR="$PROJECT_DIR/build"


if [ ! -f "$BUILD_DIR/CMakeCache.txt" ]; then
    cmake -S "$PROJECT_DIR" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Release
fi
cmake --build "$BUILD_DIR" --target control -j"$(nproc)"

# The FTDI USB-serial latency timer defaults to 16 ms, which caps the
# Dynamixel loop far below 500 Hz. It must be 1 ms -- on every U2D2 (one per arm).
found=0
for LAT_FILE in /sys/bus/usb-serial/devices/ttyUSB*/latency_timer; do
    [ -f "$LAT_FILE" ] || continue
    found=1
    DEV="$(basename "$(dirname "$LAT_FILE")")"
    LAT="$(cat "$LAT_FILE")"
    if [ "$LAT" != "1" ]; then
        echo "/dev/$DEV latency_timer is ${LAT} ms -- setting it to 1 ms (needs sudo)."
        echo 1 | sudo tee "$LAT_FILE" > /dev/null
    fi
done
if [ "$found" = "0" ]; then
    echo "[warning] no /dev/ttyUSB* found -- is the U2D2 plugged in?"
fi

cd "$BUILD_DIR"
# sudo lets the control and I/O threads use SCHED_FIFO real-time priority.
# Without it the program still runs, at normal priority.
if [ "$(id -u)" -ne 0 ] && [ "${NO_SUDO:-0}" != "1" ]; then
    # sudo keeps DISPLAY/XAUTHORITY by default; make sure XAUTHORITY is set so
    # root can open the GUI window on your X session.
    export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
    sudo ./control
else
    ./control
fi
