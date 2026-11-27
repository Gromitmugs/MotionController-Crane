#!/usr/bin/env bash
# Configure (first time), build and run the CRANE-X7 motion controller on Linux.
#   ./run.sh                        -> checks /dev/ttyUSB0
#   DEVICE=/dev/ttyUSB1 ./run.sh    (only affects the latency check; the port
#                                    the program opens is DEVICENAME in
#                                    inc/crane_parameters.h)
#   NO_SUDO=1 ./run.sh              run without sudo (normal priority)
set -e

PROJECT_DIR="$(cd "$(dirname "$0")" && pwd)"
BUILD_DIR="$PROJECT_DIR/build"
DEVICE="${DEVICE:-/dev/ttyUSB0}"

if [ ! -f "$BUILD_DIR/CMakeCache.txt" ]; then
    cmake -S "$PROJECT_DIR" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Release
fi
cmake --build "$BUILD_DIR" --target control -j"$(nproc)"

# The FTDI USB-serial latency timer defaults to 16 ms, which caps the
# Dynamixel loop far below 500 Hz. It must be 1 ms.
LAT_FILE="/sys/bus/usb-serial/devices/$(basename "$DEVICE")/latency_timer"
if [ -f "$LAT_FILE" ]; then
    LAT="$(cat "$LAT_FILE")"
    if [ "$LAT" != "1" ]; then
        echo "USB latency_timer is ${LAT} ms -- setting it to 1 ms (needs sudo)."
        echo 1 | sudo tee "$LAT_FILE" > /dev/null
    fi
else
    echo "[warning] $LAT_FILE not found -- is the U2D2 plugged in at $DEVICE?"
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
