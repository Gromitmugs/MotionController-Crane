# MotionController-Crane

Real-time motion controller for the CRANE-X7 (Dynamixel, Windows or Linux),
structured after `MotionController-main` and using the DOB controller from
`dob_test_unified.cpp`.

Both platforms use the DynamixelSDK in `../DynamixelSDK/c++`. To use another
location, pass `-DDXL_SDK_ROOT=...` when you configure.

## Build & run: Windows
```
run.bat
```
This configures `build/` the first time, builds `control.exe` (Release) and runs it.
It links the prebuilt `build/win64/output/dxl_x64_cpp.dll` from the SDK.
The serial port is `COM3`.

## Build & run: Linux
```
sudo apt install build-essential cmake
sudo usermod -aG dialout $USER   # serial port access; log out and in again
chmod +x run.sh
./run.sh
```
- On Linux the SDK core is compiled from source as part of this build, so you
  don't need to install it separately.
- The serial port is `/dev/ttyUSB0`. To change it, edit `DEVICENAME` in
  `inc/crane_parameters.h`.
- `run.sh` sets the FTDI **USB latency timer to 1 ms**. The default is 16 ms,
  which would limit the loop to roughly 60 Hz. The setting is lost when the
  U2D2 is unplugged, and `run.sh` sets it again each time.
- `run.sh` starts the program with `sudo` so the control and I/O threads can use
  `SCHED_FIFO` real-time priority. Run `NO_SUDO=1 ./run.sh` to skip that. The
  program then prints a warning and runs at normal priority.

## Keys (in place of the reference GUI buttons)
| key | action |
|-----|--------|
| `0` | idle: zero current on every joint, so **the arm goes limp** |
| `1` | position_control: hold the posture the arm is in when you press `1` (same as `dob_test_unified.cpp`) |
| `q` / Esc / Ctrl+C | stop, disable torque, save `crane_motion_log.csv` |

## Where to edit
- **Target position**: none to edit. Position the arm, then press `1`. The held posture is captured in `src/controller.cc`.
- **Start-up mode**: `INITIAL_CONTROL_MODE` in `src/main.cc`.
- **Gains, DOB cutoffs, current clips, serial port, model**: `inc/crane_parameters.h`.
- **OS-specific code** (timer, thread priority, keyboard): `inc/platform.h` and `src/platform.cc`.
- **New control mode**: add an entry to `mc::control_mode` in `inc/mode_definition.h`
  and its name to `control_mode_name()`, then register a lambda in
  `src/controller.cc`. Its number key selects it automatically.

## Control loop (every 2 ms)
1. `read_sensor`: angle and velocity from the I/O thread, J_eff(q), gravity(q),
   and tau_res = tau_dis_hat - D*dq - g.
2. `calculate_output_command`: runs the mode's controller, which sets `f_out` (Nm).
3. `update_disturbance_observer`: ZOH DOB from `f_out`. It runs in every mode.
4. `convert_torque_to_current`: per-joint clip, then send to the GroupSyncWrite I/O thread.

## Layout
- `inc/`: headers (`mode_definition.h`, `joint_parameter_definition.h`, `robot_system.h`, ...)
- `src/`: `main.cc`, `system_controller.cc`, `controller.cc`, `dynamixel_io.cc`, `platform.cc`
