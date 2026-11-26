# MotionController-Crane

Real-time motion controller for the CRANE-X7 (Dynamixel, Windows), structured
after `MotionController-main` and using the DOB controller from
`dob_test_unified.cpp`.

## Build & run
```
run.bat
```
This configures `build/` the first time, builds `control.exe` (Release) and runs it.
It needs the DynamixelSDK, already built, in `../DynamixelSDK/c++`. To use another
location, pass `-DDXL_SDK_ROOT=...` when you configure.

## Keys (in place of the reference GUI buttons)
| key | action |
|-----|--------|
| `0` | idle: zero current on every joint, so **the arm goes limp** |
| `1` | position_control: move to `TARGET_POSITION_DEG` and hold |
| `q` / Esc / Ctrl+C | stop, disable torque, save `crane_motion_log.csv` |

## Where to edit
- **Target position**: `TARGET_POSITION_DEG` and `MOVE_DURATION_S` in `src/controller.cc`.
- **Start-up mode**: `INITIAL_CONTROL_MODE` in `src/main.cc`.
- **Gains, DOB cutoffs, current clips, COM port, model**: `inc/crane_parameters.h`.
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
- `src/`: `main.cc`, `system_controller.cc`, `controller.cc`, `dynamixel_io.cc`
