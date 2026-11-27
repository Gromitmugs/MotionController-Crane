# MotionController-Crane

Real-time motion controller for the CRANE-X7 (Dynamixel, Windows or Linux),
structured after `MotionController-main` and using the DOB controller from
`dob_test_unified.cpp` (kept in `reference/`).

The repository is self-contained: DynamixelSDK 4.0.5, GLFW 3.4, Dear ImGui and
ImPlot are vendored under `lib/` and built from source; nothing is downloaded.
Developers and AI agents: read `AGENTS.md` first.

## Build & run: Windows
```
run.bat
```
This configures `build/` the first time, builds `control.exe` (Release) and runs it.
The Dynamixel SDK is compiled into `control.exe` (no DLL).
Each arm's serial port is set in its config file (see **Arm configuration** below).
- Set the U2D2's USB **latency timer to 1 ms**: Device Manager -> Ports -> USB Serial Port (COMx) ->
  Port Settings -> Advanced -> Latency Timer. Then replug it. At the default 16 ms, replies arrive
  late, set-up fails with `There is no status packet!` and the loop can't run at 500 Hz.

## Build & run: Linux
```
sudo apt install build-essential cmake libglfw3-dev libgl1-mesa-dev
sudo usermod -aG dialout $USER   # serial port access; log out and in again
chmod +x run.sh
./run.sh
```
- On Linux the SDK core is compiled from source as part of this build, so you
  don't need to install it separately.
- Each arm's port (`/dev/ttyUSB0`, ...) is set in its config file (see **Arm configuration**).
- `run.sh` sets the FTDI **USB latency timer to 1 ms**. The default is 16 ms,
  which would limit the loop to roughly 60 Hz. The setting is lost when the
  U2D2 is unplugged, and `run.sh` sets it again each time.
- `run.sh` starts the program with `sudo` so the control and I/O threads can use
  `SCHED_FIFO` real-time priority. Run `NO_SUDO=1 ./run.sh` to skip that. The
  program then prints a warning and runs at normal priority.

## GUI
The same window as the reference MotionController (Dear ImGui 1.84 + ImPlot 0.10
from its `lib/imgui`, Roboto font, panels placed by `config/layout.json` on a
6x5 grid):

| panel | contents |
|-------|----------|
| `display_robot` | `Mode: n`, then task time / period [us] for compute_engine, read_sensor, write_output and the Dynamixel I/O thread; per joint: position [rad], velocity [rad/s], goal current [mA], time [s] |
| `plot_state` | last 5 s of Joint1-3 angle, DOB torque `f_dis` and held target `x_cmd` |
| `record_mode_selection` | `record` / `stop`: writes `record/<date>_<time>.csv` (same columns as the log) |
| `button` | `start` / `stop` only print, as in the reference; `close` closes the window |
| `control_mode_selection` | one button per mode: `idle` (every arm: torque on but zero current, so **the arms are limp**), `arm1_position_control` (read arm1's current posture and hold it; arm2 stays at zero current) |

Closing the window (or `q` in it) stops the program: torque off, `crane_motion_log.csv` saved.
To change the plotted signals, edit `plot_state()` in `inc/gui_widget.h`.
`gui_test` opens the GUI without the robot: `cmake --build build --config Release --target gui_test`.

Terminal keys still work too: `0`/`1` select the mode, `q` / Esc / Ctrl+C quit.
If the window can't open (no display), the program keeps running with these keys.

## Telemetry (always on)
Every run writes `telemetry/<date>_<time>/`:
- `telemetry.csv`: one row per control cycle (500 Hz). Per joint: angle, velocity, target, `f_ref`, `f_out`,
  DOB `f_dis`, `f_res`, model `J` and `g`, current **asked** (before the clip), **sent** and **measured** by
  the motor. Also: cycle period, loop time, age of the Dynamixel data, read failures.
- `events.log`: the settings used (gains, DOB cutoffs, current clips), then events: mode changes, current
  saturation start/end, tracking error > 10 deg, fast motion > 3 rad/s while holding, late cycles,
  stale or failed Dynamixel reads.

It is written by a background thread and flushed every 100 ms, so a crash or a closed console loses at
most the last ~100 ms. After a bad run:
```
python tools/analyze_telemetry.py                 # newest run: summary + joints_<arm>.png, timing.png
python tools/analyze_telemetry.py --from 12 --to 15   # zoom in
```
Thresholds for events are at the top of the telemetry section in `src/system_controller.cc`.

## Arm configuration (`config/arm1.json`, `config/arm2.json`)
One file per arm. Everything you would tune is here; the program reads both at start-up and stops with
a message naming the file and field if something is missing or invalid.

| field | meaning |
|-------|---------|
| `enabled` | `false`: the arm is not connected, controlled or logged (arm2 until it is plugged in) |
| `bilateral_role` | `"master"` or `"slave"`. Recorded only; no bilateral controller yet |
| `port` | `{"windows": "COM3", "linux": "/dev/ttyUSB0"}`. Each arm needs its own U2D2 / port |
| `baudrate` | Dynamixel bus baud rate (CRANE-X7: 3000000) |
| `dynamics` | model parameters (Table I): `m2 m3 m4` [kg], `c2 c3 c4 l2 l3` [m], `Ix2 Ix3 Iy2` [kg m^2], `grav`, `J_floor` |
| `joints.<JointN>.id` | Dynamixel ID. CRANE-X7 factory IDs are Joint1=2 ... Gripper=9 |
| `joints.<JointN>.active` | `false`: read only, never sent current |
| `joints.<JointN>.inertia` | nominal inertia J_n [kg m^2], or `"model"` for the posture-dependent J (Joint1-3 only) |
| `joints.<JointN>.gravity` | subtract the model gravity torque (Joint2-4 only) |
| `joints.<JointN>.friction_D` | viscous friction [Nm s/rad] |
| `joints.<JointN>.dob_cutoff` | DOB cutoff [rad/s] |
| `joints.<JointN>.kp`, `kd`, `kf` | gains: Kp_eff = J/2*kp, Kd_eff = J/2*kd, Kf_eff = kf/2 |
| `joints.<JointN>.current_limit_mA` | goal-current clip [mA] (1 raw unit = 2.69 mA) |

To add the second arm: set its `port`, check the `id`s, set `"enabled": true` in `config/arm2.json`, and
set its USB latency timer to 1 ms. At start-up the program warns if a port's latency timer isn't 1 ms.

## Where to edit
- **Target position**: none to edit. Position arm1, then click `arm1_position_control` (or press `1`). The held posture is captured in `src/controller.cc`.
- **Start-up**: the program connects every enabled arm, sets current-control mode and turns torque on,
  then starts in `idle` (zero current). Select `arm1_position_control` to hold arm1 where it is.
- **Ports, IDs, gains, inertias, friction, DOB cutoffs, current limits, model**: `config/arm1.json`, `config/arm2.json`.
- **Fixed hardware constants and the model equations**: `inc/crane_parameters.h`.
- **OS-specific code** (timer, thread priority, keyboard): `inc/platform.h` and `src/platform.cc`.
- **New control mode**: add an entry to `mc::control_mode` in `inc/mode_definition.h`
  and its name to `control_mode_name()`, then register a lambda in
  `src/controller.cc`. It gets a GUI button and a number key automatically.

## Control loop (every 2 ms)
1. `read_sensor`: angle and velocity from the I/O thread, J_eff(q), gravity(q),
   and tau_res = tau_dis_hat - D*dq - g.
2. `calculate_output_command`: runs the mode's controller, which sets `f_out` (Nm).
3. `update_disturbance_observer`: ZOH DOB from `f_out`. It runs in every mode.
4. `convert_torque_to_current`: per-joint clip, then send to the GroupSyncWrite I/O thread.

## Layout
- `inc/`: headers (`mode_definition.h`, `joint_parameter_definition.h`, `robot_system.h`, ...)
- `src/`: `main.cc`, `system_controller.cc`, `controller.cc`, `dynamixel_io.cc`, `platform.cc`, `gui.cc`, `gui_test.cc`
- `inc/gui.h`, `inc/gui_widget.h`, `inc/layout.h`: GUI window, panels, layout reader
- `lib/imgui/`: Dear ImGui + ImPlot + gl3w, copied from the reference
- `config/`: `layout.json`, `fonts/Roboto-Medium.ttf`
