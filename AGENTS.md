# Developer & agent guide: CRANE-X7 motion controller

Context for anyone (human or AI agent) working on this repository. Read this
before changing control code. It drives a real 7-DOF arm: mistakes move hardware.

## What this is
A 500 Hz real-time controller for one or two **RT CRANE-X7** arms (Dynamixel
XM430-W350 motors; Joint2 is an XM540-W270), in current (torque) mode, with a
disturbance observer (DOB) and reaction-force observer (RFOB). It follows the
University of Tsukuba / Saitama University bilateral-control line of work (see
**References**). Today it provides: a GUI, `idle` (zero current) and
`arm1_position_control` (hold the posture at the moment it is selected),
always-on telemetry, and two-arm configuration. Bilateral (leader/follower)
control is **not implemented yet**.

## Repository layout
The repository is self-contained: every dependency is vendored under `lib/`
and built from source. Do not add references to files outside the repository
or downloads at build time.
```
MotionController-Crane/         (git root)
  AGENTS.md                     this file  (CLAUDE.md imports it)
  README.md                     user-facing docs (config fields, GUI, telemetry)
  CMakeLists.txt, run.bat, run.sh
  config/arm1.json, arm2.json   per-arm config (port, IDs, gains, model...)  <- tune here
  config/layout.json, fonts/    GUI layout (same grid as the reference MotionController)
  inc/, src/                    C++17 sources (see Architecture)
  lib/DynamixelSDK/             vendored ROBOTIS DynamixelSDK 4.0.5 C++ (Apache-2.0)  (do not edit)
  lib/glfw/                     vendored GLFW 3.4 (zlib)  (do not edit)
  lib/imgui/                    vendored Dear ImGui 1.84 + ImPlot 0.10 + gl3w (MIT)  (do not edit)
  reference/dob_test_unified.cpp  original single-file prototype the controller was ported from
  reference/README.md           the papers below, with arXiv links
  tools/analyze_telemetry.py    summarise/plot a telemetry run
  .claude/skills/karpathy-guidelines/  coding guidelines skill for Claude Code
  refs/                         optional local copies of the paper PDFs, NOT in git
  telemetry/, record/, build/   run/build output, NOT in git
```

## Setup, build, run
1. Nothing to install besides a C++17 compiler and CMake >= 3.15 (Windows:
   MSVC; Linux: `build-essential cmake libgl1-mesa-dev`, optionally
   `libglfw3-dev`, otherwise the vendored GLFW is built).
2. **USB latency timer must be 1 ms** on every U2D2 (Windows: Device Manager ->
   port -> Advanced -> Latency Timer, then replug; Linux: `run.sh` sets it).
   At the default 16 ms set-up fails with "There is no status packet!" and
   replies arrive late. The program warns at start-up if it is not 1 ms.
3. Build & run: `run.bat` (Windows) or `run.sh` (Linux; runs with sudo for
   SCHED_FIFO real-time priority).
4. Without hardware: `cmake --build build --config Release --target gui_test`
   opens the GUI with no serial port. There is no simulator and no unit-test
   suite; `control` always talks to the arms.

**Running `control` turns motor torque on at start-up** (zero current, the arm
is limp). Only run it with an operator at the arm. Agents must not start it on
their own.

## Architecture
Threads:
| thread | where | rate | notes |
|---|---|---|---|
| GUI | `main.cc` -> `gui.cc` (main thread, GLFW) | ~50 Hz | reads shared data without locks (display only) |
| control loop | `system_controller::run` | 500 Hz | read_sensor -> calculate_output_command -> write_output -> log |
| Dynamixel I/O, one per enabled arm | `dynamixel_io::io_thread_func` | 500 Hz | GroupSyncWrite goal current + GroupSyncRead current/velocity/position |
| telemetry writer | `telemetry.cc` | 10 Hz flush | also prints events to the console |
| status / keyboard | `main.cc` | 1 Hz / 50 Hz | console only |

Key types:
- `arm_config` (`arm_config.h/.cc`): everything read from `config/armN.json`.
- `robot_system` (`robot_system.h`): `arms[0]` = arm1, `arms[1]` = arm2 (always
  both; disabled arms are skipped everywhere), mode request/state, timing atomics.
- `arm_state`: one arm's config + 8 `joint<double>`.
- `joint`: `data[type][state]` (types: command/response/reference/output;
  states: x, dx, f, f_dis, f_res, inertia, gravity, dob_integral, current_raw,
  current_unclipped, current_present) and `parameter[...]` (from the JSON).
- Code accesses joint data through macros in the reference style, e.g.
  `x_res(n)`, `f_dis(n)`, which expand to `jts[(n)].data[...]` -- a local
  `auto &jts = robot.arms[a].joints;` must be in scope.

Control law per joint (`controller.cc`, `system_controller.cc`), as in the references:
```
tau_ref = J/2*kp*(x_cmd - x) + J/2*kd*(dx_cmd - dx) + kf/2*(tau_cmd - tau_res)
f_out   = tau_ref + f_dis                 (f_dis: DOB output)
tau_res = f_dis - D*dx - g(theta)         (RFOB)
current = clip(f_out / Kt, current_limit)
```
J for Joint1-3 is posture-dependent (`crane::dyn_J1/2/3`), Joint4-8 fixed (JSON).

Adding a control mode: add it to `mc::control_mode` and `control_mode_name()`
in `inc/mode_definition.h`, register a lambda in `src/controller.cc`
(`robot.step() == 0` on its first cycle). It gets a GUI button and a number key.

## Conventions
- **Units:** angle rad, velocity rad/s, torque Nm, current in mA in configs and
  logs (Dynamixel raw current unit = 2.69 mA). Telemetry `x` is rad.
- **Angles are the raw Dynamixel position** x 2pi/4096 (centre 2048 = 180 deg;
  at rest Joint1-3,5 read ~170-200 deg, Joint4 ~20 deg). This matches the
  Motion ReTouch model the dynamics come from. Oaki et al. use a different
  zero (0 = straight up) -- convert if you use their parameters.
- **Joints:** `Joint1`..`Joint7`, `Gripper` = theta1..theta8 in the papers.
  The GUI table numbers them 0..7 (inherited from the reference GUI).
- **Arms:** named by config file (`arm1`, `arm2`). `bilateral_role` is
  `"master"`/`"slave"` (the papers say leader/follower); nothing uses it yet.
- Telemetry columns are `<arm>_<Joint>_<field>`; events are `<arm> <Joint> ...`.
- Comments/README in plain English; keep the reference MotionController's
  naming (`robot_system`, `system_controller`, `register_controller`, macros).

## Safety rules (learned the hard way)
1. **Nothing in the control thread may block** -- no console output, no
   blocking file I/O, no waiting on the GUI. Console writes once froze the
   loop for up to 2.7 s while the motors kept the last current and the arm ran
   away. Use `notify()` / `telemetry::event()` (queued, printed elsewhere).
2. **Keep the I/O watchdog** (`IO_WATCHDOG_S`, 20 ms): if no fresh command
   arrives the I/O thread sends zero current instead of repeating the last one.
3. **Current limits** are clipped per joint and validated at load
   (<= 3209 mA, the XM430's own limit; a larger goal current is silently
   rejected by the motor).
4. **Every control change must be tested on hardware with the arm supported**,
   starting in `idle`, then checked with `tools/analyze_telemetry.py`.
   A simulation agreeing is not enough (see Known issues).
5. Config errors must stop start-up with the file and field named -- don't add
   silent defaults.

## Debugging workflow
Every run writes `telemetry/<date>_<time>/`
(`telemetry.csv` at 500 Hz, `events.log` with the settings used + events).
`python tools/analyze_telemetry.py [run] [--from t --to t]` prints per-joint
summaries (tracking error, saturation, measured vs commanded current, stalls,
watchdog trips) and writes `joints_<arm>.png`, `timing.png`. Ask the operator
for the run folder and analyse it before guessing.

## Known issues and open work
- **The DOB differs from the papers.** `signal_processing.h` computes
  `f_dis = g(J*dx - LPF(f_out)/g)`, which on logged data is about -1x the
  papers' `g/(s+g)(tau_ref - J s dx)` (Yamane 2023 eq. 2). The current gains
  were tuned around this and the arm holds stably, so it is **kept on purpose**.
- **An attempted "fix to match the papers" made Joint1 shake violently and was
  reverted.** It changed, together: the DOB to eq. 2; `dyn_J1` (three
  `sin(2x)` terms -> `sin^2 x`, as in Motion ReTouch eq. 7); link 4's lever arm
  in J1/J2 from `l2` to `l2 + l3` (0.25 m, as the gravity model uses); a
  per-joint torque constant (XM430 2.3179, XM540 3.1317 Nm/A, Oaki et al.,
  instead of 4.1/2.3 = 1.78 for all); and a Joint1-Joint3 coupled inertia
  `M13`. With the upper arm vertical, Joint1 and Joint3 axes align and the two
  joints oscillated in anti-phase at ~5.6 Hz. If you revisit this, apply
  **one change at a time** with a hardware test and telemetry after each.
  (The full attempt exists only as a `git stash` in the old parent `Crane/` repository on the original machine.)
- About 3 failed Dynamixel sync-reads per second (comm result -3001); harmless
  at that rate (the previous reading is reused), but watch it.
- Velocity is the motor's Present Velocity register (0.024 rad/s resolution),
  not pseudo-differentiation of the angle as in the papers.
- Next planned feature: 4-channel bilateral control between arm1 and arm2
  (Yamane 2023 eqs. 5-7; Yamane 2025 for the newer full-dynamics approach).

## References (links: `reference/README.md`; PDFs are not in git)
- Inami, Sakaino, Tsuji, *Motion ReTouch*, [arXiv:2502.20982](https://arxiv.org/abs/2502.20982) -- source of the
  dynamics model (eq. 7, 9) and Table I parameters used here.
- Saigusa, Sakaino, Tsuji, *Imitation Learning for Nonprehensile Manipulation...*,
  [arXiv:2206.10289](https://arxiv.org/abs/2206.10289) -- controller structure, per-joint gains (Table 1).
- Yamane, Saigusa, Sakaino, Tsuji, *Soft and Rigid Object Grasping...*,
  [arXiv:2311.09555](https://arxiv.org/abs/2311.09555) -- 4ch bilateral control, DOB/RFOB equations (1)-(7).
- Yamane et al., *Fast Bilateral Teleoperation ... via Accurate Dynamics Model*,
  [arXiv:2507.06174](https://arxiv.org/abs/2507.06174) -- full M(theta) model, velocity/external-force observer.
- Oaki, Yamane, Inami, Sakaino, *Dynamic Parameter Identification ... CRANE-X7*,
  [arXiv:2605.15949](https://arxiv.org/abs/2605.15949) -- identification method, measured Kt, I/O delay (~1.5 ms).

## Git
This folder is its own repository (history before the move is kept: it was
split out of the earlier `Crane/` repository). `main` is the working,
hardware-tested state. Branch for anything that changes control behaviour.
There is no CI. Do not commit `telemetry/`, `record/`, `refs/`, `build/` or
`.claude/settings.local.json` (all in `.gitignore`).
