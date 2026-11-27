"""Summarise and plot a CRANE-X7 telemetry run.

    python tools/analyze_telemetry.py              # newest run in telemetry/
    python tools/analyze_telemetry.py <run dir>    # a specific run
    python tools/analyze_telemetry.py --from 12 --to 15   # zoom to t = 12..15 s
    python tools/analyze_telemetry.py --no-show    # only write the PNGs

Prints a per-joint summary (worst tracking error, current saturation, how far
the DOB estimate went, measured vs commanded current), lists events.log, and
saves into the run directory:
    joints.png   per active joint: angle vs target | torques | currents | velocity
    timing.png   control period, loop time, age of the Dynamixel data
Vertical lines mark mode changes (blue) and saturation / tracking events (red).
"""
import argparse
import re
import sys
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent
JOINTS = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6", "Joint7", "Gripper"]
MODES = {0: "idle", 1: "position_control"}


def newest_run():
    runs = sorted(p for p in (ROOT / "telemetry").glob("*") if (p / "telemetry.csv").exists())
    if not runs:
        sys.exit(f"No telemetry runs in {ROOT / 'telemetry'}")
    return runs[-1]


def read_events(run):
    events, settings = [], []
    path = run / "events.log"
    if not path.exists():
        return events, settings
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        m = re.match(r"t=([-\d.]+)\s+(.*)", line)
        if m:
            events.append((float(m.group(1)), m.group(2)))
        elif line.strip():
            settings.append(line)
    return events, settings


def summarise(df, events, settings):
    print("\n".join(settings))
    dur = df.t.iloc[-1] - df.t.iloc[0] if len(df) else 0.0
    print(f"\nSamples: {len(df)}  duration {dur:.1f} s  ({len(df) / max(dur, 1e-9):.0f} Hz)")
    dt = df.dt_ms
    print(f"Control period: median {dt.median():.2f} ms, p99 {dt.quantile(.99):.2f} ms, max {dt.max():.2f} ms, "
          f"{(dt > 4).sum()} cycles > 4 ms")
    age = df.io_age_us[df.io_age_us >= 0] / 1000
    if len(age):
        print(f"Dynamixel data age: median {age.median():.2f} ms, max {age.max():.2f} ms")
    print(f"Failed Dynamixel reads: {int(df.io_skipped.iloc[-1] - df.io_skipped.iloc[0])}")
    gaps = df.t.diff()
    stalls = gaps[gaps > 0.05]
    print(f"Control loop stalls > 50 ms: {len(stalls)}, total {stalls.sum():.2f} s, longest {gaps.max() * 1000:.0f} ms")
    if "io_watchdog" in df:
        print(f"I/O watchdog (zero current sent, no fresh command): "
              f"{int(df.io_watchdog.iloc[-1] - df.io_watchdog.iloc[0])} I/O cycles")

    hold = df["mode"] != 0
    print(f"\nTime holding (mode != idle): {hold.sum() / max(len(df), 1) * dur:.1f} s")
    print(f"{'joint':8} {'max|err|':>10} {'sat %':>6} {'max|f_dis|':>10} {'max|f_out|':>10} "
          f"{'max|i_ask|':>10} {'clip':>6} {'max|i_meas-i_cmd|':>17} {'max|dx|':>8}")
    for j in JOINTS:
        if f"{j}_x" not in df:
            continue
        clip = df[f"{j}_i_cmd_mA"].abs().max()
        d = df[hold] if hold.any() else df
        err = np.degrees((d[f"{j}_x_cmd"] - d[f"{j}_x"]).abs()).max() if hold.any() else float("nan")
        sat = (d[f"{j}_i_unclipped_mA"].abs() > d[f"{j}_i_cmd_mA"].abs() + 1).mean() * 100
        mismatch = (d[f"{j}_i_present_mA"] - d[f"{j}_i_cmd_mA"]).abs().max()
        print(f"{j:8} {err:7.1f}deg {sat:6.1f} {d[f'{j}_f_dis'].abs().max():10.3f} {d[f'{j}_f_out'].abs().max():10.3f} "
              f"{d[f'{j}_i_unclipped_mA'].abs().max():9.0f}m {clip:5.0f}m {mismatch:16.0f}m "
              f"{d[f'{j}_dx'].abs().max():8.2f}")
    print("  err = |target - angle| while holding; sat % = share of holding time the current was clipped;\n"
          "  i_ask = current asked for before the clip; i_meas = current the motor measured.")

    print(f"\nEvents ({len(events)}):")
    for t, msg in events[:200]:
        print(f"  t={t:8.3f}  {msg}")
    if len(events) > 200:
        print(f"  ... {len(events) - 200} more in events.log")


def mark_events(ax, events, t0, t1, joint=None):
    for t, msg in events:
        if joint and not msg.startswith("mode") and not msg.startswith(joint + " "):
            continue
        if t0 <= t <= t1:
            if msg.startswith("mode"):
                ax.axvline(t, color="tab:blue", lw=0.8, alpha=0.6)
            elif "SATURATED" in msg or "tracking error" in msg and "back" not in msg:
                ax.axvline(t, color="tab:red", lw=0.6, alpha=0.4)


def plot(df, events, run, show):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = df.t
    t0, t1 = t.iloc[0], t.iloc[-1]
    active = [j for j in JOINTS if f"{j}_x" in df and df[f"{j}_i_cmd_mA"].abs().max() + df[f"{j}_f_dis"].abs().max() > 0]
    if not active:
        active = [j for j in JOINTS if f"{j}_x" in df]

    fig, axes = plt.subplots(4, len(active), figsize=(3.2 * len(active), 10), sharex=True, squeeze=False)
    for c, j in enumerate(active):
        a = axes[:, c]
        a[0].plot(t, np.degrees(df[f"{j}_x"]), label="x")
        a[0].plot(t, np.degrees(df[f"{j}_x_cmd"]), "--", label="x_cmd")
        a[0].set_title(j)
        a[1].plot(t, df[f"{j}_f_out"], label="f_out")
        a[1].plot(t, df[f"{j}_f_dis"], label="f_dis")
        a[1].plot(t, df[f"{j}_f_ref"], label="f_ref", alpha=0.7)
        a[1].plot(t, df[f"{j}_g"], ":", label="g")
        a[2].plot(t, df[f"{j}_i_unclipped_mA"], label="asked", alpha=0.6)
        a[2].plot(t, df[f"{j}_i_cmd_mA"], label="sent")
        a[2].plot(t, df[f"{j}_i_present_mA"], label="measured", alpha=0.8)
        a[3].plot(t, df[f"{j}_dx"], label="dx")
        for ax in a:
            mark_events(ax, events, t0, t1, joint=j)
            ax.grid(alpha=0.3)
    for r, lab in enumerate(["angle [deg]", "torque [Nm]", "current [mA]", "velocity [rad/s]"]):
        axes[r, 0].set_ylabel(lab)
        axes[r, 0].legend(fontsize=7, loc="upper left")
    for ax in axes[-1]:
        ax.set_xlabel("t [s]")
    fig.suptitle(f"{run.name}   (blue: mode change, red: saturation / tracking events)")
    fig.tight_layout()
    fig.savefig(run / "joints.png", dpi=110)

    fig2, b = plt.subplots(3, 1, figsize=(10, 6), sharex=True)
    b[0].plot(t, df.dt_ms)
    b[0].set_ylabel("period [ms]")
    b[1].plot(t, df.exec_us / 1000)
    b[1].set_ylabel("loop time [ms]")
    b[2].plot(t, df.io_age_us.clip(lower=0) / 1000)
    b[2].set_ylabel("data age [ms]")
    b[2].set_xlabel("t [s]")
    for ax in b:
        mark_events(ax, events, t0, t1)
        ax.grid(alpha=0.3)
    fig2.tight_layout()
    fig2.savefig(run / "timing.png", dpi=110)
    print(f"\nPlots: {run / 'joints.png'}\n       {run / 'timing.png'}")
    if show:
        plt.show()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", nargs="?", help="telemetry/<date>_<time> directory (default: newest)")
    ap.add_argument("--from", dest="t_from", type=float, help="start time [s]")
    ap.add_argument("--to", dest="t_to", type=float, help="end time [s]")
    ap.add_argument("--no-show", action="store_true", help="only save the PNGs")
    args = ap.parse_args()

    run = Path(args.run) if args.run else newest_run()
    df = pd.read_csv(run / "telemetry.csv", on_bad_lines="skip")
    df = df.dropna(subset=[df.columns[-1]])  # last line may be cut off by a crash
    if args.t_from is not None:
        df = df[df.t >= args.t_from]
    if args.t_to is not None:
        df = df[df.t <= args.t_to]
    if df.empty:
        sys.exit("No samples in that range.")
    events, settings = read_events(run)
    print(f"Run: {run}")
    summarise(df, events, settings)
    plot(df, events, run, show=not args.no_show)


if __name__ == "__main__":
    main()
