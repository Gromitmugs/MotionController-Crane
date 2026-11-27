"""Summarise and plot a CRANE-X7 telemetry run.

    python tools/analyze_telemetry.py              # newest run in telemetry/
    python tools/analyze_telemetry.py <run dir>    # a specific run
    python tools/analyze_telemetry.py --from 12 --to 15   # zoom to t = 12..15 s
    python tools/analyze_telemetry.py --no-show    # only write the PNGs

Prints, per arm, a per-joint summary (worst tracking error, current saturation,
how far the DOB estimate went, measured vs commanded current), lists
events.log, and saves into the run directory:
    joints_<arm>.png  per active joint: angle vs target | torques | currents | velocity
    timing.png        control period, loop time, age of each arm's Dynamixel data
Vertical lines mark mode changes (blue) and saturation / tracking events (red).
Older single-arm runs (columns without an arm prefix) are read as arm1.
"""
import argparse
import re
import sys
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent
JOINTS = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6", "Joint7", "Gripper"]
IO_FIELDS = ["io_age_us", "io_reads", "io_skipped", "io_comm", "io_watchdog"]
HELD_ARM = "arm1"  # the arm held by arm1_position_control (mode 1)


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


def normalise(df):
    """Give old single-arm runs the arm1_ prefix used since two-arm support."""
    if "Joint1_x" in df:
        df = df.rename(columns={c: f"arm1_{c}" for c in df.columns
                                if c.split("_")[0] in JOINTS or c in IO_FIELDS})
    return df


def arms_in(df):
    return sorted(c[: -len("_Joint1_x")] for c in df.columns if c.endswith("_Joint1_x"))


def summarise(df, events, settings):
    print("\n".join(settings))
    dur = df.t.iloc[-1] - df.t.iloc[0] if len(df) else 0.0
    print(f"\nSamples: {len(df)}  duration {dur:.1f} s  ({len(df) / max(dur, 1e-9):.0f} Hz)")
    dt = df.dt_ms
    print(f"Control period: median {dt.median():.2f} ms, p99 {dt.quantile(.99):.2f} ms, max {dt.max():.2f} ms, "
          f"{(dt > 4).sum()} cycles > 4 ms")
    gaps = df.t.diff()
    stalls = gaps[gaps > 0.05]
    print(f"Control loop stalls > 50 ms: {len(stalls)}, total {stalls.sum():.2f} s, longest {gaps.max() * 1000:.0f} ms")

    hold = df["mode"] != 0
    print(f"Time in arm1_position_control: {hold.sum() / max(len(df), 1) * dur:.1f} s")

    for arm in arms_in(df):
        print(f"\n=== {arm} ===")
        age = df[f"{arm}_io_age_us"]
        age = age[age >= 0] / 1000
        if len(age):
            print(f"Dynamixel data age: median {age.median():.2f} ms, max {age.max():.2f} ms")
        print(f"Failed Dynamixel reads: {int(df[f'{arm}_io_skipped'].iloc[-1] - df[f'{arm}_io_skipped'].iloc[0])}")
        if f"{arm}_io_watchdog" in df:
            print(f"I/O watchdog (zero current sent, no fresh command): "
                  f"{int(df[f'{arm}_io_watchdog'].iloc[-1] - df[f'{arm}_io_watchdog'].iloc[0])} I/O cycles")
        held = hold if arm == HELD_ARM else pd.Series(False, index=df.index)
        d = df[held] if held.any() else df
        print(f"{'joint':8} {'max|err|':>10} {'sat %':>6} {'max|f_dis|':>10} {'max|f_out|':>10} "
              f"{'max|i_ask|':>10} {'clip':>6} {'max|i_meas-i_cmd|':>17} {'max|dx|':>8}")
        for j in JOINTS:
            p = f"{arm}_{j}"
            if f"{p}_x" not in df:
                continue
            clip = df[f"{p}_i_cmd_mA"].abs().max()
            err = np.degrees((d[f"{p}_x_cmd"] - d[f"{p}_x"]).abs()).max() if held.any() else float("nan")
            sat = (d[f"{p}_i_unclipped_mA"].abs() > d[f"{p}_i_cmd_mA"].abs() + 1).mean() * 100
            mismatch = (d[f"{p}_i_present_mA"] - d[f"{p}_i_cmd_mA"]).abs().max()
            print(f"{j:8} {err:7.1f}deg {sat:6.1f} {d[f'{p}_f_dis'].abs().max():10.3f} {d[f'{p}_f_out'].abs().max():10.3f} "
                  f"{d[f'{p}_i_unclipped_mA'].abs().max():9.0f}m {clip:5.0f}m {mismatch:16.0f}m "
                  f"{d[f'{p}_dx'].abs().max():8.2f}")
    print("  err = |target - angle| while held; sat % = share of (held) time the current was clipped;\n"
          "  i_ask = current asked for before the clip; i_meas = current the motor measured.")

    print(f"\nEvents ({len(events)}):")
    for t, msg in events[:200]:
        print(f"  t={t:8.3f}  {msg}")
    if len(events) > 200:
        print(f"  ... {len(events) - 200} more in events.log")


def mark_events(ax, events, t0, t1, arm=None, joint=None):
    for t, msg in events:
        if not t0 <= t <= t1:
            continue
        if msg.startswith("mode"):
            ax.axvline(t, color="tab:blue", lw=0.8, alpha=0.6)
            continue
        if joint:
            mine = msg.startswith(f"{arm} {joint} ") or (arm == "arm1" and msg.startswith(f"{joint} "))
            if not mine:
                continue
        if "SATURATED" in msg or ("tracking error" in msg and "back" not in msg):
            ax.axvline(t, color="tab:red", lw=0.6, alpha=0.4)


def plot(df, events, run, show):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = df.t
    t0, t1 = t.iloc[0], t.iloc[-1]
    saved = []
    for arm in arms_in(df):
        cols = [j for j in JOINTS if f"{arm}_{j}_x" in df]
        active = [j for j in cols
                  if df[f"{arm}_{j}_i_cmd_mA"].abs().max() + df[f"{arm}_{j}_f_dis"].abs().max() > 0] or cols
        fig, axes = plt.subplots(4, len(active), figsize=(3.2 * len(active), 10), sharex=True, squeeze=False)
        for c, j in enumerate(active):
            p = f"{arm}_{j}"
            a = axes[:, c]
            a[0].plot(t, np.degrees(df[f"{p}_x"]), label="x")
            a[0].plot(t, np.degrees(df[f"{p}_x_cmd"]), "--", label="x_cmd")
            a[0].set_title(f"{arm} {j}")
            a[1].plot(t, df[f"{p}_f_out"], label="f_out")
            a[1].plot(t, df[f"{p}_f_dis"], label="f_dis")
            a[1].plot(t, df[f"{p}_f_ref"], label="f_ref", alpha=0.7)
            a[1].plot(t, df[f"{p}_g"], ":", label="g")
            a[2].plot(t, df[f"{p}_i_unclipped_mA"], label="asked", alpha=0.6)
            a[2].plot(t, df[f"{p}_i_cmd_mA"], label="sent")
            a[2].plot(t, df[f"{p}_i_present_mA"], label="measured", alpha=0.8)
            a[3].plot(t, df[f"{p}_dx"], label="dx")
            for ax in a:
                mark_events(ax, events, t0, t1, arm=arm, joint=j)
                ax.grid(alpha=0.3)
        for r, lab in enumerate(["angle [deg]", "torque [Nm]", "current [mA]", "velocity [rad/s]"]):
            axes[r, 0].set_ylabel(lab)
            axes[r, 0].legend(fontsize=7, loc="upper left")
        for ax in axes[-1]:
            ax.set_xlabel("t [s]")
        fig.suptitle(f"{run.name}  {arm}   (blue: mode change, red: saturation / tracking events)")
        fig.tight_layout()
        path = run / f"joints_{arm}.png"
        fig.savefig(path, dpi=110)
        saved.append(path)

    fig2, b = plt.subplots(3, 1, figsize=(10, 6), sharex=True)
    b[0].plot(t, df.dt_ms)
    b[0].set_ylabel("period [ms]")
    b[1].plot(t, df.exec_us / 1000)
    b[1].set_ylabel("loop time [ms]")
    for arm in arms_in(df):
        b[2].plot(t, df[f"{arm}_io_age_us"].clip(lower=0) / 1000, label=arm)
    b[2].set_ylabel("data age [ms]")
    b[2].legend(fontsize=7)
    b[2].set_xlabel("t [s]")
    for ax in b:
        mark_events(ax, events, t0, t1)
        ax.grid(alpha=0.3)
    fig2.tight_layout()
    fig2.savefig(run / "timing.png", dpi=110)
    saved.append(run / "timing.png")
    print("\nPlots: " + "\n       ".join(str(p) for p in saved))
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
    df = normalise(df)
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
