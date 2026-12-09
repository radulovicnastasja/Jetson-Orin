#!/usr/bin/env python3
"""Lab 05 post-lab analysis: plot pitch, motor speed and duty for each logged
run, overlay runs for comparison, and grade each gain setting.

Usage:
    python3 plot_runs.py logs/*.csv
    python3 plot_runs.py "logs/run_*_PID_*.csv" --tmax 15
    python3 plot_runs.py logs/*.csv --outdir report_figs

Outputs:
    <run>.png              next to each CSV (3 rows: pitch / RPM / duty)
    comparison_pitch.png   pitch of every run, t = 0 at motor enable
    comparison_rpm.png     mean wheel speed of every run
    summary.csv            one row per run (also printed)
Comparison figures and summary.csv go to --outdir (default: folder of the
first CSV).
"""
import argparse
import glob
import os
import re
import sys

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ---------------------------------------------------------------- constants
TARGET_DEG = 0.0            # plotted target line (code uses -0.03 deg)
CUTOFF_DEG = 4.0            # balance_loop.c MAX_PITCH_DEG safety cutoff
DUTY_LIMIT = 0.75           # balance_loop.c MAX_DUTY
SAT_TOL = 1e-3              # |duty| >= DUTY_LIMIT - SAT_TOL counts as saturated

SETTLE_BAND_DEG = 2.0       # settling: |pitch| stays below this ...
SETTLE_HOLD_S = 1.0         # ... for at least this long
ZC_HYSTERESIS_DEG = 0.25    # zero-crossing deadband for oscillation frequency

# Verdict thresholds (evaluated top to bottom)
DIVERGED_MAX_DEG = 3.8      # diverged: hit cutoff or |pitch| ever above this
STABLE_STD_DEG = 0.5        # stable: settled AND late std <= this AND ...
STABLE_SAT_PCT = 5.0        #         ... saturated <= this % of the time
NEAR_STD_DEG = 1.0          # near-stable: late std <= this AND ...
NEAR_SAT_PCT = 25.0         #              ... saturated <= this %
                            # anything else that stayed up: oscillatory

# Colorblind-validated categorical palette, fixed order (never cycled).
MODE_COLORS = {"P": "#2a78d6", "PI": "#eb6834", "PID": "#1baf7a",
               "PD": "#eda100", "OFF": "#7a7a73"}
MOTOR_COLORS = ("#2a78d6", "#eb6834")
LINESTYLES = ["-", "--", ":", "-."]
INK, MUTED, GRID = "#2b2a27", "#6b6a63", "#e3e2dc"

REQUIRED = ["t_s", "enabled", "pitch_deg", "error_deg", "rpm0", "rpm1",
            "duty0", "duty1", "kp", "ki", "kd", "p_term", "i_term", "d_term"]


# ---------------------------------------------------------------- helpers
def mode_of(kp, ki, kd):
    if kd > 0:
        return "PID" if ki > 0 else "PD"
    if ki > 0:
        return "PI"
    return "P" if kp > 0 else "OFF"


def gains_label(kp, ki, kd):
    return f"Kp={kp:g}, Ki={ki:g}, Kd={kd:g}"


def style_axes(ax):
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(MUTED)
    ax.tick_params(colors=MUTED, labelcolor=INK)


def expand_inputs(patterns):
    files = []
    for p in patterns:  # expand globs ourselves too (Windows shells don't)
        hits = sorted(glob.glob(p)) if any(c in p for c in "*?[") else [p]
        files.extend(h for h in hits if h.lower().endswith(".csv"))
    seen = set()
    return [f for f in files if not (f in seen or seen.add(f))]


def settling_time(t, pitch):
    """First time |pitch| enters the band and stays there >= SETTLE_HOLD_S."""
    inside = np.abs(pitch) < SETTLE_BAND_DEG
    start = None
    for ti, ok in zip(t, inside):
        if ok:
            if start is None:
                start = ti
            if ti - start >= SETTLE_HOLD_S:
                return start
        else:
            start = None
    return None


def oscillation_hz(t, x):
    """Frequency from zero crossings of x, with a hysteresis deadband."""
    state, crossings = 0, []
    for ti, xi in zip(t, x):
        s = 1 if xi > ZC_HYSTERESIS_DEG else (-1 if xi < -ZC_HYSTERESIS_DEG else 0)
        if s and s != state:
            if state:
                crossings.append(ti)
            state = s
    if len(crossings) < 3:
        return np.nan
    return (len(crossings) - 1) / 2.0 / (crossings[-1] - crossings[0])


def wheel_direction(df):
    """+1/-1 per motor so that + means 'the direction positive controller
    output pushes'. Motors are mounted mirrored, so raw rpm0/rpm1 have
    opposite signs; averaging them raw would cancel out."""
    out = (df["p_term"] + df["i_term"] + df["d_term"]).to_numpy()
    signs = []
    for i in (0, 1):
        duty = df[f"duty{i}"].to_numpy()
        rpm = df[f"rpm{i}"].to_numpy()
        a = np.sign(np.dot(duty, out)) or 1.0         # wiring sign of the PWM
        b = np.sign(np.dot(duty, rpm)) or 1.0         # encoder vs PWM sign
        signs.append(a * b)
    return signs


# ---------------------------------------------------------------- analysis
def load_run(path):
    df = pd.read_csv(path)
    missing = [c for c in REQUIRED if c not in df.columns]
    if missing:
        raise ValueError(f"missing columns {missing}")
    df = df[REQUIRED].apply(pd.to_numeric, errors="coerce").dropna()
    if df.empty:
        raise ValueError("no data rows")
    return df.reset_index(drop=True)


def analyze(path, df, tmax):
    run = {"file": os.path.basename(path), "path": path}
    en = df["enabled"].to_numpy() > 0.5

    # Active window = first stretch with the controller enabled.
    if en.any():
        i0 = int(np.argmax(en))
        off_after = np.nonzero(~en[i0:])[0]
        i1 = i0 + int(off_after[0]) if off_after.size else len(df)
        t_enable = float(df["t_s"].iloc[i0])
    else:
        i0, i1, t_enable = 0, 0, float(df["t_s"].iloc[0])
    run["t_enable"] = t_enable

    first = df.iloc[i0] if en.any() else df.iloc[0]
    kp, ki, kd = float(first.kp), float(first.ki), float(first.kd)
    run.update(kp=kp, ki=ki, kd=kd, mode=mode_of(kp, ki, kd))
    gains_changed = df[["kp", "ki", "kd"]].nunique().max() > 1
    run["gains_changed"] = bool(gains_changed)
    run["label"] = f"{run['mode']}  {gains_label(kp, ki, kd)}" + (" *" if gains_changed else "")

    act = df.iloc[i0:i1].copy()
    act["t"] = act["t_s"] - t_enable
    if tmax is not None:
        act = act[act["t"] <= tmax]
    run["active"] = act

    # How did the active window end?
    if not en.any():
        ended = "never enabled"
    elif i1 < len(df) and (tmax is None or df["t_s"].iloc[i1] - t_enable <= tmax):
        nxt = df.iloc[i1]
        ended = "safety cutoff" if abs(nxt.pitch_deg) >= CUTOFF_DEG - 0.1 else "disabled"
        run["end_point"] = (float(nxt.t_s) - t_enable, float(nxt.pitch_deg))
    else:
        ended = "still running"
    run["ended_by"] = ended

    if act.empty:
        run.update(duration_s=0.0, rms_err_deg=np.nan, max_abs_pitch_deg=np.nan,
                   late_std_deg=np.nan, sat_pct=np.nan, settling_s="N/A",
                   osc_hz=np.nan, verdict="not enabled")
        return run

    t = act["t"].to_numpy()
    pitch = act["pitch_deg"].to_numpy()
    err = act["error_deg"].to_numpy()
    duty = np.maximum(act["duty0"].abs(), act["duty1"].abs()).to_numpy()
    late = pitch[t >= t[0] + 0.5 * (t[-1] - t[0])]

    run["duration_s"] = float(t[-1] - t[0])
    run["rms_err_deg"] = float(np.sqrt(np.mean(err ** 2)))
    run["max_abs_pitch_deg"] = float(np.max(np.abs(pitch)))
    run["late_std_deg"] = float(np.std(late)) if late.size > 1 else np.nan
    run["sat_pct"] = float(100.0 * np.mean(duty >= DUTY_LIMIT - SAT_TOL))
    ts = settling_time(t, pitch)
    run["settling_s"] = f"{ts:.2f}" if ts is not None else "N/A"
    run["osc_hz"] = oscillation_hz(t, err)

    if ended == "safety cutoff" or run["max_abs_pitch_deg"] >= DIVERGED_MAX_DEG:
        v = "diverged"
    elif ts is not None and run["late_std_deg"] <= STABLE_STD_DEG and run["sat_pct"] <= STABLE_SAT_PCT:
        v = "stable"
    elif run["late_std_deg"] <= NEAR_STD_DEG and run["sat_pct"] <= NEAR_SAT_PCT:
        v = "near-stable"
    else:
        v = "oscillatory"
    run["verdict"] = v

    s0, s1 = wheel_direction(act)
    run["mean_rpm"] = (s0 * act["rpm0"] + s1 * act["rpm1"]).to_numpy() / 2.0
    return run


# ---------------------------------------------------------------- plotting
def shade_disabled(ax, t, enabled):
    off = ~enabled
    if not off.any():
        return
    edges = np.diff(np.concatenate([[0], off.astype(int), [0]]))
    for a, b in zip(np.nonzero(edges == 1)[0], np.nonzero(edges == -1)[0]):
        ax.axvspan(t[a], t[min(b, len(t) - 1)], color=GRID, alpha=0.6, linewidth=0)


def plot_run(run, df, tmax):
    t = (df["t_s"] - run["t_enable"]).to_numpy()
    keep = np.ones_like(t, dtype=bool) if tmax is None else (t <= tmax)
    d = df[keep]
    t = t[keep]
    en = d["enabled"].to_numpy() > 0.5

    fig, (a1, a2, a3) = plt.subplots(3, 1, figsize=(11, 8.5), sharex=True)
    for ax in (a1, a2, a3):
        style_axes(ax)
        shade_disabled(ax, t, en)

    a1.plot(t, d["pitch_deg"], color=MODE_COLORS[run["mode"]], linewidth=1.3)
    a1.axhline(TARGET_DEG, color=INK, linestyle="--", linewidth=1)
    for y in (CUTOFF_DEG, -CUTOFF_DEG):
        a1.axhline(y, color=MUTED, linestyle=":", linewidth=1)
    a1.set_ylabel("Pitch (deg)")
    a1.set_ylim(-CUTOFF_DEG - 1, CUTOFF_DEG + 1)
    a1.text(t[0], TARGET_DEG, "0° target ", va="bottom", ha="left", fontsize=8, color=MUTED)
    a1.text(t[0], CUTOFF_DEG, "±4° safety cutoff ", va="bottom", ha="left", fontsize=8,
            color=MUTED)

    for i in (0, 1):
        a2.plot(t, d[f"rpm{i}"], color=MOTOR_COLORS[i], linewidth=1.2, label=f"Motor {i}")
    a2.set_ylabel("Motor speed (RPM)")

    for i in (0, 1):
        a3.plot(t, d[f"duty{i}"], color=MOTOR_COLORS[i], linewidth=1.2)
    for y in (DUTY_LIMIT, -DUTY_LIMIT):
        a3.axhline(y, color=INK, linestyle="--", linewidth=1)
    a3.text(t[0], DUTY_LIMIT, "±0.75 saturation ", va="bottom", ha="left",
            fontsize=8, color=MUTED)
    a3.set_ylim(-1.0, 1.0)
    a3.set_ylabel("Duty cycle (−1 … 1)")
    a3.set_xlabel("Time since motors enabled (s)  (gray = controller disabled)")
    fig.legend(*a2.get_legend_handles_labels(), loc="upper right", ncol=2,
               frameon=False, fontsize=9)

    title = f"{run['mode']} control: {gains_label(run['kp'], run['ki'], run['kd'])}"
    if run["gains_changed"]:
        title += "  (gains changed during run)"
    fig.suptitle(title, x=0.06, ha="left", fontsize=12, color=INK)
    a1.set_title(f"verdict: {run['verdict']}   ended by: {run['ended_by']}",
                 loc="left", fontsize=9, color=MUTED)
    fig.tight_layout()
    out = os.path.splitext(run["path"])[0] + ".png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def assign_styles(runs):
    count = {}
    for r in runs:
        k = count.get(r["mode"], 0)
        count[r["mode"]] = k + 1
        r["color"] = MODE_COLORS[r["mode"]]
        r["ls"] = LINESTYLES[k % len(LINESTYLES)]
        if k >= len(LINESTYLES):
            print(f"warning: more than {len(LINESTYLES)} {r['mode']} runs; line styles repeat")


def plot_comparison(runs, key, ylabel, title, out, extra=None):
    fig, ax = plt.subplots(figsize=(11, 5.5))
    style_axes(ax)
    for r in runs:
        act = r["active"]
        if act.empty:
            continue
        y = act["pitch_deg"] if key == "pitch" else r["mean_rpm"]
        ax.plot(act["t"], y, color=r["color"], linestyle=r["ls"], linewidth=1.4,
                label=r["label"])
        if r["ended_by"] == "safety cutoff":
            xe, ye = (r["end_point"] if key == "pitch"
                      else (act["t"].iloc[-1], np.asarray(y)[-1]))
            ax.plot(xe, ye, marker="X", markersize=9,
                    color=r["color"], markeredgecolor="white", markeredgewidth=1.2)
    if extra:
        extra(ax)
    ax.set_xlabel("Time since motors enabled (s)")
    ax.set_ylabel(ylabel)
    ax.set_title(title, loc="left", fontsize=12, color=INK)
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1), frameon=False, fontsize=8,
              title="mode, gains  (X = safety cutoff, * = gains changed)",
              title_fontsize=8)
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


def pitch_refs(ax):
    ax.axhline(TARGET_DEG, color=INK, linestyle="--", linewidth=1)
    for y in (CUTOFF_DEG, -CUTOFF_DEG):
        ax.axhline(y, color=MUTED, linestyle=":", linewidth=1)


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inputs", nargs="+", help="CSV files or glob patterns")
    ap.add_argument("--tmax", type=float, default=None,
                    help="only use the first N seconds after motor enable")
    ap.add_argument("--outdir", default=None,
                    help="where comparison PNGs and summary.csv go "
                         "(default: folder of the first CSV)")
    args = ap.parse_args()

    files = expand_inputs(args.inputs)
    if not files:
        sys.exit("No CSV files matched.")
    outdir = args.outdir or os.path.dirname(os.path.abspath(files[0]))
    os.makedirs(outdir, exist_ok=True)

    runs = []
    for f in files:
        try:
            df = load_run(f)
        except Exception as e:  # noqa: BLE001 - report and keep going
            print(f"skip {f}: {e}")
            continue
        run = analyze(f, df, args.tmax)
        runs.append(run)
        print(f"wrote {plot_run(run, df, args.tmax)}")
    if not runs:
        sys.exit("No usable runs.")

    order = {"OFF": 0, "P": 1, "PI": 2, "PD": 3, "PID": 4}
    runs.sort(key=lambda r: (order[r["mode"]], r["kp"], r["ki"], r["kd"]))
    assign_styles(runs)

    span = f" (first {args.tmax:g} s)" if args.tmax else ""
    plot_comparison(runs, "pitch", "Pitch (deg)", "Pitch angle by gain setting" + span,
                    os.path.join(outdir, "comparison_pitch.png"), pitch_refs)
    plot_comparison(runs, "rpm", "Mean wheel speed (RPM, + = positive controller output)",
                    "Mean wheel speed by gain setting" + span,
                    os.path.join(outdir, "comparison_rpm.png"),
                    lambda ax: ax.axhline(0, color=INK, linewidth=0.8))

    cols = ["mode", "kp", "ki", "kd", "rms_err_deg", "max_abs_pitch_deg", "late_std_deg",
            "sat_pct", "settling_s", "osc_hz", "duration_s", "ended_by", "verdict", "file"]
    table = pd.DataFrame([{c: r.get(c) for c in cols} for r in runs])
    table.to_csv(os.path.join(outdir, "summary.csv"), index=False, float_format="%.3f")
    with pd.option_context("display.width", 200, "display.max_columns", None):
        print()
        print(table.drop(columns="file").to_string(index=False, float_format=lambda x: f"{x:.3f}"))
    print(f"\nwrote {os.path.join(outdir, 'comparison_pitch.png')}")
    print(f"wrote {os.path.join(outdir, 'comparison_rpm.png')}")
    print(f"wrote {os.path.join(outdir, 'summary.csv')}")


if __name__ == "__main__":
    main()
