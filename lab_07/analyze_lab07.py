#!/usr/bin/env python3
"""Lab 07 plots (Section 12).

Usage: python3 analyze_lab07.py LOG.csv [DISTURBANCE.csv]
Plots 1-4 come from LOG.csv; plot 5 comes from DISTURBANCE.csv (or LOG.csv).
"""
import sys
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

log = sys.argv[1] if len(sys.argv) > 1 else "lab07_log.csv"
dist = sys.argv[2] if len(sys.argv) > 2 else log

df = pd.read_csv(log)
t = df.time_ms / 1000.0


def plot(name, title, ylabel, series, data_t):
    fig, ax = plt.subplots(figsize=(10, 4))
    for y, label in series:
        ax.plot(data_t, y, label=label)
    ax.set(title=title, xlabel="Time (s)", ylabel=ylabel)
    ax.grid(True)
    if len(series) > 1:
        ax.legend()
    fig.tight_layout()
    fig.savefig(name, dpi=150)
    plt.close(fig)
    print("saved", name)


plot("lab07_speed.png", "Target and measured speed",
     "Speed (encoder units)",
     [(df.target_speed, "Target speed"), (df.measured_speed, "Measured speed")], t)
plot("lab07_pitch.png", "Pitch angle and pitch-angle target", "Pitch (deg)",
     [(df.pitch_target_deg, "Pitch target"), (df.pitch_deg, "Pitch angle")], t)
plot("lab07_pid_output.png", "PID controller output", "PID output (PWM duty)",
     [(df.pid_output, "PID output")], t)
plot("lab07_pwm.png", "Left and right PWM commands", "PWM duty",
     [(df.left_pwm, "Left PWM"), (df.right_pwm, "Right PWM")], t)

dd = pd.read_csv(dist)
plot("lab07_disturbance.png", "Robot response during a disturbance",
     "Pitch (deg)",
     [(dd.pitch_target_deg, "Pitch target"), (dd.pitch_deg, "Pitch angle")],
     dd.time_ms / 1000.0)
