import pandas as pd
import numpy as np
import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import os

# Lab 09 - Vision Controlled Balancing Robot

tests = {
    "vision_test_A.csv": "Test A - Stationary Balance and Vision Response",
    "vision_test_B.csv": "Test B - Repeated Forward and Stop Commands",
    "vision_test_C.csv": "Test C - Command Retention"
}

for filename, title in tests.items():

    if not os.path.exists(filename):
        continue

    # Read CSV data

    df = pd.read_csv(filename)

    if df.empty:
        print("Empty file:", filename)
        continue

    # Convert time to seconds

    t = df["time_ms"] / 1000.0

    red = df["red_percent"]
    green = df["green_percent"]

    target_speed = df["target_speed"]

    pitch = df["pitch_deg"]
    pitch_target = df["pitch_target_deg"]

    left_pwm = df["left_pwm"] * 100
    right_pwm = df["right_pwm"] * 100

    # Calculate performance statistics

    error = pitch_target - pitch

    mean_pitch = pitch.mean()
    mae = np.mean(np.abs(error))
    rmse = np.sqrt(np.mean(error ** 2))

    max_pitch = pitch.max()
    min_pitch = pitch.min()

    max_pwm = max(
        np.abs(left_pwm).max(),
        np.abs(right_pwm).max()
    )

    saturation = (
        (np.abs(left_pwm) >= 24.9) |
        (np.abs(right_pwm) >= 24.9)
    ).mean() * 100

    transitions = int(
        target_speed.diff().fillna(0).ne(0).sum()
    )

    mean_interval = df["time_ms"].diff().mean()

    # Display statistics

    print("\n====================================")
    print(title)
    print("====================================")

    print("Last timestamp:", round(t.iloc[-1], 3), "seconds")
    print("Valid samples:", len(df))
    print("Mean sampling interval:",
          round(mean_interval, 3), "ms")

    print("Command transitions:", transitions)

    print("Maximum red percentage:",
          round(red.max(), 2), "%")

    print("Maximum green percentage:",
          round(green.max(), 2), "%")

    print("Mean pitch:", round(mean_pitch, 4))
    print("Mean absolute pitch error:", round(mae, 4))
    print("Pitch RMSE:", round(rmse, 4))

    print("Maximum pitch:", round(max_pitch, 4))
    print("Minimum pitch:", round(min_pitch, 4))

    print("Maximum absolute PWM:",
          round(max_pwm, 2), "%")

    print("PWM saturation:",
          round(saturation, 2), "%")

    # Create six required plots

    fig, ax = plt.subplots(
        6, 1,
        figsize=(15, 18),
        sharex=True
    )

    fig.suptitle(
        "Lab 09 - Vision Controlled Self-Balancing Robot\n"
        + title,
        fontsize=17,
        fontweight="bold"
    )

    # 1. Red percentage

    ax[0].plot(
        t, red,
        color="red",
        linewidth=1.3,
        label="Red Detection"
    )

    ax[0].axhline(
        3,
        color="black",
        linestyle="--",
        label="3% Threshold"
    )

    ax[0].set_ylabel("Red (%)")
    ax[0].set_title("Red Pixel Percentage vs. Time")
    ax[0].set_ylim(-2, 105)
    ax[0].legend(loc="upper right")

    # 2. Green percentage

    ax[1].plot(
        t, green,
        color="green",
        linewidth=1.3,
        label="Green Detection"
    )

    ax[1].axhline(
        3,
        color="black",
        linestyle="--",
        label="3% Threshold"
    )

    ax[1].set_ylabel("Green (%)")
    ax[1].set_title("Green Pixel Percentage vs. Time")
    ax[1].set_ylim(-2, 105)
    ax[1].legend(loc="upper right")

    # 3. Target speed

    ax[2].step(
        t, target_speed,
        where="post",
        color="blue",
        linewidth=1.8,
        label="Target Speed"
    )

    ax[2].set_ylabel("Speed Command")
    ax[2].set_title("Target Speed vs. Time")
    ax[2].set_ylim(-5, 60)
    ax[2].legend(loc="upper right")

    # 4. Pitch angle

    ax[3].plot(
        t, pitch,
        color="blue",
        linewidth=0.9,
        label="Measured Pitch"
    )

    ax[3].plot(
        t, pitch_target,
        color="red",
        linestyle="--",
        linewidth=2,
        label="Target Pitch"
    )

    ax[3].set_ylabel("Pitch (degrees)")
    ax[3].set_title("Measured and Target Pitch vs. Time")
    ax[3].legend(loc="upper right")

    # 5. Left motor PWM

    ax[4].plot(
        t, left_pwm,
        color="purple",
        linewidth=0.8,
        label="Left PWM"
    )

    ax[4].axhline(
        25,
        color="red",
        linestyle="--",
        label="PWM Limits"
    )

    ax[4].axhline(
        -25,
        color="red",
        linestyle="--"
    )

    ax[4].set_ylabel("Left PWM (%)")
    ax[4].set_title("Left Motor PWM vs. Time")
    ax[4].set_ylim(-30, 30)
    ax[4].legend(loc="upper right")

    # 6. Right motor PWM

    ax[5].plot(
        t, right_pwm,
        color="darkorange",
        linewidth=0.8,
        label="Right PWM"
    )

    ax[5].axhline(
        25,
        color="red",
        linestyle="--",
        label="PWM Limits"
    )

    ax[5].axhline(
        -25,
        color="red",
        linestyle="--"
    )

    ax[5].set_ylabel("Right PWM (%)")
    ax[5].set_xlabel("Time (seconds)")
    ax[5].set_title("Right Motor PWM vs. Time")
    ax[5].set_ylim(-30, 30)
    ax[5].legend(loc="upper right")

    # Formatting

    for axis in ax:
        axis.grid(True, alpha=0.35)
        axis.set_xlim(0, t.iloc[-1])

    plt.tight_layout(rect=[0, 0, 1, 0.96])

    # Save plot

    output = filename.replace(".csv", ".png")

    plt.savefig(output, dpi=200, bbox_inches="tight")

    plt.close()

    print("Plot saved:", output)