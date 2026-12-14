import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

df = pd.read_csv("best_balance.csv")

# Remove incomplete rows
df = df.dropna(subset=["right_pwm", "sequence"])

t = df["time_ms"] / 1000

fig, ax = plt.subplots(4, 1, figsize=(13, 12),
                       sharex=True)

# Pitch angle
ax[0].plot(t, df["pitch_deg"],
           color="blue", label="Measured Pitch")

ax[0].plot(t, df["pitch_target_deg"],
           "r--", label="Target Pitch")

ax[0].set_title("Pitch Angle vs. Time")
ax[0].set_ylabel("Pitch (degrees)")
ax[0].legend()
ax[0].grid(True)

# Pitch error
ax[1].plot(t, df["error_deg"], color="purple")
ax[1].axhline(0, color="black", linestyle="--")
ax[1].set_title("Pitch Tracking Error")
ax[1].set_ylabel("Error (degrees)")
ax[1].grid(True)

# Encoder speed
ax[2].plot(t, df["measured_speed"],
           color="green", label="Measured Speed")

ax[2].plot(t, df["target_speed"],
           "r--", label="Target Speed")

ax[2].set_title("Target and Measured Speed")
ax[2].set_ylabel("Speed (counts/s)")
ax[2].legend()
ax[2].grid(True)

# PWM commands
ax[3].plot(t, df["left_pwm"] * 100,
           label="Left PWM")

ax[3].plot(t, df["right_pwm"] * 100,
           label="Right PWM")

ax[3].set_title("Motor PWM Commands")
ax[3].set_ylabel("PWM (%)")
ax[3].set_xlabel("Time (seconds)")
ax[3].legend()
ax[3].grid(True)

plt.suptitle(
    "Lab 08 - Independent Balancing Performance\n"
    "Kp = 0.1000, Ki = 0.1000, Kd = 0.0044, PWM = 5 kHz",
    fontsize=15,
    fontweight="bold"
)

plt.tight_layout()

plt.savefig("best_balance.png",
            dpi=300, bbox_inches="tight")

print("\nBALANCING PERFORMANCE")
print("---------------------------")
print("Duration:", round(t.iloc[-1], 3), "s")
print("Samples:", len(df))
print("Mean pitch:", round(df["pitch_deg"].mean(), 4))
print("Mean absolute error:",
      round(df["error_deg"].abs().mean(), 4))
print("Pitch RMSE:",
      round(np.sqrt(np.mean(df["error_deg"]**2)), 4))
print("Maximum pitch:", df["pitch_deg"].max())
print("Minimum pitch:", df["pitch_deg"].min())

plt.show()