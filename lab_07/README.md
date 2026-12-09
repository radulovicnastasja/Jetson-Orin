# CPE 4700 Lab 07 — Self-Balancing Robot

## Build
```bash
make clean && make
```

## Run
```bash
sudo ./lab07 /dev/input/event6                 # sensor check: motors stay off (Procedure 10.1)
sudo ./lab07 /dev/input/event6 Kp Ki Kd Kv     # balancing with the given gains
```
D-pad Up/Down = forward/reverse, D-pad Left/Right = steer, START = exit.
(Lab 06 gamepad module: press and release the D-pad once before the first drive command.)

Every run writes `lab07_log.csv` (one row every 20 ms). Rename it after each test,
e.g. `mv lab07_log.csv stationary.csv`.

## Settings (top of `main.c`)
`THETA0` (Lab 05 = -0.03°), `MAX_LEAN` (pitch-target limit), `SPEED_CMD`, `STEER_PWM`,
motor/encoder signs, `LOOP_NS` (10 ms). Kv may be negative; its sign must make the robot
lean toward the commanded direction.

## Before balancing (robot supported above the floor)
1. Sensor check: tip forward/back and confirm the pitch sign changes; roll the wheels and confirm
   `vL`/`vR` follow wheel speed and are positive when moving forward (`RIGHT_ENC_SIGN` is unverified).
2. Run with a small Kp only (Ki = Kd = Kv = 0), tilt the robot, and confirm the wheels drive
   to oppose the tilt. If they don't, the motor polarity is wrong.
3. Confirm D-pad Right turns right (otherwise flip `STEER_SIGN`).
4. Tune: Kp first, then Kd, then Ki, then Kv.

## Plots (Section 12)
```bash
python3 analyze_lab07.py forward.csv disturbance.csv
```
This creates `lab07_speed.png`, `lab07_pitch.png`, `lab07_pid_output.png`, `lab07_pwm.png` and
`lab07_disturbance.png`.
