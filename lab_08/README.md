# CPE 4700 - Lab 08
## Voice-Controlled Self-Balancing Robot

Author: Nastasja Radulovic

## Overview

This project implements offline voice recognition and motion
control on a Jetson Orin Nano self-balancing robot.

## Hardware

- NVIDIA Jetson Orin Nano
- BNO055 IMU
- Quadrature motor encoders
- MOVO wireless microphone
- USB speaker

## Software

- C and GCC
- Vosk 0.3.45
- ALSA
- JSON-C
- eSpeak NG
- libgpiod
- POSIX threads

## Controller Configuration

- Kp = 0.1000
- Ki = 0.1000
- Kd = 0.0044
- Kv = 0.0000
- Target pitch = -4.50 degrees
- PWM frequency = 5 kHz
- Control frequency = 100 Hz nominal
- Maximum PWM duty = 25%
- CSV logging interval = 20 ms

The experimental implementation includes changes to the
original Lab 07 gains, pitch target, PWM frequency and
encoder velocity feedback configuration.

## Voice Commands

- Forward
- Reverse
- Left
- Right
- Fast
- Slow
- Stop

Vosk uses a restricted recognition grammar.
JSON-C extracts recognized text and validates commands.
eSpeak NG provides audible confirmation.

## Dependencies

sudo apt install build-essential libasound2-dev \
libjson-c-dev libgpiod-dev espeak-ng alsa-utils

Install the Vosk Linux AArch64 0.3.45 library and
vosk-model-small-en-us-0.15 English model.

## Compilation

export VOSK_DIR="$HOME/vosk-linux-aarch64-0.3.45"

make -f Makefile.lab08

## Standalone Voice Test

make -f Makefile.lab08 voice_check

./voice_check ~/vosk-models/vosk-model-small-en-us-0.15

## Integrated Application

./lab08_best ~/vosk-models/vosk-model-small-en-us-0.15

The controller requires manual arming.
Ctrl+C requests shutdown.
The spoken stop command clears motion targets while
retaining balance control.

## Experimental Results

- best_balance.csv
- best_balance.png
- voice_test_C.csv
- voice_test_C.png

## Plot Generation

Requires Python 3, pandas, NumPy and Matplotlib.

python3 plot_best_balance.py
python3 plot_voice_C.py

## Limitations

Independent balancing was demonstrated temporarily.
Sustained oscillations and velocity tracking errors remain.
All seven commands were recognized in Test C.
Fast, slow and stop were accepted at zero target speed.
