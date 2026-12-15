import subprocess

WIDTH = 640
HEIGHT = 360
PIXELS = WIDTH * HEIGHT

def create_frame(red_percent, green_percent):

    red_pixels = int(PIXELS * red_percent / 100)
    green_pixels = int(PIXELS * green_percent / 100)
    remaining = PIXELS - red_pixels - green_pixels

    red = bytes([255, 0, 0]) * red_pixels
    green = bytes([0, 255, 0]) * green_pixels
    background = bytes([100, 100, 100]) * remaining

    return red + green + background


tests = [
    (0, 0, "NONE", 0.00),
    (0, 25, "GREEN", 0.25),
    (0, 0, "NONE", 0.25),
    (25, 25, "BOTH", 0.25),
    (25, 0, "RED", 0.00),
    (0, 2, "NONE", 0.00),
    (0, 3, "NONE", 0.00),
    (0, 50, "GREEN", 0.25),
    (50, 0, "RED", 0.00)
]

frames = b""

for red, green, color, speed in tests:
    frames += create_frame(red, green)

result = subprocess.run(
    ["./vision_test", "3"],
    input=frames,
    capture_output=True,
    check=True
)

lines = result.stdout.decode().splitlines()

passed = 0

print("\nLAB 09 - COLOR DETECTION TEST")
print("=" * 60)

for i, test in enumerate(tests):

    red, green, color, speed = test

    expected = f"| {color} | speed {speed:.2f}"

    if i < len(lines) and expected in lines[i]:
        print(f"Test {i+1}: PASS")
        passed += 1
    else:
        print(f"Test {i+1}: FAIL")

    if i < len(lines):
        print(lines[i])

    print()

print("=" * 60)
print(f"Tests passed: {passed}/{len(tests)}")

if passed != len(tests):
    raise SystemExit(1)