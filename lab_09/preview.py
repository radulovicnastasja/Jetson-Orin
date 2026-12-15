import os
import sys
import time
import threading
import subprocess
import socket
import re

from http.server import BaseHTTPRequestHandler
from http.server import ThreadingHTTPServer

WIDTH = 640
HEIGHT = 360
FRAME_SIZE = WIDTH * HEIGHT * 3
PORT = 8090
# UDP communication with balancing controller

UDP_IP = "127.0.0.1"
UDP_PORT = 5005

udp_socket = socket.socket(
    socket.AF_INET,
    socket.SOCK_DGRAM
)

latest_frame = None
latest_status = "Waiting for camera"
last_update = 0

lock = threading.Lock()

# Web page for live camera display

HTML = """
<!DOCTYPE html>
<html>
<head>
<title>Lab 09 Vision Control</title>
<style>
body {
    background: #17212b;
    color: white;
    text-align: center;
    font-family: Arial;
}
canvas {
    border: 2px solid white;
    max-width: 95%;
}
#status {
    font-size: 20px;
    font-weight: bold;
}
</style>
</head>

<body>

<h1>Lab 09 - Vision Control</h1>
<h3>Jetson Orin Nano - IMX219</h3>

<canvas id="camera" width="640" height="360"></canvas>

<p id="status">Waiting for camera...</p>
<p>Detection Test - Motors Disabled</p>

<script>

const canvas = document.getElementById("camera");
const ctx = canvas.getContext("2d");
const img = ctx.createImageData(640, 360);

async function update()
{
    const status = document.getElementById("status");

    try
    {
        const response = await fetch("/frame", {
            cache: "no-store"
        });

        if (!response.ok)
            throw new Error();

        const data = new Uint8Array(
            await response.arrayBuffer()
        );

        if (data.length !== 640 * 360 * 3)
            throw new Error();

        let j = 0;

        for (let i = 0; i < data.length; i += 3)
        {
            img.data[j++] = data[i];
            img.data[j++] = data[i + 1];
            img.data[j++] = data[i + 2];
            img.data[j++] = 255;
        }

        ctx.putImageData(img, 0, 0);

        const result = response.headers.get("X-Detection");

        status.textContent = result;

        if (result.includes("GREEN"))
            status.style.color = "lime";
        else if (result.includes("RED"))
            status.style.color = "red";
        else if (result.includes("BOTH"))
            status.style.color = "orange";
        else
            status.style.color = "white";
    }
    catch
    {
        status.textContent = "Waiting for live frame...";
        ctx.clearRect(0, 0, 640, 360);
    }

    setTimeout(update, 120);
}

update();

</script>
</body>
</html>
"""


# HTTP server

class CameraHandler(BaseHTTPRequestHandler):

    def log_message(self, *args):
        pass

    def do_GET(self):

        if self.path == "/":

            data = HTML.encode()

            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()

            self.wfile.write(data)

        elif self.path == "/frame":

            with lock:
                frame = latest_frame
                status = latest_status
                timestamp = last_update

            if frame is None or time.monotonic() - timestamp > 2:
                self.send_error(503)
                return

            self.send_response(200)

            self.send_header(
                "Content-Type",
                "application/octet-stream"
            )

            self.send_header("X-Detection", status)
            self.send_header("Content-Length", str(len(frame)))
            self.end_headers()

            self.wfile.write(frame)

        else:
            self.send_error(404)


# Main program

def main():

    global latest_frame
    global latest_status
    global last_update

    sensor = sys.argv[1] if len(sys.argv) > 1 else "0"
    threshold = sys.argv[2] if len(sys.argv) > 2 else "5.0"

    if sensor not in ("0", "1"):
        print("Camera must be 0 or 1")
        return

    server = ThreadingHTTPServer(
        ("127.0.0.1", PORT),
        CameraHandler
    )

    threading.Thread(
        target=server.serve_forever,
        daemon=True
    ).start()

    print("Starting camera", sensor)
    print("Detection threshold:", threshold, "%")
    print("Open http://localhost:8090")
    print("Press Ctrl+C to stop")

    # Start C detection program

    detector = subprocess.Popen(
        ["./vision_test", threshold],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE
    )

    # Separate raw RGB frames from GStreamer messages

    read_fd, write_fd = os.pipe()

    pipeline = (
        f"gst-launch-1.0 -q "
        f"nvarguscamerasrc sensor-id={sensor} ! "
        "video/x-raw(memory:NVMM),"
        "width=1280,height=720,framerate=30/1 ! "
        "nvvidconv ! "
        "video/x-raw,width=640,height=360,format=BGRx ! "
        "videoconvert ! "
        "video/x-raw,format=RGB ! "
        f"fdsink fd={write_fd} sync=false"
    )

    camera = subprocess.Popen(
        pipeline.split(),
        pass_fds=(write_fd,)
    )

    os.close(write_fd)

    stream = os.fdopen(read_fd, "rb")

    last_print = 0

    try:

        while True:

            frame = stream.read(FRAME_SIZE)

            if len(frame) != FRAME_SIZE:
                print("Camera stream ended")
                break

            # Send RGB frame to C program

            detector.stdin.write(frame)
            detector.stdin.flush()

            # Read detection results

            status = detector.stdout.readline().decode().strip()

            if not status:
                print("Detection program stopped")
                break

                        # Extract color detection results

            match = re.search(
                r"red\s+([\d.]+)%\s+green\s+([\d.]+)%\s+\|\s+(\w+)",
                status
            )

            if match:

                red_percent = float(match.group(1))
                green_percent = float(match.group(2))
                color = match.group(3)

                timestamp = time.monotonic()

                # Create UDP message

                message = (
                    f"{timestamp:.9f},"
                    f"{red_percent:.2f},"
                    f"{green_percent:.2f},"
                    f"{color}"
                )

                # Send to C balancing controller

                udp_socket.sendto(
                    message.encode(),
                    (UDP_IP, UDP_PORT)
                )

            with lock:
                latest_frame = frame
                latest_status = status
                last_update = time.monotonic()

            # Print four times per second

            if time.monotonic() - last_print >= 0.25:

                print(status)

                last_print = time.monotonic()

    except KeyboardInterrupt:
        print("\nStopping camera...")

    finally:

        udp_socket.close()

        camera.terminate()
        detector.terminate()

        stream.close()

        camera.wait()
        detector.wait()

        server.shutdown()
        server.server_close()

        print("Camera stopped successfully")


if __name__ == "__main__":
    main()