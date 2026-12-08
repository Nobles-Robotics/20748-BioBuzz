#!/usr/bin/env python3
"""
Watch / record the Limelight 3A's camera video on your laptop, at whatever frame rate you want.

Works with the Limelight plugged into the CONTROL HUB (laptop on the robot's Wi-Fi), or plugged
straight into the laptop over USB. It reads the Limelight's MJPEG video stream (port 5800), the
same one the web UI shows. Nothing needs to run on the robot, so it works alongside any OpMode
(e.g. Vision Test) and shows whichever pipeline the robot has selected, with its overlays.

Usage (from the project folder):
    python3 tools/limelight_stream.py                         # live window, as fast as frames arrive
    python3 tools/limelight_stream.py --fps 5                 # live window, 5 frames per second
    python3 tools/limelight_stream.py --fps 0.2 --save shots  # 1 frame every 5 s, also saved as JPEGs
    python3 tools/limelight_stream.py --no-show --save shots  # no window, just save (no OpenCV needed)
    python3 tools/limelight_stream.py --ip 172.29.0.1         # Limelight plugged into the laptop

  --ip default 192.168.43.1 = the Control Hub (laptop connected to the robot's Wi-Fi).

The window needs OpenCV (e.g. ~/anaconda3/bin/python). Saving alone needs only the standard library.
Press q in the window, or Ctrl+C in the terminal, to stop.

Max speed is whatever the Limelight streams (set Stream rate / resolution in the web UI, port 5801).
Slower rates always show the NEWEST frame: older frames are read and thrown away, so there's no lag.
"""

import argparse
import os
import sys
import threading
import time
import urllib.error
import urllib.request

SOI = b"\xff\xd8"   # JPEG start marker
EOI = b"\xff\xd9"   # JPEG end marker
MAX_BUFFER = 4_000_000


class StreamReader(threading.Thread):
    """Reads the MJPEG stream nonstop in the background and keeps only the newest frame."""

    def __init__(self, url):
        super().__init__(daemon=True)
        self.url = url
        self.lock = threading.Lock()
        self.frame = None          # newest JPEG bytes
        self.frame_id = 0          # increments on every new frame
        self.received = 0          # frames received in the current 1 s window
        self.stream_fps = 0.0
        self.error = None
        self.running = True

    def run(self):
        while self.running:
            try:
                with urllib.request.urlopen(self.url, timeout=5) as resp:
                    self.error = None
                    self._read(resp)
            except (urllib.error.URLError, TimeoutError, OSError) as e:
                self.error = str(e)
                time.sleep(1.0)   # retry; the robot may still be booting

    def _read(self, resp):
        buf = b""
        window_start = time.monotonic()
        while self.running:
            chunk = resp.read(16384)
            if not chunk:
                raise OSError("stream ended")
            buf += chunk
            # Pull out every complete JPEG in the buffer
            while True:
                start = buf.find(SOI)
                if start < 0:
                    buf = b""
                    break
                end = buf.find(EOI, start + 2)
                if end < 0:
                    buf = buf[start:]       # wait for the rest of this frame
                    break
                jpeg = buf[start:end + 2]
                buf = buf[end + 2:]
                with self.lock:
                    self.frame = jpeg
                    self.frame_id += 1
                    self.received += 1
            if len(buf) > MAX_BUFFER:
                buf = b""                   # corrupt stream; resync on the next frame
            now = time.monotonic()
            if now - window_start >= 1.0:
                with self.lock:
                    self.stream_fps = self.received / (now - window_start)
                    self.received = 0
                window_start = now

    def latest(self):
        with self.lock:
            return self.frame, self.frame_id, self.stream_fps


def main():
    parser = argparse.ArgumentParser(description="View/record the Limelight video stream")
    parser.add_argument("--ip", default="192.168.43.1",
                        help="192.168.43.1 = via Control Hub Wi-Fi (default), 172.29.0.1 = USB to laptop")
    parser.add_argument("--port", type=int, default=5800, help="MJPEG stream port (default 5800)")
    parser.add_argument("--fps", type=float, default=0,
                        help="Frames per second to show/save. 0 = every frame as it arrives (default)")
    parser.add_argument("--save", default=None, help="Folder to save frames into as JPEGs")
    parser.add_argument("--no-show", action="store_true", help="Don't open a window (no OpenCV needed)")
    args = parser.parse_args()

    cv2 = np = None
    if not args.no_show:
        try:
            import cv2
            import numpy as np
        except ImportError:
            sys.exit("The window needs OpenCV. Run with ~/anaconda3/bin/python, "
                     "`pip install opencv-python`, or use --no-show --save <folder>.")
    elif not args.save:
        sys.exit("--no-show without --save does nothing. Add --save <folder>.")

    if args.save:
        os.makedirs(args.save, exist_ok=True)

    url = f"http://{args.ip}:{args.port}/"
    reader = StreamReader(url)
    reader.start()
    print(f"Reading {url}  (Ctrl+C to stop)")

    period = 1.0 / args.fps if args.fps > 0 else 0.0
    last_id = 0
    shown = 0
    saved = 0
    show_fps = 0.0
    window_start = time.monotonic()
    last_status = 0.0

    try:
        while True:
            loop_start = time.monotonic()
            jpeg, frame_id, stream_fps = reader.latest()

            if jpeg is not None and frame_id != last_id:
                last_id = frame_id
                shown += 1
                if args.save:
                    name = time.strftime("%Y%m%d-%H%M%S") + f"-{int((time.time() % 1) * 1000):03d}.jpg"
                    with open(os.path.join(args.save, name), "wb") as f:
                        f.write(jpeg)
                    saved += 1
                if cv2 is not None:
                    img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                    if img is not None:
                        text = f"stream {stream_fps:4.1f} fps   shown {show_fps:4.1f} fps"
                        cv2.putText(img, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
                        cv2.putText(img, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
                        cv2.imshow("Limelight", img)

            if cv2 is not None and (cv2.waitKey(1) & 0xFF) == ord("q"):
                break

            now = time.monotonic()
            if now - window_start >= 1.0:
                show_fps = shown / (now - window_start)
                shown = 0
                window_start = now
            if now - last_status >= 1.0:
                last_status = now
                if reader.error:
                    status = (f"Can't reach {url}: {reader.error}. "
                              f"On the robot's Wi-Fi? Does http://{args.ip}:5801 load in a browser?")
                else:
                    status = f"stream {stream_fps:5.1f} fps | shown {show_fps:5.1f} fps"
                    if args.save:
                        status += f" | saved {saved} to {args.save}"
                sys.stdout.write("\r" + status[:150].ljust(150))
                sys.stdout.flush()

            # Wait until the next frame is due. With --fps 0, just poll often for new frames.
            wait = (period - (time.monotonic() - loop_start)) if period else 0.005
            if wait > 0:
                if cv2 is not None:
                    if (cv2.waitKey(max(1, int(wait * 1000))) & 0xFF) == ord("q"):
                        break
                else:
                    time.sleep(wait)
    except KeyboardInterrupt:
        pass
    finally:
        reader.running = False
        if cv2 is not None:
            cv2.destroyAllWindows()
        print("\nStopped.")


if __name__ == "__main__":
    main()
