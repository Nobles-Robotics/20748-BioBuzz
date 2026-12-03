#!/usr/bin/env python3
"""
Live RED / BLUE / YELLOW ball detector viewer for a Limelight 3A plugged into your laptop.

The detection itself runs ON THE LIMELIGHT, in a Python SnapScript
(tools/snapscripts/ball_detector.py). This script uploads it, switches to that pipeline,
and shows what it finds.

One-time setup:
  1. In the Limelight web UI (http://172.29.0.1:5801 in Safari), pick an unused pipeline slot
     (default: 1, so AprilTags stay on 0) and set its Pipeline Type to "Python". Save.
  2. python3 tools/ball_live.py --upload     <- sends the SnapScript to that pipeline

Usage (from the project folder):
    python3 tools/ball_live.py                       # pipeline 1
    python3 tools/ball_live.py --upload              # re-upload after editing ball_detector.py
    python3 tools/ball_live.py --apply-settings      # set the camera settings the colors were tuned for
    python3 tools/ball_live.py --pipeline 2          # use a different pipeline slot

On startup it reads the pipeline's camera settings and warns if they differ from
BALL_CAMERA_SETTINGS, because the color ranges only work with the settings they were tuned on.

Ball sizes (for distance) are in BALL_DIAMETERS_IN below: red/blue 4", yellow 2.5".

Press Ctrl+C to stop. No extra packages needed (standard library only).
"""

import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from llcommon import (NETWORK_ERRORS, PipelineKeeper, base_url, fetch_results, get_json,  # noqa: E402
                      pipeline_type, post)

BALL_PIPELINE = 1
SNAPSCRIPT_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "snapscripts", "ball_detector.py")
COLOR_NAMES = {1: "RED", 2: "BLUE", 3: "YELLOW"}
BALL_DIAMETERS_IN = {"RED": 4.0, "BLUE": 4.0, "YELLOW": 2.5}   # must match ball_detector.py

# Camera settings the color ranges in ball_detector.py were tuned on (2026-12-02 snapshots).
# Keys are the Limelight's own pipeline setting names. "lcgain" is Sensor Gain in the web UI.
# If you change these, take new snapshots and re-tune with tools/tune_colors.py.
BALL_CAMERA_SETTINGS = {
    "exposure": 2266.0,
    "lcgain": 5.6,
    "red_balance": 1000.0,
    "blue_balance": 2000.0,
}
VALUES_PER_BALL = 3  # colorSize, tx, ty  (must match ball_detector.py)
COLOR_PACK = 100     # colorSize = color * 100 + size (must match ball_detector.py)


def decode(python_out):
    """Turns the SnapScript's llpython array into a list of ball dicts."""
    if not python_out:
        return []
    balls = []
    count = int(python_out[0])
    for i in range(count):
        j = 1 + VALUES_PER_BALL * i
        if j + VALUES_PER_BALL > len(python_out):
            break
        color_size, tx, ty = python_out[j:j + VALUES_PER_BALL]
        code = int(color_size // COLOR_PACK)
        size = color_size - code * COLOR_PACK
        balls.append({"color": COLOR_NAMES.get(code, f"?{code}"),
                      "tx": tx, "ty": ty, "size": size})
    return balls


def distance_in(size_deg, diameter_in):
    """Straight-line distance from the camera to the ball center, from its angular size."""
    if size_deg <= 0.01:
        return None
    return (diameter_in / 2) / math.tan(math.radians(size_deg / 2))


def settings_differences(base, index):
    """Returns (differences, error). differences: list of (key, expected, actual)."""
    try:
        config = get_json(base, f"/pipeline-atindex?index={index}")
    except NETWORK_ERRORS as e:
        return None, f"Could not read pipeline {index} settings: {e}"
    diffs = []
    for key, expected in BALL_CAMERA_SETTINGS.items():
        actual = config.get(key)
        if actual is None or abs(float(actual) - expected) > 1e-6 * max(1.0, abs(expected)):
            diffs.append((key, expected, actual))
    return diffs, None


def apply_settings(base, index):
    """Writes BALL_CAMERA_SETTINGS to the (already active) pipeline and saves them."""
    try:
        ok = post(base, "/update-pipeline?flush=1", json.dumps(BALL_CAMERA_SETTINGS))
    except NETWORK_ERRORS as e:
        return False, f"Could not apply settings: {e}"
    if not ok:
        return False, "Limelight refused the settings update."
    time.sleep(0.5)
    diffs, error = settings_differences(base, index)
    if error:
        return False, error
    if diffs:
        return False, "Settings sent, but these didn't stick: " + ", ".join(
            f"{k}={actual} (wanted {expected})" for k, expected, actual in diffs)
    return True, f"Camera settings applied to pipeline {index}: {BALL_CAMERA_SETTINGS}"


def upload_snapscript(base, index):
    with open(SNAPSCRIPT_PATH, "r", encoding="utf-8") as f:
        code = f.read()
    try:
        ok = post(base, f"/upload-python?index={index}", code, timeout=15)
    except NETWORK_ERRORS as e:
        return False, f"Upload failed: {e}"
    return (True, f"Uploaded {os.path.basename(SNAPSCRIPT_PATH)} to pipeline {index}.") if ok \
        else (False, f"Limelight refused the upload to pipeline {index}.")


def main():
    parser = argparse.ArgumentParser(description="Live Limelight ball detector viewer")
    parser.add_argument("--ip", default="172.29.0.1", help="Limelight IP (USB default: 172.29.0.1)")
    parser.add_argument("--pipeline", type=int, default=BALL_PIPELINE,
                        help=f"Python pipeline slot running the detector (default {BALL_PIPELINE})")
    parser.add_argument("--upload", action="store_true",
                        help="Upload snapscripts/ball_detector.py to the pipeline before starting")
    parser.add_argument("--apply-settings", action="store_true",
                        help="Set the pipeline's exposure/gain/white balance to BALL_CAMERA_SETTINGS")
    parser.add_argument("--hz", type=float, default=30, help="How often to poll (default 30)")
    args = parser.parse_args()

    base = base_url(args.ip)
    period = 1.0 / args.hz

    if args.upload:
        ok, msg = upload_snapscript(base, args.pipeline)
        print(("OK: " if ok else "ERROR: ") + msg)
        if not ok:
            return

    print(f"Switching Limelight at {args.ip} to ball pipeline {args.pipeline}...")
    keeper = PipelineKeeper(base, args.pipeline, "python", "Python")
    print(("OK: " if keeper.ok else "WARNING: ") + keeper.message)
    pause = not keeper.ok

    # /update-pipeline changes whichever pipeline is active, so this must come after the switch
    if args.apply_settings and keeper.ok:
        ok, msg = apply_settings(base, args.pipeline)
        print(("OK: " if ok else "WARNING: ") + msg)
        pause = pause or not ok

    diffs, error = settings_differences(base, args.pipeline)
    if error:
        print("WARNING: " + error)
        pause = True
    elif diffs:
        print("WARNING: camera settings differ from what the colors were tuned on:")
        for key, expected, actual in diffs:
            print(f"   {key}: Limelight has {actual}, tuned for {expected}")
        print("   Run with --apply-settings, or re-tune with tools/tune_colors.py.")
        pause = True
    else:
        print("OK: camera settings match the tuned values.")

    if pause:
        time.sleep(4)  # give time to read the warnings before the screen starts redrawing

    last_ts = None
    frames = 0
    fps = 0.0
    fps_window_start = time.monotonic()

    try:
        while True:
            loop_start = time.monotonic()
            try:
                result = fetch_results(base)
                error = None
            except NETWORK_ERRORS as e:
                result, error = None, str(e)

            now = time.monotonic()
            if result is not None and result.get("ts") != last_ts:
                last_ts = result.get("ts")
                frames += 1
            if now - fps_window_start >= 1.0:
                fps = frames / (now - fps_window_start)
                frames = 0
                fps_window_start = now

            # ---- Draw ----
            out = ["\033[H\033[J"]  # clear screen
            out.append(f"Limelight {args.ip}   BALL DETECTOR   new frames/s: {fps:5.1f}")
            if error:
                out.append(f"\nCONNECTION ERROR: {error}")
                out.append("Check: is it plugged in? Does http://172.29.0.1:5801 load in Safari?")
            else:
                latency_ms = float(result.get("cl", 0)) + float(result.get("tl", 0))
                out.append(f"Pipeline: {int(result.get('pID', 0))}  type: {pipeline_type(result)}  "
                           f"latency: {latency_ms:.1f} ms")
                warning = keeper.check(result)
                if warning:
                    out.append(warning)

                balls = decode(result.get("PythonOut"))
                counts = {name: sum(1 for b in balls if b["color"] == name) for name in COLOR_NAMES.values()}
                out.append("")
                out.append(f"Balls: {len(balls)}   (" +
                           ", ".join(f"{name.lower()} {n}" for name, n in counts.items()) + ")")
                out.append("")
                out.append("   #  color     tx(deg)   ty(deg)   size(deg)   dist(in)")
                for i, b in enumerate(balls, 1):
                    diameter = BALL_DIAMETERS_IN.get(b["color"])
                    d = distance_in(b["size"], diameter) if diameter else None
                    d_text = f"{d:8.1f}" if d is not None else "     n/a"
                    out.append(f"  {i:2}  {b['color']:<8} {b['tx']:+8.2f}  {b['ty']:+8.2f}   {b['size']:8.2f}   {d_text}")
                if not balls:
                    out.append("   (no balls detected)")
                    if not result.get("PythonOut"):
                        out.append("   No SnapScript output. Is this a Python pipeline running ball_detector.py?")
                        out.append("   Run with --upload to install it.")
                out.append("")
                out.append("Closest first. Distance assumes " +
                           ", ".join(f"{c.lower()} {d:g} in" for c, d in BALL_DIAMETERS_IN.items()) + ".")

            sys.stdout.write("\n".join(out) + "\n")
            sys.stdout.flush()
            time.sleep(max(0.0, period - (time.monotonic() - loop_start)))
    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()
