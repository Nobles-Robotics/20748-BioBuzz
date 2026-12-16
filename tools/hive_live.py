#!/usr/bin/env python3
"""
Live hive finder for a Limelight 3A plugged into your LAPTOP over USB.

For every run of 4 AprilTags it sees (36h11, smallest ID on the left), it works out:
  * where the hive's MOUTH (center of the cell's open end) is relative to the camera,
  * where the camera is, and which way it points, relative to the mouth,
  * whether the hive is RED or BLUE (one-time color check, key c).

Why a one-time check: the AprilTag pipeline's image has no color. Hive color doesn't change
during a match, so press c once while the tags are in view. It:
  1. remembers where the color strip under the tags is (from the current tag pose),
  2. switches to the color pipeline (default 1, the Python ball pipeline),
  3. measures red vs. blue inside that strip over a few frames,
  4. switches back to the AprilTag pipeline,
and prints how long each step took. Hold the camera still while it runs (well under a second).
The color frame it used is shown in a second window and saved to hive_snaps/ for tuning.

It draws on the Limelight's video so you can check it by eye: the yellow squares should sit on
the tags, the green house-shaped outline on the real opening, and the thin box on the color strip.

Usage (from the project folder; needs OpenCV + numpy, e.g. ~/anaconda3/bin/python):
    python3 tools/hive_live.py                    # tag run 34-37
    python3 tools/hive_live.py --runs 34,40       # several hives, each with its own tag run
    python3 tools/hive_live.py --open-end down    # the open end is toward the BOTTOM of the tags
    python3 tools/hive_live.py --color-pipeline 2 # use another color (Python/color) pipeline

Keys in the video window:
    c = color check    o = flip which way the open end is    s = save a snapshot    q = quit

Hive geometry (from the CAD, panel frame: origin = tag panel center, x along the 17" panel,
y toward the cell's open end, z up into the box):
  * Mouth center = (0, +187.3, +140) mm: the open edge of the skin, at the area-centroid height
    of the house-shaped opening (floor z = 0, roof apex z = 355.7).
  * The 4-tag run is centered left-to-right on the panel, and sits 0.25" above the panel's center
    (the colored strip is along the bottom): RUN_ABOVE_PANEL_CENTER_IN.

Things to check with the overlay:
  * Tag layout [n] 0.5" [n+1] 2.25" [n+2] 0.5" [n+3], 3.25" tags (same as limelight_live.py).
  * Which way the open end is along the tags (--open-end, or key o). If the mouth outline is on
    the wrong side of the tags, flip it.
  * The color strip box (COLOR_STRIP_* below) should cover the colored strip under the tags.
  * Field of view 54.5 x 42 deg with the lens centered (Limelight 3A), for BOTH pipelines. If the
    yellow squares don't sit on the tags, the video is cropped or scaled differently.
  * Video and pose are fetched separately, so the overlay lags a little while the camera moves.

The AprilTag pipeline (default 0) needs full 3D pose on. Ctrl+C or q to stop.
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from llcommon import (NETWORK_ERRORS, PipelineKeeper, base_url, fetch_results,  # noqa: E402
                      pipeline_index, switch_pipeline)
from limelight_stream import StreamReader  # noqa: E402

try:
    import cv2
    import numpy as np
except ImportError:
    sys.exit("This needs OpenCV and numpy. Run with ~/anaconda3/bin/python, "
             "or `pip install opencv-python numpy`.")

APRILTAG_PIPELINE = 0          # same as Vision.APRILTAG_PIPELINE
COLOR_PIPELINE = 1             # same as Vision.BALL_PIPELINE: Python pipeline, color image
STREAM_PORT = 5800

IN = 0.0254                    # meters per inch
MM = 0.001                     # meters per mm

# ---- Tag runs ----
TAG_SIZE_IN = 3.25
RUN_OFFSETS_IN = (-6.5, -2.75, 2.75, 6.5)  # tag centers from the middle of the run, smallest ID (leftmost) first
OUTLIER_M = 0.05               # a tag whose center estimate is this far from the median is dropped (3+ tags)
ROTATION_CHECK_WARN_MM = 30    # see tag_rotation()

# ---- Hive geometry, panel frame (mm) ----
MOUTH_Y_MM = 187.3             # open edge of the skin
MOUTH_Z_MM = 140.0             # area centroid of the house-shaped opening
# Inside outline of the opening, (x, z) at y = MOUTH_Y_MM: floor, 45 deg corners, walls, roof apex
MOUTH_OUTLINE_XZ_MM = [(-228.6, 0.0), (228.6, 0.0), (256.0, 27.4), (256.0, 186.4),
                       (0.0, 355.7), (-256.0, 186.4), (-256.0, 27.4)]
PANEL_HALF_X_MM = 431.8 / 2
PANEL_HALF_Y_MM = 127.0 / 2
# The tags are NOT centered top-to-bottom on the panel: the colored strip takes up the bottom of it.
# How far the run's center line sits above the panel's center, toward the top of the tags (inches).
# Measured: panel bottom edge to tag center = 2.75", panel half-height = 2.5" -> 0.25".
RUN_ABOVE_PANEL_CENTER_IN = 0.25

# ---- Camera (Limelight 3A) ----
H_FOV = 54.5
V_FOV = 42.0

# ---- Color strip under the tags (on the tag plane) ----
# The strip runs along the panel's bottom edge, below a white gap under the tags, with small black
# "ID: n" labels printed in it and notches at both ends. Distances are from the run's center line
# toward the BOTTOM of the tags. Measured: tag center is 2.75" above the panel's bottom edge and
# the strip is the bottom 0.5", so the strip spans 2.25"-2.75" (tags' bottom edge: 1.625").
# The box stays a little inside it, clear of the edges and the end notches.
COLOR_STRIP_FROM_IN = 2.3
COLOR_STRIP_TO_IN = 2.7
COLOR_STRIP_HALF_WIDTH_IN = 7.0
RED_HSV = [((0, 100, 50), (10, 255, 255)), ((170, 100, 50), (179, 255, 255))]
BLUE_HSV = [((100, 100, 40), (130, 255, 255))]
MIN_COLOR_FRACTION = 0.25          # at least this much of the strip box must be the color

# ---- Color check timing ----
COLOR_SETTLE_S = 0.10          # after the switch is confirmed, let exposure / stream catch up
COLOR_SKIP_FRAMES = 2          # then throw away this many video frames (may still be the old pipeline)
COLOR_FRAMES = 5               # then average over this many frames
STEP_TIMEOUT_S = 2.0

HIVE_POSE_MAX_AGE_S = 0.5      # the color check needs a hive pose at least this recent
SNAPSHOT_DIR = "hive_snaps"


# ---------------------------------------------------------------- math

def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-9 else v


def tag_rotation(tag_in_cam, cam_in_tag):
    """
    Rotation taking tag-space vectors into camera space, and a self-check in meters.

    The Limelight's angle convention isn't documented, so try the likely ones and keep the one
    that agrees with its own camera-in-tag position: for the right rotation R, R^T * t = -c.
    The leftover error is the self-check (near 0 = trusted).
    """
    t = np.array(tag_in_cam[:3], float)
    c = np.array(cam_in_tag[:3], float)
    rx, ry, rz = (math.radians(a) for a in tag_in_cam[3:6])
    zyx = rot_z(rz) @ rot_y(ry) @ rot_x(rx)
    xyz = rot_x(rx) @ rot_y(ry) @ rot_z(rz)
    best_r, best_err = None, float("inf")
    for r in (zyx, zyx.T, xyz, xyz.T):
        err = np.linalg.norm(r.T @ t + c)
        if err < best_err:
            best_r, best_err = r, err
    return best_r, best_err


# ---------------------------------------------------------------- hive pose

def run_base(tag_id, bases):
    for b in bases:
        if b <= tag_id <= b + 3:
            return b
    return None


def find_hives(result, bases, open_sign):
    """One dict per tag run in view (see solve_hive). Also returns True if tags lacked 3D pose."""
    groups = {}
    missing_3d = False
    for t in result.get("Fiducial") or []:
        try:
            tag_id = int(t.get("fID", -1))
        except (TypeError, ValueError):
            continue
        base = run_base(tag_id, bases)
        if base is None:
            continue
        tag_in_cam, cam_in_tag = t.get("t6t_cs"), t.get("t6c_ts")
        if (not tag_in_cam or len(tag_in_cam) < 6 or not cam_in_tag or len(cam_in_tag) < 3
                or np.linalg.norm(tag_in_cam[:3]) < 1e-6):
            missing_3d = True
            continue
        r, check = tag_rotation(tag_in_cam, cam_in_tag)
        groups.setdefault(base, []).append({
            "id": tag_id, "slot": tag_id - base,
            "t": np.array(tag_in_cam[:3], float), "r": r, "check": check})
    return [solve_hive(base, tags, open_sign) for base, tags in sorted(groups.items())], missing_3d


def solve_hive(base, tags, open_sign):
    """
    Combines one run's tags into the hive pose, all in camera space (x right, y down, z forward):
      center: middle of the tag run (= panel center)
      u:      along the run, toward bigger IDs (left to right)
      down:   toward the bottom of the printed tags
      axes:   hive axes as columns: x across the panel, y toward the open end, z into the box
      mouth:  center of the mouth
    """
    for e in tags:
        e["w"] = 1.0 / max(np.linalg.norm(e["t"]), 0.05) ** 2   # noise grows ~distance^2

    # Tag-plane normal, pointing away from the camera (= into the box)
    n = np.zeros(3)
    for e in tags:
        z = e["r"][:, 2]
        n += e["w"] * (z if z @ e["t"] > 0 else -z)
    n = unit(n)

    # Direction along the run. With 2+ tags, measure it from their positions.
    tags.sort(key=lambda e: e["slot"])
    if len(tags) >= 2:
        u = tags[-1]["t"] - tags[0]["t"]
        dir_source = "measured"
    else:
        u = tags[0]["r"][:, 0].copy()
        if u[0] < 0:
            u = -u   # smallest ID is leftmost, so bigger IDs are to the right in the image
        dir_source = "assumed (1 tag)"
    u = unit(u - (u @ n) * n)
    down = np.cross(n, u)

    # Each tag's estimate of the run's center
    for e in tags:
        e["center"] = e["t"] - RUN_OFFSETS_IN[e["slot"]] * IN * u
        e["used"] = True
    if len(tags) >= 3:
        med = np.median([e["center"] for e in tags], axis=0)
        for e in tags:
            e["used"] = np.linalg.norm(e["center"] - med) <= OUTLIER_M
        if not any(e["used"] for e in tags):
            min(tags, key=lambda e: np.linalg.norm(e["t"]))["used"] = True
    used = [e for e in tags if e["used"]]
    w_total = sum(e["w"] for e in used)
    run_center = sum(e["w"] * e["center"] for e in used) / w_total
    center = run_center + RUN_ABOVE_PANEL_CENTER_IN * IN * down   # panel center = hive frame origin

    y_h = open_sign * down                 # toward the open end
    z_h = n                                # into the box
    x_h = np.cross(y_h, z_h)               # right-handed
    axes = np.column_stack([x_h, y_h, z_h])
    mouth = center + axes @ (np.array([0.0, MOUTH_Y_MM, MOUTH_Z_MM]) * MM)

    return {"base": base, "tags": tags, "used": len(used), "dir_source": dir_source,
            "check_mm": max(e["check"] for e in used) * 1000, "run_center": run_center,
            "center": center, "u": u, "down": down, "n": n, "axes": axes, "mouth": mouth}


def hive_point(h, x_mm, y_mm, z_mm):
    """A point given in hive (panel) coordinates, in camera space."""
    return h["center"] + h["axes"] @ (np.array([x_mm, y_mm, z_mm]) * MM)


def pose_summary(h):
    """Numbers to show: the mouth from the camera, and the camera from the mouth."""
    m = h["mouth"]
    a = h["axes"]
    cam_axes_in_hive = a.T
    return {
        "mouth_in": m / IN,
        "dist_in": np.linalg.norm(m) / IN,
        "tx": math.degrees(math.atan2(m[0], m[2])),
        "ty": math.degrees(math.atan2(-m[1], math.hypot(m[0], m[2]))),
        "cam_in": (-a.T @ m) / IN,
        # Camera orientation in the hive frame, as Z-Y-X (yaw about hive z, pitch, roll) angles
        "yaw": math.degrees(math.atan2(cam_axes_in_hive[1, 0], cam_axes_in_hive[0, 0])),
        "pitch": math.degrees(math.asin(max(-1.0, min(1.0, -cam_axes_in_hive[2, 0])))),
        "roll": math.degrees(math.atan2(cam_axes_in_hive[2, 1], cam_axes_in_hive[2, 2])),
        # How far the camera's view is from looking straight at the tags
        "off_axis": math.degrees(math.acos(max(-1.0, min(1.0, h["n"][2])))),
    }


# ---------------------------------------------------------------- image

def project(p, w, h):
    """Camera-space point -> pixel, or None if it's behind the camera."""
    if p[2] < 0.05:
        return None
    fx = (w / 2) / math.tan(math.radians(H_FOV / 2))
    fy = (h / 2) / math.tan(math.radians(V_FOV / 2))
    return int(round(w / 2 + fx * p[0] / p[2])), int(round(h / 2 + fy * p[1] / p[2]))


def project_poly(points, w, h):
    pixels = [project(p, w, h) for p in points]
    if any(px is None for px in pixels):
        return None
    return np.array(pixels, np.int32)


def color_strip(h):
    """3D corners (camera space) of the color sample box on the strip under the tags."""
    c, u, down = h["run_center"], h["u"], h["down"]
    a = COLOR_STRIP_HALF_WIDTH_IN * IN
    b0, b1 = COLOR_STRIP_FROM_IN * IN, COLOR_STRIP_TO_IN * IN
    return [c - a * u + b0 * down, c + a * u + b0 * down, c + a * u + b1 * down, c - a * u + b1 * down]


def measure_color(hsv, poly):
    """(red fraction, blue fraction) inside the polygon, or None if it's too small / off screen."""
    mask = np.zeros(hsv.shape[:2], np.uint8)
    cv2.fillPoly(mask, [poly], 255)
    total = cv2.countNonZero(mask)
    if total < 30:
        return None

    def fraction(ranges):
        hits = np.zeros_like(mask)
        for lo, hi in ranges:
            hits |= cv2.inRange(hsv, lo, hi)
        return cv2.countNonZero(hits & mask) / total

    return fraction(RED_HSV), fraction(BLUE_HSV)


def classify(red, blue):
    if red >= MIN_COLOR_FRACTION and red > 2 * blue:
        return "RED"
    if blue >= MIN_COLOR_FRACTION and blue > 2 * red:
        return "BLUE"
    return "?"


DRAW_COLORS = {"RED": (0, 0, 255), "BLUE": (255, 0, 0), "?": (255, 255, 255)}


def draw_text(img, text, org, color, scale=0.5):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1)


def draw_hive(img, h, summary, color):
    H, W = img.shape[:2]
    s = TAG_SIZE_IN * IN / 2
    for e in h["tags"]:
        corners = [e["t"] + a * s * h["u"] + b * s * h["down"] for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        poly = project_poly(corners, W, H)
        if poly is not None:
            cv2.polylines(img, [poly], True, (0, 255, 255) if e["used"] else (128, 128, 128), 2)

    panel = [hive_point(h, x, y, 0) for x, y in ((-PANEL_HALF_X_MM, -PANEL_HALF_Y_MM), (PANEL_HALF_X_MM, -PANEL_HALF_Y_MM),
                                                  (PANEL_HALF_X_MM, PANEL_HALF_Y_MM), (-PANEL_HALF_X_MM, PANEL_HALF_Y_MM))]
    poly = project_poly(panel, W, H)
    if poly is not None:
        cv2.polylines(img, [poly], True, (255, 255, 0), 1)

    poly = project_poly(color_strip(h), W, H)
    if poly is not None:
        cv2.polylines(img, [poly], True, DRAW_COLORS[color], 1)

    mouth = [hive_point(h, x, MOUTH_Y_MM, z) for x, z in MOUTH_OUTLINE_XZ_MM]
    poly = project_poly(mouth, W, H)
    if poly is not None:
        cv2.polylines(img, [poly], True, (0, 255, 0), 2)
    center = project(h["mouth"], W, H)
    if center is not None:
        cv2.drawMarker(img, center, (0, 255, 0), cv2.MARKER_CROSS, 16, 2)
        draw_text(img, f"{color} mouth {summary['dist_in']:.0f}in", (center[0] + 8, center[1] - 8),
                  DRAW_COLORS[color])


# ---------------------------------------------------------------- one-time color check

def wait_for_new_frames(reader, count, deadline):
    """Waits for `count` new video frames. Returns the last (jpeg, frame_id), or None on timeout."""
    _, last_id, _ = reader.latest()
    got = None
    while count > 0 and time.monotonic() < deadline:
        jpeg, frame_id, _ = reader.latest()
        if jpeg is not None and frame_id != last_id:
            last_id = frame_id
            got = (jpeg, frame_id)
            count -= 1
        else:
            time.sleep(0.003)
    return got if count == 0 else None


def color_check(base, reader, hives, tag_pipeline, color_pipeline):
    """
    Switches to the color pipeline, measures each hive's strip, switches back.
    Returns (colors, timings_ms, preview_image, error). colors: {run base: (color, red, blue)}.
    """
    strips = {h["base"]: color_strip(h) for h in hives}   # where to look, from the tag pose just before
    timings = {}
    t0 = time.monotonic()

    ok, msg = switch_pipeline(base, color_pipeline, "python", "a Python (color) pipeline",
                              wait_s=STEP_TIMEOUT_S)
    timings["switch to color"] = (time.monotonic() - t0) * 1000
    if not ok:
        switch_pipeline(base, tag_pipeline, "fiducial", "Fiducial/AprilTag", wait_s=STEP_TIMEOUT_S)
        return {}, timings, None, msg

    # Let the camera settle, skip frames that may still be from the AprilTag pipeline, then sample
    t1 = time.monotonic()
    time.sleep(COLOR_SETTLE_S)
    wait_for_new_frames(reader, COLOR_SKIP_FRAMES, t1 + STEP_TIMEOUT_S)
    samples = {b: [] for b in strips}
    preview, first_jpeg = None, None
    for _ in range(COLOR_FRAMES):
        got = wait_for_new_frames(reader, 1, time.monotonic() + STEP_TIMEOUT_S)
        if got is None:
            break
        jpeg = got[0]
        img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            continue
        first_jpeg = first_jpeg or jpeg
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        H, W = img.shape[:2]
        for b, pts in strips.items():
            poly = project_poly(pts, W, H)
            if poly is None:
                continue
            fractions = measure_color(hsv, poly)
            if fractions is not None:
                samples[b].append(fractions)
            cv2.polylines(img, [poly], True, (255, 255, 255), 1)
        preview = img
    timings["settle + sample"] = (time.monotonic() - t1) * 1000

    # Back to AprilTags, and time until tags show up again
    t2 = time.monotonic()
    ok_back, msg_back = switch_pipeline(base, tag_pipeline, "fiducial", "Fiducial/AprilTag",
                                        wait_s=STEP_TIMEOUT_S)
    timings["switch back"] = (time.monotonic() - t2) * 1000
    deadline = time.monotonic() + STEP_TIMEOUT_S
    while ok_back and time.monotonic() < deadline:
        try:
            r = fetch_results(base)
            if pipeline_index(r) == tag_pipeline and r.get("Fiducial"):
                break
        except NETWORK_ERRORS:
            pass
        time.sleep(0.005)
    timings["until tags seen again"] = (time.monotonic() - t2) * 1000
    timings["total"] = (time.monotonic() - t0) * 1000

    colors = {}
    for b, s in samples.items():
        if s:
            red = sum(f[0] for f in s) / len(s)
            blue = sum(f[1] for f in s) / len(s)
            colors[b] = (classify(red, blue), red, blue)

    if first_jpeg is not None:
        os.makedirs(SNAPSHOT_DIR, exist_ok=True)
        with open(os.path.join(SNAPSHOT_DIR, time.strftime("%Y%m%d-%H%M%S") + "-colorcheck.jpg"), "wb") as f:
            f.write(first_jpeg)
    if preview is not None:
        for b, (color, red, blue) in colors.items():
            draw_text(preview, f"{b}-{b + 3}: {color}  red {red * 100:.0f}%  blue {blue * 100:.0f}%",
                      (8, 20 + 18 * list(colors).index(b)), DRAW_COLORS[color])

    error = None if ok_back else msg_back
    if not colors and error is None:
        error = "No usable color frames (strip off screen, or no video from the color pipeline)."
    return colors, timings, preview, error


# ---------------------------------------------------------------- main

def main():
    parser = argparse.ArgumentParser(description="Live hive pose + one-time color check, Limelight over USB")
    parser.add_argument("--ip", default="172.29.0.1", help="Limelight IP (USB default: 172.29.0.1)")
    parser.add_argument("--pipeline", type=int, default=APRILTAG_PIPELINE,
                        help=f"AprilTag pipeline slot (default {APRILTAG_PIPELINE})")
    parser.add_argument("--color-pipeline", type=int, default=COLOR_PIPELINE,
                        help=f"Python pipeline with a color image, for the color check (default {COLOR_PIPELINE})")
    parser.add_argument("--runs", default="34",
                        help="Smallest tag ID of each 4-tag run, comma separated (default 34 = tags 34-37)")
    parser.add_argument("--open-end", choices=("up", "down"), default="up",
                        help="Which way the cell's open end is, along the printed tags (default up)")
    parser.add_argument("--hz", type=float, default=20, help="How often to update (default 20)")
    args = parser.parse_args()

    bases = [int(x) for x in args.runs.split(",") if x.strip()]
    open_sign = -1.0 if args.open_end == "up" else 1.0
    base = base_url(args.ip)

    print(f"Switching Limelight at {args.ip} to AprilTag pipeline {args.pipeline}...")
    keeper = PipelineKeeper(base, args.pipeline, "fiducial", "Fiducial/AprilTag")
    print(("OK: " if keeper.ok else "WARNING: ") + keeper.message)
    if not keeper.ok:
        time.sleep(3)

    reader = StreamReader(f"http://{args.ip}:{STREAM_PORT}/")
    reader.start()

    hive_colors = {}          # run base -> (color, red, blue, time checked)
    last_hives, last_hives_time = [], 0.0
    last_check = None         # (timings, error)
    period = 1.0 / args.hz
    last_print = 0.0

    try:
        while True:
            loop_start = time.monotonic()
            try:
                result, error = fetch_results(base), None
            except NETWORK_ERRORS as e:
                result, error = None, str(e)

            hives, missing_3d, warning = [], False, None
            if result is not None:
                warning = keeper.check(result)
                hives, missing_3d = find_hives(result, bases, open_sign)
            now = time.monotonic()
            if hives:
                last_hives, last_hives_time = hives, now

            jpeg, _, stream_fps = reader.latest()
            img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR) if jpeg else None

            summaries = [pose_summary(h) for h in hives]
            if img is not None:
                for h, s in zip(hives, summaries):
                    draw_hive(img, h, s, hive_colors.get(h["base"], ("?",))[0])
                draw_text(img, f"open end: {'top' if open_sign < 0 else 'bottom'} of tags (o)   c = color check   "
                               f"s = snapshot   q = quit   video {stream_fps:4.1f} fps", (8, 18), (0, 255, 0), 0.45)
                cv2.imshow("Hive finder", img)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord("o"):
                open_sign = -open_sign
            if key == ord("s") and jpeg is not None:
                os.makedirs(SNAPSHOT_DIR, exist_ok=True)
                stamp = time.strftime("%Y%m%d-%H%M%S")
                with open(os.path.join(SNAPSHOT_DIR, f"{stamp}-raw.jpg"), "wb") as f:
                    f.write(jpeg)
                if img is not None:
                    cv2.imwrite(os.path.join(SNAPSHOT_DIR, f"{stamp}-overlay.png"), img)
            if key == ord("c"):
                if not last_hives or now - last_hives_time > HIVE_POSE_MAX_AGE_S:
                    last_check = ({}, "No tag run in view. Point the camera at the tags, then press c.")
                else:
                    print("\nColor check: switching pipelines, hold still...")
                    colors, timings, preview, check_error = color_check(
                        base, reader, last_hives, args.pipeline, args.color_pipeline)
                    for b, (color, red, blue) in colors.items():
                        hive_colors[b] = (color, red, blue, time.monotonic())
                    last_check = (timings, check_error)
                    if preview is not None:
                        cv2.imshow("Color check", preview)

            # ---- Terminal readout ----
            if now - last_print >= 0.1:
                last_print = now
                out = ["\033[H\033[J"]
                out.append(f"Limelight {args.ip}   HIVE FINDER   runs {[f'{b}-{b + 3}' for b in bases]}   "
                           f"open end: {'top' if open_sign < 0 else 'bottom'} of tags   c = color check")
                if error:
                    out.append(f"\nCONNECTION ERROR: {error}")
                    out.append(f"Check: is it plugged in? Does http://{args.ip}:5801 load in a browser?")
                if reader.error:
                    out.append(f"VIDEO ERROR: {reader.error} (video stream, port {STREAM_PORT})")
                if warning:
                    out.append(warning)
                if missing_3d:
                    out.append("! Tags seen but no 3D pose. Turn on full 3D in the AprilTag pipeline (web UI).")
                if last_check is not None:
                    timings, check_error = last_check
                    if timings:
                        out.append("Last color check: " + ",  ".join(f"{k} {v:.0f} ms" for k, v in timings.items()))
                    if check_error:
                        out.append(f"! Color check: {check_error}")
                if result is not None and not hives:
                    out.append("\nNo tag run in view.")
                for h, s in zip(hives, summaries):
                    stored = hive_colors.get(h["base"])
                    if stored:
                        color_text = (f"{stored[0]}   (red {stored[1] * 100:.0f}%, blue {stored[2] * 100:.0f}%, "
                                      f"checked {time.monotonic() - stored[3]:.0f} s ago)")
                    else:
                        color_text = "not checked yet (press c)"
                    check = f"{h['check_mm']:.0f} mm" + (" !! rotation suspect" if h["check_mm"] > ROTATION_CHECK_WARN_MM else "")
                    out.append("")
                    out.append(f"Hive {h['base']}-{h['base'] + 3}:  {color_text}")
                    out.append(f"  tags {[e['id'] for e in h['tags']]}, used {h['used']}, "
                               f"direction {h['dir_source']}, rotation check {check}")
                    m = s["mouth_in"]
                    out.append(f"  Mouth from camera:  x {m[0]:+6.1f}  y {m[1]:+6.1f}  z {m[2]:+6.1f} in"
                               f"   (x right, y down, z forward)")
                    out.append(f"                      distance {s['dist_in']:5.1f} in   tx {s['tx']:+5.1f} deg"
                               f"   ty {s['ty']:+5.1f} deg")
                    c = s["cam_in"]
                    out.append(f"  Camera from mouth:  x {c[0]:+6.1f}  y {c[1]:+6.1f}  z {c[2]:+6.1f} in"
                               f"   (hive: x across, y toward open end, z into box)")
                    out.append(f"  Camera rotation:    yaw {s['yaw']:+6.1f}  pitch {s['pitch']:+6.1f}  "
                               f"roll {s['roll']:+6.1f} deg   ({s['off_axis']:.0f} deg off looking straight at the tags)")
                sys.stdout.write("\n".join(out) + "\n")
                sys.stdout.flush()

            time.sleep(max(0.0, period - (time.monotonic() - loop_start)))
    except KeyboardInterrupt:
        pass
    finally:
        reader.running = False
        cv2.destroyAllWindows()
        print("\nStopped.")


if __name__ == "__main__":
    main()
