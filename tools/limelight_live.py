#!/usr/bin/env python3
"""
Live AprilTag localization test for a Limelight 3A plugged into your LAPTOP over USB.

Two modes:
  * Strip mode (default): every visible tag on the 4-tag strip (36h11 IDs 34-37) gives its own
    estimate of where the camera is. Tags that disagree are thrown out, and the rest are
    averaged (closer tags count more).
  * Single-tag mode (--tag N): tracks one tag only, same math as Vision.java.

Both show live position, orientation, velocity, range, and noise (std dev over the last
STATS_WINDOW frames) so you can compare how steady each mode is.

Usage (from the project folder):
    python3 tools/limelight_live.py                # strip averaging (tags 34-37)
    python3 tools/limelight_live.py --tag 34       # one tag only, for comparison
    python3 tools/limelight_live.py --log run.csv  # also save every frame to a CSV
    python3 tools/limelight_live.py --flip-x       # use if the tags disagree by about their spacing
    python3 tools/limelight_live.py --pipeline 2   # use AprilTag pipeline 2 instead of 0

On startup it switches the Limelight to the AprilTag pipeline (default 0, same as Vision.java)
and checks that pipeline really is an AprilTag (Fiducial) pipeline. If anything switches it
away while running, it switches back.

Press Ctrl+C to stop. No extra packages needed (standard library only).
"""

import argparse
import csv
import math
import os
import statistics
import sys
import time
from collections import deque

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from llcommon import NETWORK_ERRORS, PipelineKeeper, base_url, fetch_results, pipeline_type  # noqa: E402

APRILTAG_PIPELINE = 0      # same as Vision.APRILTAG_PIPELINE

# ---- Same tuning as Vision.java ----
VELOCITY_SMOOTHING = 0.3   # 0..1, lower = smoother but slower to react
TAG_LOST_TIMEOUT_S = 0.25  # tags gone longer than this -> velocity resets to 0
MAX_FRAME_GAP_S = 0.5      # ignore bigger gaps between frames when computing velocity

# ---- Tag strip geometry ----
IN = 0.0254                # meters per inch
TAG_SIZE_IN = 3.25         # black square, edge to edge. Must match the Limelight pipeline setting.
# Center of each tag along the strip, measured from the middle of the strip (inches).
# Layout, black edge to black edge:  [34] 0.5" [35] 2.25" [36] 0.5" [37]
# Keep in sync with Vision.STRIP_OFFSETS_IN on the robot.
STRIP_OFFSETS_IN = {34: -6.5, 35: -2.75, 36: 2.75, 37: 6.5}

OUTLIER_M = 0.05           # a tag whose estimate is this far from the median is rejected
STATS_WINDOW = 60          # frames used for the live noise (std dev) readout


# ---------------------------------------------------------------- small math helpers

def norm3(v):
    return math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)


def dist3(a, b):
    return norm3((a[0] - b[0], a[1] - b[1], a[2] - b[2]))


def median(values):
    s = sorted(values)
    n = len(s)
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def weighted_angle_mean_deg(angles, weights):
    """Averages angles correctly across the +/-180 wrap (179 and -179 average to 180, not 0)."""
    s = sum(w * math.sin(math.radians(a)) for a, w in zip(angles, weights))
    c = sum(w * math.cos(math.radians(a)) for a, w in zip(angles, weights))
    return math.degrees(math.atan2(s, c))


# ---------------------------------------------------------------- estimators

def single_estimate(result, tag_id):
    """Camera pose relative to one tag, or None if it isn't visible."""
    for t in result.get("Fiducial") or []:
        pose = t.get("t6c_ts")
        if t.get("fID") == tag_id and pose and len(pose) >= 6:
            return {"pos": tuple(pose[0:3]), "rot": tuple(pose[3:6]),
                    "used": 1, "seen": 1, "spread": 0.0}
    return None


def strip_estimate(result, flip_x):
    """
    Averages the camera position over every visible strip tag.

    Returns (measurement, per_tag):
      measurement: None if no strip tag is visible, otherwise
                   {"pos", "rot", "used", "seen", "spread"} relative to the strip center.
      per_tag:     one dict per visible strip tag, for display.
    """
    sign = -1.0 if flip_x else 1.0
    per_tag = []
    for t in result.get("Fiducial") or []:
        tag_id = t.get("fID")
        pose = t.get("t6c_ts")
        if tag_id not in STRIP_OFFSETS_IN or not pose or len(pose) < 6:
            continue
        rng = norm3(pose[0:3])
        # All tags are on the same flat sheet, so each tag's axes point the same way as the
        # strip's. Going from "camera relative to this tag" to "camera relative to the strip
        # center" is just a shift along x by where this tag sits on the strip.
        offset = sign * STRIP_OFFSETS_IN[tag_id] * IN
        per_tag.append({
            "id": tag_id,
            "pos": (pose[0] + offset, pose[1], pose[2]),
            "rot": (pose[3], pose[4], pose[5]),
            "range": rng,
            "weight": 1.0 / max(rng, 0.05) ** 2,  # noise grows ~distance^2, so closer counts more
            "used": True,
        })

    if not per_tag:
        return None, per_tag

    # Reject tags that disagree with the median (e.g. one tag's pose flipped)
    if len(per_tag) >= 2:
        med = tuple(median([e["pos"][i] for e in per_tag]) for i in range(3))
        for e in per_tag:
            e["used"] = dist3(e["pos"], med) <= OUTLIER_M
        if not any(e["used"] for e in per_tag):
            # Everyone disagrees: trust the closest tag only
            min(per_tag, key=lambda e: e["range"])["used"] = True

    used = [e for e in per_tag if e["used"]]
    weights = [e["weight"] for e in used]
    w_total = sum(weights)
    pos = tuple(sum(e["weight"] * e["pos"][i] for e in used) / w_total for i in range(3))
    rot = tuple(weighted_angle_mean_deg([e["rot"][i] for e in used], weights) for i in range(3))
    # How much the tags that were used agree with each other (0 = perfectly)
    spread = math.sqrt(sum(e["weight"] * dist3(e["pos"], pos) ** 2 for e in used) / w_total)

    return {"pos": pos, "rot": rot, "used": len(used), "seen": len(per_tag), "spread": spread}, per_tag


def spacing_check(result):
    """
    Distance between each pair of visible strip tags as measured by the camera, vs. the real
    spacing. If these are off, the tag size setting or camera calibration is wrong.
    Returns a list of (id_a, id_b, measured_in, expected_in).
    """
    centers = {}
    for t in result.get("Fiducial") or []:
        tag_pose_in_camera = t.get("t6t_cs")
        if t.get("fID") in STRIP_OFFSETS_IN and tag_pose_in_camera and len(tag_pose_in_camera) >= 3:
            centers[t["fID"]] = tag_pose_in_camera[0:3]
    rows = []
    ids = sorted(centers)
    for i in range(len(ids)):
        for j in range(i + 1, len(ids)):
            a, b = ids[i], ids[j]
            measured = dist3(centers[a], centers[b]) / IN
            expected = abs(STRIP_OFFSETS_IN[a] - STRIP_OFFSETS_IN[b])
            rows.append((a, b, measured, expected))
    return rows


# ---------------------------------------------------------------- tracking + stats

class Tracker:
    """Velocity/range tracking, same logic as Vision.updateTagTracking()."""

    def __init__(self):
        self.visible = False
        self.pos = (0.0, 0.0, 0.0)      # meters
        self.rot = (0.0, 0.0, 0.0)      # raw pose[3], pose[4], pose[5], degrees
        self.vel = [0.0, 0.0, 0.0]      # m/s, smoothed
        self.range = 0.0
        self.range_rate = 0.0
        self.has_previous = False
        self.last_frame_ts = None
        self.last_capture_s = 0.0
        self.last_seen_s = 0.0

    def reset_motion(self):
        self.vel = [0.0, 0.0, 0.0]
        self.range_rate = 0.0
        self.has_previous = False

    @staticmethod
    def smooth(previous, raw):
        return previous + VELOCITY_SMOOTHING * (raw - previous)

    def update(self, meas, frame_ts, latency_ms, received_s):
        """Returns True if this was a new camera frame with a measurement."""
        if meas is None:
            self.visible = False
            if received_s - self.last_seen_s > TAG_LOST_TIMEOUT_S:
                self.reset_motion()
            return False

        self.visible = True
        self.last_seen_s = received_s

        # Skip repeated frames (same Limelight timestamp)
        if frame_ts == self.last_frame_ts:
            return False
        self.last_frame_ts = frame_ts

        # When the image was actually captured, on the laptop's clock
        capture_s = received_s - latency_ms / 1000.0

        x, y, z = meas["pos"]
        rng = norm3(meas["pos"])

        if self.has_previous:
            dt = capture_s - self.last_capture_s
            if 1e-3 < dt < MAX_FRAME_GAP_S:
                new = (x, y, z)
                self.vel = [self.smooth(self.vel[i], (new[i] - self.pos[i]) / dt) for i in range(3)]
                self.range_rate = self.smooth(self.range_rate, (rng - self.range) / dt)
            else:
                self.reset_motion()

        self.pos = (x, y, z)
        self.rot = meas["rot"]
        self.range = rng
        self.last_capture_s = capture_s
        self.has_previous = True
        return True


class RollingStats:
    """Std dev of position over the last N frames (how noisy the measurement is)."""

    def __init__(self, n):
        self.buf = deque(maxlen=n)

    def add(self, pos):
        self.buf.append(pos)

    def std_mm(self):
        if len(self.buf) < 2:
            return None
        return tuple(statistics.pstdev(p[i] for p in self.buf) * 1000 for i in range(3))


# ---------------------------------------------------------------- main loop

def main():
    parser = argparse.ArgumentParser(description="Live Limelight AprilTag localization test")
    parser.add_argument("--ip", default="172.29.0.1", help="Limelight IP (USB default: 172.29.0.1)")
    parser.add_argument("--tag", type=int, default=None,
                        help="Track only this tag ID (single-tag mode). Default: strip averaging.")
    parser.add_argument("--flip-x", action="store_true",
                        help="Flip the strip direction if the per-tag estimates disagree by about their spacing")
    parser.add_argument("--pipeline", type=int, default=APRILTAG_PIPELINE,
                        help=f"AprilTag pipeline index to switch to (default {APRILTAG_PIPELINE})")
    parser.add_argument("--hz", type=float, default=30, help="How often to poll (default 30)")
    parser.add_argument("--log", default=None, help="Optional CSV file to save each new frame")
    args = parser.parse_args()

    mode = "single" if args.tag is not None else "strip"
    base = base_url(args.ip)

    print(f"Switching Limelight at {args.ip} to AprilTag pipeline {args.pipeline}...")
    keeper = PipelineKeeper(base, args.pipeline, "fiducial", "Fiducial (AprilTag)")
    print(("OK: " if keeper.ok else "WARNING: ") + keeper.message)
    if not keeper.ok:
        time.sleep(3)  # give time to read the warning before the screen starts redrawing
    tracker = Tracker()
    stats = RollingStats(STATS_WINDOW)
    period = 1.0 / args.hz

    log_file = None
    writer = None
    if args.log:
        log_file = open(args.log, "w", newline="")
        writer = csv.writer(log_file)
        writer.writerow(["time_s", "mode", "tags_used", "tags_seen", "x", "y", "z",
                         "pose3", "pose4", "pose5", "vx", "vy", "vz",
                         "range", "range_rate", "spread"])

    frames = 0
    fps = 0.0
    fps_window_start = time.monotonic()
    start = time.monotonic()

    print(f"Polling {base}/results ... (Ctrl+C to stop)")
    try:
        while True:
            loop_start = time.monotonic()
            try:
                result = fetch_results(base)
                error = None
            except NETWORK_ERRORS as e:
                result, error = None, str(e)

            received_s = time.monotonic()
            meas = None
            per_tag = []
            spacing = []
            visible_ids = []
            latency_ms = 0.0
            new_frame = False

            if result is not None:
                visible_ids = [t.get("fID") for t in (result.get("Fiducial") or [])]
                latency_ms = float(result.get("cl", 0)) + float(result.get("tl", 0))
                if mode == "strip":
                    meas, per_tag = strip_estimate(result, args.flip_x)
                    spacing = spacing_check(result)
                else:
                    meas = single_estimate(result, args.tag)
                new_frame = tracker.update(meas, result.get("ts"), latency_ms, received_s)
            else:
                tracker.update(None, None, 0.0, received_s)

            if new_frame:
                frames += 1
                stats.add(tracker.pos)
                if writer:
                    writer.writerow([f"{received_s - start:.3f}", mode, meas["used"], meas["seen"],
                                     *[f"{v:.4f}" for v in tracker.pos],
                                     *[f"{v:.2f}" for v in tracker.rot],
                                     *[f"{v:.4f}" for v in tracker.vel],
                                     f"{tracker.range:.4f}", f"{tracker.range_rate:.4f}",
                                     f"{meas['spread']:.4f}"])

            if received_s - fps_window_start >= 1.0:
                fps = frames / (received_s - fps_window_start)
                frames = 0
                fps_window_start = received_s

            # ---- Draw ----
            out = ["\033[H\033[J"]  # clear screen
            strip_ids = sorted(STRIP_OFFSETS_IN)
            mode_label = (f"STRIP AVERAGE ({strip_ids[0]}-{strip_ids[-1]})" if mode == "strip"
                          else f"SINGLE TAG {args.tag}")
            out.append(f"Limelight {args.ip}   mode: {mode_label}   new frames/s: {fps:5.1f}")

            if error:
                out.append(f"\nCONNECTION ERROR: {error}")
                out.append("Check: is it plugged in? Does http://172.29.0.1:5801 load in Safari?")
            else:
                out.append(f"Pipeline: {int(result.get('pID', 0))}  type: {pipeline_type(result)}  latency: {latency_ms:.1f} ms")
                warning = keeper.check(result)
                if warning:
                    out.append(warning)
                out.append(f"Tags in view: {visible_ids if visible_ids else 'none'}")

                if mode == "strip":
                    out.append("")
                    out.append("Per-tag estimates of camera position (strip center = origin):")
                    out.append("   ID   range(m)       x        y        z     ")
                    for e in sorted(per_tag, key=lambda e: e["id"]):
                        x, y, z = e["pos"]
                        status = "used" if e["used"] else "REJECTED (disagrees)"
                        out.append(f"   {e['id']}   {e['range']:6.3f}   {x:+7.3f}  {y:+7.3f}  {z:+7.3f}   {status}")
                    if not per_tag:
                        out.append("   (no strip tags in view)")

                    if spacing:
                        out.append("")
                        out.append("Spacing check (camera-measured vs real, inches):")
                        for a, b, measured, expected in spacing:
                            out.append(f"   {a}<->{b}: {measured:6.2f} vs {expected:6.2f}   ({measured - expected:+.2f})")

                out.append("")
                if meas is not None and mode == "strip":
                    out.append(f"Averaged: using {meas['used']}/{meas['seen']} tags, "
                               f"spread {meas['spread'] * 1000:.1f} mm")
                    if meas["seen"] >= 2 and meas["used"] == 1:
                        out.append("   ! Tags disagree. If they're off by about their spacing, rerun with --flip-x")

                out.append(f"Camera: {'VISIBLE' if tracker.visible else 'not seen'}")
                x, y, z = tracker.pos
                out.append(f"  Position (m)      : x={x:+.3f}  y={y:+.3f}  z={z:+.3f}")
                r3, r4, r5 = tracker.rot
                out.append(f"  Rotation raw (deg): [3]={r3:+7.2f}  [4]={r4:+7.2f}  [5]={r5:+7.2f}")
                out.append(f"                      Limelight docs: [3]=pitch [4]=yaw [5]=roll")
                vx, vy, vz = tracker.vel
                out.append(f"  Velocity (m/s)    : vx={vx:+.3f}  vy={vy:+.3f}  vz={vz:+.3f}")
                out.append(f"  Range             : {tracker.range:.3f} m   rate {tracker.range_rate:+.3f} m/s")
                std = stats.std_mm()
                if std:
                    out.append(f"  Noise, last {len(stats.buf):>2} fr : x={std[0]:5.1f}  y={std[1]:5.1f}  z={std[2]:5.1f} mm (std dev)")

            if writer:
                out.append(f"\nLogging to {args.log}")
            sys.stdout.write("\n".join(out) + "\n")
            sys.stdout.flush()

            time.sleep(max(0.0, period - (time.monotonic() - loop_start)))
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        if log_file:
            log_file.close()


if __name__ == "__main__":
    main()
