#!/usr/bin/env python3
"""
Tune and test the ball detector on Limelight snapshots, on your Mac.

  1. Measures the real HSV colors of the ball in each snapshot and suggests color ranges.
  2. Runs ball_detector.py on every snapshot and reports what it finds (a regression test).

Snapshot file names must contain the ball color: e.g. Red_ball.png, blue_2.png, YELLOW-far.png.
Each snapshot should show balls of that one color on a non-colorful background.

Usage (needs OpenCV, e.g. Anaconda's python):
    ~/anaconda3/bin/python tools/tune_colors.py "/path/to/snapshots"
    ~/anaconda3/bin/python tools/tune_colors.py "/path/to/snapshots" --annotate /tmp/annotated
"""

import argparse
import glob
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "snapscripts"))
import ball_detector as B  # noqa: E402

CODE_TO_NAME = {code: name for name, (code, _, _, _) in B.COLORS.items()}

# How saturated a pixel must be to count as "ball" when measuring (background mats are dull)
BALL_MIN_SAT = 90
# Margins added around the measured range when suggesting new ranges
HUE_MARGIN = 4
SV_MARGIN = 25


def color_from_filename(path):
    lower = os.path.basename(path).lower()
    for name in B.COLORS:
        if name in lower:
            return name
    return None


def ball_pixels(hsv):
    """Pixels of the biggest saturated blob (holes filled), i.e. the ball."""
    sat = (hsv[..., 1] >= BALL_MIN_SAT).astype(np.uint8) * 255
    contours, _ = cv2.findContours(sat, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    biggest = max(contours, key=cv2.contourArea)
    region = np.zeros_like(sat)
    cv2.drawContours(region, [biggest], -1, 255, -1)
    # Stay away from the ball's outline, where pixels blend with the background
    region = cv2.erode(region, np.ones((7, 7), np.uint8))
    # Only the colored plastic, not the holes (which show background); shrink the plastic
    # too, so the blended rims of the holes don't count
    plastic = cv2.erode(sat, np.ones((5, 5), np.uint8))
    return (region > 0) & (plastic > 0)


def hue_percentiles(h, wraps):
    """Hue 2nd/50th/98th percentiles; red wraps around 0/179, so shift it before measuring."""
    if wraps:
        shifted = (h.astype(int) + 90) % 180
        lo, mid, hi = np.percentile(shifted, [2, 50, 98])
        return [int((v - 90) % 180) for v in (lo, mid, hi)]
    return [int(v) for v in np.percentile(h, [2, 50, 98])]


def blob_stats(hsv, ranges):
    """Shape stats for the biggest blob of one color, using the detector's own mask steps."""
    mask = None
    for lower, upper in ranges:
        m = cv2.inRange(hsv, np.array(lower, np.uint8), np.array(upper, np.uint8))
        mask = m if mask is None else cv2.bitwise_or(mask, m)
    coverage = mask.mean() / 255 * 100
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, B.KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, B.KERNEL)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return coverage, None
    c = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(c)
    perimeter = cv2.arcLength(c, True)
    (_, _), r = cv2.minEnclosingCircle(c)
    circ = 4 * math.pi * area / (perimeter * perimeter) if perimeter else 0
    fill = area / (math.pi * r * r) if r else 0
    return coverage, (area, circ, fill, r)


def detector_input(img):
    """The image the detector actually processes (shrunk to 320x240 if bigger)."""
    if img.shape[1] > B.PROCESS_WIDTH:
        img = cv2.resize(img, (B.PROCESS_WIDTH, B.PROCESS_HEIGHT), interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(cv2.GaussianBlur(img, (3, 3), 0), cv2.COLOR_BGR2HSV)


def main():
    parser = argparse.ArgumentParser(description="Tune/test ball_detector.py on snapshots")
    parser.add_argument("folder", help="Folder of snapshots (.png/.jpg) named by ball color")
    parser.add_argument("--annotate", default=None, help="Folder to save annotated detector output")
    args = parser.parse_args()

    paths = sorted(p for ext in ("png", "jpg", "jpeg")
                   for p in glob.glob(os.path.join(args.folder, f"*.{ext}")))
    if not paths:
        sys.exit(f"No images found in {args.folder}")
    if args.annotate:
        os.makedirs(args.annotate, exist_ok=True)

    measured = {}   # color -> list of (h, s, v) arrays
    passed = 0
    print(f"Current ranges from ball_detector.py; images processed at up to "
          f"{B.PROCESS_WIDTH}x{B.PROCESS_HEIGHT}\n")

    for path in paths:
        name = os.path.basename(path)
        expected = color_from_filename(path)
        img = cv2.imread(path)
        if img is None:
            print(f"== {name}: could not read, skipped")
            continue
        hsv = detector_input(img)
        print(f"== {name}  ({img.shape[1]}x{img.shape[0]})  expected: {expected or '?'}")

        px = ball_pixels(hsv)
        if px is not None and px.any():
            h, s, v = hsv[..., 0][px], hsv[..., 1][px], hsv[..., 2][px]
            hp = hue_percentiles(h, wraps=(expected == "red"))
            sp = [int(x) for x in np.percentile(s, [1, 50, 99])]
            vp = [int(x) for x in np.percentile(v, [1, 50, 99])]
            print(f"   measured ball  H {hp}  S {sp}  V {vp}   (H: 2/50/98th, S/V: 1/50/99th percentile)")
            if expected:
                measured.setdefault(expected, []).append((h, s, v))
        else:
            print("   measured ball  (no saturated blob found)")

        for cname, (code, _, ranges, _) in B.COLORS.items():
            coverage, stats = blob_stats(hsv, ranges)
            if stats is None:
                print(f"   {cname:<6} range covers {coverage:5.1f}% of image, no blob")
                continue
            area, circ, fill, r = stats
            flags = []
            if area < B.MIN_AREA_PX:
                flags.append("too small")
            if circ < B.MIN_CIRCULARITY:
                flags.append(f"circularity < {B.MIN_CIRCULARITY}")
            if fill < B.MIN_FILL:
                flags.append(f"fill < {B.MIN_FILL}")
            print(f"   {cname:<6} range covers {coverage:5.1f}%, biggest blob r={r:4.0f}px "
                  f"circ={circ:.2f} fill={fill:.2f}  {'REJECTED: ' + ', '.join(flags) if flags else 'ok'}")

        _, annotated, ll = B.runPipeline(img.copy(), [])
        found = [CODE_TO_NAME[int(ll[1 + 3 * i] // B.COLOR_PACK)] for i in range(int(ll[0]))]
        ok = expected is not None and found[:1] == [expected]
        passed += ok
        print(f"   DETECTOR -> {found or 'nothing'}   {'PASS' if ok else 'FAIL'}\n")
        if args.annotate:
            cv2.imwrite(os.path.join(args.annotate, name), annotated)

    print(f"Detector: {passed}/{len(paths)} snapshots passed (closest detection = expected color)\n")

    if measured:
        print("Suggested ranges from these snapshots (paste into COLORS in ball_detector.py):")
        for cname, samples in measured.items():
            h = np.concatenate([x[0] for x in samples])
            s = np.concatenate([x[1] for x in samples])
            v = np.concatenate([x[2] for x in samples])
            s_lo = max(0, int(np.percentile(s, 1)) - SV_MARGIN)
            v_lo = max(0, int(np.percentile(v, 1)) - SV_MARGIN)
            if cname == "red":
                lo, _, hi = hue_percentiles(h, wraps=True)
                lo = (lo - HUE_MARGIN) % 180
                hi = (hi + HUE_MARGIN) % 180
                if lo > hi:  # wraps through 0
                    rng = f"[(({lo}, {s_lo}, {v_lo}), (179, 255, 255)), ((0, {s_lo}, {v_lo}), ({hi}, 255, 255))]"
                else:
                    rng = f"[(({lo}, {s_lo}, {v_lo}), ({hi}, 255, 255))]"
            else:
                lo = max(0, int(np.percentile(h, 2)) - HUE_MARGIN)
                hi = min(179, int(np.percentile(h, 98)) + HUE_MARGIN)
                rng = f"[(({lo}, {s_lo}, {v_lo}), ({hi}, 255, 255))]"
            print(f"   {cname:<6} {rng}")
        print("\nMore snapshots (different distances, lighting, partly hidden balls) = better ranges.")


if __name__ == "__main__":
    main()
