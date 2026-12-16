"""
Limelight Python SnapScript: finds RED, BLUE, and YELLOW balls in every frame.

This file runs ON THE LIMELIGHT, not on your laptop or the robot.
Install it with:  python3 tools/ball_live.py --upload
(or paste it into the pipeline's code editor in the Limelight web UI).

The pipeline it runs in must have Pipeline Type = Python.

Speed: every frame is shrunk to PROCESS_WIDTH x PROCESS_HEIGHT (320x240) before processing,
about 4x faster than 640x480. Setting the pipeline's resolution to 320x240 in the web UI
too saves the camera from capturing pixels we throw away.

Output (llpython array, read on the robot with result.getPythonOutput()):
    [count,
     colorSize, tx, ty,       <- ball 1 (closest)
     colorSize, tx, ty,       <- ball 2
     ...]                     up to MAX_BALLS balls within MAX_DISTANCE_IN, closest first
  colorSize: color * 100 + size, packed into one number so 10 balls fit in 32 values.
             color = int(colorSize // 100), size = colorSize - color * 100
    color: 1 = red, 2 = blue, 3 = yellow
    size:  angular diameter of the ball, degrees (always < 100, the FOV is 54.5).
           distance = (ballDiameter / 2) / tan(size / 2)
  tx:    horizontal angle to the ball center, degrees (+ = right)
  ty:    vertical angle to the ball center, degrees (+ = up)

Tuning: the HSV ranges below depend on the camera settings and lighting. They were tuned on
snapshots taken with these pipeline settings (ball_live.py --apply-settings sets them):
    exposure 2266, sensor gain 5.6, red balance 1000, blue balance 2000
If you change any of those, re-tune: take snapshots and run tools/tune_colors.py on them.
OpenCV hue runs 0-179 (not 0-359).
"""

import math

import cv2
import numpy as np

# ---- Limelight 3A field of view (degrees) ----
H_FOV = 54.5
V_FOV = 42.0

# ---- Processing resolution ----
PROCESS_WIDTH = 320
PROCESS_HEIGHT = 240

# ---- Colors: (code, ball diameter in inches, (lower HSV, upper HSV) ranges, draw color BGR) ----
# Red needs two ranges because its hue wraps around 0/179.
# Measured on the 2026-12-02 snapshots (core of each ball, hue 2nd-98th percentile):
#   red    H 178..~5 (median 0)   S >= 104   V >= 47
#   blue   H 109..120 (median 115) S >= 112  V >= 53
#   yellow H 24..38 (median 29)   S >= 104   V >= 52
# Gray-green floor mat: H 44..77, S typically ~75 but up to ~140, V 58..118.
# Red and blue hues are far from the mat's, so they can use low S/V limits to keep the shaded
# side of the ball. Yellow's hue sits right next to the mat's, so it stays tighter
# (H <= 38, S >= 120): this matches < 0.3% of mat pixels in the snapshots. V >= 90 drops
# the yellowish glow the ball casts on the mat; lower V made the blob ~12% too big.
COLORS = {
    "red":    (1, 4.0, [((0, 90, 40), (10, 255, 255)), ((170, 90, 40), (179, 255, 255))], (0, 0, 255)),
    "blue":   (2, 4.0, [((100, 120, 40), (130, 255, 255))], (255, 0, 0)),
    "yellow": (3, 2.5, [((20, 120, 90), (38, 255, 255))], (0, 255, 255)),
}

# ---- Filtering (in 320x240 pixels) ----
MIN_AREA_PX = 30         # ignore blobs smaller than this. A 2.5" yellow ball is ~30 px at ~8 ft.
MIN_CIRCULARITY = 0.55   # 1.0 = perfect circle. Lower accepts squashed/partly hidden balls.
MIN_FILL = 0.70          # blob area / area of its enclosing circle. Circle ~1.0, square ~0.64.
MAX_BALLS = 10           # 1 + 10 * 3 = 31 values; the FTC SDK reads at most 32
MAX_DISTANCE_IN = 96     # ignore balls farther than this (8 ft). Distance comes from apparent size.
COLOR_PACK = 100         # colorSize = color * COLOR_PACK + size (see Output above)

KERNEL = np.ones((3, 3), np.uint8)   # 3x3 at 320x240 ~= 5x5 at 640x480


def find_balls(hsv, ranges):
    """Returns a list of (radius_px, cx, cy, contour) for one color, in processing pixels."""
    mask = None
    for lower, upper in ranges:
        m = cv2.inRange(hsv, np.array(lower, dtype=np.uint8), np.array(upper, dtype=np.uint8))
        mask = m if mask is None else cv2.bitwise_or(mask, m)

    # Remove specks, then fill small holes (glare spots on the ball)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    balls = []
    for c in contours:
        area = cv2.contourArea(c)
        if area < MIN_AREA_PX:
            continue
        perimeter = cv2.arcLength(c, True)
        if perimeter == 0:
            continue
        circularity = 4 * math.pi * area / (perimeter * perimeter)
        if circularity < MIN_CIRCULARITY:
            continue
        (cx, cy), radius = cv2.minEnclosingCircle(c)
        if radius <= 0 or area / (math.pi * radius * radius) < MIN_FILL:
            continue  # not round enough to be a ball (e.g. a square or a long strip)
        balls.append((radius, cx, cy, c))
    return balls


def runPipeline(image, llrobot):
    full_h, full_w = image.shape[:2]

    # Shrink to the processing resolution (skip if the camera is already that small)
    if full_w > PROCESS_WIDTH:
        small = cv2.resize(image, (PROCESS_WIDTH, PROCESS_HEIGHT), interpolation=cv2.INTER_AREA)
    else:
        small = image
    h, w = small.shape[:2]
    scale = full_w / w   # processing pixels -> full image pixels, for drawing

    # Focal lengths in processing pixels, from the field of view
    fx = (w / 2) / math.tan(math.radians(H_FOV / 2))
    fy = (h / 2) / math.tan(math.radians(V_FOV / 2))

    hsv = cv2.cvtColor(cv2.GaussianBlur(small, (3, 3), 0), cv2.COLOR_BGR2HSV)

    detections = []
    for name, (code, diameter_in, ranges, draw_color) in COLORS.items():
        for radius, cx, cy, contour in find_balls(hsv, ranges):
            tx = math.degrees(math.atan((cx - w / 2) / fx))
            ty = -math.degrees(math.atan((cy - h / 2) / fy))    # image y points down; ty + = up
            size = 2 * math.degrees(math.atan(radius / fx))
            # Different colors are different sizes, so sort by real distance, not pixel size
            distance_in = (diameter_in / 2) / math.tan(math.radians(size / 2))
            if distance_in > MAX_DISTANCE_IN:
                continue   # too far: skip before the MAX_BALLS cut so it can't take a slot
            detections.append((distance_in, code, tx, ty, size, radius, cx, cy, contour, draw_color, name))

    # Closest first
    detections.sort(key=lambda d: d[0])
    detections = detections[:MAX_BALLS]

    llpython = [float(len(detections))]
    for distance_in, code, tx, ty, size, radius, cx, cy, contour, draw_color, name in detections:
        llpython += [float(code * COLOR_PACK) + size, tx, ty]

        # Draw on the full-size image the web UI shows
        center = (int(cx * scale), int(cy * scale))
        r = int(radius * scale)
        cv2.circle(image, center, r, draw_color, 2)
        cv2.putText(image, f"{name} {distance_in:.0f}in", (center[0] - r, max(12, center[1] - r - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, draw_color, 1)

    # The closest ball also drives the Limelight's own crosshair targeting (tx/ty in results).
    # Scale its contour back to full-image pixels.
    if detections:
        closest_contour = (detections[0][8].astype(np.float32) * scale).astype(np.int32)
    else:
        closest_contour = np.array([[]])
    return closest_contour, image, llpython
