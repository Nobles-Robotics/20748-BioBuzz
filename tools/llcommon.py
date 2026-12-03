"""
Shared helpers for the laptop-side Limelight scripts (limelight_live.py, ball_live.py).

Talks to the Limelight's REST API on port 5807, using the same endpoints the FTC SDK's
Limelight3A driver uses (GET /results, POST /pipeline-switch, POST /upload-python).
"""

import json
import time
import urllib.error
import urllib.request

PORT = 5807

# Errors that mean "couldn't talk to the Limelight this time"
NETWORK_ERRORS = (urllib.error.URLError, TimeoutError, OSError, json.JSONDecodeError)


def base_url(ip):
    return f"http://{ip}:{PORT}"


def fetch_results(base, timeout=0.5):
    """Returns the latest results dict. Raises one of NETWORK_ERRORS on failure."""
    with urllib.request.urlopen(base + "/results", timeout=timeout) as resp:
        data = json.loads(resp.read().decode("utf-8"))
    # Some Limelight OS versions wrap everything in {"Results": {...}}
    return data.get("Results", data)


def get_json(base, endpoint, timeout=3.0, retries=4):
    """GETs JSON from the Limelight, retrying (it sometimes sends an empty first reply)."""
    last_error = None
    for _ in range(retries):
        try:
            with urllib.request.urlopen(base + endpoint, timeout=timeout) as resp:
                return json.loads(resp.read().decode("utf-8"))
        except NETWORK_ERRORS as e:
            last_error = e
            time.sleep(0.2)
    raise last_error


def post(base, endpoint, body=None, timeout=5.0):
    """POSTs to the Limelight. Returns True on HTTP 200."""
    data = body.encode("utf-8") if body is not None else b""
    req = urllib.request.Request(base + endpoint, data=data, method="POST",
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return resp.status == 200


def pipeline_type(result):
    """The active pipeline's type string, e.g. 'pipe_fiducial'."""
    return str(result.get("pTYPE", result.get("pipelineType", "?")))


def pipeline_index(result):
    try:
        return int(result.get("pID", -1))
    except (TypeError, ValueError):
        return -1


def switch_pipeline(base, index, expected_type, type_label, wait_s=3.0):
    """
    Switches the Limelight to pipeline `index`, waits until the results confirm it, and
    checks that the pipeline's type contains `expected_type` (e.g. 'fiducial', 'python').

    Returns (ok, message).
    """
    try:
        if not post(base, f"/pipeline-switch?index={index}"):
            return False, f"Limelight refused the switch to pipeline {index}."
    except NETWORK_ERRORS as e:
        return False, f"Could not switch to pipeline {index}: {e}"

    deadline = time.monotonic() + wait_s
    last_index = None
    while time.monotonic() < deadline:
        try:
            result = fetch_results(base)
            last_index = pipeline_index(result)
            if last_index == index:
                ptype = pipeline_type(result)
                if expected_type in ptype.lower():
                    return True, f"Pipeline {index} active ({ptype})."
                return False, (f"Pipeline {index} is a '{ptype}' pipeline, not {type_label}. "
                               f"In the Limelight web UI (port 5801), set pipeline {index}'s "
                               f"Pipeline Type to {type_label}, or pass a different --pipeline.")
        except NETWORK_ERRORS:
            pass
        time.sleep(0.1)
    return False, f"Asked for pipeline {index}, but the Limelight still reports pipeline {last_index}."


class PipelineKeeper:
    """
    Keeps the Limelight on the pipeline we want. If something else switches it (the web UI,
    or a robot OpMode calling pipelineSwitch), switch it back, at most once every few seconds.
    """

    def __init__(self, base, index, expected_type, type_label, retry_s=2.0):
        self.base = base
        self.index = index
        self.expected_type = expected_type
        self.type_label = type_label
        self.retry_s = retry_s
        self.last_attempt = 0.0
        self.ok, self.message = switch_pipeline(base, index, expected_type, type_label)
        self.last_attempt = time.monotonic()

    def check(self, result):
        """Call every loop with the latest results. Returns a warning string, or None if all good."""
        if pipeline_index(result) != self.index:
            if time.monotonic() - self.last_attempt > self.retry_s:
                self.last_attempt = time.monotonic()
                self.ok, self.message = switch_pipeline(self.base, self.index,
                                                        self.expected_type, self.type_label, wait_s=1.0)
            return (f"! Limelight is on pipeline {pipeline_index(result)}, "
                    f"switching back to {self.index}...")
        if self.expected_type not in pipeline_type(result).lower():
            return (f"! Pipeline {self.index} is '{pipeline_type(result)}', not {self.type_label}. "
                    f"Change its Pipeline Type in the web UI (port 5801).")
        return None
