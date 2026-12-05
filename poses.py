"""poses.py -- named TCP poses saved by the operator (/pose save NAME), usable in plans as {"pose_ref": "NAME"}.

Stored in POSES_FILE (JSON, next to the program). A named pose is a target like "start": the robot returns to it EXACTLY
or the plan is refused (never adjusted). Reading a broken file never crashes the program; it is reported instead.
"""
import json
import math
import os
import re

import limits as L

NAME_RE = re.compile(r"^[a-z][a-z0-9_]{0,23}$")
RESERVED = {"start", "session_start", "last_task_start", "home"}


def _path():
    return L.POSES_FILE


def load():
    """{name: [x, y, z, rx, ry, rz]} -- invalid entries are skipped."""
    try:
        with open(_path(), encoding="utf-8") as fh:
            data = json.load(fh)
    except FileNotFoundError:
        return {}
    except (OSError, ValueError):
        return {}
    out = {}
    if isinstance(data, dict):
        for k, v in data.items():
            if (isinstance(k, str) and NAME_RE.match(k) and isinstance(v, list) and len(v) == 6
                    and all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in v)):
                out[k] = [float(x) for x in v]
    return out


def _write(data):
    tmp = _path() + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(data, fh, indent=2)
    os.replace(tmp, _path())


def check_name(name):
    if not NAME_RE.match(name or ""):
        return "Pose names: lowercase letter first, then letters, digits or _ (max 24 characters), e.g. above_box."
    if name in RESERVED:
        return f"'{name}' is reserved ({', '.join(sorted(RESERVED))})."
    return None


def save(name, pose):
    err = check_name(name)
    if err:
        return False, err
    if pose is None or len(pose) != 6:
        return False, "No live TCP pose to save."
    data = load()
    data[name] = [round(float(x), 9) for x in pose]
    _write(data)
    return True, f"Pose '{name}' saved: ({pose[0]:.4f}, {pose[1]:.4f}, {pose[2]:.4f}) m. Use it in a task: 'go to {name}'."


def delete(name):
    data = load()
    if name not in data:
        return False, f"No saved pose '{name}'."
    del data[name]
    _write(data)
    return True, f"Pose '{name}' deleted."
