"""lidar_cal.py: the lidar heading for one robot in one run, from the per-MoCap-session calibration files.

agv2_ws/src/agv_bringup/calibration/lidar/sessions.json lists MoCap sessions, each with its calibration file (written
by scripts/calibration/lidar_mocap_calib.py). The lidar heading is fitted against MoCap truth, and the truth heading
convention differed between sessions (1-3 Dec: 3 Dec supervisor offsets; 7 Dec: marker-plate offsets; see
publication/METHODOLOGY.md section 2), so a run must use its own session's file. Rules, in order:

 1. session: the one whose valid interval contains the run's scan times;
 2. independence: if the run is one of that file's recordings (its scans overlap the recording window), the robot's
    leave-this-run-out heading is used; if the robot has no other recording in the session there is no independent
    value, and the session value is not used;
 3. otherwise the session's pooled heading.

heading() returns None when no independent same-session value exists. The caller then falls back to the run's own
scan/odometry fit (and may use cross_session() as a flagged last resort).
"""
import json
import math
from pathlib import Path

CAL_DIR = Path(__file__).resolve().parents[2] / "agv2_ws/src/agv_bringup/calibration/lidar"
CAMERA_CAL_DIR = Path(__file__).resolve().parents[2] / "agv2_ws/src/agv_bringup/calibration/camera_yaw"


def _sessions(cal_dir):
    p = Path(cal_dir) / "sessions.json"
    return json.loads(p.read_text())["sessions"] if p.is_file() else []


def _windows(session, doc):
    return session.get("recording_windows_epoch_s") or doc.get("recording_windows_epoch_s") or {}


def session_for(t0_s, t1_s, cal_dir=CAL_DIR):
    """The session whose valid interval contains [t0_s, t1_s] (epoch seconds), or None."""
    for s in _sessions(cal_dir):
        lo, hi = s["valid_epoch_s"]
        if lo <= t0_s and t1_s <= hi:
            return s
    return None


def heading(robot, t0_s, t1_s, cal_dir=CAL_DIR):
    """{mirror, phi_rad, pairs, source, session, left_out} for robot in a run spanning [t0_s, t1_s], or None."""
    s = session_for(t0_s, t1_s, cal_dir)
    if s is None:
        return None
    path = Path(cal_dir) / s["file"]
    doc = json.loads(path.read_text())
    e = doc.get("robots", {}).get(robot)
    if not e or e.get("status") != "ok" or e.get("mirror") is None:
        return None
    own = [lab for lab, (a, b) in _windows(s, doc).items() if a < t1_s and t0_s < b]
    out = {"mirror": bool(e["mirror"]), "pairs": int(e["pairs"]), "session": s["name"], "file": path.name}
    if own:
        lab = own[0]
        run = (e.get("runs") or {}).get(lab)
        if run is None:                         # this robot was not calibrated from this run: pooled value is independent
            return {**out, "phi_rad": float(e["heading_rad"]), "left_out": None,
                    "source": f"MoCap session {s['name']} calibration {path.name}"}
        loo = run.get("leave_this_run_out_heading_deg")
        if loo is None:
            return None                         # its only recording in the session is this run
        return {**out, "phi_rad": math.radians(loo), "left_out": lab,
                "source": f"MoCap session {s['name']} calibration {path.name}, leave-{lab}-out"}
    return {**out, "phi_rad": float(e["heading_rad"]), "left_out": None,
            "source": f"MoCap session {s['name']} calibration {path.name}"}


def cross_session(robot, t0_s, t1_s, cal_dir=CAL_DIR):
    """Last resort: the robot's value from the nearest OTHER session (MoCap heading may differ by a few degrees)."""
    best = None
    for s in _sessions(cal_dir):
        lo, hi = s["valid_epoch_s"]
        if lo <= t0_s and t1_s <= hi:
            continue
        e = json.loads((Path(cal_dir) / s["file"]).read_text()).get("robots", {}).get(robot)
        if not e or e.get("status") != "ok" or e.get("mirror") is None:
            continue
        gap = min(abs(t0_s - hi), abs(lo - t1_s))
        if best is None or gap < best[0]:
            best = (gap, s, e)
    if best is None:
        return None
    _, s, e = best
    return {"mirror": bool(e["mirror"]), "phi_rad": float(e["heading_rad"]), "pairs": int(e["pairs"]),
            "session": s["name"], "file": s["file"], "left_out": None,
            "source": f"CROSS-SESSION: MoCap session {s['name']} calibration {s['file']} (heading may be off by a few deg)"}


def camera_yaw(robot, t0_s, t1_s, cal_dir=CAMERA_CAL_DIR):
    """Heading of the visual-odometry front end's planar frame in the robot frame (phi_rad), same session and
    leave-this-run-out rules as heading() (scripts/calibration/camera_yaw_mocap_calib.py writes the same schema).
    The lidar heading in that front-end frame is heading() - camera_yaw(); the MoCap reference cancels in the
    difference. None when no independent same-session value exists."""
    return heading(robot, t0_s, t1_s, cal_dir)


def lidar_in_front_end_other_sessions(robot, t0_s, t1_s, front_end, lidar_dir=CAL_DIR, camera_dir=CAMERA_CAL_DIR):
    """Fallback when the run's own session has no independent value (the robot's only recording in that session is
    this run): the lidar heading in the front-end frame from the robot's OTHER sessions. In each other session the
    lidar and camera headings are fitted against the same MoCap, so the difference is a pure mounting angle (the
    MoCap heading convention cancels) and carries across sessions while nothing is remounted (tested 9 Dec: 3 Dec vs
    7 Dec agree within 0.1-1.1 deg on six robots). Sessions are pooled by a run-weighted circular mean; the spread
    between sessions is reported. None if no other session has both values for this front end."""
    vals = []
    for s in _sessions(lidar_dir):
        lo, hi = s["valid_epoch_s"]
        if lo <= t0_s and t1_s <= hi:
            continue                                         # the run's own session: not independent (see heading())
        cs = next((c for c in _sessions(camera_dir) if c["name"] == s["name"]), None)
        if cs is None:
            continue
        cdoc = json.loads((Path(camera_dir) / cs["file"]).read_text())
        if cdoc.get("front_end") != front_end:
            continue
        le = json.loads((Path(lidar_dir) / s["file"]).read_text()).get("robots", {}).get(robot)
        ce = cdoc.get("robots", {}).get(robot)
        if not le or not ce or le.get("status") != "ok" or le.get("mirror") is None or "heading_rad" not in ce:
            continue
        n = max(len(le.get("runs") or {}), 1)
        vals.append((s["name"], float(le["heading_rad"]) - float(ce["heading_rad"]), bool(le["mirror"]), n,
                     float(ce["heading_rad"])))
    if not vals or len({v[2] for v in vals}) != 1:
        return None                                          # none, or the sessions disagree on beam order
    w = [v[3] for v in vals]
    phi = math.atan2(sum(wi * math.sin(v[1]) for wi, v in zip(w, vals)),
                     sum(wi * math.cos(v[1]) for wi, v in zip(w, vals))) % (2 * math.pi)
    spread = max(abs(math.degrees((v[1] - phi + math.pi) % (2 * math.pi) - math.pi)) for v in vals)
    cam = math.atan2(sum(wi * math.sin(v[4]) for wi, v in zip(w, vals)), sum(wi * math.cos(v[4]) for wi, v in zip(w, vals)))
    return {"phi_rad": phi, "mirror": vals[0][2], "camera_yaw_rad": cam, "session": "+".join(v[0] for v in vals),
            "spread_deg": spread,
            "source": f"OTHER SESSIONS ({', '.join(f'{v[0]}: {math.degrees(v[1]) % 360:.2f} deg, {v[3]} runs' for v in vals)};"
                      f" run-weighted mean, max deviation {spread:.2f} deg): lidar minus camera ({front_end}) heading"}


def lidar_in_front_end(robot, t0_s, t1_s, front_end, lidar_dir=CAL_DIR, camera_dir=CAMERA_CAL_DIR):
    """{phi_rad, mirror, camera_yaw_rad, source} lidar heading in the front end's planar frame, or None when either
    calibration lacks an independent same-session value or the camera file was fitted for another front end."""
    h, c = heading(robot, t0_s, t1_s, lidar_dir), camera_yaw(robot, t0_s, t1_s, camera_dir)
    if h is None or c is None:
        return None
    if json.loads((Path(camera_dir) / c["file"]).read_text()).get("front_end") != front_end:
        return None
    phi = (h["phi_rad"] - c["phi_rad"]) % (2 * math.pi)
    return {"phi_rad": phi, "mirror": h["mirror"], "camera_yaw_rad": c["phi_rad"], "session": h["session"],
            "source": f"lidar: {h['source']}; minus camera ({front_end}) heading: {c['source']}"}
