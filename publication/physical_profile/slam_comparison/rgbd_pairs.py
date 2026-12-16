#!/usr/bin/env python3
"""rgbd_pairs.py: explicit RGB-D pair manifest with exact integer-nanosecond IDs, plus the two input adaptations the
sim-vs-real SLAM comparison needs. Exploratory study tooling; does not touch the frozen baseline.

  manifest <rgbd_dir>                      write <rgbd_dir>/pairs.json from pairs.txt
  window <rgbd_dir> <start_ns> <end_ns>    keep only pairs whose colour stamp is inside [start, end] (keeps pairs.all.json)
  restamp <rgbd_dir> <odometry.csv> <out>  re-attach VO rows to exact pair IDs (rtabmap_replay writes t_s as a double,
                                           which drops the last digits of ~1.8e9 s epoch stamps); fails beyond 1 ms
  replay-view <rgbd_dir> <out_dir>         hard-linked copy for replay_s2b.py, which expects depth/<colour_ns>.png;
                                           the depth stamp of every pair stays in the manifest (depth_ns)

pairs.json: {"pairs": [{"id_ns", "color", "depth", "depth_ns"}], "source": "pairs.txt", ...}. IDs are the colour
header stamps as integers; they are never re-sorted or restamped here, so a source clock step (agv106) stays visible
to the caller, which must flag it.
"""
import bisect
import csv
import json
import os
import sys
from decimal import Decimal
from pathlib import Path


def ns_of(text):
    v = Decimal(text) * 10**9
    if v != int(v):
        raise ValueError(f"stamp below 1 ns resolution: {text}")
    return int(v)


def stem_ns(path):
    return int(Path(path).stem)


def sec_text(ns):
    return f"{ns // 10**9}.{ns % 10**9:09d}"


def read_txt(d):
    out = []
    for line in (d / "pairs.txt").read_text().splitlines():
        if not line.strip():
            continue
        t, color, depth = line.split()
        cid = stem_ns(color)
        if ns_of(t) != cid:
            raise ValueError(f"pairs.txt stamp {t} does not match colour file {color}")
        out.append({"id_ns": cid, "color": color, "depth": depth, "depth_ns": stem_ns(depth)})
    return out


def write_json(d, pairs, **extra):
    ids = [p["id_ns"] for p in pairs]
    steps_back = [i for i in range(1, len(ids)) if ids[i] <= ids[i - 1]]
    doc = {"pairs": pairs, "count": len(pairs), "id_unit": "ns (colour header stamp)",
           "non_increasing_ids": steps_back, **extra}
    (d / "pairs.json").write_text(json.dumps(doc, indent=0) + "\n")
    return doc


def load(d):
    return json.loads((d / "pairs.json").read_text())


def main():
    cmd, *a = sys.argv[1:]
    if cmd == "manifest":
        d = Path(a[0]); doc = write_json(d, read_txt(d), source="pairs.txt")
        print(f"{d}: {doc['count']} pairs, {len(doc['non_increasing_ids'])} non-increasing ids")
    elif cmd == "window":
        d, t0, t1 = Path(a[0]), int(a[1]), int(a[2])
        doc = load(d)
        if not (d / "pairs.all.json").exists():
            (d / "pairs.all.json").write_text(json.dumps(doc, indent=0) + "\n")
        full = json.loads((d / "pairs.all.json").read_text())["pairs"]
        keep = [p for p in full if t0 <= p["id_ns"] <= t1]
        write_json(d, keep, source="pairs.all.json", window_ns=[t0, t1])
        (d / "pairs.txt").write_text("".join(f"{sec_text(p['id_ns'])} {p['color']} {p['depth']}\n" for p in keep))
        print(f"{d}: window keeps {len(keep)} of {len(full)} pairs")
    elif cmd == "restamp":
        d, odo, out = Path(a[0]), Path(a[1]), Path(a[2])
        ids = sorted(p["id_ns"] for p in load(d)["pairs"])
        rows = list(csv.DictReader(odo.open()))
        worst = 0
        for r in rows:
            t = ns_of(r["t_s"]); i = bisect.bisect_left(ids, t)
            j = min((k for k in (i - 1, i) if 0 <= k < len(ids)), key=lambda k: abs(ids[k] - t))
            worst = max(worst, abs(ids[j] - t))
            if abs(ids[j] - t) > 1_000_000:
                raise SystemExit(f"odometry row {r['t_s']} has no pair within 1 ms")
            r["t_s"] = sec_text(ids[j])
        with out.open("w", newline="") as f:
            w = csv.DictWriter(f, rows[0].keys()); w.writeheader(); w.writerows(rows)
        print(f"{out}: {len(rows)} rows re-attached to exact pair ids; largest shift {worst} ns")
    elif cmd == "replay-view":
        d, out = Path(a[0]), Path(a[1])
        doc = load(d)
        (out / "rgb").mkdir(parents=True, exist_ok=True); (out / "depth").mkdir(exist_ok=True)
        lines = []
        for p in doc["pairs"]:
            for src, dst in ((d / p["color"], out / "rgb" / f"{p['id_ns']}.png"),
                             (d / p["depth"], out / "depth" / f"{p['id_ns']}.png")):
                if not dst.exists():
                    os.link(src, dst)
            lines.append(f"{sec_text(p['id_ns'])} rgb/{p['id_ns']}.png depth/{p['id_ns']}.png\n")
        (out / "pairs.txt").write_text("".join(lines))
        (out / "calibration.txt").write_text((d / "calibration.txt").read_text())
        write_json(out, [{**p, "color": f"rgb/{p['id_ns']}.png", "depth": f"depth/{p['id_ns']}.png"} for p in doc["pairs"]],
                   source=str(d / "pairs.json"), note="depth files linked under their colour pair id; depth_ns kept")
        print(f"{out}: {len(lines)} pairs linked for replay")
    else:
        raise SystemExit(__doc__)


if __name__ == "__main__":
    main()
