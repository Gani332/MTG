"""Check the MTG companion against derived data without accessing the UCL store."""
from collections import defaultdict
from pathlib import Path
from statistics import median
import csv
import gzip
import hashlib
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "companion"


def read(name):
    path = DATA / name
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def tables():
    overview = read("benchmark_results.csv")
    assert overview == read("../catalogue/recordings.csv")
    index = {r["recording_id"]: r for r in overview}
    assert len(index) == 25
    maps = {(r["recording"], r["method"], r["dimension"]): r for r in read("map_metrics.csv")}
    assert len(maps) == 400
    columns = {"ORB-SLAM3": "orbslam3", "ORB-SLAM3 + IMU": "orbslam3_vi",
               "RTAB-Map VO": "rtabmap_vo", "SLAM Toolbox": "slam_toolbox"}
    results = defaultdict(list)
    for entry in read("all_outcomes.csv"):
        results[entry["recording_id"], entry["method"]].append(entry)
    paper = read("paper_results.csv")
    assert len({(r["recording"], r["method"]) for r in paper}) == len(paper) == 200
    for r in paper:
        rid, method = r["recording"], r["method"]
        row = index[rid]
        n = int(row["robots"])
        if method in columns:
            key = columns[method]
            scores = results[rid, key]
            assert len(scores) == n
            score = median(float(x["ate_m"]) for x in scores) * 100
            label = f"{score:.2f}"
            assert label == row[key + "_median_cm"]
        else:
            key = method.lower()
            status = row[key + "_status"]
            label = {"no full-team score": "NC", "diverged (run log)": "D"}.get(status)
            if label is None:
                [team] = [e for e in results[rid, "fleet/" + key] if e["unit"].count("_") == n]
                value = f"{100*float(team['ate_m']):.2f}"
                assert value == row[key + "_team_cm"]
                label = value + ("†" if team["converged"] == "False" else "")
        assert label == r["ATE_cm"], (rid, method)
        for dimension in ("2D", "3D"):
            m = maps[rid, method, dimension]
            expected = {"disconnected": "NC", "diverged": "D"}.get(m["status"])
            if not expected:
                p, q = float(m["precision_10cm"]), float(m["recall_10cm"])
                assert abs(2*p*q/(p+q) - float(m["f1_10cm"])) < 1e-8
                expected = f"{100*float(m['f1_10cm']):.1f}" + ("†" if m["status"] == "iteration_limit" else "")
            assert r["F1_" + dimension] == expected, (rid, method, dimension)
    print("Tables 3–5 | 200 ATE entries and 400 map outcomes including individual maps")


def ate_cm(x, y):
    """Fit one planar rigid transform to all retained poses, with fixed scale."""
    x, y = x - x.mean(0), y - y.mean(0)
    u, _, v = np.linalg.svd(x.T @ y)
    rotation = u @ np.diag([1, np.linalg.det(u @ v)]) @ v
    return 100 * np.sqrt(np.mean(np.sum((x @ rotation - y)**2, axis=1)))


def fixed_team():
    groups = defaultdict(list)
    for r in read("s4/keyframes.csv.gz"):
        groups[r["recording"], r["selection"]].append(
            [float(r[k]) for k in ("slot", "time", "x", "y", "ref_x", "ref_y")])
    assert len(groups) == 18
    reductions = []
    worse = 0
    comparison = read("s4/pair_comparison.csv")
    for row in read("s4/retained_6.csv"):
        rid = row.pop("recording")
        reference = None
        selections = [r for r in comparison if r["recording_id"] == rid]
        assert len(row) == len(selections) == 6
        for (key, score), detail in zip(row.items(), selections):
            a = np.array(groups[rid, key])
            assert set(a[:, 0]) == {1, 2, 4, 7, 9, 10}
            support = a[:, [0, 1, 4, 5]]
            if reference is None:
                reference = support
            assert np.array_equal(reference, support)
            assert hashlib.sha256(support.astype("<f8").tobytes()).hexdigest() == detail["keyframe_sha256"]
            assert abs(ate_cm(a[:, 2:4], a[:, 4:]) - float(score)) < 1e-8
            assert float(detail["shared_ATE_original_six_cm"]) == float(score)
        for key in row:
            if key.startswith("plus_"):
                reductions.append(100 * (1 - float(row[key]) / float(row["base_6"])))
                worse += float(row["all_10"]) > float(row[key])
    assert sum(v > 0 for v in reductions) == 11 and worse == 5 and len(reductions) == 12
    assert round(median(reductions), 1) == 26.8
    print(f"S4 | 11/12 improved, median reduction {median(reductions):.4f}%, 5/12 worse with all ten")


def checks():
    rows = read("reference_comparison.csv")
    assert len(rows) == 106 and len({r["recording_id"] for r in rows}) == 23
    assert sum(r["solver"] == "mesa_gn" for r in rows) == 19
    change = [10 * abs(float(r["previous_cm"]) - float(r["export_cm"])) for r in rows]
    assert round(median(change), 2) == .50 and round(max(change), 2) == 1.11
    runs = read("s6/replays.csv")
    assert runs == read("../catalogue/replays.csv") and len(runs) == 75
    mesa = [r for r in runs if r["mode"] == "online" and r["method"] == "mesa" and r["profile"] != "C0"]
    assert len(mesa) == 12 and all(r["status"] == "diverged" for r in mesa)
    timeline = read("s6/incremental-gbp.csv")
    for row in read("s6/figure9.csv"):
        def selected(r):
            return r["recording"] == row["recording"] and r["profile"] == row["profile"]
        [score] = [r for r in runs if selected(r) and r["mode"] == "online" and r["method"] == "gbp"]
        assert f"{float(score['ATE_cm']):.2f}" == row["shared_ATE_cm"]
        for n, field in [(9, "time_to_nine_s"), (10, "time_to_ten_s")]:
            first = min(int(r["seconds_from_first_common_snapshot"]) for r in timeline
                        if selected(r) and int(r["largest_shared_frame"]) >= n)
            assert first == int(row[field])
    print("Reference | 106 solutions. S6 | 75 replays, Figure 9 and 12 capped incremental MESA failures")


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Run with Python assertions enabled.")
    tables()
    fixed_team()
    checks()
