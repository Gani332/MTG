#!/usr/bin/env python3
"""Allan-variance noise characterisation of a static IMU recording, with removal of narrow vibration lines.

Run it on a workstation, never on a robot Pi (2 GB RAM). Input is a rosbag2 directory or .mcap with a
sensor_msgs/Imu topic (read with `rosbags`), or an .npy pair from an earlier extraction
(<name>.npy = N x 6 [gyro xyz, accel xyz], <name>_t.npy = stamps in seconds).

What it does
  1. Continuity check on the header stamps (rate, gaps, backwards steps, zero accel).
  2. Vibration detection: Welch spectra over chunks spread through the recording. A narrow line far above
     the broadband floor (the spinning lidar on myAGV, ~17 Hz) is located per chunk (so slow speed drift is
     tracked), then its harmonics are checked, including harmonics aliased back below Nyquist.
  3. Overlapping Allan deviation per axis, raw and with the detected lines removed by zero-phase Butterworth
     band-stops. The band-stops' own effect on pure white noise is measured on synthetic noise and divided
     out of the notched noise density.
  4. Parameters per axis (IEEE-952 slopes):
       N  white noise density   median sigma*sqrt(tau) over the -1/2 slope region
       B  bias instability      min sigma / 0.664
       K  rate/accel random walk median sigma*sqrt(3/tau) over the +1/2 slope region; when the curve never
                                 reaches +1/2, the upper bound min_tau sigma*sqrt(3/tau) is reported instead
       N_psd white noise density from the median PSD floor in 1-8 Hz, N = sqrt(S/2): below the vibration
                                 and above the bias wander. Preferred sensor-only value when bias instability
                                 cuts the -1/2 region short (the accel on agv111), which inflates the Allan fit
       N_eff                    in-operation equivalent noise density: per-sample std after removing a 1 s
                                 moving mean, divided by sqrt(fs); includes all vibration
  5. Writes <out>/<robot>_imu_noise.yaml (everything above, raw and notched, plus provenance),
     <out>/<robot>_kalibr_imu.yaml (Kalibr imu.yaml), <out>/<robot>_allan_curves.csv and plots, and adds or
     replaces the run's row (robot, start, bag duration, N, B, K) in the fleet record docs/EXT_IMU_CALIBRATION.md.

Usage
  scripts/calibration/imu_allan.py <bag-dir|file.mcap|file.npy> --robot agv111 \
      [--temp-log run.temp.log] [--note "stationary, lidar spinning"] [--out DIR]
  scripts/calibration/imu_allan.py --selftest
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import os
import sys
from pathlib import Path

import numpy as np
from scipy import signal

AXES = ["gyro_x", "gyro_y", "gyro_z", "accel_x", "accel_y", "accel_z"]
ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUT = ROOT / "agv2_ws/src/agv_bringup/calibration/ext_imu"


# ----------------------------------------------------------------------------------------------- loading
def check_memory(n: int, force: bool) -> None:
    try:
        total = os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES")
    except (ValueError, OSError):
        return
    need = n * 6 * 8 * 4  # raw, notched, cumsum workspace, margin
    if (total < 4 * 2**30 or need > 0.6 * total) and not force:
        sys.exit(f"refusing: needs ~{need / 2**30:.1f} GB of {total / 2**30:.1f} GB RAM. Run on a workstation, "
                 "not a robot Pi (--force to override).")


def load_npy(path: Path, force: bool):
    t_path = path.with_name(path.stem + "_t.npy")
    t = np.load(t_path, mmap_mode="r")
    check_memory(len(t), force)
    return np.asarray(t, dtype=np.float64), np.asarray(np.load(path, mmap_mode="r"), dtype=np.float64)


def load_bag(path: Path, topic: str, force: bool):
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    bag = path.parent if path.suffix in (".mcap", ".db3") else path
    with AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        if not conns:
            sys.exit(f"{topic} not in {bag}; topics: {sorted({c.topic for c in reader.connections})}")
        n = sum(c.msgcount for c in conns)
        check_memory(n, force)
        t = np.empty(n)
        x = np.empty((n, 6))
        i = 0
        for conn, _, raw in reader.messages(connections=conns):
            m = reader.deserialize(raw, conn.msgtype)
            t[i] = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            w, a = m.angular_velocity, m.linear_acceleration
            x[i] = (w.x, w.y, w.z, a.x, a.y, a.z)
            i += 1
            if i % 1_000_000 == 0:
                print(f"  read {i}/{n}", flush=True)
    return t[:i], x[:i]


# ----------------------------------------------------------------------------------------------- analysis
def continuity(t, x):
    d = np.diff(t)
    fs = 1.0 / np.median(d)
    return {
        "samples": int(len(t)),
        "duration_h": float((t[-1] - t[0]) / 3600),
        "rate_hz": float(fs),
        "max_step_ms": float(d.max() * 1e3),
        "gaps_over_5_periods": int((d > 5 / fs).sum()),
        "gap_time_s": float(d[d > 5 / fs].sum()),
        "backwards_steps": int((d <= 0).sum()),
        "zero_accel_samples": int((np.linalg.norm(x[:, 3:], axis=1) < 1.0).sum()),
    }


def chunk_spectra(x, fs):
    n = len(x)
    dur = n / fs
    nchunks = int(min(12, max(1, dur // 300)))
    clen = int(min(1200 * fs, n / nchunks))
    nper = int(2 ** round(np.log2(fs * 30)))
    nper = min(nper, clen)
    starts = [int(k * (n - clen) / max(1, nchunks - 1)) for k in range(nchunks)]
    P = []
    for s in starts:
        seg = x[s:s + clen]
        f, p = signal.welch(seg - seg.mean(0), fs=fs, nperseg=nper, axis=0)
        P.append(p.T)  # axes x freq
    return f, np.array(P)  # chunk x axis x freq


def fold(f, fs):
    f = f % fs
    return fs - f if f > fs / 2 else f


def detect_lines(f, P, fs, min_ratio, harm_ratio, max_harm):
    nyq = fs / 2
    band = (f > 1.0) & (f < 0.95 * nyq)
    floor = np.median(P[:, :, band], axis=2, keepdims=True)
    R = P / floor                       # ratio to broadband floor
    S = R.max(axis=1)                   # chunk x freq, worst axis
    df = f[1] - f[0]
    f0s = []
    for c in range(S.shape[0]):
        s = np.where(band & (f > 2.0), S[c], 0)
        k = int(np.argmax(s))
        if s[k] < min_ratio:
            continue
        fp = f[k]
        # if the strongest line is a harmonic, walk down to the fundamental
        for div in (4, 3, 2):
            j = int(round(fp / div / df))
            lo, hi = max(0, j - 3), j + 4
            if fp / div > 2.0 and S[c, lo:hi].max() > harm_ratio:
                fp = f[lo + int(np.argmax(S[c, lo:hi]))]
                break
        f0s.append(float(fp))
    if not f0s:
        return {"detected": False, "bands": []}
    # A chunk whose fundamental disagrees with the median by > 10 % is a mis-detection (e.g. the harmonic walk-down
    # halving the 17.9 Hz line to 8.96 Hz in one chunk of agv109's 27 Nov bag, which widened the notch to 8.96-17.9 Hz
    # and inflated the filtered noise ~3x). The lidar line drifts by well under 10 % within a recording.
    med = float(np.median(f0s))
    outliers = [x for x in f0s if abs(x - med) > 0.1 * med]
    f0s = [x for x in f0s if abs(x - med) <= 0.1 * med]
    f_lo, f_hi = min(f0s), max(f0s)
    Smean = S.max(axis=0)   # max over chunks: a drifting line sits at a different bin in each chunk
    bands = []
    for h in range(1, max_harm + 1):
        a, b = sorted((fold(h * f_lo, fs), fold(h * f_hi, fs)))
        if b - a > nyq / 4:       # range straddles a fold point; skip rather than notch half the spectrum
            continue
        lo_i = max(1, int(np.floor(a / df)) - 2)
        hi_i = min(len(f) - 2, int(np.ceil(b / df)) + 2)
        peak = Smean[lo_i:hi_i + 1].max()
        if h > 1 and peak < harm_ratio:
            continue
        lim = int(round(1.0 / df))  # expand edges while the line stays above 3x floor, at most 1 Hz
        e = 0
        while lo_i > 1 and Smean[lo_i - 1] > 3 and e < lim:
            lo_i -= 1; e += 1
        e = 0
        while hi_i < len(f) - 2 and Smean[hi_i + 1] > 3 and e < lim:
            hi_i += 1; e += 1
        lo_f, hi_f = max(0.2, f[lo_i] - df), min(nyq - 0.2, f[hi_i] + df)
        if hi_f <= lo_f:
            continue
        bands.append({"harmonic": h, "aliased": bool(h * f_hi > nyq), "lo_hz": float(lo_f), "hi_hz": float(hi_f),
                      "peak_over_floor": float(peak)})
    return {"detected": True, "fundamental_hz_min": f_lo, "fundamental_hz_max": f_hi,
            "per_chunk_fundamental_hz": f0s, "rejected_chunk_fundamental_hz": outliers, "bands": bands}


def notch_bank(bands, fs):
    return [signal.butter(2, [b["lo_hz"], b["hi_hz"]], btype="bandstop", fs=fs, output="sos") for b in bands]


def apply_bank(x, bank):
    y = x
    for sos in bank:
        y = signal.sosfiltfilt(sos, y, axis=0)
    return y


def adev_curve(x, m_list):
    c = np.concatenate(([0.0], np.cumsum(x - x.mean())))
    out = []
    for m in m_list:
        avg = (c[m:] - c[:-m]) / m
        d = avg[m:] - avg[:-m]
        out.append(np.sqrt(0.5 * np.mean(d * d)) if len(d) > 10 else np.nan)
    return np.array(out)


def tau_grid(n, fs, per_decade=8):
    m = np.unique(np.round(np.logspace(0, np.log10(n / 9), int(per_decade * np.log10(n / 9)) + 1)).astype(int))
    return m, m / fs


def extract(taus, s, fs, n):
    ls, lt = np.log10(s), np.log10(taus)
    slope = np.gradient(ls, lt)
    k = int(np.nanargmin(s))
    white = (taus <= taus[k]) & (taus >= 10 / fs) & (np.abs(slope + 0.5) < 0.15)
    if white.sum() >= 2:
        N, N_src = float(np.median(s[white] * np.sqrt(taus[white]))), "fit"
    else:
        N, N_src = float(10 ** np.interp(0.0, lt, ls)), "sigma(1s)"
    rw = taus >= 3 * taus[k]
    rw_slope = float(np.polyfit(lt[rw], ls[rw], 1)[0]) if rw.sum() >= 3 else float("nan")
    clusters = n / (taus * fs)
    err = 1 / np.sqrt(2 * np.maximum(clusters - 1, 1))
    res = {
        "noise_density": N, "noise_density_source": N_src,
        "noise_density_tau_range_s": [float(taus[white].min()), float(taus[white].max())] if white.any() else None,
        "sigma_at_1s": float(10 ** np.interp(0.0, lt, ls)),
        "bias_instability": float(s[k] / 0.664), "bias_instability_tau_s": float(taus[k]),
        "bias_instability_rel_error": float(err[k]),
    }
    if rw.sum() >= 3 and rw_slope > 0.3:
        res["random_walk"] = float(np.exp(np.mean(np.log(s[rw] * np.sqrt(3 / taus[rw])))))
        res["random_walk_status"] = f"measured (fit over tau >= {taus[rw][0]:.0f} s, slope {rw_slope:+.2f})"
    else:
        j = int(np.nanargmin(s * np.sqrt(3 / taus)))
        res["random_walk"] = float(s[j] * np.sqrt(3 / taus[j]))
        res["random_walk_status"] = f"upper bound (no +1/2 slope within {taus[-1]:.0f} s)"
    return res


def hp_var(x, fs):
    """Variance after removing a 1 s moving mean (drops the slow bias wander)."""
    w = max(3, int(round(fs)))
    hp = x - np.convolve(x, np.ones(w) / w, mode="same")
    return float(np.var(hp[w:-w]))


def vib_density(raw, N_sensor, fs):
    """In-operation density: the total per-sample scatter (all vibration, lines and broadband, plus sensor noise)
    expressed as a white density, N_eff = std/sqrt(fs) after removing a 1 s moving mean. Floored at N_sensor because
    the chip's anti-alias filter makes std/sqrt(fs) read slightly low when there is no vibration.
    Also returns the RMS of everything above the sensor's white noise."""
    v = hp_var(raw, fs)
    return float(max(N_sensor, np.sqrt(v / fs))), float(np.sqrt(max(0.0, v - N_sensor ** 2 * fs)))


def psd_floor_density(f, P, lo=1.0, hi=8.0):
    """White noise density from the median one-sided PSD in [lo, hi] Hz: N = sqrt(S/2). A cross-check on the Allan
    fit that is independent of any vibration above hi."""
    sel = (f >= lo) & (f <= hi)
    return np.sqrt(np.median(P[:, :, sel], axis=(0, 2)) / 2)


def notch_white_correction(bank, fs, n, m_list, taus, seed=1):
    """ADEV ratio (per tau) and high-passed variance ratio of the band-stop bank on synthetic white noise."""
    if not bank:
        return np.ones(len(taus)), 1.0
    L = int(min(n, 2**21))
    rng = np.random.default_rng(seed)
    w = rng.standard_normal(L)
    keep = m_list <= L / 9
    r = np.full(len(taus), np.nan)
    wf = apply_bank(w, bank)
    r[keep] = adev_curve(wf, m_list[keep]) / adev_curve(w, m_list[keep])
    r[~keep] = r[keep][-1] if keep.any() else 1.0
    return r, hp_var(wf, fs) / hp_var(w, fs)


def temperature(t, x, log_path):
    temps = {}
    for ln in open(log_path):
        p = ln.split()
        if len(p) >= 2:
            try:
                temps[p[0][:5]] = float(p[1].replace("'C", "").replace("C", ""))
            except ValueError:
                pass
    mins = ((t - t[0]) // 60).astype(int)
    res = {}
    mm = np.array([x[mins == k].mean(0) for k in range(mins.max() + 1)])
    tv = np.array([temps.get(dt.datetime.fromtimestamp(t[0] + 60 * k, dt.timezone.utc).strftime("%H:%M"), np.nan)
                   for k in range(len(mm))])
    ok = ~np.isnan(tv)
    if ok.sum() < 10:
        return {"note": "too few matching temperature samples (log times are matched as UTC HH:MM)"}
    res["pi_temp_c_range"] = [float(np.nanmin(tv)), float(np.nanmax(tv))]
    for j, ax in enumerate(AXES):
        cf = np.polyfit(tv[ok], mm[ok, j], 1)
        res[ax] = {"mean_first_min": float(mm[0, j]), "mean_last_min": float(mm[-1, j]),
                   "slope_per_c": float(cf[0]), "corr_with_pi_temp": float(np.corrcoef(tv[ok], mm[ok, j])[0, 1])}
    return res


# ----------------------------------------------------------------------------------------------- output
def write_yaml(path, data, header, flow=None):
    import yaml
    with open(path, "w") as fh:
        fh.write(header)
        yaml.safe_dump(data, fh, sort_keys=False, default_flow_style=flow, width=110)


RECORD = ROOT / "docs/EXT_IMU_CALIBRATION.md"
RECORD_HEAD = """# External IMU calibration record

One row per analysed static recording, updated by `scripts/calibration/imu_allan.py` (it replaces the row with the
same robot and recording start, and adds new ones). Method, caveats and how to record: `docs/EXT_IMU_NOISE_CHARACTERISATION.md`.
Per-robot detail and the Kalibr file: `agv2_ws/src/agv_bringup/calibration/ext_imu/<robot>/`.

- **N sensor**: white noise density from the PSD floor at 1-8 Hz (below the lidar vibration). Gyro rad/s/sqrt(Hz),
  accel m/s^2/sqrt(Hz), axes x / y / z.
- **N in operation**: total per-sample scatter including vibration; worst axis; `<robot>_kalibr_imu.yaml` uses it
  (for unfiltered data).
- **N in operation, lines filtered**: the same after notching the lidar line; `<robot>_kalibr_imu_filtered.yaml`
  uses it as the starting point for calibration on filtered data.
- **B**: bias instability (gyro rad/s, accel m/s^2). **K**: rate / accel random walk; `<=` marks an upper bound
  (the +1/2 slope was not reached within the bag), so longer bags can tighten it.
- Bags differ in length: B and K are only resolved up to about duration/9, so compare rows with the duration in mind.

"""
RECORD_COLS = ["Robot", "Recorded (UTC)", "Bag duration (h)", "Rate (Hz)", "Gyro N sensor", "Accel N sensor",
               "Gyro N in operation (worst)", "Accel N in operation (worst)", "Gyro / Accel N in operation, lines filtered (worst)", "Gyro B", "Accel B", "Gyro K", "Accel K",
               "Vibration line (Hz)", "Conditions", "Analysed (UTC)"]


def update_record(path, report):
    """Add or replace this run's row (keyed by robot + recording start) in the markdown calibration record."""
    rec, ax = report["recording"], report["axes"]
    g, a = AXES[:3], AXES[3:]
    trip = lambda axes, f: " / ".join(f(ax[k]) for k in axes)
    kfmt = lambda v: ("<=" if v["lines_removed"]["random_walk_status"].startswith("upper bound") else "") + \
        f"{v['lines_removed']['random_walk']:.2e}"
    vl = report["vibration_lines"]
    row = [report["robot"], rec["start_utc"].replace("T", " ").rstrip("Z")[:16], f"{rec['duration_h']:.2f}",
           f"{rec['rate_hz']:.1f}",
           trip(g, lambda v: f"{v['noise_density_psd_floor_1_8hz']:.2e}"),
           trip(a, lambda v: f"{v['noise_density_psd_floor_1_8hz']:.2e}"),
           f"{max(ax[k]['noise_density_in_operation'] for k in g):.2e}",
           f"{max(ax[k]['noise_density_in_operation'] for k in a):.2e}",
           f"{max(ax[k]['noise_density_in_operation_filtered'] for k in g):.2e} / "
           f"{max(ax[k]['noise_density_in_operation_filtered'] for k in a):.2e}",
           trip(g, lambda v: f"{v['lines_removed']['bias_instability']:.2e}"),
           trip(a, lambda v: f"{v['lines_removed']['bias_instability']:.2e}"),
           trip(g, kfmt), trip(a, kfmt),
           f"{vl['fundamental_hz_min']:.2f}-{vl['fundamental_hz_max']:.2f}" if vl["detected"] else "none",
           (rec["conditions"] or "").replace("|", "/").replace("\n", " "),
           report["generated_utc"].replace("T", " ").rstrip("Z")[:16]]
    rows, tail = [], ""
    if path.exists():
        # Only the first table (the noise record) is ours; everything after it (e.g. the camera-to-IMU section,
        # which has its own tables) is kept verbatim.
        lines = path.read_text().splitlines()
        start = next((i for i, ln in enumerate(lines) if ln.startswith("| Robot")), None)
        end = start
        if start is not None:
            while end < len(lines) and lines[end].startswith("|"):
                end += 1
            tail = "\n".join(lines[end:]).strip("\n")
            for ln in lines[start:end]:
                if ln.startswith("| ") and not ln.startswith("| Robot") and not set(ln) <= set("|- "):
                    cells = [c.strip() for c in ln.strip().strip("|").split("|")]
                    if (cells[0], cells[1]) != (row[0], row[1]):
                        rows.append(cells)
    rows.append(row)
    rows.sort(key=lambda r: (r[0], r[1]))
    lines = ["| " + " | ".join(RECORD_COLS) + " |", "|" + "---|" * len(RECORD_COLS)]
    lines += ["| " + " | ".join(r) + " |" for r in rows]
    path.write_text(RECORD_HEAD + "\n".join(lines) + "\n" + ("\n" + tail + "\n" if tail else ""))


def plots(out, robot, taus, curves, f, P, lines):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib missing, no plots")
        return
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.6))
    cols = ["tab:blue", "tab:orange", "tab:green"]
    for g, ax in enumerate(axs):
        for j in range(3):
            a = 3 * g + j
            ax.loglog(taus, curves["raw"][a], ":", color=cols[j], alpha=0.8)
            ax.loglog(taus, curves["notched"][a], "-", color=cols[j], label=AXES[a])
        ax.set_xlabel("tau [s]")
        ax.set_ylabel("Allan deviation [rad/s]" if g == 0 else "Allan deviation [m/s^2]")
        ax.grid(True, which="both", alpha=0.3)
        ax.legend(title="solid: lines removed, dotted: raw", fontsize=8, title_fontsize=8)
    fig.suptitle(f"{robot} IMU Allan deviation")
    fig.tight_layout()
    fig.savefig(out / f"{robot}_allan.png", dpi=130)
    plt.close(fig)

    fig, axs = plt.subplots(2, 1, figsize=(12, 6.5), sharex=True)
    Pm = P.mean(axis=0)
    for g, ax in enumerate(axs):
        for j in range(3):
            ax.semilogy(f[1:], Pm[3 * g + j, 1:], color=cols[j], lw=0.7, label=AXES[3 * g + j])
        for b in lines.get("bands", []):
            ax.axvspan(b["lo_hz"], b["hi_hz"], color="red", alpha=0.15)
        ax.set_ylabel("PSD [(rad/s)^2/Hz]" if g == 0 else "PSD [(m/s^2)^2/Hz]")
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8)
    axs[1].set_xlabel("frequency [Hz] (red: removed bands)")
    fig.suptitle(f"{robot} IMU spectrum, mean over chunks")
    fig.tight_layout()
    fig.savefig(out / f"{robot}_psd.png", dpi=130)
    plt.close(fig)


# ----------------------------------------------------------------------------------------------- main
def analyse(t, x, args, source):
    order = np.argsort(t, kind="stable")
    resorted = bool((order != np.arange(len(t))).any())
    if resorted:
        t, x = t[order], x[order]
    cont = continuity(t, x)
    cont["resorted_by_stamp"] = resorted
    fs, n = cont["rate_hz"], len(t)
    print(f"{n} samples, {cont['duration_h']:.2f} h at {fs:.2f} Hz; max step {cont['max_step_ms']:.1f} ms; "
          f"gaps {cont['gaps_over_5_periods']} ({cont['gap_time_s']:.2f} s); backwards {cont['backwards_steps']}; "
          f"zero accel {cont['zero_accel_samples']}")

    f, P = chunk_spectra(x, fs)
    lines = {"detected": False, "bands": []} if args.no_notch else detect_lines(
        f, P, fs, args.min_line_ratio, args.harmonic_ratio, args.max_harmonic)
    if lines["detected"]:
        print(f"vibration line {lines['fundamental_hz_min']:.2f}-{lines['fundamental_hz_max']:.2f} Hz; removing "
              + ", ".join(f"h{b['harmonic']}{'(alias)' if b['aliased'] else ''} {b['lo_hz']:.2f}-{b['hi_hz']:.2f}"
                          for b in lines["bands"]))
    else:
        print("no vibration line detected")
    bank = notch_bank(lines["bands"], fs)

    m_list, taus = tau_grid(n, fs)
    corr, white_var_ratio = notch_white_correction(bank, fs, n, m_list, taus)
    removed_bw = sum(b["hi_hz"] - b["lo_hz"] for b in lines["bands"])
    curves = {"raw": [], "notched": []}
    n_psd = psd_floor_density(f, P)
    params = {}
    for j, ax in enumerate(AXES):
        raw = adev_curve(x[:, j], m_list)
        y = apply_bank(x[:, j], bank) if bank else x[:, j]
        notched = adev_curve(y, m_list) / corr
        curves["raw"].append(raw)
        curves["notched"].append(notched)
        unit = "rad/s" if ax.startswith("gyro") else "m/s^2"
        pr, pn = extract(taus, raw, fs, n), extract(taus, notched, fs, n)
        n_eff, vib_std = vib_density(x[:, j], pn["noise_density"], fs)
        # Same scatter measure after notching the lines: what a VIO/Kalibr user sees on lidar-filtered data. Not
        # floored (unlike N_eff); it can read slightly under the PSD floor because the notches remove some noise.
        n_eff_f = float(np.sqrt(hp_var(y, fs) / fs))
        params[ax] = {"unit": unit, "raw": pr, "lines_removed": pn, "noise_density_psd_floor_1_8hz": float(n_psd[j]),
                      "noise_density_in_operation": n_eff, "noise_density_in_operation_filtered": n_eff_f,
                      "vibration_rms": vib_std}
        print(f"{ax}: N raw {pr['noise_density']:.3e} | lines removed {pn['noise_density']:.3e} "
              f"| PSD 1-8 Hz {n_psd[j]:.3e} | in operation {n_eff:.3e} {unit}/sqrt(Hz); B {pn['bias_instability']:.3e} {unit} at "
              f"{pn['bias_instability_tau_s']:.0f} s; K {pn['random_walk']:.3e} [{pn['random_walk_status']}]")
    temp = temperature(t, x, args.temp_log) if args.temp_log else None
    return cont, lines, taus, curves, params, temp, f, P, (corr, white_var_ratio), removed_bw


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("input", nargs="?", type=Path)
    ap.add_argument("--robot")
    ap.add_argument("--topic", default="/imu")
    ap.add_argument("--sensor", default="Adafruit ISM330DHCX (st_lsm6dsx, spi-gpio), 208 Hz ODR setting")
    ap.add_argument("--note", default="", help="recording conditions, e.g. 'stationary, lidar spinning'")
    ap.add_argument("--temp-log", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--record", type=Path, help="calibration record to update (default: docs/EXT_IMU_CALIBRATION.md)")
    ap.add_argument("--no-notch", action="store_true")
    ap.add_argument("--min-line-ratio", type=float, default=100.0)
    ap.add_argument("--harmonic-ratio", type=float, default=10.0)
    ap.add_argument("--max-harmonic", type=int, default=8)
    ap.add_argument("--force", action="store_true", help="skip the low-RAM guard")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args(argv)
    if args.selftest:
        return selftest()
    if not args.input or not args.robot:
        ap.error("input and --robot are required")

    src = args.input.resolve()
    print(f"loading {src}")
    t, x = load_npy(src, args.force) if src.suffix == ".npy" else load_bag(src, args.topic, args.force)
    if args.temp_log is None and src.suffix != ".npy":   # imu_allan_record.sh copies its log into the bag
        logs = sorted((src if src.is_dir() else src.parent).glob("*.temp.log"))
        if logs:
            args.temp_log = logs[0]
            print(f"using temperature log {logs[0].name}")
    cont, lines, taus, curves, params, temp, f, P, (corr, white_var_ratio), removed_bw = analyse(t, x, args, src)

    out = (args.out or DEFAULT_OUT / args.robot).resolve()
    out.mkdir(parents=True, exist_ok=True)
    i_corr = int(np.argmin(np.abs(taus - 1.0)))
    report = {
        "robot": args.robot, "sensor": args.sensor, "topic": args.topic,
        "generated_utc": dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "recording": {"source": str(src),
                      "start_utc": dt.datetime.fromtimestamp(t[0], dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
                      "conditions": args.note, **cont},
        "vibration_lines": lines,
        "notch_effect_on_white_noise": {"removed_bandwidth_hz": float(removed_bw),
                                        "adev_ratio_at_1s": float(corr[i_corr]),
                                        "variance_ratio_above_1hz": float(white_var_ratio),
                                        "note": "measured on synthetic white noise and divided out of the "
                                                "lines_removed curves"},
        "axes": params,
    }
    if temp:
        report["temperature"] = temp
    hdr = (f"# {args.robot} IMU noise characterisation, generated by scripts/calibration/imu_allan.py\n"
           "# raw: as recorded. lines_removed: narrow vibration lines notched out (sensor-only estimate).\n"
           "# noise_density_psd_floor_1_8hz: cross-check of the sensor white noise from the spectrum below the vibration.\n"
           "# noise_density_in_operation: per-sample scatter incl. all vibration, as a density (std/sqrt(fs)).\n"
           "# noise_density_in_operation_filtered: the same after notching the vibration lines (broadband remains).\n"
           "# Units: gyro rad/s/sqrt(Hz), rad/s, rad/s^2/sqrt(Hz); accel m/s^2/sqrt(Hz), m/s^2, m/s^3/sqrt(Hz).\n")
    write_yaml(out / f"{args.robot}_imu_noise.yaml", report, hdr)

    def worst(group, key, variant):
        return max(params[a][variant][key] for a in AXES if a.startswith(group))
    kal = {
        "rostopic": args.topic,
        "update_rate": round(cont["rate_hz"], 1),
        "accelerometer_noise_density": max(params[a]["noise_density_in_operation"] for a in AXES[3:]),
        "accelerometer_random_walk": worst("accel", "random_walk", "lines_removed"),
        "gyroscope_noise_density": max(params[a]["noise_density_in_operation"] for a in AXES[:3]),
        "gyroscope_random_walk": worst("gyro", "random_walk", "lines_removed"),
    }
    khdr = (f"# Kalibr IMU noise model for {args.robot}, from {src.name} ({cont['duration_h']:.1f} h static).\n"
            "# Noise densities: worst axis, in operation (include the lidar vibration the robot always has).\n"
            "# Random walks: worst axis from the lines-removed curves. Where the axis is marked 'upper bound' in\n"
            f"# {args.robot}_imu_noise.yaml it is a bound, not a measurement. Values are not inflated; Kalibr\n"
            "# users commonly inflate static Allan values for dynamic calibration, decide that explicitly.\n"
            "# Sensor-only worst-axis white noise density (preferred: PSD floor 1-8 Hz; Allan -1/2 fit in brackets):\n"
            f"#   gyro {max(params[a]['noise_density_psd_floor_1_8hz'] for a in AXES[:3]):.3e}"
            f" [{worst('gyro', 'noise_density', 'lines_removed'):.3e}],"
            f" accel {max(params[a]['noise_density_psd_floor_1_8hz'] for a in AXES[3:]):.3e}"
            f" [{worst('accel', 'noise_density', 'lines_removed'):.3e}]\n")
    write_yaml(out / f"{args.robot}_kalibr_imu.yaml", kal, khdr, flow=False)
    kalf = dict(kal, accelerometer_noise_density=max(params[a]["noise_density_in_operation_filtered"] for a in AXES[3:]),
                gyroscope_noise_density=max(params[a]["noise_density_in_operation_filtered"] for a in AXES[:3]))
    write_yaml(out / f"{args.robot}_kalibr_imu_filtered.yaml", kalf,
               f"# Kalibr IMU noise model for {args.robot} on LIDAR-FILTERED data (kalibr_prepare.py notches the line).\n"
               "# Noise densities: worst axis, in operation after notching (broadband vibration still included).\n"
               "# Starting point for camera-IMU calibration: scale the densities until Kalibr's normalised gyro and\n"
               "# accel residuals are ~1 (docs/EXT_IMU_KALIBR.md), then record the scaled file.\n", flow=False)

    with open(out / f"{args.robot}_allan_curves.csv", "w", newline="") as fh:
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(["tau_s"] + [f"{a}_raw" for a in AXES] + [f"{a}_lines_removed" for a in AXES])
        for i, tau in enumerate(taus):
            w.writerow([f"{tau:.6g}"] + [f"{curves['raw'][j][i]:.6e}" for j in range(6)]
                       + [f"{curves['notched'][j][i]:.6e}" for j in range(6)])
    plots(out, args.robot, taus, curves, f, P, lines)
    record = (args.record or RECORD).resolve()
    update_record(record, report)
    print(f"updated {record}")
    print(f"wrote {out}")
    return 0


# ----------------------------------------------------------------------------------------------- selftest
def selftest():
    """Synthetic IMU with known N and K plus a drifting 17 Hz line and harmonics; checks recovery."""
    fs, hours = 217.6, 6.0
    n = int(hours * 3600 * fs)
    rng = np.random.default_rng(7)
    t = np.arange(n) / fs
    N_true = np.array([9e-5, 8e-5, 7e-5, 5.5e-4, 5.3e-4, 5.5e-4])
    K_true = np.array([2e-6, 2e-6, 2e-6, 2.5e-5, 2.5e-5, 2.5e-5])
    x = rng.standard_normal((n, 6)) * N_true * np.sqrt(fs)
    x += np.cumsum(rng.standard_normal((n, 6)) * K_true / np.sqrt(fs), axis=0)
    x[:, 5] += 9.81
    f_inst = 17.0 + 0.7 * t / t[-1]
    ph = 2 * np.pi * np.cumsum(f_inst) / fs
    amp = np.array([2e-4, 2e-3, 5e-5, 2e-2, 5e-3, 5e-3])
    gains = ((1, 1.0), (2, 0.1), (3, 0.05), (4, 0.2), (7, 0.05))
    for h, g in gains:
        x += np.outer(np.sin(h * ph), amp * g)
    Neff_true = np.sqrt(N_true ** 2 + (amp ** 2 / 2) * sum(g * g for _, g in gains) / fs)
    args = argparse.Namespace(no_notch=False, min_line_ratio=100.0, harmonic_ratio=10.0, max_harmonic=8,
                              temp_log=None)
    _, lines, _, _, params, *_ = analyse(t, x, args, "selftest")
    ok = lines["detected"] and 16.7 < lines["fundamental_hz_min"] < 17.3 and 17.4 < lines["fundamental_hz_max"] < 17.9
    print(f"line detection: {'PASS' if ok else 'FAIL'}")
    for j, a in enumerate(AXES):
        p = params[a]["lines_removed"]
        eN = p["noise_density"] / N_true[j] - 1
        eK = p["random_walk"] / K_true[j] - 1
        good_n = abs(eN) < 0.05
        good_k = p["random_walk_status"].startswith("measured") and abs(eK) < 0.35
        eE = params[a]["noise_density_in_operation"] / Neff_true[j] - 1
        good_e = abs(eE) < 0.10
        ok &= good_n and good_k and good_e
        print(f"{a}: in-operation density err {eE:+.1%} {'PASS' if good_e else 'FAIL'}")
        print(f"{a}: N err {eN:+.1%} {'PASS' if good_n else 'FAIL'}; K err {eK:+.1%} ({p['random_walk_status']}) "
              f"{'PASS' if good_k else 'FAIL'}")
    print("SELFTEST", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
