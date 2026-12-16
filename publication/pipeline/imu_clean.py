"""Lidar-line notch for the external IMU — the same detector and filter the Kalibr calibrations used.

Vendored verbatim (logic and defaults) from the ros2-migration branch so pipeline inputs match how the camera-IMU
calibrations and residual-matched noise were produced:
  scripts/calibration/imu_allan.py      chunk_spectra, fold, detect_lines, notch_bank, apply_bank   (63da708)
  scripts/calibration/kalibr_prepare.py segments, notch (8 Hz high-pass for detection only; nothing below
                                        min_line_hz is notched; zero-phase per continuous segment)     (59dfeac)
The myAGV lidar spins whenever powered and puts a 17.0-17.9 Hz line plus harmonics into the IMU.
"""
import numpy as np
from scipy import signal

MIN_LINE_HZ, MIN_LINE_RATIO, HARMONIC_RATIO, MAX_HARMONIC = 10.0, 100.0, 10.0, 8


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
        P.append(p.T)
    return f, np.array(P)


def fold(f, fs):
    f = f % fs
    return fs - f if f > fs / 2 else f


def detect_lines(f, P, fs, min_ratio, harm_ratio, max_harm):
    nyq = fs / 2
    band = (f > 1.0) & (f < 0.95 * nyq)
    floor = np.median(P[:, :, band], axis=2, keepdims=True)
    R = P / floor
    S = R.max(axis=1)
    df = f[1] - f[0]
    f0s = []
    for c in range(S.shape[0]):
        s = np.where(band & (f > 2.0), S[c], 0)
        k = int(np.argmax(s))
        if s[k] < min_ratio:
            continue
        fp = f[k]
        for div in (4, 3, 2):
            j = int(round(fp / div / df))
            lo, hi = max(0, j - 3), j + 4
            if fp / div > 2.0 and S[c, lo:hi].max() > harm_ratio:
                fp = f[lo + int(np.argmax(S[c, lo:hi]))]
                break
        f0s.append(float(fp))
    if not f0s:
        return {"detected": False, "bands": []}
    f_lo, f_hi = min(f0s), max(f0s)
    Smean = S.max(axis=0)
    bands = []
    for h in range(1, max_harm + 1):
        a, b = sorted((fold(h * f_lo, fs), fold(h * f_hi, fs)))
        if b - a > nyq / 4:
            continue
        lo_i = max(1, int(np.floor(a / df)) - 2)
        hi_i = min(len(f) - 2, int(np.ceil(b / df)) + 2)
        peak = Smean[lo_i:hi_i + 1].max()
        if h > 1 and peak < harm_ratio:
            continue
        lim = int(round(1.0 / df))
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
            "per_chunk_fundamental_hz": f0s, "bands": bands}


def notch_bank(bands, fs):
    return [signal.butter(2, [b["lo_hz"], b["hi_hz"]], btype="bandstop", fs=fs, output="sos") for b in bands]


def apply_bank(x, bank):
    y = x
    for sos in bank:
        y = signal.sosfiltfilt(sos, y, axis=0)
    return y


def segments(t, fs):
    cut = np.where(np.diff(t) > 5 / fs)[0] + 1
    edges = np.concatenate([[0], cut, [len(t)]])
    return list(zip(edges[:-1], edges[1:]))


def notch(t, x, fs):
    """t: seconds, x: (n, 6) gyro+accel. Returns (filtered x, detection report)."""
    hp = signal.butter(4, 8.0, btype="highpass", fs=fs, output="sos")
    xd = signal.sosfiltfilt(hp, x, axis=0)
    f, P = chunk_spectra(xd, fs)
    lo = f < MIN_LINE_HZ
    P = P.copy()
    P[:, :, lo] = np.median(P[:, :, ~lo & (f < 0.95 * fs / 2)], axis=2, keepdims=True)
    lines = detect_lines(f, P, fs, MIN_LINE_RATIO, HARMONIC_RATIO, MAX_HARMONIC)
    if lines["detected"] and min(b["lo_hz"] for b in lines["bands"]) < MIN_LINE_HZ:
        raise ValueError(f"refusing: a notch band starts below {MIN_LINE_HZ} Hz: {lines['bands']}")
    if not lines["detected"]:
        return x.copy(), lines
    bank = notch_bank(lines["bands"], fs)
    y = np.empty_like(x)
    for a, b in segments(t, fs):
        y[a:b] = x[a:b] if b - a < 200 else apply_bank(x[a:b], bank)
    return y, lines
