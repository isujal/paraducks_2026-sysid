"""
Fit feedforward constants from SysId logs recorded by "SysId: Characterise".

    python sysid/fit_sysid.py logs/2026-12-18/shooter_*.csv
    python sysid/fit_sysid.py --fit-delay logs/2026-12-18/drive_forward_*.csv

--delay-ms D : the motor acts on the voltage commanded D ms earlier (command -> wheel -> sensor lag).
--fit-delay  : try 0..150 ms and keep the delay whose replayed velocity matches the robot best.
               The shooter needed ~65 ms; without it kS / kA come out biased.

Model (volts):
    FLYWHEEL / SIMPLE : V = kS*sign(v) + kV*v + kA*a
    ELEVATOR          : V = kS*sign(v) + kV*v + kA*a + kG
    ARM               : V = kS*sign(v) + kV*v + kA*a + kCos*cos(angle)

Writes sysid/results/<mechanism>.json and <mechanism>.png, and prints the constants in both
volts and FTC "power" units (volts / 12), which is what FTC code like SHOOTER_kV uses.

Works for any robot: the mechanism type and units are read from each CSV's "# key=value" lines.
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

NOMINAL_VOLTS = 12.0


# ----------------------------------------------------------------------------- loading

def load_run(path):
    meta = {}
    header = None
    rows = []
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            if line.startswith("#"):
                key, _, value = line[1:].strip().partition("=")
                meta[key.strip()] = value.strip()
            elif header is None:
                header = line.split(",")
            else:
                rows.append([float(x) for x in line.split(",")])
    if header is None or len(rows) < 10:
        return None
    data = np.array(rows)
    run = {name: data[:, i] for i, name in enumerate(header)}
    run["meta"] = meta
    run["path"] = path
    return run


def expand(patterns):
    """PowerShell does not expand *, so do it here."""
    files = []
    for p in patterns:
        matches = glob.glob(p)
        files.extend(matches if matches else [p])
    return sorted(set(f for f in files if os.path.isfile(f)))


# ----------------------------------------------------------------------------- fitting
#
# Discrete-time least squares (same idea as WPILib SysId). With the voltage held over one loop,
# the continuous model  kA*a = V - kS*sign(v) - kV*v - kG  integrates exactly to
#
#     v[k+1] = alpha*v[k] + beta*V[k] + gamma*sign(v[k]) + delta*g[k]
#     alpha = exp(-kV*dt/kA),  beta = (1-alpha)/kV,  gamma = -kS*beta,  delta = -kG*beta
#
# Only velocities appear as regressors (no numerical derivative), so encoder noise barely
# biases kA - a plain fit on differentiated velocity under-estimates kA badly.

def smooth(x, dt, window_s=0.06):
    from scipy.signal import savgol_filter
    win = max(5, int(round(window_s / dt)) | 1)
    if win >= len(x):
        return x
    return savgol_filter(x, win, 2)


def held(run, key, times, delay=0.0):
    """Zero-order-hold value of run[key] at (times - delay); 0 before the run started."""
    t = run["t"]
    q = np.asarray(times) - delay
    idx = np.clip(np.searchsorted(t, q, side="right") - 1, 0, len(t) - 1)
    return np.where(q < t[0], 0.0, run[key][idx])


def resample(run, dt, delay=0.0):
    """Uniform time grid. Voltage is held (zero-order) and delayed, velocity/position interpolated."""
    t = run["t"]
    grid = np.arange(t[0], t[-1], dt)
    return {
        "t": grid,
        "velocity": np.interp(grid, t, run["velocity"]),
        "position": np.interp(grid, t, run["position"]),
        "volts_applied": held(run, "volts_applied", grid, delay),
        "volts_cmd": held(run, "volts_cmd", grid, delay),
    }


def gravity_column(mtype, position, arm_zero_deg):
    if mtype == "ELEVATOR":
        return np.ones_like(position), "kG"
    if mtype == "ARM":
        return np.cos(np.radians(arm_zero_deg + position)), "kCos"
    return None, None


def build_rows(run, dt, mtype, arm_zero_deg, vel_threshold, delay=0.0):
    u = resample(run, dt, delay)
    v = smooth(u["velocity"], dt)
    volts = u["volts_applied"]
    g, _ = gravity_column(mtype, u["position"], arm_zero_deg)
    driven = u["volts_cmd"] != 0           # coast-down = motor open-circuit, not modelled
    ok = driven[:-1] & driven[1:] & (np.abs(v[:-1]) > vel_threshold)
    cols = [v[:-1], volts[:-1], np.sign(v[:-1])]
    if g is not None:
        cols.append(g[:-1])
    X = np.column_stack(cols)[ok]
    y = v[1:][ok]
    return X, y


def fit(runs, mtype, arm_zero_deg, vel_threshold, delay=0.0, quiet=False):
    dt = float(np.median(np.concatenate([np.diff(r["t"]) for r in runs])))
    Xs, ys = [], []
    for r in runs:
        X, y = build_rows(r, dt, mtype, arm_zero_deg, vel_threshold, delay)
        r["_n"] = len(y)
        Xs.append(X)
        ys.append(y)
    X = np.vstack(Xs)
    y = np.concatenate(ys)
    if len(y) < 20:
        sys.exit(f"Only {len(y)} usable samples. Run longer tests (hold the button longer).")
    coef, *_ = np.linalg.lstsq(X, y, rcond=None)
    alpha, beta, gamma = coef[0], coef[1], coef[2]
    if not (0 < alpha < 1) or beta <= 0:
        if quiet:
            return None, float("nan"), len(y), dt
        sys.exit(f"Fit failed (alpha={alpha:.4f}, beta={beta:.4g}). Check that velocity rises with "
                 "positive voltage (encoder direction) and that tests ran long enough.")
    kV = (1 - alpha) / beta
    kA = -kV * dt / np.log(alpha)
    k = {"kS": -gamma / beta, "kV": kV, "kA": kA}
    _, gname = gravity_column(mtype, np.zeros(1), 0)
    if gname:
        k[gname] = -coef[3] / beta
    pred = X @ coef
    ss_res = float(np.sum((y - pred) ** 2))
    ss_tot = float(np.sum((y - y.mean()) ** 2))
    r2 = 1 - ss_res / ss_tot if ss_tot > 0 else float("nan")
    return {n: float(val) for n, val in k.items()}, r2, len(y), dt


# ----------------------------------------------------------------------------- simulation check

def simulate(run, k, mtype, arm_zero_deg, delay=0.0):
    """Re-play the logged voltage (delayed) through the fitted model; returns predicted velocity."""
    t = run["t"]
    volts = held(run, "volts_applied", t, delay)
    v = np.zeros_like(t)
    pos = np.zeros_like(t)
    v[0] = run["velocity"][0]
    pos[0] = run["position"][0]
    kA = max(k["kA"], 1e-9)
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        if run["volts_cmd"][i - 1] == 0 and mtype == "FLYWHEEL":
            v[i] = run["velocity"][i]               # coasting: no model, follow measurement
            pos[i] = run["position"][i]
            continue
        grav = 0.0
        if mtype == "ELEVATOR":
            grav = k["kG"]
        elif mtype == "ARM":
            grav = k["kCos"] * np.cos(np.radians(arm_zero_deg + pos[i - 1]))
        friction = k["kS"] * np.sign(v[i - 1]) if abs(v[i - 1]) > 1e-6 else 0.0
        acc = (volts[i - 1] - friction - k["kV"] * v[i - 1] - grav) / kA
        if abs(v[i - 1]) <= 1e-6 and abs(volts[i - 1] - grav) <= k["kS"]:
            acc = 0.0                                # stuck by static friction
        v[i] = v[i - 1] + acc * dt
        pos[i] = pos[i - 1] + v[i] * dt
    return v


# ----------------------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+", help="CSV files or patterns, e.g. logs/2026-12-18/shooter_*.csv")
    ap.add_argument("--vel-threshold", type=float, default=None,
                    help="ignore samples slower than this (units/s). Default: 2%% of the fastest sample")
    ap.add_argument("--delay-ms", type=float, default=0.0, help="command -> response delay (ms), default 0")
    ap.add_argument("--fit-delay", action="store_true", help="search the delay 0..150 ms (best replay match)")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "results"))
    args = ap.parse_args()

    files = expand(args.files)
    runs = [r for r in (load_run(f) for f in files) if r is not None]
    if not runs:
        sys.exit("No usable CSV files found. Check the path (e.g. logs\\2026-12-18\\shooter_*.csv).")

    names = {r["meta"].get("mechanism", "?") for r in runs}
    types = {r["meta"].get("type", "SIMPLE") for r in runs}
    if len(names) > 1 or len(types) > 1:
        sys.exit(f"Files mix mechanisms {sorted(names)}; fit one mechanism at a time.")
    mech = names.pop()
    mtype = types.pop()
    unit = runs[0]["meta"].get("unit", "units")
    arm_zero = float(runs[0]["meta"].get("arm_zero_deg", "0"))

    vmax = max(np.max(np.abs(r["velocity"])) for r in runs)
    threshold = args.vel_threshold if args.vel_threshold is not None else 0.02 * vmax

    def replay_error(k, delay):
        """Replay each run's voltage through the model; mean RMS velocity error, % of max speed."""
        errs = []
        for r in runs:
            r["_sim"] = simulate(r, k, mtype, arm_zero, delay)
            driven = r["volts_cmd"] != 0
            if driven.any():
                errs.append(np.sqrt(np.mean((r["_sim"][driven] - r["velocity"][driven]) ** 2)))
        return 100 * float(np.mean(errs)) / vmax if errs else float("nan")

    delay = args.delay_ms / 1000.0
    if args.fit_delay:
        print("\ndelay_ms      kS        kV        kA   replay error (% of max)")
        best = None
        for d_ms in range(0, 151, 5):
            kd, r2d, _, _ = fit(runs, mtype, arm_zero, threshold, d_ms / 1000.0, quiet=True)
            if kd is None:
                continue
            e = replay_error(kd, d_ms / 1000.0)
            print(f"{d_ms:8d}{kd['kS']:10.4g}{kd['kV']:10.4g}{kd['kA']:10.4g}{e:12.2f}")
            if np.isfinite(e) and (best is None or e < best[1]):
                best = (d_ms, e)
        if best is None:
            sys.exit("No delay gave a usable fit.")
        delay = best[0] / 1000.0
        print(f"Best delay: {best[0]} ms")

    k, r2_step, n_used, dt = fit(runs, mtype, arm_zero, threshold, delay)
    cols = list(k.keys())
    sim_err_pct = replay_error(k, delay)

    # ---- report ----
    print(f"\nMechanism: {mech}  [{mtype}]   files: {len(runs)}   samples used: {n_used}   dt: {dt*1000:.1f} ms"
          f"   delay: {delay*1000:.0f} ms")
    print(f"Velocity unit: {unit}/s   (samples slower than {threshold:.1f} {unit}/s ignored)\n")
    print(f"{'':6s}{'volts':>14s}{'power (/12 V)':>18s}")
    for name in cols:
        print(f"{name:6s}{k[name]:14.6g}{k[name] / NOMINAL_VOLTS:18.6g}")
    print(f"\nOne-step R^2 = {r2_step:.5f}   simulated-velocity error = {sim_err_pct:.1f}% of max speed")
    if sim_err_pct > 5:
        print("WARNING: model error above 5% - check for binding, slack belts/strings, or a loose encoder.")
    if k["kA"] <= 0 or k["kV"] <= 0:
        print("WARNING: kV or kA is not positive - the data does not fit the model. Check encoder direction.")

    extra = {}
    if k["kV"] > 0:
        free = (NOMINAL_VOLTS - abs(k["kS"]) - (k.get("kG", 0.0))) / k["kV"]
        tau = k["kA"] / k["kV"] if k["kA"] > 0 else float("nan")
        extra = {"max_velocity_at_12V": free, "time_constant_s": tau}
        print(f"\nMax velocity at 12 V: {free:.0f} {unit}/s   time constant kA/kV: {tau:.3f} s")
        if mtype == "FLYWHEEL":
            print(f"From rest, a flywheel driven at 12 V reaches ~95% of top speed in ~{3 * tau:.2f} s.")

    # ---- save ----
    os.makedirs(args.out, exist_ok=True)
    result = {
        "mechanism": mech, "type": mtype, "unit": unit, "arm_zero_deg": arm_zero,
        "volts": k, "power_per_12V": {n: k[n] / NOMINAL_VOLTS for n in cols},
        "r2_one_step": r2_step, "sim_error_pct_of_max": sim_err_pct, "samples": n_used,
        "dt_s": dt, "velocity_threshold": threshold, "delay_s": delay,
        "files": [os.path.basename(r["path"]) for r in runs], **extra,
    }
    json_path = os.path.join(args.out, f"{mech}.json")
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(result, f, indent=2)
    print(f"\nSaved {json_path}")

    # ---- plot ----
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed - skipping plot")
        return

    fig, axes = plt.subplots(len(runs), 1, figsize=(10, 2.6 * len(runs)), squeeze=False)
    for ax, r in zip(axes[:, 0], runs):
        ax.plot(r["t"], r["velocity"], label="measured", lw=1.2)
        model = np.where(r["volts_cmd"] != 0, r["_sim"], np.nan)   # no model while coasting
        ax.plot(r["t"], model, "--", label="model", lw=1.2)
        ax.set_title(f"{os.path.basename(r['path'])}  ({r['_n']} samples used)", fontsize=9)
        ax.set_ylabel(f"{unit}/s")
        ax2 = ax.twinx()
        ax2.plot(r["t"], r["volts_applied"], color="grey", alpha=0.4, lw=1)
        ax2.set_ylabel("V", color="grey")
        ax.legend(loc="upper left", fontsize=8)
    axes[-1, 0].set_xlabel("time (s)")
    fig.suptitle(f"{mech}: measured vs model (error {sim_err_pct:.1f}% of max speed)", fontsize=10)
    fig.tight_layout()
    png_path = os.path.join(args.out, f"{mech}.png")
    fig.savefig(png_path, dpi=110)
    print(f"Saved {png_path}")


if __name__ == "__main__":
    main()
