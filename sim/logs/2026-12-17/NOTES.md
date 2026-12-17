# Shooter SysId session, 17 Dec 2026

Battery 13.3-13.6 V at rest, no pollen loaded.

| File | Test | Notes |
| --- | --- | --- |
| `shooter_quasistatic-forward_*_073703/073740/073808` | A, ramp to ~10.3 V (~20.5 s) | Clean, consistent; breakaway ~0.95 V |
| `shooter_dynamic-forward_*_073615` | X, 6 V step, 6.9 s | Good |
| `shooter_dynamic-forward_*_073841/073857` | X, 6 V step, ~3.4 s | Good |
| `taps/` | X taps (0.07 s, 0.12 s) from the direction check | **Not used in the fit.** Three other taps (073532, 073537, 073603) were lost: copied with Windows Explorer (MTP) as 0-byte files. |

Fit: `python sysid/fit_sysid.py "logs/2026-12-17/shooter_*.csv"` (from `sim/`)
-> kS 0.80 V, kV 0.00436 V/(tick/s), kA 0.00138 V/(tick/s^2), model error 1.4% of max speed.

Observed: the hub's reported velocity lags the true speed by ~1-2 loops (~25 ms).
Correcting for it moves kA by ~5% (0.00138 -> 0.00145); kS and kV are unaffected.
