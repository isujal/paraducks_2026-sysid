# Paraducks V2: full-robot data and simulation plan (DRAFT for review)

Status: draft, 17 Dec 2026. Nothing here is built yet except the shooter SysId (Phase 1).
Companion file: `sim/spec/robot_spec.yaml` (the robot's numbers, with where each one came from).

---

## 1. The goal in one paragraph

Every practice session on the robot produces logs. The laptop fits models to those logs, and a
simulation keeps calibrating itself to them. An optimiser then searches the simulation for the best
**motion profiles, speed limits and gains**, and returns them as plain constants that go back into
the robot code. Then the next practice session checks them and adds more data. This works **even when
the CAD is incomplete**, because the simulation's dynamics come from the robot's own data, not from CAD.

```
 ROBOT                               LAPTOP (CPU, free)                       CLOUD GPU (Brev, paid)
 ----------------------------------  ---------------------------------------  ----------------------
 SysId OpModes (planned tests)  --+
                                  +-> logs -> fit models -> calibrated sim -> Isaac Sim / Lab
 Always-on logger (every TeleOp  -+          (kS kV kA,    (1-DOF -> 2D ->   (many randomised
   and Auto, every practice)                  delays,       MuJoCo)           copies, cameras)
                                              noise)            |                   |
 robot_spec.yaml (CAD + ruler + scale) ---------------------->  +----- optimiser ---+
                                                                         |
 Robot code  <---- generated constants (profiles, limits, gains) <-------+
```

## 2. The rule that makes incomplete CAD workable

| Simulation needs | Comes from | Notes |
| --- | --- | --- |
| **Geometry**: which links exist, where the joints are, axes, rough shapes | CAD if it exists, **otherwise ruler + photos** | Boxes and cylinders are fine. |
| **Mass and centre of gravity** | **Kitchen/bathroom scale** (+ CAD estimate if available) | Measured beats CAD every time. |
| **Dynamics**: effective inertia, friction, motor limits, battery sag, servo lag, delays | **Robot logs only** | This is what the SysId and always-on logs provide. |

Every number in `robot_spec.yaml` records its source: `measured`, `fitted`, `cad`, `code` or `guess`.
When CAD and data disagree, **data wins**. Example: the flywheel's CAD mass might be wrong or missing,
but the fitted kA already contains the true inertia of motor + belt + wheel together.

## 3. Mechanism by mechanism

| Mechanism | Hardware (from code) | Sensor today | What to measure | How | What the sim and optimiser get |
| --- | --- | --- | --- | --- | --- |
| **Shooter** | `shooter1` + `shooter2`, hub velocity PIDF | Both encoders | kS, kV, kA (**in progress**); then the speed drop and recovery after each shot | SysId OpMode; always-on logger + beam breaks during real shooting | Spin-up and recovery model → kA feedforward, idle speed, `SHOOTER_READY_TOL`, minimum time between shots |
| **Drivetrain** | `fl fr bl br` mecanum, Pinpoint | Pinpoint pose and velocity | kS, kV, kA for **forward, strafe and turn**; deceleration (Pedro already has `naturalForwardDeceleration` and `naturalStrafeDeceleration`) | New **drive SysId OpMode** (ramps and steps on the field) + always-on logs | Force-based mecanum model → path speed and acceleration limits, `MAX_SPEED_IPS` and `MAX_TURN_DPS` for shooting while moving |
| **Turret** | `turret1` + `turret2`, Axon MAX, **no feedback** | **None** | Dead time, slew rate (deg/s), settling. Today `TURRET_SLEW_DEG_PER_S = 300` and `LATENCY_S = 0.10` are **estimates** | Best: an encoder on the turret axis (e.g. REV Through Bore) into a spare motor port's encoder input. Or: the Axon feedback wire to an analog port, if your servos have it. Fallback: 240 fps phone video with a printed angle scale. **New turret step-test OpMode.** | Turret model (delay + rate limit + first order) → real `LATENCY_S`, `AIM_TOL_DEG` and slew values for the shoot-on-the-move solver |
| **Shot flight (pollen)** | Flywheel speed + hood | Shot table logger exists | Exit speed vs flywheel speed, time of flight vs distance. Today `TOF_BASE_S = 0.10` and `TOF_PER_IN = 0.005` are guesses | `ShotTableLogger` data + slow-motion video + hit/miss notes | Projectile model with drag → time-of-flight table, speed table (`TRACK_VEL_*`) |
| **Hood** | `hood` servo | None | Only if it moves during play (`HOOD_INIT = HOOD_UP = 0.50` now) | Same as turret, low priority | Timing only |
| **Intake / feeder** | `intake`, `feeder`, open loop | Beam breaks b1–b5 | Pollen per second, feed timing, current when jammed | Always-on logger (beam break times + motor current) | Timing model (when pollen arrives at the shooter); jam detection |
| **Deploy, ramp, feed lock** | `intakeDeploy`, `flowerRamp`, `feedLock` servos | Beam breaks | Command to actual motion delay | Always-on logger (command time vs beam-break change) | Delays only. No physics needed. |
| **Vision** | Webcam + Limelight 3A | Itself | Latency and pose noise | Log the timestamp of each detection against Pinpoint | Sensor noise model for the sim (later) |

## 4. The always-on logger (design only: needs your approval before any code)

**Why:** the planned SysId tests cover a few minutes. Practice covers hours, under real conditions
(battery sag, pollen, collisions, real driving). That's the data that keeps the sim honest and lets the
"GPU learn from the robot".

**What it is:** a new class `teamcode/logging/RobotLogger.java`. The only change to existing code is
**one line per OpMode** after `robot.update()`, plus `start()` and `close()`.

**What each row holds** (one row per loop, about 50–100 Hz):

| Group | Columns |
| --- | --- |
| Timing | `t`, `loop_ms`, `battery` |
| Drive | power, velocity and position for `fl fr bl br`; Pinpoint `x y h vx vy w` |
| Shooter | target, `v1`, `v2`, sent F, state (OFF/IDLE/ON) |
| Turret / SOTM | tracking, wanted and commanded degrees, servo position, at-limit, virtual goal, time of flight, lead |
| Intake | intake and feeder power, `b1`–`b5`, shot start/end events |
| Servos | last commanded position for each servo (from our own variables, no extra hardware reads) |
| Current | motor currents **sampled at about 10 Hz, round-robin**. Each current read costs bus time; encoders are free with bulk reads. |
| Driver | gamepad buttons and sticks (shows how the robot is really driven) |

**File header:** OpMode name, date, alliance, git commit, and a **snapshot of every Globals value**, so
every log says which settings produced it.

**Rules it must follow:**
- **Never slows or crashes the robot.** Rows go into a buffer and a background thread writes the file.
  Target under 0.5 ms per loop. Any error turns logging off quietly; the OpMode keeps running.
- On/off switch `LOG_ENABLED` in Globals (Dashboard-editable).
- Files: `/sdcard/FIRST/robotlogs/<opmode>_<yyyyMMdd_HHmmss>.csv`, about 5–10 MB per 2.5-minute match.
  `pull_logs.ps1` gets an option to pull these too.
- Later: a converter to WPILOG so AdvantageScope can replay whole matches.

**Open decision for you:** keep it on during competition matches (more data, tiny risk) or practice only.

## 5. Simulation fidelity ladder (spend GPU money only where it pays off)

| Level | Runs on | What it models | Questions it answers | When |
| --- | --- | --- | --- | --- |
| **L0** 1-DOF models | Laptop | Each mechanism alone (fitted equations) | Shooter spin-up/recovery, profile limits | **Now** (shooter fit) |
| **L1** 2D field sim | Laptop | Drivetrain force model + turret lag + SOTM solver + pollen flight + field | Shot accuracy vs driving speed; best `MAX_SPEED_IPS`, `LATENCY_S`, aim tolerance; auto timing | After drive and turret data. Reuses the maths in `tools/sotm-visualiser.html` and `AimSolver`. |
| **L2** MuJoCo 3D | Laptop CPU | Rigid-body robot skeleton, contacts | Intake contact, collisions, CG and tipping | After the spec sheet has masses |
| **L3** Isaac Sim / Lab | Brev L40S | Same skeleton, many parallel randomised copies, camera sim | Large optimisation searches, vision, robustness | Only after L1 matches the logs |

Each level is **calibrated to the same logs** before it's trusted. Acceptance: the sim replays a logged
session and matches it within 5% (mechanisms) or a few inches (robot pose over a path).

## 6. How the "learning from data" loop works

1. **Calibrate:** fit sim parameters (friction, inertia, delays, battery resistance) so replayed logs match.
2. **Validate:** check on sessions not used for fitting (other days, other batteries).
3. **Randomise:** the spread across sessions sets the randomisation ranges (battery 12.0–13.8 V, worn belts...).
4. **Optimise:** search profiles, limits and gains in the randomised sim, scored on the **worst** copy.
5. **Export:** plain constants → generated Java → robot → new logs → back to step 1.
6. **Bonus: health monitoring.** If kV or kS drifts between sessions, a belt is wearing or something is binding.

The output stays as readable constants, not a neural network: easy to check, safe at competitions.

## 7. Milestones and approval gates

| # | What | You | Me | Changes existing code? |
| --- | --- | --- | --- | --- |
| M1 | Shooter SysId + fit | Run the tests, push the logs | Review the fit | No |
| M1b | Fill in `robot_spec.yaml` basics | Weigh, measure, answer section 8 | Pre-fill from code and CAD | No |
| M2 | Always-on logger | Approve the design, test on the robot | Write it | **Yes: one line per OpMode (approval)** |
| M2b | Drive SysId + turret step-test OpModes | Run them (turret needs a sensor, see section 3) | Write them | No (new files only) |
| M3 | Fit drive and turret; L1 2D sim calibrated to logs | Push logs | Build fitter and sim, validation report | No |
| M4 | Generated constants (shooter kA FF, turret model in SOTM, drive limits) | Test on the robot | Code generator | **Yes (approval)** |
| M5 | Robot skeleton → MuJoCo, then Isaac | CAD export or measurements | Build the models | No |
| M6 | Isaac Lab optimisation | Start/stop Brev instance | Set up and run | No, until results go to M4 |

## 8. What I need from you

1. **CAD:** is there an Onshape model? Roughly what % is there (chassis / turret / shooter / intake)?
2. **Motors:** model and gear ratio of `shooter1/2`, `fl fr bl br`, `intake`, `feeder`.
3. **Shooter:** flywheel diameter and material, belt or gear ratio motor → wheel, number of wheels.
4. **Drive:** wheel type and diameter.
5. **Turret:** exact Axon model (MAX or MAX+ with feedback wire?), gear ratio servo → turret,
   and is there a spare motor encoder port for a Through Bore encoder?
6. **Robot mass** (whole robot on a bathroom scale), and the turret assembly's mass if it comes off easily.
7. **Logger in matches:** practice only, or also competition?
