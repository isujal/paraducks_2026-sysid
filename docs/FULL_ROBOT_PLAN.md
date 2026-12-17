# Paraducks V2: full-robot data and simulation plan (DRAFT for review)

Status: draft v2, 17 Dec 2026. Nothing here is built yet except the shooter SysId (Phase 1).
Companion file: `sim/spec/robot_spec.yaml` (the robot's numbers, with where each one came from).

---

## 1. The goal

The **whole robot** is simulated, not one mechanism at a time: drivetrain, odometry, turret, shooter,
shot flight, intake/feed and the robot's own control code, together on the field. The simulation is
calibrated to real robot logs, so it behaves like *this* robot. It is then used to find every effect
that needs compensating, design the compensation, and tune it before it goes on the robot.

The five things the simulation is ultimately for:

1. **Shooting while moving** (SOTM)
2. **Turret tracking**
3. **Shooter tuning**
4. **Feedback controllers** (tuning and checking every closed loop on the robot)
5. **Proper robot functioning** (full cycles, autos, state machines, failure cases)

Every practice session produces logs. The laptop fits models to them, and the simulation keeps
re-calibrating itself. An optimiser searches it for the best **profiles, limits, gains and
compensation constants**, and returns them as plain numbers for the robot code. The next practice
session checks them and adds more data. This works **even when the CAD is incomplete**, because the
simulation's dynamics come from the robot's own data, not from CAD.

```
 ROBOT                               LAPTOP (CPU, free)                       CLOUD GPU (Brev, paid)
 ----------------------------------  ---------------------------------------  ----------------------
 SysId OpModes (planned tests)  --+
                                  +-> logs -> fit models -> WHOLE-ROBOT SIM -> Isaac Sim / Lab
 Always-on logger (every TeleOp  -+          (per part)    runs the robot's   (many randomised
   and Auto, every practice)                               own aim/shoot code  copies, cameras)
                                                                |                   |
 robot_spec.yaml (CAD + ruler + scale) ---------------------->  +----- optimiser ---+
                                                                         |
 Robot code  <---- profiles, limits, gains, compensation constants <-----+
```

## 2. What the simulation must do for each goal

Each goal is a **chain** through the robot. The sim models the whole chain, so an error anywhere in it
shows up, and its fix can be tested.

| Goal | Chain the sim models | Calibrated from | What it finds / tunes on the robot | Success measured on the robot |
| --- | --- | --- | --- | --- |
| **1. Shoot while moving** | driving → Pinpoint pose (delay, noise) → `AimSolver` lead → turret lag → feed delay → flywheel speed at release → pollen flight → hit or miss | Drive SysId, turret step tests, shooter fit, shot-table + video, always-on logs with hit/miss marks | `LATENCY_S`, time-of-flight table, velocity filter, max speed and turn rate while shooting, **fire-gating** (only fire when predicted aim error is small) | Hit rate vs robot speed, at least 2 speeds and 2 distances |
| **2. Turret tracking** | robot heading and position → wanted angle → servo command → Axon lag and slew → actual turret angle; dead zone and limits | Turret step tests (needs a turret angle sensor) + always-on logs | **Heading-rate feedforward** (turn the turret against the robot's rotation), command lead for servo delay, slew-aware "arrived" estimate, limit/dead-zone behaviour | Tracking error (deg) while driving and spinning |
| **3. Shooter tuning** | target speed → hub PIDF (+ feedforward) → motors with battery sag → flywheel → speed drop per pollen → recovery | Shooter SysId (kS kV kA) + always-on logs during real shooting | kS/kV/kA feedforward, voltage compensation, hub PIDF gains, **pre-boost before a shot**, idle speed, ready tolerance, shot spacing | Speed error at release, recovery time, shots per second |
| **4. Feedback controllers** | every closed loop: shooter velocity, Pedro path follower (translational, heading, drive), turret (if an encoder is added) | The same models as above | Gains tuned in the sim first, checked for robustness against battery 12.0–13.8 V and worn friction, then fine-tuned on the robot | Overshoot, settling time, path error |
| **5. Proper robot functioning** | full match: intake → beam breaks → feed lock → shoot sequence → auto paths, using the robot's **own** state-machine code | Always-on logs (timings), beam-break events | Cycle-time bottlenecks, timeouts (`SHOT_MAX_S`, `CLEAR_S`...), jam and low-battery cases, auto timing margins | Cycle time, auto completion rate |

## 3. Compensation catalogue

Everything the robot may need to compensate, what measures it, and the fix the sim would design.
The sim's job is to show **which of these matter and by how much**, before anything is coded.

| Effect | Hurts | Measured by | Compensation |
| --- | --- | --- | --- |
| Battery sag (13.8 → 12 V) | Shooter, drive, turret speed | Battery column in every log | Voltage-compensated feedforward (shooter has it for F; extend to drive and intake) |
| Flywheel speed drop per pollen | Shot consistency in bursts | Always-on logs + beam breaks | kA feedforward, pre-boost before feeding, fire when speed is back |
| Turret servo dead time and slew | Tracking, SOTM | Turret step test | Command lead (aim where the turret will be), slew-aware fire-gating |
| Robot rotation | Turret tracking | Pinpoint `w` + turret angle | Heading-rate feedforward on the turret |
| Loop and pose latency | SOTM, tracking | Logs (timestamps), vision latency | Pose prediction (`LATENCY_S`), measured per part rather than one guess |
| Odometry noise | SOTM distance → speed table | Pinpoint logs | Filtering (`VEL_FILTER`, `TRACK_DIST_FILTER`), tuned in sim |
| Exit speed ≠ flywheel speed (slip, compression) | Shot distance | Shot table + video | Speed table vs distance (`TRACK_VEL_*`), hood setting |
| Pivot offset from robot centre | SOTM lead when turning | Measurement (`TURRET_OFFSET_*` is TODO) | Correct offset in the solver |
| Drive acceleration limits (slip, tipping) | Paths, shooting while moving | Drive SysId + logs | Acceleration and speed limits per action |
| Wear drift (belts, bearings) | Everything, slowly | kS/kV changing between sessions | Re-fit and alert (health monitoring) |

## 4. The rule that makes incomplete CAD workable

| Simulation needs | Comes from | Notes |
| --- | --- | --- |
| **Geometry**: which links exist, where the joints are, axes, rough shapes | CAD if it exists, **otherwise ruler + photos** | Boxes and cylinders are fine. |
| **Mass and centre of gravity** | **Kitchen/bathroom scale** (+ CAD estimate if available) | Measured beats CAD every time. |
| **Dynamics**: effective inertia, friction, motor limits, battery sag, servo lag, delays | **Robot logs only** | This is what the SysId and always-on logs provide. |

Every number in `robot_spec.yaml` records its source: `measured`, `fitted`, `cad`, `code` or `guess`.
When CAD and data disagree, **data wins**. Example: the flywheel's CAD mass might be wrong or missing,
but the fitted kA already contains the true inertia of motor + belt + wheel together.

## 5. Mechanism by mechanism

| Mechanism | Hardware (from code) | Sensor today | What to measure | How | What the sim and optimiser get |
| --- | --- | --- | --- | --- | --- |
| **Shooter** | `shooter1` + `shooter2`, hub velocity PIDF | Both encoders | kS, kV, kA (**in progress**); then the speed drop and recovery after each shot | SysId OpMode; always-on logger + beam breaks during real shooting | Spin-up and recovery model → goal 3 |
| **Drivetrain** | `fl fr bl br` mecanum, Pinpoint | Pinpoint pose and velocity | kS, kV, kA for **forward, strafe and turn**; deceleration (Pedro already has `naturalForwardDeceleration` and `naturalStrafeDeceleration`) | New **drive SysId OpMode** (ramps and steps on the field) + always-on logs | Force-based mecanum model → goals 1, 4, 5 |
| **Turret** | `turret1` + `turret2`, Axon MAX, **no feedback** | **None** | Dead time, slew rate (deg/s), settling. Today `TURRET_SLEW_DEG_PER_S = 300` and `LATENCY_S = 0.10` are **estimates** | Best: an encoder on the turret axis (e.g. REV Through Bore) into a spare motor port's encoder input. Or: the Axon feedback wire to an analog port, if your servos have it. Fallback: 240 fps phone video with a printed angle scale. **New turret step-test OpMode.** | Turret model (delay + rate limit + first order) → goals 1, 2 |
| **Shot flight (pollen)** | Flywheel speed + hood | Shot table logger exists | Exit speed vs flywheel speed, time of flight vs distance. Today `TOF_BASE_S = 0.10` and `TOF_PER_IN = 0.005` are guesses | `ShotTableLogger` data + slow-motion video + hit/miss marks | Projectile model with drag → goal 1 |
| **Hood** | `hood` servo | None | Only if it moves during play (`HOOD_INIT = HOOD_UP = 0.50` now) | Same as turret, low priority | Timing only |
| **Intake / feeder** | `intake`, `feeder`, open loop | Beam breaks b1–b5 | Pollen per second, feed timing, current when jammed | Always-on logger (beam break times + motor current) | Timing model → goal 5 |
| **Deploy, ramp, feed lock** | `intakeDeploy`, `flowerRamp`, `feedLock` servos | Beam breaks | Command to actual motion delay | Always-on logger (command time vs beam-break change) | Delays → goal 5 |
| **Vision** | Webcam + Limelight 3A | Itself | Latency and pose noise | Log the timestamp of each detection against Pinpoint | Sensor noise model → goals 1, 2 |

**Highest-value missing sensor: a turret angle sensor.** Goals 1 and 2 both depend on knowing where the
turret really is. Without it, turret behaviour can only be estimated from video.

## 6. The always-on logger (design only: needs your approval before any code)

**Why:** the planned SysId tests cover a few minutes. Practice covers hours, under real conditions
(battery sag, pollen, collisions, real driving). That's the data that keeps the whole-robot sim honest.

**What it is:** a new class `teamcode/logging/RobotLogger.java`. The only change to existing code is
**one line per OpMode** after `robot.update()`, plus `start()` and `close()`.

**What each row holds** (one row per loop, about 50–100 Hz):

| Group | Columns |
| --- | --- |
| Timing | `t`, `loop_ms`, `battery` |
| Drive | power, velocity and position for `fl fr bl br`; Pinpoint `x y h vx vy w`; Pedro target pose and path progress (autos) |
| Shooter | target, `v1`, `v2`, sent F, state (OFF/IDLE/ON) |
| Turret / SOTM | tracking, wanted and commanded degrees, servo position, at-limit, `AimSolver` result (virtual goal, time of flight, lead), turret sensor angle once fitted |
| Intake | intake and feeder power, `b1`–`b5`, shot start/end events, sequence/state-machine state |
| Servos | last commanded position for each servo (from our own variables, no extra hardware reads) |
| Current | motor currents **sampled at about 10 Hz, round-robin**. Each current read costs bus time; encoders are free with bulk reads. |
| Driver | gamepad buttons and sticks (shows how the robot is really driven) |
| **Labels** | **hit / miss mark**: a spare gamepad2 button the operator taps after a miss. This turns practice into labelled SOTM data. |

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

## 7. Simulation architecture

### 7.1 The robot's own code runs inside the sim (software-in-the-loop)

To test compensation honestly, the sim must run the **same logic the robot runs**, not a rewrite of it.

- **Pure-maths classes** (`AimSolver`, `TrackingSS` interpolation, turret angle maps) have no hardware
  calls, so they can run unchanged against the sim.
- **Subsystems and state machines** (`ShooterSS`, `TurretSS`, shoot/intake sequences) talk to
  `RobotHardware`. A **simulated hardware layer** (fake motors, servos, beam breaks and Pinpoint, driven by
  the calibrated models) lets the real Java code run on the laptop against the sim.
- This needs one design decision later: a thin interface between the subsystems and `RobotHardware`.
  That's a change to existing code, so it goes through an approval gate (M4b) and is kept as small as possible.

Until then, the sim uses Python copies of those classes, checked against the Java on logged inputs.

### 7.2 Fidelity ladder (spend GPU money only where it pays off)

| Level | Runs on | What it models | Goals it serves | When |
| --- | --- | --- | --- | --- |
| **L0** per-part models | Laptop | Each mechanism alone (fitted equations) | 3, 4 (shooter) | **Now** (shooter fit) |
| **L1** whole-robot 2D field sim | Laptop | Drivetrain force model + odometry noise + turret lag + `AimSolver` + shooter + pollen flight + intake timing + field | **1, 2, 3, 4, 5**: the main workhorse | After drive and turret data. Reuses the maths in `tools/sotm-visualiser.html` and `AimSolver`. |
| **L2** MuJoCo 3D | Laptop CPU | Rigid-body robot skeleton, contacts | 5 (intake contact, collisions, CG and tipping) | After the spec sheet has masses |
| **L3** Isaac Sim / Lab | Brev L40S | Same skeleton, many parallel randomised copies, camera sim | 1, 2 at scale; vision; large optimisation searches | Only after L1 matches the logs |

Each level is **calibrated to the same logs** before it's trusted. Acceptance: the sim replays a logged
session and matches it within 5% (mechanisms) or a few inches (robot pose over a path).

## 8. How the "learning from data" loop works

1. **Calibrate:** fit sim parameters (friction, inertia, delays, battery resistance) so replayed logs match.
2. **Validate:** check on sessions not used for fitting (other days, other batteries).
3. **Randomise:** the spread across sessions sets the randomisation ranges (battery 12.0–13.8 V, worn belts...).
4. **Optimise:** search profiles, limits, gains and compensation constants in the randomised sim, scored on
   the **worst** copy and on the goals in section 2 (hit rate, tracking error, recovery time, cycle time).
5. **Export:** plain constants → generated Java → robot → new logs → back to step 1.
6. **Bonus: health monitoring.** If kV or kS drifts between sessions, a belt is wearing or something is binding.

The output stays as readable constants, not a neural network: easy to check, safe at competitions.

## 9. Milestones and approval gates

| # | What | You | Me | Changes existing code? |
| --- | --- | --- | --- | --- |
| M1 | Shooter SysId + fit | Run the tests, push the logs | Review the fit | No |
| M1b | Fill in `robot_spec.yaml` basics | Weigh, measure, answer section 10 | Pre-fill from code and CAD | No |
| M2 | Always-on logger (with hit/miss labels) | Approve the design, test on the robot | Write it | **Yes: one line per OpMode (approval)** |
| M2b | Drive SysId + turret step-test OpModes; turret angle sensor fitted | Run them, fit the sensor | Write them | No (new files only) |
| M3 | Fit drive, turret, shot flight; **L1 whole-robot sim** calibrated to logs | Push logs | Build fitters and sim, validation report | No |
| M4 | Compensation round 1: shooter feedforward + pre-boost, turret heading-rate FF + lead, SOTM latency/TOF/fire-gating, drive limits | Test on the robot | Design in sim, generate constants | **Yes (approval)** |
| M4b | Simulated hardware layer so the robot's real Java code runs in the sim | Approve the interface | Build it | **Yes: small interface (approval)** |
| M5 | Robot skeleton → MuJoCo, then Isaac | CAD export or measurements | Build the models | No |
| M6 | Isaac Lab optimisation of goals 1–5 | Start/stop Brev instance | Set up and run | No, until results go to M4 |

## 10. What I need from you

1. **CAD:** is there an Onshape model? Roughly what % is there (chassis / turret / shooter / intake)?
2. **Motors:** model and gear ratio of `shooter1/2`, `fl fr bl br`, `intake`, `feeder`.
3. **Shooter:** flywheel diameter and material, belt or gear ratio motor → wheel, number of wheels.
4. **Drive:** wheel type and diameter.
5. **Turret:** exact Axon model (MAX or MAX+ with feedback wire?), gear ratio servo → turret,
   and is there a spare motor encoder port for a Through Bore encoder?
6. **Robot mass** (whole robot on a bathroom scale), and the turret assembly's mass if it comes off easily.
7. **Logger in matches:** practice only, or also competition?
8. **Hit/miss button:** which gamepad2 button is free for the operator to mark a missed shot?
