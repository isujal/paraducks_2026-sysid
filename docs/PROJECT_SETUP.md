# FTC Robot System ID and Simulation Project: Complete Setup Guide

Last updated: 17 December 2026 · Author: Sujal Patil

This file holds everything needed to set up the project from scratch on a new Windows laptop with a new robot codebase, push it to a new GitHub repository, and run Phase 1 (logging and system identification). It sums up the full planning conversation and includes the complete source of every file, so Claude Code can rebuild the project from this file plus the robot's code.

---

## 0. Instructions for Claude Code

You are setting up this project inside a copy of an FTC robot codebase. Do this, in order:

1. **Read the robot code first.** Under `robot/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`, list every `DcMotor` / `DcMotorEx` with:
   - its hardware-map name, direction (`FORWARD`/`REVERSE`), run mode and zero-power behaviour;
   - whether its encoder is read (`getCurrentPosition`, `getVelocity`, or a closed-loop mode);
   - which mechanism it belongs to (shooter, lift, arm, intake, drivetrain...).
   Also list every servo, so you can tell the user which mechanisms *cannot* be characterised (servos have no encoder).
2. **Classify each motor mechanism** as `FLYWHEEL`, `ELEVATOR`, `ARM`, `SIMPLE`, or *skip*:
   - skip the drivetrain if Pedro Pathing or Road Runner is used (their own tuners handle it);
   - skip open-loop motors with no encoder (for example intake rollers);
   - flag anything where gear ratio, spool diameter, arm length or zero angle is not in the code. **Ask the user**, never guess physical numbers.
3. **Create the `sysid` package** with the four Java files in Appendix A. Write `SysIdRobotConfig.java` for this robot: use the robot's own hardware-map names and directions. If the robot has a globals/config class with these names (as the Matrix robot's `IvyGlobals` does), reference it so they stay in sync.
4. **Check the Gradle files** (Section 6.3): FTC Dashboard must be present, and no dependency line may contain a placeholder such as `<version>`.
5. **Do not change any existing robot code.** Only add the `sysid` package (and fix broken Gradle lines if needed).
6. **Create the laptop side** (`sim/`): files from Appendix B, plus `requirements.txt` and the root `.gitignore` from Section 5.
7. **Build** with `.\gradlew.bat :TeamCode:assembleDebug` from `robot\` and fix compile errors.
8. **Git:** the new project must NOT push to the robot code's original GitHub repo. Follow Section 5.
9. Finish by telling the user: the mechanism list you configured, anything you need them to measure, and the next command to run.

---

## 1. Goal

The end product is **motion-profile code for each robot mechanism**, built from **real Control Hub logs**. Later it is refined in an **NVIDIA Isaac Sim** digital twin of the robot, running on a cloud GPU.

| Phase | Where | Output |
| --- | --- | --- |
| 1. Collect real data | Robot + laptop | CSV logs of voltage, position, velocity, current for each mechanism |
| 2. System ID and code generation | Laptop | Fitted kS, kV, kA, kG/kCos, then generated Java constants and profiled controllers |
| 3. CAD to Isaac Sim twin | Cloud GPU | Robot USD model with real motor models |
| 4. Calibrate the sim to the logs | Cloud GPU | Sim matches the real step tests within 5% |
| 5. Optimise in Isaac Lab | Cloud GPU | Fastest safe limits and gains, fed back into the generator |
| 6. Live outputs and digital twin | Laptop + cloud | AdvantageScope / FTC Dashboard views, sim mirroring the robot |

**Phases 1–2 alone give competition-ready motion profiles.** Phases 3–6 are refinements.

---

## 2. Decisions made during planning

### 2.1 Hardware
- **Laptop:** Intel Core i5-13420H (8 cores), 16 GB RAM, **Intel UHD Graphics only (no NVIDIA GPU)**, Windows 11 (Ubuntu dual-boot also available).
- **Isaac Sim cannot run on this laptop.** It needs an NVIDIA RTX GPU (official minimum: RTX 4080 16 GB, 32 GB RAM). Integrated Intel graphics can't run it at all.
- **Isaac Sim runs in the cloud instead:** NVIDIA Brev, using the **Isaac Launchable** (browser-based, VS Code plus a streamed Isaac Sim viewport) on an **L40S** GPU. Budget estimate: about 30 GPU-hours for Phases 3–5. The median L40S price was about $1.65/h in December 2026; check Brev's own price. **Always stop the instance after each session.**
- **Jetson Orin Nano is not a replacement for the L40S.** Isaac Sim and Isaac Lab don't run on Jetson (no RT cores, 8 GB shared memory, Arm). A Jetson is only useful later for running trained models or vision on a robot.
- **The laptop handles everything else:** Python fitting, code generation, MuJoCo (CPU), Android Studio, AdvantageScope, ADB.

### 2.2 Tools
- **Logging:** a custom dependency-free CSV logger (`SysIdLogger`). **KoalaLog was dropped.** Its docs only give a `<version>` placeholder, and a placeholder left in `build.gradle` breaks the build.
- **Live view:** FTC Dashboard at `http://192.168.43.1:8080/dash`. AdvantageScope (the WPILib 2026 build is fine) is for reviewing logs.
- **Fitting method:** discrete-time least squares, the same approach as WPILib SysId. A plain regression on differentiated velocity under-estimated kA by about 3x on noisy test data. The discrete form recovered known constants within about 6% (kA) and about 2% (kS, kV, kG).
- **Drivetrain:** if the robot uses **Pedro Pathing**, leave the drivetrain to Pedro's tuners. Don't characterise it here.

### 2.3 Example: the Matrix robot (`TIS2025/Matrix_2026`)
- **Shooter:** `shooter1` + `shooter2` on one belt, both encoders read, `RUN_WITHOUT_ENCODER` + `FLOAT`, custom velocity PD with voltage compensation. The current hand-tuned values are `SHOOTER_kS = 0.05`, `SHOOTER_kV = 0.000313` (power per tick/s), `kP = 0.01`, `kD = 0.00005`, target 2010 ticks/s. **This is the only closed-loop motor mechanism**, so it's the one to characterise.
- **Drivetrain:** `fl`, `fr`, `bl`, `br` + goBILDA Pinpoint, tuned with Pedro Pathing. Skipped.
- **Intake:** `intakeLeft`, `intakeRight`, open-loop power. Skipped.
- **Servos (no encoder):** `turret1` + `turret2`, `hood`, `flap`, `deployerLeft`, `deployerRight`, `flowerIntake`.
- SDK 12.0.0, FTCLib 2.1.1, Pedro Pathing (revhub 3.0.2, tuning 1.0.3, ivy 1.1.1), FTC Dashboard 0.6.0.

---

## 3. How the pieces fit

```
ROBOT (Control Hub)                  LAPTOP (Windows, no GPU)                 CLOUD GPU (Brev L40S)
---------------------------          -----------------------------           ----------------------
SysId: Characterise OpMode  --CSV--> pull_logs.ps1 (ADB)                       Isaac Sim twin
  writes /sdcard/FIRST/sysid           -> sim/logs/<date>/                       (CAD + motors)
                                     fit_sysid.py                                     |
                                       -> kS, kV, kA (+kG/kCos), plot  --logs-->  calibrate to logs
                                     code generator (Phase 2)                         |
Profiled controllers  <--Java------    -> <Mechanism>Constants.java  <--limits-- Isaac Lab search
```

---

## 4. One-time laptop setup

Do this once per laptop. It takes about 1–2 hours and needs about 15 GB of disk.

### 4.1 Install tools (PowerShell **as administrator**)
```powershell
winget install --id Git.Git -e
winget install --id Python.Python.3.12 -e
winget install --id Microsoft.VisualStudioCode -e
winget install --id Google.AndroidStudio -e
winget install --id Google.PlatformTools -e
```
If an ID isn't found, install it manually from the vendor's site. For Python, tick **"Add python.exe to PATH"**. Close and reopen PowerShell, then check:
```powershell
git --version; python --version; adb version
```

### 4.2 Allow local scripts (once, normal PowerShell)
```powershell
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
```

### 4.3 Git identity (once)
```powershell
git config --global user.name "Sujal Patil"
git config --global user.email "your-github-email@example.com"
```

### 4.4 AdvantageScope
Use an existing install (for example "AdvantageScope (WPILib) 2026"), or download it from the AdvantageScope GitHub releases page.

### 4.5 Accounts (free until used)
- **GitHub:** for the new private repo.
- **Onshape (education plan):** for the CAD used in Phase 3.
- **NVIDIA Brev:** sign up, but **don't launch an instance** until Phase 3.

---

## 5. Create the new project and push it to a new GitHub repo

The new project is a **fresh repository**. It copies the robot code **without** its old `.git` folder, so it has no link to the original team repo and can never push to it.

### 5.1 Project structure
```
C:\robotics\<project-name>\             <- new git repo root
├── README.md                           <- short intro + link to docs\PROJECT_SETUP.md
├── .gitignore
├── docs\
│   └── PROJECT_SETUP.md                <- this file
├── robot\                              <- the full FTC Android Studio project (open THIS in Android Studio)
│   ├── FtcRobotController\
│   ├── TeamCode\src\main\java\org\firstinspires\ftc\teamcode\
│   │   ├── ...existing team code...
│   │   └── sysid\                      <- NEW (Appendix A)
│   │       ├── SysIdOpMode.java
│   │       ├── SysIdRobotConfig.java   <- the only file edited per robot
│   │       ├── SysIdMechanism.java
│   │       └── SysIdLogger.java
│   ├── build.gradle, build.common.gradle, build.dependencies.gradle, settings.gradle, gradlew.bat ...
└── sim\                                <- laptop tools (Python)
    ├── requirements.txt
    ├── .venv\                          <- not committed
    ├── sysid\
    │   ├── fit_sysid.py                <- Appendix B
    │   └── results\                    <- created by fit_sysid.py (<mechanism>.json, .png)
    ├── tools\
    │   └── pull_logs.ps1               <- Appendix B
    ├── logs\                           <- filled by pull_logs.ps1 (logs\<date>\*.csv)
    ├── codegen\                        <- Phase 2
    ├── sim\                            <- MuJoCo / Isaac work, Phases 3–5
    └── cad\                            <- simplified CAD exports, Phase 3
```

### 5.2 Create it (PowerShell)
Pick a name, for example `matrix-sysid`, and set the path to the robot code you have:
```powershell
$proj  = "C:\robotics\matrix-sysid"
$robotSrc = "C:\Users\thein\StudioProjects\Matrix_2026"     # the robot code you were given

# copy the robot code WITHOUT its git history, build output or local IDE files
robocopy $robotSrc "$proj\robot" /E /XD .git build .gradle .idea /XF local.properties *.iml
# robocopy exit codes 0-7 mean success

# laptop-side folders
"sim\sysid","sim\tools","sim\logs","sim\codegen","sim\sim","sim\cad","docs" | ForEach-Object {
    New-Item -ItemType Directory -Force -Path "$proj\$_" | Out-Null }
"sim\logs","sim\codegen","sim\sim","sim\cad" | ForEach-Object {
    New-Item -ItemType File -Force -Path "$proj\$_\.gitkeep" | Out-Null }
```
Then put the files in place (Claude Code can create them straight from the appendices):
- Appendix A → `robot\TeamCode\src\main\java\org\firstinspires\ftc\teamcode\sysid\`
- Appendix B → `sim\sysid\fit_sysid.py` and `sim\tools\pull_logs.ps1`
- this file → `docs\PROJECT_SETUP.md`

If you downloaded `pull_logs.ps1` from a browser, run `Unblock-File "$proj\sim\tools\pull_logs.ps1"`. Otherwise Windows refuses to run it.

### 5.3 `.gitignore` (project root)
```gitignore
# Android / Gradle
.gradle/
build/
local.properties
.idea/
*.iml
captures/
.externalNativeBuild/
.cxx/

# Python
.venv/
__pycache__/
*.pyc
.ipynb_checkpoints/

# OS
Thumbs.db
.DS_Store
```
Create it with VS Code, or with Claude Code. **Don't** create it with `echo ... > .gitignore` in Windows PowerShell 5.1: that saves the file as UTF-16, which Git silently ignores. In PowerShell, use `Set-Content -Encoding ascii`.

### 5.4 `sim\requirements.txt`
```text
numpy
scipy
matplotlib
mujoco
```

### 5.5 Python environment
```powershell
cd "$proj\sim"
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
python -c "import numpy, scipy, matplotlib, mujoco; print('ok', mujoco.__version__)"
```

### 5.6 First commit and push to a NEW private GitHub repo
1. On GitHub: **New repository** → name `matrix-sysid` → **Private** → leave README, .gitignore and licence **unticked** → Create.
2. Copy its URL (`https://github.com/<your-username>/matrix-sysid.git`).
3. Run the following, replacing the URL with your real one:
```powershell
cd $proj
git init
git add .
git status            # check: no .venv, no build, no .gradle folders listed
git commit -m "Project skeleton: robot code + sysid + sim tools"
git branch -M main
git remote add origin https://github.com/YOUR-USERNAME/matrix-sysid.git
git push -u origin main
```
- **Replace `YOUR-USERNAME`.** Leaving a placeholder in the URL gives `error: 400`. To fix it afterwards: `git remote set-url origin <real url>`.
- On the first push, a browser window asks you to sign in to GitHub. Never type your password into the terminal.
- Keep the repo **private**. It contains a team's competition code.

### 5.7 Alternative: keep the original history but block pushes to it
If you'd rather work in the original clone:
```powershell
cd C:\Users\thein\StudioProjects\Matrix_2026
git remote rename origin upstream
git remote set-url --push upstream DISABLED      # any push to the original now fails
git remote add origin https://github.com/YOUR-USERNAME/Matrix_2026-sysid.git
git remote -v
git push -u origin master
```
Use `git pull upstream master` to bring in the team's later changes.

---

## 6. Add the SysId code to the robot

### 6.1 Open the project
Android Studio → **File → Open** → select `C:\robotics\<project>\robot` (the folder containing `settings.gradle`) → wait for Gradle Sync to finish.

### 6.2 Configure mechanisms
Edit **only** `sysid\SysIdRobotConfig.java`:
- `motors(...)`: every motor driving the mechanism (all get the same voltage).
- `reversed(...)`: the same directions the robot code uses.
- `encoders(...)`: motors whose encoders are plugged in (they are averaged).
- `units(name, ticksPerUnit)`: `("ticks", 1)` for flywheels; inches or degrees for lifts and arms.
- `softLimits(min, max)`: **required** for ELEVATOR and ARM. The test stops when the mechanism passes them.
- `armZeroDeg(...)`: for ARM, the angle from horizontal when the encoder reads 0.

Appendix A has the Matrix version (it reads names from `IvyGlobals`) and a generic template with lift and arm examples.

### 6.3 Gradle checks
- FTC Dashboard must be present. The Matrix robot has, in `build.dependencies.gradle`:
  ```groovy
  repositories { maven { url = 'https://maven.brott.dev/' } }
  dependencies { implementation 'com.acmerobotics.dashboard:dashboard:0.6.0' }
  ```
- **No line may contain `<version>`** or any other placeholder. Delete any KoalaLog lines:
  ```groovy
  implementation 'com.github.ori-coval.Koala-Log:KoalaLogger:<version>'                    // DELETE
  annotationProcessor 'com.github.ori-coval.Koala-Log:KoalaLoggingProcessor:<version>'     // DELETE
  ```
  Remove the `jitpack` repository block too, unless something else needs it.
- If Gradle reports duplicate classes from both `com.acmerobotics.dashboard:dashboard` and `com.acmerobotics.slothboard:dashboard`, keep only the one the team's setup uses (Slothboard if they use the Sloth plugin).

### 6.4 Build and deploy
Click **Sync Now**, then **Run ▶** to the Control Hub. To build from the command line:
```powershell
cd C:\robotics\<project>\robot
.\gradlew.bat :TeamCode:assembleDebug
```

---

## 7. Phase 1: record data on the robot

### 7.1 Before every session
- [ ] Battery **above 13.0 V** (the init screen shows it).
- [ ] No game pieces loaded. Flywheels spin freely.
- [ ] ELEVATOR / ARM: the mechanism is at its **zero position before pressing START** (encoders reset at START).
- [ ] The laptop is on the robot's Wi-Fi. FTC Dashboard open at `http://192.168.43.1:8080/dash` for live graphs.

### 7.2 Running the OpMode
Driver Station → **"SysId: Characterise"** → INIT → **d-pad up/down** to choose the mechanism → START.

| Button (HOLD) | Test | Notes |
| --- | --- | --- |
| A | quasistatic forward | voltage rises at `RAMP_VOLTS_PER_SEC` (0.5 V/s) |
| X | dynamic forward | sudden `STEP_VOLTS` (6 V) |
| B | quasistatic reverse | not for FLYWHEEL (unless `allowReverse(true)`) |
| Y | dynamic reverse | not for FLYWHEEL |

**Releasing the button always stops the motors** (dead-man). One hold = one CSV file. For FLYWHEEL, logging continues 3 s after release to record the coast-down (that part isn't used in the fit). Ramp rate, step voltage, coast time and current logging can be changed live in FTC Dashboard → Config → `SysIdOpMode`.

### 7.3 How many runs
| Type | Runs |
| --- | --- |
| FLYWHEEL | 3x **A** held until the screen shows ~10 V (~20 s) · 3x **X** held ~3 s |
| ELEVATOR | 3x **A** (up) and 3x **B** (down; drive up first), 3x **X**, 3x **Y**. The soft limits end each run. Test empty and holding a game element. |
| ARM | same as ELEVATOR, within the arm's safe range |

### 7.4 Where the files go
`/sdcard/FIRST/sysid/<mechanism>_<test>_<yyyyMMdd_HHmmss>.csv`, made up of `# key=value` metadata lines, a header, then one row per loop:
`t, dt, volts_cmd, volts_applied, battery, power, position, velocity, vel_<encoder>..., amps_<motor>...`

---

## 8. Phase 1: pull logs and fit (laptop)

```powershell
cd C:\robotics\<project>\sim
.\.venv\Scripts\Activate.ps1
.\tools\pull_logs.ps1                       # or: .\tools\pull_logs.ps1 -Name new-belt
python sysid\fit_sysid.py "logs\2026-12-18\shooter_*.csv"
```
- **Keep the quotes around the pattern.** PowerShell doesn't expand `*` for Python; the script expands it itself.
- Fit **one mechanism at a time**. The script refuses mixed files.
- After checking the files, clear them off the robot: `adb shell rm /sdcard/FIRST/sysid/*.csv`

### 8.1 Output
- Printed: **kS, kV, kA** (+ **kG** for ELEVATOR, **kCos** for ARM) in **volts** and in **FTC power units (÷ 12 V)**. Also the max velocity at 12 V and the time constant kA/kV.
- `sysid\results\<mechanism>.json`: all constants plus fit statistics.
- `sysid\results\<mechanism>.png`: measured velocity against the model replaying the same voltage, for every run.

### 8.2 Is the data good?
- **Simulated-velocity error under 5% of max speed** is good. Above 5% usually means binding, slack belts or string, or a loose encoder cable. Fix it mechanically and re-record.
- **"Fit failed" or a negative kV/kA:** an encoder is probably reading backwards. Set `encodersReversed(true)` for it.
- **Matrix shooter:** compare the *power* column with `SHOOTER_kS = 0.05` and `SHOOTER_kV = 0.000313` (same units). kA is new. The current controller has no acceleration term.

### 8.3 Commit the data
```powershell
cd C:\robotics\<project>
git add sim\logs sim\sysid\results
git commit -m "SysId: shooter logs and fit, <date>"
git push
```

---

## 9. Next phases (not built yet)

**Phase 2: code generator** (`sim\codegen\`). Reads `results\<mechanism>.json` and writes into `robot\...\teamcode\`:
- FLYWHEEL: `ShooterConstants.java` with fitted kS/kV/kA, plus an acceleration-limited target ramp so kA feedforward speeds up spin-up and recovery after each shot. Keep the voltage compensation.
- ELEVATOR / ARM: `<Mech>Constants.java` + `Profiled<Mech>.java`, an S-curve profile plus feedforward `u = (12/Vbatt)(kS·sign(v) + kV·v + kA·a + kG or kCos·cosθ) + kP·e + kD·ė`, with soft limits.
- Validate on the robot: overshoot under 2% of travel, settling under 150 ms after the profile ends.

**Phase 3: CAD to Isaac Sim** (cloud). Simplify the CAD to one part per moving link, using only revolute and prismatic joints. Import with the Isaac Sim Onshape importer or the Onshape Labs SimReady Publisher (URDF as a fallback). Model each joint as an Isaac Lab DC motor actuator. For mecanum drive, start with a force-based model, not roller contact.

**Phase 4: calibrate.** Replay the Phase 1 tests in the sim and fit friction, damping, armature and battery resistance until the sim matches within 5%. Use an ActuatorNet only if needed.

**Phase 5: optimise.** Isaac Lab with many parallel copies, randomised battery voltage and friction, searching max velocity, acceleration, jerk, kP and kD. The score uses the worst copy. The output is plain constants, not a neural network.

**Phase 6: live.** FTC Dashboard and AdvantageScope for the robot. The sim mirrors the robot during **practice only**: never control the robot through it, and don't run it at competitions.

**For a new robot later:** copy the `sysid` package, edit only `SysIdRobotConfig.java`, and reuse `sim\` unchanged. Every CSV records its own mechanism type and units.

---

## 10. Troubleshooting (things already hit once)

| Symptom | Cause | Fix |
| --- | --- | --- |
| PowerShell install "stuck"; window title starts with **"Select"** | Clicking inside the console enters selection mode, which pauses the program | Press **Esc**. Don't click inside running consoles. |
| Chocolatey output (`vcredist140`...) during installs | Some installers (for example Node.js "tools for native modules") pull in Chocolatey | Harmless. Let it finish. |
| `.gitignore` ignored | Created with `echo` in PowerShell 5.1 (UTF-16) | Recreate with `Set-Content -Encoding ascii` or an editor |
| `git push` → `error: 400` | A placeholder like `<your-username>` left in the URL | `git remote set-url origin <real url>` |
| `pull_logs.ps1 cannot be loaded` | Script downloaded from a browser is blocked | `Unblock-File <path>`, plus `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned` once |
| Gradle can't resolve `...:<version>` | Placeholder left in `build.gradle` | Delete the line or set a real version |
| `fit_sysid.py`: "No usable CSV files" | Wrong path, or the pattern wasn't quoted | `python sysid\fit_sysid.py "logs\<date>\shooter_*.csv"` |
| `LF will be replaced by CRLF` warning | Git line-ending conversion on Windows | Harmless |
| `adb devices` empty | Not on the robot Wi-Fi | Join the Control Hub Wi-Fi, then `adb connect 192.168.43.1:5555` |

---

## 11. Final checklist

- [ ] Laptop tools installed (Section 4)
- [ ] New project created, with no `.git` from the original robot repo (Section 5.2)
- [ ] `.gitignore`, `requirements.txt`, Python `.venv` working (Sections 5.3–5.5)
- [ ] Pushed to a **new private** GitHub repo (Section 5.6)
- [ ] `sysid` package added, `SysIdRobotConfig` matches the robot (Section 6)
- [ ] Gradle: Dashboard present, no placeholders, build succeeds (Section 6.3)
- [ ] Recorded runs for each mechanism (Section 7)
- [ ] Fit error under 5%; results committed (Section 8)

---

# Appendix A: robot code (`robot/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/sysid/`)

Compiled at the Java 8 language level against stand-ins for the FTC SDK classes used. Android API 25 safe (no `String.join` and similar).

## A.1 `SysIdOpMode.java`

```java
package org.firstinspires.ftc.teamcode.sysid;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.io.IOException;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/*
 * SYSID: CHARACTERISE - records the data the laptop needs to fit kS, kV, kA (+ kG / kCos).
 *
 * INIT:   dpad up/down picks the mechanism (list in SysIdRobotConfig). ELEVATOR / ARM: start
 *         the OpMode with the mechanism at its zero position - encoders are reset at START.
 * RUN:    HOLD a button to run a test. RELEASE = motors stop (dead-man). One hold = one file.
 *           A  quasistatic forward   (voltage ramps up slowly: RAMP_VOLTS_PER_SEC)
 *           X  dynamic forward       (sudden STEP_VOLTS)
 *           B  quasistatic reverse   (not for FLYWHEEL unless allowReverse(true))
 *           Y  dynamic reverse
 *         FLYWHEEL: after release, logging continues COAST_LOG_SECONDS while it coasts down.
 *
 * Recommended runs per mechanism (full battery, > 13.0 V):
 *   FLYWHEEL  3x A held until the voltage reaches ~10 V, 3x X held ~3 s
 *   ELEVATOR  3x A and 3x B (lift travels up / down), 3x X and 3x Y - soft limits stop each run
 *   ARM       same as ELEVATOR
 *
 * Live graphs: FTC Dashboard (http://192.168.43.1:8080/dash) shows volts, velocity, position.
 * Tunables live in Dashboard under "SysIdOpMode".
 */
@Config
@TeleOp(name = "SysId: Characterise", group = "SysId")
public class SysIdOpMode extends LinearOpMode {

    public static double RAMP_VOLTS_PER_SEC = 0.5;
    public static double STEP_VOLTS = 6.0;
    public static double COAST_LOG_SECONDS = 3.0;
    public static boolean LOG_CURRENT = true;      // current reads slow the loop slightly

    private enum Test {
        QUASISTATIC_FORWARD("quasistatic-forward", 1, true),
        QUASISTATIC_REVERSE("quasistatic-reverse", -1, true),
        DYNAMIC_FORWARD("dynamic-forward", 1, false),
        DYNAMIC_REVERSE("dynamic-reverse", -1, false);

        final String label;
        final int sign;
        final boolean ramp;

        Test(String label, int sign, boolean ramp) {
            this.label = label;
            this.sign = sign;
            this.ramp = ramp;
        }
    }

    private List<LynxModule> hubs;
    private VoltageSensor battery;
    private SysIdMechanism mech;
    private DcMotorEx[] motors;
    private DcMotorEx[] encoders;
    private int filesSaved = 0;
    private String lastMessage = "No runs yet";

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        battery = hardwareMap.voltageSensor.iterator().next();

        SysIdMechanism[] mechs = SysIdRobotConfig.mechanisms();
        int index = 0;
        boolean lastUp = false;
        boolean lastDown = false;

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_up && !lastUp) index = (index + mechs.length - 1) % mechs.length;
            if (gamepad1.dpad_down && !lastDown) index = (index + 1) % mechs.length;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            telemetry.addLine("Pick a mechanism (dpad up/down), then START");
            for (int i = 0; i < mechs.length; i++) {
                String problem = mechs[i].problem();
                telemetry.addLine((i == index ? "> " : "  ") + mechs[i].name + "  [" + mechs[i].type + "]"
                        + (problem != null ? "  CONFIG ERROR: " + problem : ""));
            }
            if (mechs[index].type == SysIdMechanism.Type.ELEVATOR || mechs[index].type == SysIdMechanism.Type.ARM) {
                telemetry.addLine("Mechanism must be at its ZERO position now - encoders reset at START");
            }
            telemetry.addData("Battery", "%.2f V (want > 13.0 V)", battery.getVoltage());
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;

        mech = mechs[index];
        String problem = mech.problem();
        if (problem != null) {
            telemetry.addLine("CONFIG ERROR: " + problem);
            telemetry.addLine("Fix SysIdRobotConfig and redeploy.");
            telemetry.update();
            while (opModeIsActive()) sleep(50);
            return;
        }
        setUpMotors();

        try {
            while (opModeIsActive()) {
                Test test = heldTest();
                if (test != null) {
                    runTest(test);
                } else {
                    showIdle();
                }
            }
        } finally {
            setVolts(0, battery.getVoltage());
        }
    }

    // ------------------------------------------------------------------ setup

    private void setUpMotors() {
        motors = new DcMotorEx[mech.motorNames.length];
        for (int i = 0; i < motors.length; i++) {
            DcMotorEx m = hardwareMap.get(DcMotorEx.class, mech.motorNames[i]);
            m.setDirection(mech.reversed[i] ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // raw power; encoder is still read
            m.setZeroPowerBehavior(mech.type == SysIdMechanism.Type.FLYWHEEL
                    ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
            m.setPower(0);
            motors[i] = m;
        }
        encoders = new DcMotorEx[mech.encoderNames.length];
        for (int i = 0; i < encoders.length; i++) {
            encoders[i] = hardwareMap.get(DcMotorEx.class, mech.encoderNames[i]);
        }
    }

    // ------------------------------------------------------------------ tests

    private Test heldTest() {
        if (gamepad1.a) return Test.QUASISTATIC_FORWARD;
        if (gamepad1.x) return Test.DYNAMIC_FORWARD;
        if (mech.allowReverse && gamepad1.b) return Test.QUASISTATIC_REVERSE;
        if (mech.allowReverse && gamepad1.y) return Test.DYNAMIC_REVERSE;
        return null;
    }

    private boolean stillHeld(Test test) {
        switch (test) {
            case QUASISTATIC_FORWARD: return gamepad1.a;
            case DYNAMIC_FORWARD: return gamepad1.x;
            case QUASISTATIC_REVERSE: return gamepad1.b;
            case DYNAMIC_REVERSE: return gamepad1.y;
            default: return false;
        }
    }

    private void runTest(Test test) {
        String[] columns = columns();
        Map<String, String> meta = new LinkedHashMap<>();
        meta.put("mechanism", mech.name);
        meta.put("type", mech.type.name());
        meta.put("test", test.label);
        meta.put("unit", mech.unit);
        meta.put("ticks_per_unit", Double.toString(mech.ticksPerUnit));
        meta.put("arm_zero_deg", Double.toString(mech.armZeroDeg));
        meta.put("ramp_volts_per_sec", Double.toString(RAMP_VOLTS_PER_SEC));
        meta.put("step_volts", Double.toString(STEP_VOLTS));
        meta.put("motors", join(mech.motorNames));

        SysIdLogger log;
        try {
            log = new SysIdLogger(mech.name, test.label, meta, columns);
        } catch (IOException e) {
            lastMessage = "Could not open log file: " + e.getMessage();
            waitForRelease(test);
            return;
        }

        ElapsedTime clock = new ElapsedTime();
        double lastT = 0;
        double[] row = new double[columns.length];
        String endReason = "button released";

        try {
            // ---- driven phase: while the button is held ----
            while (opModeIsActive() && stillHeld(test)) {
                Sample s = read();
                double t = clock.seconds();

                double volts = test.ramp ? test.sign * RAMP_VOLTS_PER_SEC * t : test.sign * STEP_VOLTS;
                volts = Range.clip(volts, -mech.maxVolts, mech.maxVolts);
                if (pastSoftLimit(s.position, volts)) {
                    volts = 0;
                    endReason = "soft limit reached";
                }
                double power = setVolts(volts, s.battery);

                fillRow(row, t, t - lastT, volts, power, s);
                log.row(row);
                lastT = t;
                showRunning(test, t, volts, s);

                if (endReason.equals("soft limit reached")) break;
            }
            setVolts(0, battery.getVoltage());

            // ---- coast phase (FLYWHEEL only): motors off, keep logging ----
            if (mech.type == SysIdMechanism.Type.FLYWHEEL) {
                double coastStart = clock.seconds();
                while (opModeIsActive() && clock.seconds() - coastStart < COAST_LOG_SECONDS) {
                    Sample s = read();
                    double t = clock.seconds();
                    fillRow(row, t, t - lastT, 0, 0, s);
                    log.row(row);
                    lastT = t;
                    showRunning(test, t, 0, s);
                }
            }
        } catch (IOException e) {
            endReason = "write error: " + e.getMessage();
        } finally {
            setVolts(0, battery.getVoltage());
            try {
                log.close();
                filesSaved++;
                lastMessage = String.format(Locale.US, "Saved %s (%s, %.1f s)",
                        log.file.getName(), endReason, lastT);
            } catch (IOException e) {
                lastMessage = "Could not close log file: " + e.getMessage();
            }
        }
        waitForRelease(test);
    }

    private boolean pastSoftLimit(double position, double volts) {
        return (volts > 0 && position >= mech.maxPosition) || (volts < 0 && position <= mech.minPosition);
    }

    private void waitForRelease(Test test) {
        while (opModeIsActive() && stillHeld(test)) {
            showIdle();
        }
    }

    // ------------------------------------------------------------------ hardware

    private static class Sample {
        double battery;
        double position;
        double velocity;
        double[] encVelocity;
        double[] current;
    }

    private Sample read() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        Sample s = new Sample();
        s.battery = battery.getVoltage();
        s.encVelocity = new double[encoders.length];
        double posSum = 0;
        double velSum = 0;
        for (int i = 0; i < encoders.length; i++) {
            double sign = mech.encoderReversed[i] ? -1 : 1;
            double pos = sign * encoders[i].getCurrentPosition() / mech.ticksPerUnit;
            double vel = sign * encoders[i].getVelocity() / mech.ticksPerUnit;
            s.encVelocity[i] = vel;
            posSum += pos;
            velSum += vel;
        }
        s.position = posSum / encoders.length;
        s.velocity = velSum / encoders.length;
        s.current = new double[LOG_CURRENT ? motors.length : 0];
        for (int i = 0; i < s.current.length; i++) {
            s.current[i] = motors[i].getCurrent(CurrentUnit.AMPS);
        }
        return s;
    }

    /** Commands a voltage, compensated for the battery. Returns the power actually sent. */
    private double setVolts(double volts, double batteryVolts) {
        double power = batteryVolts > 6.0 ? Range.clip(volts / batteryVolts, -1, 1) : 0;
        if (motors != null) {
            for (DcMotorEx m : motors) m.setPower(power);
        }
        return power;
    }

    // ------------------------------------------------------------------ logging

    private String[] columns() {
        int n = 8 + encoders.length + (LOG_CURRENT ? motors.length : 0);
        String[] c = new String[n];
        int k = 0;
        c[k++] = "t";
        c[k++] = "dt";
        c[k++] = "volts_cmd";
        c[k++] = "volts_applied";
        c[k++] = "battery";
        c[k++] = "power";
        c[k++] = "position";
        c[k++] = "velocity";
        for (String e : mech.encoderNames) c[k++] = "vel_" + e;
        if (LOG_CURRENT) for (String m : mech.motorNames) c[k++] = "amps_" + m;
        return c;
    }

    private void fillRow(double[] row, double t, double dt, double volts, double power, Sample s) {
        int k = 0;
        row[k++] = t;
        row[k++] = dt;
        row[k++] = volts;
        row[k++] = power * s.battery;   // what the motor actually got (after clipping)
        row[k++] = s.battery;
        row[k++] = power;
        row[k++] = s.position;
        row[k++] = s.velocity;
        for (double v : s.encVelocity) row[k++] = v;
        for (int i = 0; i < s.current.length && k < row.length; i++) row[k++] = s.current[i];
    }

    // ------------------------------------------------------------------ telemetry

    private void showRunning(Test test, double t, double volts, Sample s) {
        telemetry.addData("Test", test.label);
        telemetry.addData("Time (s)", "%.2f", t);
        telemetry.addData("volts", volts);
        telemetry.addData("battery", s.battery);
        telemetry.addData("position", s.position);
        telemetry.addData("velocity", s.velocity);
        telemetry.update();
    }

    private void showIdle() {
        Sample s = read();
        telemetry.addData("Mechanism", "%s [%s]", mech.name, mech.type);
        telemetry.addLine("HOLD  A: quasistatic fwd   X: dynamic fwd"
                + (mech.allowReverse ? "   B: quasistatic rev   Y: dynamic rev" : ""));
        telemetry.addLine("RELEASE stops the motors.");
        telemetry.addData("Battery", "%.2f V", s.battery);
        telemetry.addData("Position (" + mech.unit + ")", "%.1f", s.position);
        telemetry.addData("Velocity (" + mech.unit + "/s)", "%.1f", s.velocity);
        telemetry.addData("Files saved", filesSaved);
        telemetry.addData("Last", lastMessage);
        telemetry.update();
    }

    private static String join(String[] parts) {
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < parts.length; i++) {
            if (i > 0) b.append('+');
            b.append(parts[i]);
        }
        return b.toString();
    }
}
```

## A.2 `SysIdMechanism.java`

```java
package org.firstinspires.ftc.teamcode.sysid;

/*
 * One mechanism to characterise. Describe each mechanism once in SysIdRobotConfig:
 *
 *   SysIdMechanism.flywheel("shooter")
 *       .motors("shooter1", "shooter2")
 *       .reversed(false, false)
 *       .encoders("shooter1", "shooter2")
 *
 * Types:
 *   FLYWHEEL  spins freely (shooter, roller). Forward tests only by default; coast-down is logged.
 *   ELEVATOR  linear lift against gravity. Fits kG (constant). Needs soft limits.
 *   ARM       pivoting arm. Fits kCos. Units must be degrees, armZeroDeg = angle at encoder 0.
 *   SIMPLE    anything else with no gravity term (turntable, horizontal slide).
 *
 * Units: positions are logged as ticks / ticksPerUnit. Leave units("ticks", 1) to log raw ticks.
 */
public class SysIdMechanism {

    public enum Type { FLYWHEEL, ELEVATOR, ARM, SIMPLE }

    public final String name;
    public final Type type;

    String[] motorNames = new String[0];
    boolean[] reversed = new boolean[0];
    String[] encoderNames = new String[0];
    boolean[] encoderReversed = new boolean[0];
    String unit = "ticks";
    double ticksPerUnit = 1.0;
    double minPosition = Double.NEGATIVE_INFINITY;
    double maxPosition = Double.POSITIVE_INFINITY;
    double armZeroDeg = 0.0;
    double maxVolts = 12.0;
    boolean allowReverse = true;

    private SysIdMechanism(String name, Type type) {
        this.name = name;
        this.type = type;
    }

    public static SysIdMechanism flywheel(String name) {
        SysIdMechanism m = new SysIdMechanism(name, Type.FLYWHEEL);
        m.allowReverse = false;
        return m;
    }

    public static SysIdMechanism elevator(String name) { return new SysIdMechanism(name, Type.ELEVATOR); }

    public static SysIdMechanism arm(String name) { return new SysIdMechanism(name, Type.ARM); }

    public static SysIdMechanism simple(String name) { return new SysIdMechanism(name, Type.SIMPLE); }

    /** Hardware-map names of every motor that drives this mechanism (all get the same voltage). */
    public SysIdMechanism motors(String... names) {
        motorNames = names;
        reversed = new boolean[names.length];
        return this;
    }

    /** One value per motor, in the same order as motors(). true = Direction.REVERSE. */
    public SysIdMechanism reversed(boolean... values) {
        reversed = values;
        return this;
    }

    /** Motors whose encoders are read; position and velocity are their average. */
    public SysIdMechanism encoders(String... names) {
        encoderNames = names;
        encoderReversed = new boolean[names.length];
        return this;
    }

    /** Flip an encoder's sign if it reads negative while the mechanism moves forward. */
    public SysIdMechanism encodersReversed(boolean... values) {
        encoderReversed = values;
        return this;
    }

    /** e.g. units("in", 384.5 / (Math.PI * 1.5)) for a 1.5 in spool on a 435 rpm motor. */
    public SysIdMechanism units(String unitName, double ticksPerUnitValue) {
        unit = unitName;
        ticksPerUnit = ticksPerUnitValue;
        return this;
    }

    /** Tests stop when position passes these (in units). Required for ELEVATOR and ARM. */
    public SysIdMechanism softLimits(double min, double max) {
        minPosition = min;
        maxPosition = max;
        return this;
    }

    /** ARM only: angle from horizontal (degrees) when the encoder reads 0. */
    public SysIdMechanism armZeroDeg(double degrees) {
        armZeroDeg = degrees;
        return this;
    }

    /** No test ever commands more than this many volts. */
    public SysIdMechanism maxVolts(double volts) {
        maxVolts = volts;
        return this;
    }

    /** FLYWHEEL defaults to forward-only; set true to also allow reverse tests. */
    public SysIdMechanism allowReverse(boolean allow) {
        allowReverse = allow;
        return this;
    }

    /** Returns null if the config is usable, otherwise what is wrong. */
    String problem() {
        if (motorNames.length == 0) return name + ": no motors() given";
        if (reversed.length != motorNames.length) return name + ": reversed() needs one value per motor";
        if (encoderNames.length == 0) return name + ": no encoders() given";
        if (encoderReversed.length != encoderNames.length) return name + ": encodersReversed() needs one value per encoder";
        if (ticksPerUnit <= 0) return name + ": ticksPerUnit must be > 0";
        if ((type == Type.ELEVATOR || type == Type.ARM)
                && (Double.isInfinite(minPosition) || Double.isInfinite(maxPosition))) {
            return name + ": " + type + " needs softLimits()";
        }
        return null;
    }
}
```

## A.3 `SysIdLogger.java`

```java
package org.firstinspires.ftc.teamcode.sysid;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.Closeable;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.Map;

/*
 * Writes one test run to /sdcard/FIRST/sysid/<mechanism>_<test>_<date>_<time>.csv
 *
 *   # key=value          metadata lines (mechanism, type, units, test, ...)
 *   t,dt,volts_cmd,...   column header
 *   0.000,0.000,...      one row per loop
 *
 * Pull the files to the laptop with ftc-sim/tools/pull_logs.ps1.
 */
public class SysIdLogger implements Closeable {

    public static final File DIR = new File(AppUtil.ROOT_FOLDER, "sysid");

    public final File file;
    private final BufferedWriter out;
    private final StringBuilder line = new StringBuilder(256);

    public SysIdLogger(String mechanism, String test, Map<String, String> meta, String[] columns)
            throws IOException {
        //noinspection ResultOfMethodCallIgnored
        DIR.mkdirs();
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        file = new File(DIR, mechanism + "_" + test + "_" + stamp + ".csv");
        out = new BufferedWriter(new FileWriter(file), 1 << 16);

        for (Map.Entry<String, String> entry : meta.entrySet()) {
            out.write("# " + entry.getKey() + "=" + entry.getValue());
            out.newLine();
        }
        line.setLength(0);
        for (int i = 0; i < columns.length; i++) {
            if (i > 0) line.append(',');
            line.append(columns[i]);
        }
        out.write(line.toString());
        out.newLine();
    }

    /** One row; values must be in the same order as the columns. */
    public void row(double... values) throws IOException {
        line.setLength(0);
        for (int i = 0; i < values.length; i++) {
            if (i > 0) line.append(',');
            line.append(values[i]);   // Double.toString: always '.' decimal, never locale commas
        }
        out.write(line.toString());
        out.newLine();
    }

    @Override
    public void close() throws IOException {
        out.flush();
        out.close();
    }
}
```

## A.4 `SysIdRobotConfig.java`: generic template (new robots)

Start here for any new robot. Replace the shooter example with the robot's real mechanisms.

```java
package org.firstinspires.ftc.teamcode.sysid;

/*
 * THE ONLY FILE TO CHANGE FOR A NEW ROBOT.
 * List every motor-driven mechanism with an encoder that you want to characterise.
 * The SysId OpMode shows this list on the Driver Station (dpad up/down to choose).
 *
 * Use the SAME hardware-map names and motor directions as the robot's real code.
 * Do NOT list: the drivetrain if Pedro Pathing / Road Runner tunes it, open-loop motors
 * with no encoder, or servos.
 *
 * goBILDA Yellow Jacket ticks per output revolution: 6000 rpm 28 | 1150 rpm 145.1 |
 *   435 rpm 384.5 | 312 rpm 537.7 | 223 rpm 751.8 | 117 rpm 1425.1 | 60 rpm 2786.2
 * REV HD Hex (no gearbox) 28 | REV Core Hex 288
 */
public class SysIdRobotConfig {

    public static SysIdMechanism[] mechanisms() {
        return new SysIdMechanism[] {

                // ---- FLYWHEEL example (shooter on one belt, both encoders plugged in) ----
                SysIdMechanism.flywheel("shooter")
                        .motors("shooter1", "shooter2")
                        .reversed(false, true)
                        .encoders("shooter1", "shooter2")
                        .units("ticks", 1.0)               // ticks/s, same as typical FTC kV
                        .maxVolts(12.0),

                // ---- ELEVATOR example: START THE OPMODE WITH THE LIFT FULLY DOWN ----
                // SysIdMechanism.elevator("lift")
                //         .motors("liftLeft", "liftRight")
                //         .reversed(false, true)
                //         .encoders("liftLeft")
                //         .units("in", 384.5 / (Math.PI * 1.5))   // 435 rpm, 1.5 in spool
                //         .softLimits(0.5, 28.0),                  // inches

                // ---- ARM example: START WITH THE ARM AT ITS ZERO ANGLE ----
                // SysIdMechanism.arm("arm")
                //         .motors("arm")
                //         .reversed(false)
                //         .encoders("arm")
                //         .units("deg", 1425.1 * 3.0 / 360.0)     // 117 rpm, 3:1 external
                //         .armZeroDeg(-30)                         // 30 deg below horizontal
                //         .softLimits(-25, 120),
        };
    }
}
```

## A.5 `SysIdRobotConfig.java`: Matrix robot version

Uses the names and directions in the Matrix robot's `ivy.config.IvyGlobals`. Use this version only if that class exists.

```java
package org.firstinspires.ftc.teamcode.sysid;

import org.firstinspires.ftc.teamcode.ivy.config.IvyGlobals;

/*
 * THE ONLY FILE TO CHANGE FOR A NEW ROBOT.
 * List every motor-driven mechanism to characterise. The SysId OpMode shows this list on the
 * Driver Station (dpad up/down to choose).
 *
 * Matrix robot: the shooter is the only closed-loop motor mechanism.
 *   - Drivetrain: tuned by Pedro's own tuners, not here.
 *   - Intake motors: open-loop power only.
 *   - Turret, hood, flap, deployers: servos (no encoder to measure).
 *
 * Examples for a future robot (copy, fill in, uncomment):
 *
 *   SysIdMechanism.elevator("lift")
 *       .motors("liftLeft", "liftRight").reversed(false, true)
 *       .encoders("liftLeft")
 *       .units("in", 384.5 / (Math.PI * 1.5))     // 435 rpm goBILDA, 1.5 in spool
 *       .softLimits(0.5, 28.0),                   // inches; START THE OPMODE WITH THE LIFT DOWN
 *
 *   SysIdMechanism.arm("arm")
 *       .motors("arm").reversed(false)
 *       .encoders("arm")
 *       .units("deg", 1425.1 * 3.0 / 360.0)      // 117 rpm goBILDA, 3:1 external
 *       .armZeroDeg(-30)                          // arm hangs 30 deg below horizontal at start
 *       .softLimits(-25, 120),
 */
public class SysIdRobotConfig {

    public static SysIdMechanism[] mechanisms() {
        return new SysIdMechanism[] {
                SysIdMechanism.flywheel("shooter")
                        .motors(IvyGlobals.HW_SHOOTER1_NAME, IvyGlobals.HW_SHOOTER2_NAME)
                        .reversed(IvyGlobals.HW_SHOOTER1_REVERSED, IvyGlobals.HW_SHOOTER2_REVERSED)
                        .encoders(IvyGlobals.HW_SHOOTER1_NAME, IvyGlobals.HW_SHOOTER2_NAME)
                        .units("ticks", 1.0)          // same units as SHOOTER_kV (power per tick/s)
                        .maxVolts(12.0),
        };
    }
}
```


# Appendix B: laptop code (`sim/`)

`fit_sysid.py` was tested on synthetic flywheel and lift logs with known constants. It recovered kS, kV and kG within 2% and kA within 6%.

## B.1 `sim/sysid/fit_sysid.py`

Defaults to saving results in `sim/sysid/results/` (next to the script).

```python
"""
Fit feedforward constants from SysId logs recorded by "SysId: Characterise".

    python sysid/fit_sysid.py logs/2026-12-18/shooter_*.csv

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


def resample(run, dt):
    """Uniform time grid. Voltage is held (zero-order), velocity/position interpolated."""
    t = run["t"]
    grid = np.arange(t[0], t[-1], dt)
    idx = np.clip(np.searchsorted(t, grid, side="right") - 1, 0, len(t) - 1)
    return {
        "t": grid,
        "velocity": np.interp(grid, t, run["velocity"]),
        "position": np.interp(grid, t, run["position"]),
        "volts_applied": run["volts_applied"][idx],
        "volts_cmd": run["volts_cmd"][idx],
    }


def gravity_column(mtype, position, arm_zero_deg):
    if mtype == "ELEVATOR":
        return np.ones_like(position), "kG"
    if mtype == "ARM":
        return np.cos(np.radians(arm_zero_deg + position)), "kCos"
    return None, None


def build_rows(run, dt, mtype, arm_zero_deg, vel_threshold):
    u = resample(run, dt)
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


def fit(runs, mtype, arm_zero_deg, vel_threshold):
    dt = float(np.median(np.concatenate([np.diff(r["t"]) for r in runs])))
    Xs, ys = [], []
    for r in runs:
        X, y = build_rows(r, dt, mtype, arm_zero_deg, vel_threshold)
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

def simulate(run, k, mtype, arm_zero_deg):
    """Re-play the logged voltage through the fitted model; returns predicted velocity."""
    t = run["t"]
    volts = run["volts_applied"]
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

    k, r2_step, n_used, dt = fit(runs, mtype, arm_zero, threshold)
    cols = list(k.keys())

    # Simulation check: replay each run's voltage through the fitted model.
    errs = []
    for r in runs:
        r["_sim"] = simulate(r, k, mtype, arm_zero)
        driven = r["volts_cmd"] != 0
        if driven.any():
            errs.append(np.sqrt(np.mean((r["_sim"][driven] - r["velocity"][driven]) ** 2)))
    sim_err_pct = 100 * float(np.mean(errs)) / vmax if errs else float("nan")

    # ---- report ----
    print(f"\nMechanism: {mech}  [{mtype}]   files: {len(runs)}   samples used: {n_used}   dt: {dt*1000:.1f} ms")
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
        "dt_s": dt, "velocity_threshold": threshold,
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
```

## B.2 `sim/tools/pull_logs.ps1`

Saves to `sim/logs/<date>/` (the parent of `tools/`).

```powershell
# Copies SysId logs from the Control Hub to ftc-sim\logs\<today>\
# Usage (laptop on the Control Hub Wi-Fi):   .\tools\pull_logs.ps1
#        or into a named folder:              .\tools\pull_logs.ps1 -Name shooter-new-belt
param([string]$Name = "")

$root = Split-Path -Parent $PSScriptRoot
$folder = Get-Date -Format "yyyy-MM-dd"
if ($Name -ne "") { $folder = "$folder-$Name" }
$dest = Join-Path $root "logs\$folder"

adb connect 192.168.43.1:5555 | Out-Null
$devices = adb devices | Select-String "192.168.43.1:5555\s+device"
if (-not $devices) {
    Write-Host "Control Hub not found. Connect the laptop to the robot's Wi-Fi and try again." -ForegroundColor Red
    exit 1
}

New-Item -ItemType Directory -Force -Path $dest | Out-Null
adb pull /sdcard/FIRST/sysid/. "$dest"
$count = (Get-ChildItem $dest -Filter *.csv).Count
Write-Host "$count CSV files in $dest" -ForegroundColor Green
Write-Host "Clear them off the robot after checking:  adb shell rm /sdcard/FIRST/sysid/*.csv"
```

