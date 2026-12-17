package org.firstinspires.ftc.teamcode.logging;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.hardware.GlobalsAuto;
import org.firstinspires.ftc.teamcode.hardware.GlobalsHive;
import org.firstinspires.ftc.teamcode.hardware.GlobalsSotm;
import org.firstinspires.ftc.teamcode.hardware.GlobalsTele;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.newsubsystems.IntakeSS;
import org.firstinspires.ftc.teamcode.newsubsystems.ShooterSS;
import org.firstinspires.ftc.teamcode.newsubsystems.SotmShooterSS;
import org.firstinspires.ftc.teamcode.newsubsystems.SotmTurretSS;
import org.firstinspires.ftc.teamcode.newsubsystems.TurretSS;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;

/*
 * ALWAYS-ON ROBOT LOGGER - one CSV per OpMode run, for the laptop fits and the whole-robot simulation.
 *
 * NOTHING TO CALL FROM OPMODES. It hooks in at four places that every OpMode already goes through:
 *   RobotHardware.init()   -> RobotLogger.begin(...)      (remembers the hardware, listens for START / STOP)
 *   RobotHardware.update() -> RobotLogger.tick()          (one row per loop, only between START and STOP)
 *   Constants.create()     -> RobotLogger.watchFollower() (pose + velocity)
 *   ShooterSS / TurretSS / IntakeSS constructors -> RobotLogger.watch(this)   (subsystem state)
 *
 * FILE: /sdcard/FIRST/robotlogs/<opmode>_<yyyyMMdd_HHmmss>.csv
 *   "# key=value" header lines (OpMode, date, alliance, enum names, every Globals value), a column
 *   header, then one row per loop. "# event t=<s> <text>" lines mark events (start, stop, GP2 marks).
 *   Empty field = not available. Pull:  adb pull /sdcard/FIRST/robotlogs <laptop folder>
 *
 * TIMING: a row is taken at the START of a loop (inside robot.update()): encoders, beams and battery
 *   are fresh for this loop; pose and all commands (powers, servo positions, subsystem states) are what
 *   the previous loop left. Encoder and beam reads come from the bulk cache (no extra hub traffic).
 *   Each tick first does the bulk read of every hub itself (column bulk_us), so the encoder / beam
 *   columns after it are plain cache reads. The rest of the loop then uses the same bulk data: this
 *   moves the bulk read into the logger, it does not add one (unless nothing else reads that hub).
 *   Motor currents are NOT in the bulk cache: one motor is read every 1/CURRENT_HZ s, round-robin
 *   (column amps_read = index of the motor read in this row, empty if none).
 *   Guard: only HARDWARE columns (motor / servo / beam reads) are guarded. One whose read takes over
 *   SLOW_MS for SLOW_STREAK loops IN A ROW (a hub round-trip every time, e.g. a servo never commanded
 *   in this OpMode) is switched off for the run, with an event line saying so. A one-off slow read
 *   (an Android pause) does nothing: the next fast read resets the count. Plain fields (t, pose,
 *   gamepads, subsystem state) are never guarded. Column log_us = the logger's own time in the previous loop, bulk_us included.
 *
 * OPERATOR MARKS (gamepad 2, free in every TeleOp): LEFT BUMPER = last shot MISSED, RIGHT BUMPER = HIT.
 *
 * SAFETY: rows are queued and written by a background thread, so the loop never waits for the SD card.
 *   Any error turns logging off for the rest of the OpMode; the OpMode keeps running normally.
 *   LOG_ENABLED = false (Dashboard -> Config -> RobotLogger) turns it off before the next START.
 */
@Config
public final class RobotLogger {

    public static boolean LOG_ENABLED = true;
    /** Motor current reads per second (total, round-robin). Each read costs ~1-2 ms of hub time. 0 = off. */
    public static double CURRENT_HZ = 10;
    public static String CURRENT_MOTORS = "shooter1,shooter2,intake,feeder";
    /** Oldest files beyond this many are deleted when a new log starts. */
    public static int KEEP_FILES = 150;
    /** Hardware-column guard: a read over SLOW_MS for SLOW_STREAK loops in a row switches that column off. */
    public static double SLOW_MS = 1.0;
    public static int SLOW_STREAK = 25;

    public static final File DIR = new File(AppUtil.ROOT_FOLDER, "robotlogs");
    private static final String[] DRIVE = {"fl", "fr", "bl", "br"};
    private static final int QUEUE_ROWS = 4096;

    // -------- set up by the hooks --------
    private static RobotHardware robot;
    private static HardwareMap hardwareMap;
    private static Follower follower;
    private static final List<Object> watched = new ArrayList<>();
    private static OpModeManagerImpl manager;
    private static Listener listener;

    // -------- one log --------
    private static volatile boolean startSeen = false;
    private static volatile boolean open = false;
    private static volatile boolean failed = false;
    private static String opModeName = "unknown";
    private static Writer writer;
    private static List<Channel> channels;
    private static long lastTickNs = 0;   // time the previous tick() took
    private static long bulkNs = 0;       // this tick's bulk read of all hubs
    private static int ampsRead = -1;     // index of the motor whose current was read this tick, -1 none
    private static Pose pose;            // this tick's snapshot
    private static Velocity velocity;
    private static long t0;
    private static long dropped = 0;

    // current round-robin
    private static DcMotorEx[] currentMotors = new DcMotorEx[0];
    private static double[] amps = new double[0];
    private static int currentNext = 0;
    private static long lastCurrentNs = 0;

    // operator marks
    private static boolean lastLb2 = false, lastRb2 = false;

    private RobotLogger() {}

    /** A numeric column. */
    private interface Num { double get(); }

    /** A column. Hardware columns have a slow-read guard (SLOW_STREAK slow reads in a row = off). */
    private static final class Channel {
        final String name;
        final Num fn;
        final boolean hardware;
        boolean off = false;
        int slowStreak = 0;
        Channel(String name, Num fn, boolean hardware) { this.name = name; this.fn = fn; this.hardware = hardware; }
    }

    // ================================================================== hooks

    /** From RobotHardware.init(). */
    public static synchronized void begin(RobotHardware r, HardwareMap hw) {
        try {
            if (open && manager == null) close("next OpMode started");   // no SDK listener: close here
            robot = r;
            hardwareMap = hw;
            if (manager == null) {
                manager = OpModeManagerImpl.getOpModeManagerOfActivity(AppUtil.getInstance().getActivity());
            }
            if (manager != null && listener == null) {
                listener = new Listener();
                manager.registerListener(listener);
            }
            if (manager != null) opModeName = manager.getActiveOpModeName();
        } catch (Throwable e) {
            // no listener: tick() then starts logging on its first call (INIT included)
            manager = null;
        }
    }

    /** From Constants.create(). */
    public static synchronized void watchFollower(Follower f) {
        follower = f;
    }

    /** From the ShooterSS / TurretSS / IntakeSS constructors. */
    public static synchronized void watch(Object subsystem) {
        if (!watched.contains(subsystem)) watched.add(subsystem);
    }

    /** Optional: a free-text event line (for example from an auto step). */
    public static void event(String text) {
        Writer w = writer;
        if (open && w != null) w.offer(new Event(seconds(), text));
    }

    /** From RobotHardware.update(): one row. */
    public static void tick() {
        if (failed || robot == null) return;
        try {
            if (!open) {
                if (!LOG_ENABLED || (manager != null && !startSeen)) return;
                openLog();
                if (!open) return;
            }
            Writer w = writer;
            if (w == null) return;
            long start = System.nanoTime();
            bulkRead();
            bulkNs = System.nanoTime() - start;
            readOneCurrent();
            pose = follower != null ? follower.pose() : null;
            velocity = follower != null ? follower.velocity() : null;
            long slowNs = (long) (SLOW_MS * 1e6);
            double[] row = new double[channels.size()];
            for (int i = 0; i < row.length; i++) {
                Channel c = channels.get(i);
                if (c.off) { row[i] = Double.NaN; continue; }
                double v;
                if (!c.hardware) {
                    try { v = c.fn.get(); } catch (Throwable e) { v = Double.NaN; }
                } else {
                    long a = System.nanoTime();
                    try { v = c.fn.get(); } catch (Throwable e) { v = Double.NaN; }
                    if (System.nanoTime() - a > slowNs) {
                        if (++c.slowStreak >= SLOW_STREAK) {
                            c.off = true;
                            w.offer(new Event(seconds(), "column " + c.name + " switched off: " + SLOW_STREAK
                                    + " slow reads in a row (hub round-trip every loop)"));
                        }
                    } else {
                        c.slowStreak = 0;
                    }
                }
                row[i] = v;
            }
            if (!w.offer(row)) dropped++;
            marks(w);
            lastTickNs = System.nanoTime() - start;
        } catch (Throwable e) {
            fail(e);
        }
    }

    // ================================================================== open / close

    private static synchronized void openLog() {
        try {
            //noinspection ResultOfMethodCallIgnored
            DIR.mkdirs();
            prune();
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            String safe = opModeName.replaceAll("[^A-Za-z0-9._-]+", "_");
            File file = new File(DIR, safe + "_" + stamp + ".csv");

            List<String> names = new ArrayList<>();
            channels = new ArrayList<>();
            List<String> header = new ArrayList<>();
            buildChannels(names, header);

            t0 = System.nanoTime();
            dropped = 0;
            writer = new Writer(file, header, names);
            writer.start();
            open = true;
            event("start " + opModeName);
        } catch (Throwable e) {
            fail(e);
        }
    }

    private static synchronized void close(String why) {
        Writer w = writer;
        if (open && w != null) {
            w.offer(new Event(seconds(), "stop (" + why + ")" + (dropped > 0 ? ", rows dropped: " + dropped : "")));
            w.finish();
        }
        open = false;
        writer = null;
        startSeen = false;
        failed = false;
        follower = null;
        watched.clear();
        lastLb2 = lastRb2 = false;
    }

    private static void fail(Throwable e) {
        failed = true;
        Writer w = writer;
        if (w != null) {
            w.offer(new Event(seconds(), "LOGGER ERROR, logging stopped: " + e));
            w.finish();
        }
        open = false;
        writer = null;
    }

    private static void prune() {
        File[] files = DIR.listFiles();
        if (files == null || files.length < KEEP_FILES) return;
        Arrays.sort(files, (a, b) -> Long.compare(a.lastModified(), b.lastModified()));
        for (int i = 0; i <= files.length - KEEP_FILES; i++) {
            //noinspection ResultOfMethodCallIgnored
            files[i].delete();
        }
    }

    private static double seconds() {
        return (System.nanoTime() - t0) * 1e-9;
    }

    /** START and STOP from the SDK (called on the event-loop thread). */
    private static final class Listener implements OpModeManagerNotifier.Notifications {
        @Override public void onOpModePreInit(OpMode opMode) { }

        @Override public void onOpModePreStart(OpMode opMode) {
            startSeen = true;
        }

        @Override public void onOpModePostStop(OpMode opMode) {
            close("OpMode stopped");
        }
    }

    // ================================================================== columns

    private static void buildChannels(List<String> names, List<String> header) {
        final RobotHardware r = robot;
        header.add("opmode=" + opModeName);
        header.add("date=" + new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date()));
        header.add("alliance=" + RobotHardware.getAlliance());
        header.add("row_timing=start of loop: sensors fresh, pose and commands from the previous loop");
        header.add("marks=gamepad2 LB = miss, RB = hit");

        add(names, "t", RobotLogger::seconds);
        add(names, "loop_ms", () -> r.loopTimeMs);
        add(names, "battery", () -> r.voltage);
        add(names, "log_us", () -> lastTickNs / 1000.0);   // logger's own time in the previous loop
        add(names, "bulk_us", () -> bulkNs / 1000.0);      // this loop's bulk read of all hubs (inside log_us)

        // ---- pose (Pedro, field frame: inches, radians; velocity in/s, rad/s) ----
        final Follower f = follower;
        if (f != null) {
            add(names, "x", () -> pose.x());
            add(names, "y", () -> pose.y());
            add(names, "h", () -> pose.heading());
            add(names, "vx", () -> velocity.vx);
            add(names, "vy", () -> velocity.vy);
            add(names, "omega", () -> velocity.omega);
            add(names, "following", () -> f.following() ? 1 : 0);
        }

        // ---- drivetrain (powers are the last command; velocities from the bulk cache) ----
        for (String n : DRIVE) {
            final DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, n);
            if (m == null) continue;
            hw(names, n + "_pow", m::getPower);
            hw(names, n + "_vel", m::getVelocity);
        }

        // ---- shooter / intake motors ----
        hw(names, "shooter1_vel", () -> r.shooter1.getVelocity());
        hw(names, "shooter2_vel", () -> r.shooter2.getVelocity());
        hw(names, "shooter1_pos", () -> r.shooter1.getCurrentPosition());
        hw(names, "shooter2_pos", () -> r.shooter2.getCurrentPosition());
        hw(names, "intake_pow", () -> r.intake.getPower());
        hw(names, "feeder_pow", () -> r.feeder.getPower());

        // ---- servos: last commanded position ----
        servo(names, "intakeDeploy", r.intakeDeploy);
        servo(names, "flowerRamp", r.flowerRamp);
        servo(names, "feedLock", r.feedLock);
        servo(names, "turret1", r.turret1);
        servo(names, "turret2", r.turret2);
        servo(names, "hood", r.hood);

        // ---- beams: 1 = blocked ----
        beam(names, "b1", r.b1_intake);
        beam(names, "b2", r.b2_intake);
        beam(names, "b3", r.b3_feeder);
        beam(names, "b4", r.b4_feeder);
        beam(names, "b5", r.b5_feedlock);

        // ---- currents (round-robin, last value read) ----
        List<DcMotorEx> cm = new ArrayList<>();
        List<String> cmNames = new ArrayList<>();
        for (String n : CURRENT_MOTORS.split(",")) {
            DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, n.trim());
            if (m != null) { cm.add(m); cmNames.add(n.trim()); }
        }
        currentMotors = cm.toArray(new DcMotorEx[0]);
        amps = new double[currentMotors.length];
        Arrays.fill(amps, Double.NaN);
        currentNext = 0;
        lastCurrentNs = 0;
        for (int i = 0; i < currentMotors.length; i++) {
            final int k = i;
            add(names, "amps_" + cmNames.get(i), () -> amps[k]);
        }
        add(names, "amps_read", () -> ampsRead < 0 ? Double.NaN : ampsRead);
        header.add("current_motors=" + cmNames + " (round-robin, " + CURRENT_HZ + " reads/s in total;"
                + " amps_read = index read in that row, the other amps columns hold their last value)");
        header.add("guard=hardware columns off after " + SLOW_STREAK + " reads in a row over " + SLOW_MS + " ms");

        // ---- gamepads (the previous loop's copy) ----
        pad(names, "g1", r.currentGamepad1);
        pad(names, "g2", r.currentGamepad2);
        header.add("gamepad_buttons=bit0 a, 1 b, 2 x, 3 y, 4 lb, 5 rb, 6 up, 7 down, 8 left, 9 right, 10 back, 11 start, 12 ls, 13 rs");

        // ---- subsystems ----
        for (Object o : watched) {
            if (o instanceof ShooterSS) shooter(names, header, (ShooterSS) o);
            if (o instanceof TurretSS) turret(names, header, (TurretSS) o);
            if (o instanceof IntakeSS) intake(names, header, (IntakeSS) o);
        }

        // ---- every Globals value, so the log says which settings produced it ----
        Class<?>[] cfg = {GlobalsTele.class, GlobalsSotm.class, GlobalsAuto.class, GlobalsHive.class, RobotLogger.class};
        for (Class<?> c : cfg) globals(header, c);
    }

    private static void shooter(List<String> names, List<String> header, final ShooterSS s) {
        add(names, "sh_state", () -> s.shooter == null ? Double.NaN : s.shooter.ordinal());
        add(names, "sh_target", () -> s.target);
        add(names, "sh_vel", () -> s.velocity);
        add(names, "sh_sentF", () -> s.sentF);
        header.add("enum sh_state=" + enumNames(ShooterSS.SHOOTER.class));
        if (s instanceof SotmShooterSS) {
            final SotmShooterSS so = (SotmShooterSS) s;
            add(names, "sh_onTarget", () -> so.onTarget);
        }
    }

    private static void turret(List<String> names, List<String> header, final TurretSS t) {
        add(names, "tu_tracking", () -> t.tracking ? 1 : 0);
        add(names, "tu_wanted_deg", () -> t.wantedDeg);
        add(names, "tu_cmd_deg", () -> t.commandedDeg);
        add(names, "tu_servo", () -> t.servoPos);
        add(names, "tu_at_limit", () -> t.atLimit ? 1 : 0);
        add(names, "tu_dist", () -> t.distance);
        add(names, "tu_nudge", () -> t.nudgeDeg);
        add(names, "tu_bad_pose", () -> t.badPose ? 1 : 0);
        if (t instanceof SotmTurretSS) {
            final SotmTurretSS so = (SotmTurretSS) t;
            add(names, "so_on", () -> so.sotm ? 1 : 0);
            add(names, "so_vx", () -> so.vx);
            add(names, "so_vy", () -> so.vy);
            add(names, "so_omega", () -> so.omega);
            add(names, "so_speed", () -> so.speed);
            add(names, "so_est_deg", () -> so.estDeg);
            add(names, "so_aim_err", () -> so.aimErrDeg);
            add(names, "so_gate", () -> so.gateOpen ? 1 : 0);
            add(names, "so_virt_x", () -> so.aim.virtualX);
            add(names, "so_virt_y", () -> so.aim.virtualY);
            add(names, "so_tof", () -> so.aim.tof);
            add(names, "so_lead_deg", () -> so.aim.leadDeg);
        }
    }

    private static void intake(List<String> names, List<String> header, final IntakeSS i) {
        add(names, "in_intake", () -> i.intake == null ? Double.NaN : i.intake.ordinal());
        add(names, "in_feeder", () -> i.feeder == null ? Double.NaN : i.feeder.ordinal());
        add(names, "in_deploy", () -> i.deploy == null ? Double.NaN : i.deploy.ordinal());
        add(names, "in_flower", () -> i.flower == null ? Double.NaN : i.flower.ordinal());
        add(names, "in_feedlock", () -> i.feedLock == null ? Double.NaN : i.feedLock.ordinal());
        header.add("enum in_intake=" + enumNames(IntakeSS.INTAKE.class));
        header.add("enum in_feeder=" + enumNames(IntakeSS.FEEDER.class));
        header.add("enum in_deploy=" + enumNames(IntakeSS.DEPLOY.class));
        header.add("enum in_flower=" + enumNames(IntakeSS.FLOWER.class));
        header.add("enum in_feedlock=" + enumNames(IntakeSS.FEEDLOCK.class));
    }

    /** A plain column (memory only): never guarded. */
    private static void add(List<String> names, String name, Num fn) {
        names.add(name);
        channels.add(new Channel(name, fn, false));
    }

    /** A hardware column (motor / servo / beam read): guarded. */
    private static void hw(List<String> names, String name, Num fn) {
        names.add(name);
        channels.add(new Channel(name, fn, true));
    }

    private static void servo(List<String> names, String name, final Servo s) {
        if (s != null) hw(names, name, s::getPosition);
    }

    private static void beam(List<String> names, String name, final DigitalChannel b) {
        if (b != null) hw(names, name, () -> b.getState() ? 0 : 1);
    }

    /** One bulk read per hub, so the hardware columns after it read the cache (MANUAL caching). */
    private static void bulkRead() {
        List<LynxModule> hubs = robot.allHubs;
        if (hubs == null) return;
        for (LynxModule h : hubs) {
            try { h.getBulkData(); } catch (Throwable ignored) { /* a hub that fails here fails its columns too */ }
        }
    }

    private static void pad(List<String> names, String p, final Gamepad g) {
        add(names, p + "_lx", () -> g.left_stick_x);
        add(names, p + "_ly", () -> g.left_stick_y);
        add(names, p + "_rx", () -> g.right_stick_x);
        add(names, p + "_ry", () -> g.right_stick_y);
        add(names, p + "_lt", () -> g.left_trigger);
        add(names, p + "_rt", () -> g.right_trigger);
        add(names, p + "_buttons", () -> buttons(g));
    }

    private static double buttons(Gamepad g) {
        boolean[] b = {g.a, g.b, g.x, g.y, g.left_bumper, g.right_bumper, g.dpad_up, g.dpad_down,
                g.dpad_left, g.dpad_right, g.back, g.start, g.left_stick_button, g.right_stick_button};
        int bits = 0;
        for (int i = 0; i < b.length; i++) if (b[i]) bits |= 1 << i;
        return bits;
    }

    private static void readOneCurrent() {
        ampsRead = -1;
        if (currentMotors.length == 0 || CURRENT_HZ <= 0) return;
        long now = System.nanoTime();
        if (now - lastCurrentNs < (long) (1e9 / CURRENT_HZ)) return;
        lastCurrentNs = now;
        int k = currentNext;
        currentNext = (currentNext + 1) % currentMotors.length;
        amps[k] = currentMotors[k].getCurrent(CurrentUnit.AMPS);
        ampsRead = k;
    }

    private static void marks(Writer w) {
        Gamepad g2 = robot.currentGamepad2;
        if (g2.left_bumper && !lastLb2) w.offer(new Event(seconds(), "mark miss"));
        if (g2.right_bumper && !lastRb2) w.offer(new Event(seconds(), "mark hit"));
        lastLb2 = g2.left_bumper;
        lastRb2 = g2.right_bumper;
    }

    private static String enumNames(Class<? extends Enum<?>> e) {
        StringBuilder b = new StringBuilder();
        Enum<?>[] values = e.getEnumConstants();
        for (int i = 0; i < values.length; i++) {
            if (i > 0) b.append(',');
            b.append(values[i].name());
        }
        return b.toString();
    }

    private static void globals(List<String> header, Class<?> c) {
        for (Field fld : c.getFields()) {
            int mod = fld.getModifiers();
            if (!Modifier.isStatic(mod) || Modifier.isFinal(mod)) continue;
            Class<?> type = fld.getType();
            if (!type.isPrimitive() && type != String.class) continue;
            try {
                header.add("cfg " + c.getSimpleName() + "." + fld.getName() + "=" + fld.get(null));
            } catch (Throwable ignored) {
                // skip unreadable fields
            }
        }
    }

    // ================================================================== background writer

    private static final class Event {
        final double t;
        final String text;
        Event(double t, String text) { this.t = t; this.text = text.replace('\n', ' '); }
    }

    private static final Object END = new Object();

    private static final class Writer extends Thread {
        private final ArrayBlockingQueue<Object> queue = new ArrayBlockingQueue<>(QUEUE_ROWS);
        private final File file;
        private final List<String> header;
        private final List<String> names;
        private final StringBuilder line = new StringBuilder(1024);

        Writer(File file, List<String> header, List<String> names) {
            super("RobotLogger");
            setDaemon(true);
            setPriority(Thread.MIN_PRIORITY);
            this.file = file;
            this.header = header;
            this.names = names;
        }

        boolean offer(Object item) {
            return queue.offer(item);
        }

        void finish() {
            // END must get in even when the queue is full: drop the oldest row to make room
            while (!queue.offer(END)) queue.poll();
        }

        @Override
        public void run() {
            try (BufferedWriter out = new BufferedWriter(new FileWriter(file), 1 << 16)) {
                for (String h : header) {
                    out.write("# ");
                    out.write(h.replace('\n', ' '));
                    out.newLine();
                }
                line.setLength(0);
                for (int i = 0; i < names.size(); i++) {
                    if (i > 0) line.append(',');
                    line.append(names.get(i));
                }
                out.write(line.toString());
                out.newLine();

                long lastFlush = System.nanoTime();
                while (true) {
                    Object item = queue.poll(500, TimeUnit.MILLISECONDS);
                    if (item == END) break;
                    if (item instanceof double[]) {
                        writeRow(out, (double[]) item);
                    } else if (item instanceof Event) {
                        Event e = (Event) item;
                        out.write(String.format(Locale.US, "# event t=%.3f %s", e.t, e.text));
                        out.newLine();
                    }
                    if (System.nanoTime() - lastFlush > 2_000_000_000L) {   // at most 2 s lost on power-off
                        out.flush();
                        lastFlush = System.nanoTime();
                    }
                }
                out.flush();
            } catch (IOException | InterruptedException e) {
                failed = true;
            }
        }

        private void writeRow(BufferedWriter out, double[] row) throws IOException {
            line.setLength(0);
            for (int i = 0; i < row.length; i++) {
                if (i > 0) line.append(',');
                fmt(line, row[i]);
            }
            out.write(line.toString());
            out.newLine();
        }
    }

    /** Up to 4 decimals, trailing zeros trimmed, '.' always; NaN / infinite = empty field. */
    static void fmt(StringBuilder b, double v) {
        if (Double.isNaN(v) || Double.isInfinite(v)) return;
        if (Math.abs(v) >= 1e12) { b.append(v); return; }
        long scaled = Math.round(v * 10000.0);
        if (scaled < 0) { b.append('-'); scaled = -scaled; }
        long whole = scaled / 10000;
        long frac = scaled % 10000;
        b.append(whole);
        if (frac != 0) {
            b.append('.');
            String f = Long.toString(frac + 10000).substring(1);   // zero-padded to 4 digits
            int end = 4;
            while (end > 0 && f.charAt(end - 1) == '0') end--;
            b.append(f, 0, end);
        }
    }
}
