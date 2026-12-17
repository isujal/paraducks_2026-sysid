package org.firstinspires.ftc.teamcode.newsubsystems;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.*;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.VisionHardware;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/*
 * HIVE CAM - is our target CELL tipped UP?  (camera from VisionHardware, NOT used for aiming)
 * Ported from Sankalp Quickstart HiveCamSubsystem. NOT used anywhere yet - review before wiring it in.
 *
 * The camera itself lives in hardware/VisionHardware (only created in OpModes that need it):
 *   VisionHardware vision = new VisionHardware(hardwareMap);
 *   HiveCamSS hiveCam = new HiveCamSS(vision, HiveCamSS.RED_DOWN_TAGS);   // starts the camera
 *   ...
 *   vision.close();   // end of the OpMode
 *
 * BIOBUZZ manual 9.6 / 9.9: each HIVE is a seesaw with 2 CELLS. One CELL is raised (opening up, scoring),
 * the other lowered (bottom ~25.5 in above the tiles). Enough scoring in the raised CELL tips the HIVE.
 * On the BOTTOM face of every CELL: 4 AprilTags (36h11, 3.25 in):
 *     red  30-33 "RED SCORING"   (our RED DOWN CELL)    red  34-37 "RED AUDIENCE"  (RED UP CELL)
 *     blue 38-41 "BLUE AUDIENCE" (our BLUE DOWN CELL)   blue 42-45 "BLUE SCORING"  (BLUE UP CELL)
 *
 * The SDK's own BIOBUZZ tag database is used (default AprilTagProcessor.Builder, NO custom library):
 * the 4 tags of a CELL come back as ONE AprilTagClusterDetection (metadata.name e.g. "RED SCORING").
 *
 * Every loop (periodic): for the target CELL (cluster, or a single target tag), its height above the tiles:
 *     height = CAM_HEIGHT_IN + y * sin(CAM_PITCH_DEG) + z * cos(CAM_PITCH_DEG)
 *     (y = forward, z = up from the camera, inches - the turret's rotation does not matter)
 *     CAM_UPSIDE_DOWN: the camera's own "up" points at the floor -> up (z) and right (x) change sign.
 *   target seen AND height >= CAM_TIP_HEIGHT_IN for CAM_TIP_CONFIRM_S  ->  tipped() = true
 * Numbers: GlobalsAuto CAM_* (still Sankalp's camera mount - re-measure on V2).
 */
public class HiveCamSS extends SubsystemBase {

    public static final int[] RED_DOWN_TAGS = {30, 31, 32, 33};
    public static final int[] RED_UP_TAGS = {34, 35, 36, 37};
    public static final int[] BLUE_DOWN_TAGS = {38, 39, 40, 41};
    public static final int[] BLUE_UP_TAGS = {42, 43, 44, 45};

    private final VisionHardware vision;
    private final AprilTagProcessor tags;
    private int[] targetIds;

    // results, updated every loop (telemetry)
    public boolean targetSeen = false;           // the target CELL is in the picture now
    public double targetHeight = Double.NaN;     // its centre above the tiles (in), NaN = not seen
    public double targetRange = Double.NaN;      // camera -> it (in)
    public String targetLabel = "";
    public boolean tippedNow = false;            // this frame says tipped (before CAM_TIP_CONFIRM_S)
    private boolean tipped = false;              // confirmed
    private final ElapsedTime tipTimer = new ElapsedTime();
    private boolean tipTiming = false;
    public List<AprilTagDetection> lastDetections = new ArrayList<>();

    /** targetIds = the CELL to watch, e.g. HiveCamSS.RED_DOWN_TAGS. Starts the camera if it isn't running. */
    public HiveCamSS(VisionHardware vision, int[] targetIds) {
        this.vision = vision;
        this.targetIds = targetIds;
        this.tags = vision.startCamera();
    }

    /** Watch another CELL. */
    public void setTarget(int[] ids) {
        targetIds = ids;
    }

    @Override
    public void periodic() {
        vision.applyCameraSettings();
        lastDetections = tags.getDetections();

        targetSeen = false;
        targetHeight = Double.NaN;
        targetRange = Double.NaN;
        targetLabel = "";
        for (AprilTagDetection d : lastDetections) {
            if (!isTarget(d) || d.ftcPose == null) continue;
            double h = heightOf(d);
            if (!targetSeen || h > targetHeight) {
                targetHeight = h;
                targetRange = d.ftcPose.range;
                targetLabel = labelOf(d);
            }
            targetSeen = true;
        }

        tippedNow = targetSeen && targetHeight >= CAM_TIP_HEIGHT_IN;
        if (tippedNow) {
            if (!tipTiming) {
                tipTiming = true;
                tipTimer.reset();
            }
            if (tipTimer.seconds() >= CAM_TIP_CONFIRM_S) tipped = true;
        } else {
            tipTiming = false;
            tipped = false;   // live result: drops again if the tags go low / out of view
        }
    }

    /** Confirmed: our target CELL is raised (tipped up). */
    public boolean tipped() {
        return tipped;
    }

    public boolean isStreaming() {
        return vision.isStreaming();
    }

    /** Is this detection our target CELL? Cluster: by its SDK name. Single tag: by its ID. */
    public boolean isTarget(AprilTagDetection d) {
        if (d instanceof AprilTagClusterDetection) {
            String name = ((AprilTagClusterDetection) d).metadata.name;
            return name != null && name.toUpperCase(Locale.US).equals(clusterNameOf(targetIds));
        }
        int id = idOf(d);
        for (int t : targetIds) if (t == id) return true;
        return false;
    }

    /** SDK BIOBUZZ cluster name of a CELL's tag set. */
    public static String clusterNameOf(int[] ids) {
        switch (ids[0]) {
            case 30: return "RED SCORING";
            case 34: return "RED AUDIENCE";
            case 38: return "BLUE AUDIENCE";
            case 42: return "BLUE SCORING";
            default: return "?";
        }
    }

    /** Telemetry name: "RED SCORING (75%)" for a cluster, "tag 31" for a single tag. */
    public static String labelOf(AprilTagDetection d) {
        if (d instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            return String.format(Locale.US, "%s (%d%%)", c.metadata.name, c.percentClusterFound);
        }
        return "tag " + idOf(d);
    }

    /** Tag ID of a single-tag detection, -1 for anything else (clusters). */
    public static int idOf(AprilTagDetection d) {
        return d instanceof AprilTagSingleDetection ? ((AprilTagSingleDetection) d).id : -1;
    }

    /** Centre height above the tiles (in), from the camera height + tilt. */
    public static double heightOf(AprilTagDetection d) {
        double p = Math.toRadians(CAM_PITCH_DEG);
        return CAM_HEIGHT_IN + fwdOf(d) * Math.sin(p) + upOf(d) * Math.cos(p);
    }

    // ---- camera-relative position, corrected for an upside-down camera (inches / degrees) ----
    private static double flip() {
        return CAM_UPSIDE_DOWN ? -1 : 1;
    }

    public static double fwdOf(AprilTagDetection d) {
        return d.ftcPose.y;
    }

    public static double upOf(AprilTagDetection d) {
        return d.ftcPose.z * flip();
    }

    public static double rightOf(AprilTagDetection d) {
        return d.ftcPose.x * flip();
    }

    public static double elevationOf(AprilTagDetection d) {
        return d.ftcPose.elevation * flip();
    }

    public String statusText() {
        if (!targetSeen) return clusterNameOf(targetIds) + " NOT seen" + (tipped ? "" : "  -> waiting");
        return String.format(Locale.US, "%s  height %.1f in (tip >= %.1f)  range %.1f in  -> %s",
                targetLabel, targetHeight, CAM_TIP_HEIGHT_IN, targetRange,
                tipped ? "TIPPED UP" : tippedNow ? "tipped? (confirming)" : "lowered / not tipped");
    }
}
