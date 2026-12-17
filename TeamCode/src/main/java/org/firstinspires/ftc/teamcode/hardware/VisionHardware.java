package org.firstinspires.ftc.teamcode.hardware;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.*;

import android.util.Size;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.concurrent.TimeUnit;

/*
 * VISION HARDWARE - camera + Limelight, kept OUT of RobotHardware so they only exist in the
 * OpModes that need them (a running camera costs CPU and slows every loop).
 *
 *   new VisionHardware(hardwareMap)   creates NOTHING yet (cheap)
 *   startCamera()      builds the webcam + AprilTag processor + VisionPortal on first call,
 *                      later calls return the same processor (one camera, shared by every
 *                      vision subsystem, e.g. HiveCamSS now, aiming later)
 *   startLimelight()   gets the Limelight, picks LL_PIPELINE, starts polling (first call only)
 *   pauseCamera() / resumeCamera()   stop / restart streaming while not needed (saves CPU)
 *   close()            END OF EVERY OPMODE that used it - frees the camera for the next OpMode
 *
 * Not a singleton on purpose: a new one per OpMode, so a camera can never leak from the last OpMode.
 * Numbers: GlobalsAuto CAM_* / LL_*.
 */
public class VisionHardware {

    private final HardwareMap hardwareMap;

    // null until started
    public VisionPortal portal = null;
    public AprilTagProcessor aprilTags = null;
    public Limelight3A limelight = null;

    // camera controls (applied once streaming, re-applied when GlobalsAuto changes)
    private int appliedDecimation = -1, appliedExposure = -1, appliedGain = -1;
    private Boolean appliedManual = null;
    public int minExposure = 1, maxExposure = 100, minGain = 0, maxGain = 255;
    private boolean rangesRead = false;

    public VisionHardware(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
    }

    // ==================== CAMERA ====================

    /** Builds the camera + AprilTag processor on the first call. Uses the SDK's BIOBUZZ tag database. */
    public AprilTagProcessor startCamera() {
        if (aprilTags != null) return aprilTags;

        AprilTagProcessor.Builder b = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setDrawTagID(CAM_LIVE_VIEW)
                .setDrawTagOutline(CAM_LIVE_VIEW)
                .setDrawAxes(CAM_LIVE_VIEW);
        if (CAM_FX > 0 && CAM_FY > 0) b.setLensIntrinsics(CAM_FX, CAM_FY, CAM_CX, CAM_CY);
        aprilTags = b.build();
        appliedDecimation = Math.max(1, CAM_DECIMATION);
        aprilTags.setDecimation(appliedDecimation);

        portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, CAM_WEBCAM_NAME))
                .setCameraResolution(new Size(640, 480))
                .addProcessor(aprilTags)
                .enableLiveView(CAM_LIVE_VIEW)   // Driver Hub: INIT -> 3-dot menu -> Camera Stream
                .build();
        return aprilTags;
    }

    public boolean cameraStarted() {
        return portal != null;
    }

    public boolean isStreaming() {
        return portal != null && portal.getCameraState() == VisionPortal.CameraState.STREAMING;
    }

    /** Stop streaming while the camera isn't needed (keeps it open, so resume is quick). */
    public void pauseCamera() {
        if (isStreaming()) portal.stopStreaming();
    }

    public void resumeCamera() {
        if (portal != null && portal.getCameraState() == VisionPortal.CameraState.CAMERA_DEVICE_READY) {
            portal.resumeStreaming();
            appliedManual = null;   // exposure / gain must be sent again after a restart
        }
    }

    /**
     * Decimation any time; exposure / gain only while streaming (SDK rule).
     * Cheap when nothing changed - call it every loop from the vision subsystem.
     */
    public void applyCameraSettings() {
        if (aprilTags == null) return;
        int dec = Math.max(1, CAM_DECIMATION);
        if (dec != appliedDecimation) {
            aprilTags.setDecimation(dec);
            appliedDecimation = dec;
        }
        if (!isStreaming()) return;
        ExposureControl exp = portal.getCameraControl(ExposureControl.class);
        GainControl gain = portal.getCameraControl(GainControl.class);
        if (exp == null) return;
        if (!rangesRead) {
            try {
                minExposure = (int) exp.getMinExposure(TimeUnit.MILLISECONDS) + 1;
                maxExposure = (int) exp.getMaxExposure(TimeUnit.MILLISECONDS);
                if (gain != null) {
                    minGain = gain.getMinGain();
                    maxGain = gain.getMaxGain();
                }
            } catch (Exception ignored) {
            }
            rangesRead = true;
        }
        boolean manual = CAM_EXPOSURE_MANUAL;
        if (appliedManual == null || manual != appliedManual) {
            exp.setMode(manual ? ExposureControl.Mode.Manual : ExposureControl.Mode.Auto);
            appliedManual = manual;
            appliedExposure = -1;
            appliedGain = -1;
        }
        if (!manual) return;
        int e = Range.clip(CAM_EXPOSURE_MS, minExposure, maxExposure);
        if (e != appliedExposure) {
            exp.setExposure(e, TimeUnit.MILLISECONDS);
            appliedExposure = e;
        }
        int g = Range.clip(CAM_GAIN, minGain, maxGain);
        if (gain != null && g != appliedGain) {
            gain.setGain(g);
            appliedGain = g;
        }
    }

    // ==================== LIMELIGHT ====================

    /** Gets the Limelight, selects LL_PIPELINE and starts polling, on the first call. */
    public Limelight3A startLimelight() {
        if (limelight != null) return limelight;
        limelight = hardwareMap.get(Limelight3A.class, LL_NAME);
        limelight.setPollRateHz(LL_POLL_HZ);
        limelight.pipelineSwitch(LL_PIPELINE);
        limelight.start();
        return limelight;
    }

    // ==================== END ====================

    /** Call at the end of every OpMode that started the camera or Limelight. */
    public void close() {
        if (portal != null) {
            portal.close();
            portal = null;
            aprilTags = null;
        }
        if (limelight != null) {
            limelight.stop();
            limelight = null;
        }
    }
}
