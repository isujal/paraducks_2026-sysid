package org.firstinspires.ftc.teamcode.opmodes.auto.paths.red;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/*
 * RED - preload to garden, shoot, flower pickup, shoot again (2 tips), park.
 * From the Pedro v3 visualizer export (Paraducks, 2026-12-16), original kept at the bottom.
 * Numbers are exactly as exported (including y / x = 5.75 against a wall, which presses
 * the 11.89 in wide robot 0.19 in into it - kept on purpose).
 *
 * Order: preloadToGarden -> gardenToShoot -> shootToFlower -> flowerToShoot -> shootToPark
 * Start the follower at START.
 *
 * Heading in degrees, 0 = +x, counter-clockwise positive. Linear heading takes the shortest turn
 * (Pedro Interpolator.linear uses the signed smallest difference); no turn here is exactly 180 deg.
 */
public class paraducks_red_up_2_tip_park_backup {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses
//    public static final Pose START  = DEG.of( 37.75,   5.75, 180);
    public static final Pose START        = DEG.of( 31.75,   5.75, 180);

    public static final Pose GARDEN = DEG.of(  8.75,   5.75, 180);
    public static final Pose SHOOT  = DEG.of( 46.75, 124.75,  90);
    public static final Pose FLOWER = DEG.of( 46.75, 129.75,  90);
    public static final Pose PARK   = DEG.of( 11.75, 120.75,   0);

    // Bezier control points (heading not used)
    public static final Pose SHOOT_CONTROL_1 = DEG.of( 34.75,  22.75, 0);   // garden -> shoot
    public static final Pose SHOOT_CONTROL_2 = DEG.of( 10.75,  94.75, 0);   // garden -> shoot
    public static final Pose PARK_CONTROL    = DEG.of( 35.75, 118.75, 0);   // shoot -> park

    // 1. start -> garden, holding the start heading
    public static Path preloadToGarden() {
        return Paths.line(START, GARDEN).linear(START, GARDEN);
    }

    // 2. garden -> shoot: hold the garden heading for 10 %, turn to the shoot heading by 20 %, then hold
    public static Path gardenToShoot() {
        return Paths.curve(GARDEN, SHOOT_CONTROL_1, SHOOT_CONTROL_2, SHOOT).heading(Interpolator.piecewise()
                .until(0.1, Interpolator.constant(Math.toRadians(180)))
                .until(0.2, Interpolator.linear(Math.toRadians(180), Math.toRadians(90)))
                .until(1, Interpolator.constant(Math.toRadians(90))));
    }

    // 3. shoot -> flower, holding the shoot heading
    public static Path shootToFlower() {
        return Paths.line(SHOOT, FLOWER).linear(SHOOT, FLOWER);
    }

    // 4. flower -> shoot, backing up (reverse tangent = the shoot heading)
    public static Path flowerToShoot() {
        return Paths.line(FLOWER, SHOOT).reverseTangent();
    }

    // 5. shoot -> park, turning to the park heading
    public static Path shootToPark() {
        return Paths.curve(SHOOT, PARK_CONTROL, PARK).linear(SHOOT, PARK);
    }

}

/* ===== Original visualizer export (2026-12-16, re-shared with this class name), kept for reference =====

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

public class paraducks_red_up_2_tip_park_backup {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(37.75, 5.75, 180);
    private final Pose preloadtoGarden = poseFactory.of(8.75, 5.75, 180);
    private final Pose gardentoShoot = poseFactory.of(46.75, 124.75, 90);
    private final Pose gardentoShootControl1 = poseFactory.of(34.75, 22.75, 0);
    private final Pose gardentoShootControl2 = poseFactory.of(10.75, 94.75, 0);
    private final Pose gardentoShootSegment1Start = poseFactory.of(46.75, 124.75, 180);
    private final Pose gardentoShootSegment1End = poseFactory.of(46.75, 124.75, 180);
    private final Pose gardentoShootSegment2Start = poseFactory.of(46.75, 124.75, 180);
    private final Pose gardentoShootSegment2End = poseFactory.of(46.75, 124.75, 90);
    private final Pose gardentoShootSegment3Start = poseFactory.of(46.75, 124.75, 90);
    private final Pose gardentoShootSegment3End = poseFactory.of(46.75, 124.75, 90);
    private final Pose shoottoFlowerStart = poseFactory.of(46.75, 124.75, 90);
    private final Pose shoottoFlower = poseFactory.of(46.75, 129.75, 90);
    private final Pose flowertoShoot = poseFactory.of(46.75, 124.75, 90);
    private final Pose shoottoParkStart = poseFactory.of(46.75, 124.75, 90);
    private final Pose shoottoPark = poseFactory.of(11.75, 120.75, 0);
    private final Pose shoottoParkControl1 = poseFactory.of(35.75, 118.75, 0);

    public Path preloadtoGarden() {
        return Paths.line(start, preloadtoGarden).linear(start, preloadtoGarden);
    }

    public Path gardentoShoot() {
        return Paths.curve(preloadtoGarden, gardentoShootControl1, gardentoShootControl2, gardentoShoot).heading(Interpolator.piecewise().until(0.1, Interpolator.linear(gardentoShootSegment1Start, gardentoShootSegment1End)).until(0.2, Interpolator.linear(gardentoShootSegment2Start, gardentoShootSegment2End)).until(1, Interpolator.linear(gardentoShootSegment3Start, gardentoShootSegment3End)));
    }

    public Path shoottoFlower() {
        return Paths.line(shoottoFlowerStart, shoottoFlower).linear(shoottoFlowerStart, shoottoFlower);
    }

    public Path flowertoShoot() {
        return Paths.line(shoottoFlower, flowertoShoot).reverseTangent();
    }

    public Path shoottoPark() {
        return Paths.curve(shoottoParkStart, shoottoParkControl1, shoottoPark).linear(shoottoParkStart, shoottoPark);
    }
}
*/
