package org.firstinspires.ftc.teamcode.opmodes.auto.paths.red;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/*
 * RED - preload shot, garden, flower-shoot spot (shoot 4, flower pickup in place, shoot 4), park.
 * From the Pedro v3 visualizer export (Paraducks, 2026-12-16), original kept at the bottom.
 * Numbers are exactly as exported (including y / x = 5.75 against a wall, which presses
 * the 11.89 in wide robot 0.19 in into it - kept on purpose).
 *
 * Order: preloadToGarden -> gardenToFlowerShoot -> flowerShootToPark
 * Start the follower at START.
 *
 * Heading in degrees, 0 = +x, counter-clockwise positive. Linear heading takes the shortest turn
 * (Pedro Interpolator.linear uses the signed smallest difference); no turn here is exactly 180 deg.
 */
public class paraducks_red_up_2_tip_park {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses

//    public static final Pose START        = DEG.of( 37.75,   5.75, 180);
    public static final Pose START        = DEG.of( 31.75,   5.75, 180);

    public static final Pose GARDEN       = DEG.of(  8.75,   5.75, 180);
    public static final Pose FLOWER_SHOOT = DEG.of( 46.75, 128.75,  90);
    public static final Pose PARK         = DEG.of( 11.75, 120.75,   0);

    // Bezier control points (heading not used)
    public static final Pose FLOWER_SHOOT_CONTROL_1 = DEG.of( 35.75,  22.75, 0);   // garden -> flower shoot
    public static final Pose FLOWER_SHOOT_CONTROL_2 = DEG.of( 10.75,  94.75, 0);   // garden -> flower shoot
    public static final Pose PARK_CONTROL           = DEG.of( 36.75, 118.75, 0);   // flower shoot -> park

    // 1. start -> garden, holding the start heading
    public static Path preloadToGarden() {
        return Paths.line(START, GARDEN).linear(START, GARDEN);
    }

    // 2. garden -> flower shoot: hold the garden heading for 10 %, turn by 20 %, then hold
    public static Path gardenToFlowerShoot() {
        return Paths.curve(GARDEN, FLOWER_SHOOT_CONTROL_1, FLOWER_SHOOT_CONTROL_2, FLOWER_SHOOT).heading(Interpolator.piecewise()
                .until(0.1, Interpolator.constant(Math.toRadians(180)))
                .until(0.2, Interpolator.linear(Math.toRadians(180), Math.toRadians(90)))
                .until(1, Interpolator.constant(Math.toRadians(90))));
    }

    // 3. flower shoot -> park, turning to the park heading
    public static Path flowerShootToPark() {
        return Paths.curve(FLOWER_SHOOT, PARK_CONTROL, PARK).linear(FLOWER_SHOOT, PARK);
    }

}

/* ===== Original visualizer export (2026-12-16, re-shared with this class name), kept for reference =====

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

public class paraducks_red_up_2_tip_park {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(37.75, 5.75, 180);
    private final Pose preloadtoGarden = poseFactory.of(8.75, 5.75, 180);
    private final Pose gardentoFlowerShoot = poseFactory.of(46.75, 128.75, 90);
    private final Pose gardentoFlowerShootControl1 = poseFactory.of(35.75, 22.75, 0);
    private final Pose gardentoFlowerShootControl2 = poseFactory.of(10.75, 94.75, 0);
    private final Pose gardentoFlowerShootSegment1Start = poseFactory.of(46.75, 128.75, 180);
    private final Pose gardentoFlowerShootSegment1End = poseFactory.of(46.75, 128.75, 180);
    private final Pose gardentoFlowerShootSegment2Start = poseFactory.of(46.75, 128.75, 180);
    private final Pose gardentoFlowerShootSegment2End = poseFactory.of(46.75, 128.75, 90);
    private final Pose gardentoFlowerShootSegment3Start = poseFactory.of(46.75, 128.75, 90);
    private final Pose gardentoFlowerShootSegment3End = poseFactory.of(46.75, 128.75, 90);
    private final Pose flowerShoottoParkStart = poseFactory.of(46.75, 128.75, 90);
    private final Pose flowerShoottoPark = poseFactory.of(11.75, 120.75, 0);
    private final Pose flowerShoottoParkControl1 = poseFactory.of(36.75, 118.75, 0);

    public Path preloadtoGarden() {
        return Paths.line(start, preloadtoGarden).linear(start, preloadtoGarden);
    }

    public Path gardentoFlowerShoot() {
        return Paths.curve(preloadtoGarden, gardentoFlowerShootControl1, gardentoFlowerShootControl2, gardentoFlowerShoot).heading(Interpolator.piecewise().until(0.1, Interpolator.linear(gardentoFlowerShootSegment1Start, gardentoFlowerShootSegment1End)).until(0.2, Interpolator.linear(gardentoFlowerShootSegment2Start, gardentoFlowerShootSegment2End)).until(1, Interpolator.linear(gardentoFlowerShootSegment3Start, gardentoFlowerShootSegment3End)));
    }

    public Path flowerShoottoPark() {
        return Paths.curve(flowerShoottoParkStart, flowerShoottoParkControl1, flowerShoottoPark).linear(flowerShoottoParkStart, flowerShoottoPark);
    }
}
*/
