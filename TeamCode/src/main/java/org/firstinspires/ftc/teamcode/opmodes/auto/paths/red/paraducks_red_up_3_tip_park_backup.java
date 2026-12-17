package org.firstinspires.ftc.teamcode.opmodes.auto.paths.red;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/*
 * RED - garden, shoot, flower, shoot, flower 2, shoot 2, alliance preload, shoot 2, park.
 * From the Pedro v3 visualizer export (Paraducks, 2026-12-16), original kept at the bottom.
 * Numbers are exactly as exported (including y / x = 5.75 against a wall, which presses
 * the 11.89 in wide robot 0.19 in into it - kept on purpose).
 *
 * Order: preloadToGarden -> gardenToShoot -> shootToFlower -> flowerToShoot -> shootToFlower2 -> flower2ToShoot -> shootToAlliancePreload -> alliancePreloadToShoot -> shootToPark
 * Start the follower at START.
 *
 * Heading in degrees, 0 = +x, counter-clockwise positive. Linear heading takes the shortest turn
 * (Pedro Interpolator.linear uses the signed smallest difference); no turn here is exactly 180 deg.
 */
public class paraducks_red_up_3_tip_park_backup {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses
//    public static final Pose START            = DEG.of( 37.75,   5.75, 180);
    public static final Pose START        = DEG.of( 31.75,   5.75, 180);

    public static final Pose GARDEN           = DEG.of(  8.75,   5.75, 180);
    public static final Pose SHOOT            = DEG.of( 46.75, 124.75,  90);
    public static final Pose FLOWER           = DEG.of( 46.75, 129.75,  90);
    public static final Pose FLOWER_2         = DEG.of( 11.75,  46.75, 180);
    public static final Pose SHOOT_2          = DEG.of( 37.75,   5.75, 180);
    public static final Pose ALLIANCE_PRELOAD = DEG.of(  5.75,  61.75,  90);
    public static final Pose PARK             = DEG.of(  5.75,  61.75,  90);

    // Bezier control points (heading not used)
    public static final Pose SHOOT_CONTROL_1    = DEG.of( 34.75,  22.75, 0);   // garden -> shoot
    public static final Pose SHOOT_CONTROL_2    = DEG.of( 10.75,  94.75, 0);   // garden -> shoot
    public static final Pose FLOWER_2_CONTROL_1 = DEG.of( 22.75, 106.75, 0);   // shoot -> flower 2
    public static final Pose FLOWER_2_CONTROL_2 = DEG.of( 34.75,  45.75, 0);   // shoot -> flower 2
    public static final Pose SHOOT_2_CONTROL    = DEG.of( 34.75,  45.75, 0);   // flower 2 -> shoot 2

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

    // 4. flower -> shoot, holding the shoot heading
    public static Path flowerToShoot() {
        return Paths.line(FLOWER, SHOOT).linear(FLOWER, SHOOT);
    }

    // 5. shoot -> flower 2: hold the shoot heading for 70 %, turn to the flower 2 heading by 90 %, then hold
    public static Path shootToFlower2() {
        return Paths.curve(SHOOT, FLOWER_2_CONTROL_1, FLOWER_2_CONTROL_2, FLOWER_2).heading(Interpolator.piecewise()
                .until(0.7, Interpolator.constant(Math.toRadians(90)))
                .until(0.9, Interpolator.linear(Math.toRadians(90), Math.toRadians(180)))
                .until(1, Interpolator.constant(Math.toRadians(180))));
    }

    // 6. flower 2 -> shoot 2
    public static Path flower2ToShoot() {
        return Paths.curve(FLOWER_2, SHOOT_2_CONTROL, SHOOT_2).linear(FLOWER_2, SHOOT_2);
    }

    // 7. shoot 2 -> alliance preload
    public static Path shootToAlliancePreload() {
        return Paths.line(SHOOT_2, ALLIANCE_PRELOAD).linear(SHOOT_2, ALLIANCE_PRELOAD);
    }

    // 8. alliance preload -> shoot 2
    public static Path alliancePreloadToShoot() {
        return Paths.line(ALLIANCE_PRELOAD, SHOOT_2).linear(ALLIANCE_PRELOAD, SHOOT_2);
    }

    // 9. shoot 2 -> park (same spot as the alliance preload)
    public static Path shootToPark() {
        return Paths.line(SHOOT_2, PARK).linear(SHOOT_2, PARK);
    }

}

/* ===== Original visualizer export (2026-12-16, re-shared with this class name), kept for reference =====

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

public class paraducks_red_up_3_tip_park_backup {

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
    private final Pose flowertoShootStart = poseFactory.of(46.75, 129.75, 90);
    private final Pose flowertoShoot = poseFactory.of(46.75, 124.75, 90);
    private final Pose shoottoFlower2 = poseFactory.of(11.75, 46.75, 180);
    private final Pose shoottoFlower2Control1 = poseFactory.of(22.75, 106.75, 0);
    private final Pose shoottoFlower2Control2 = poseFactory.of(34.75, 45.75, 0);
    private final Pose shoottoFlower2Segment1Start = poseFactory.of(11.75, 46.75, 90);
    private final Pose shoottoFlower2Segment1End = poseFactory.of(11.75, 46.75, 90);
    private final Pose shoottoFlower2Segment2Start = poseFactory.of(11.75, 46.75, 90);
    private final Pose shoottoFlower2Segment2End = poseFactory.of(11.75, 46.75, 180);
    private final Pose shoottoFlower2Segment3Start = poseFactory.of(11.75, 46.75, 180);
    private final Pose shoottoFlower2Segment3End = poseFactory.of(11.75, 46.75, 180);
    private final Pose flower2toShootStart = poseFactory.of(11.75, 46.75, 180);
    private final Pose flower2toShoot = poseFactory.of(37.75, 5.75, 180);
    private final Pose flower2toShootControl1 = poseFactory.of(34.75, 45.75, 0);
    private final Pose shoottoAlliancePreloadStart = poseFactory.of(37.75, 5.75, 180);
    private final Pose shoottoAlliancePreload = poseFactory.of(5.75, 61.75, 90);
    private final Pose alliancePreloadtoShootStart = poseFactory.of(5.75, 61.75, 90);
    private final Pose alliancePreloadtoShoot = poseFactory.of(37.75, 5.75, 180);
    private final Pose shoottoParkStart = poseFactory.of(37.75, 5.75, 180);
    private final Pose shoottoPark = poseFactory.of(5.75, 61.75, 90);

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
        return Paths.line(flowertoShootStart, flowertoShoot).linear(flowertoShootStart, flowertoShoot);
    }

    public Path shoottoFlower2() {
        return Paths.curve(flowertoShoot, shoottoFlower2Control1, shoottoFlower2Control2, shoottoFlower2).heading(Interpolator.piecewise().until(0.7, Interpolator.linear(shoottoFlower2Segment1Start, shoottoFlower2Segment1End)).until(0.9, Interpolator.linear(shoottoFlower2Segment2Start, shoottoFlower2Segment2End)).until(1, Interpolator.linear(shoottoFlower2Segment3Start, shoottoFlower2Segment3End)));
    }

    public Path flower2toShoot() {
        return Paths.curve(flower2toShootStart, flower2toShootControl1, flower2toShoot).linear(flower2toShootStart, flower2toShoot);
    }

    public Path shoottoAlliancePreload() {
        return Paths.line(shoottoAlliancePreloadStart, shoottoAlliancePreload).linear(shoottoAlliancePreloadStart, shoottoAlliancePreload);
    }

    public Path alliancePreloadtoShoot() {
        return Paths.line(alliancePreloadtoShootStart, alliancePreloadtoShoot).linear(alliancePreloadtoShootStart, alliancePreloadtoShoot);
    }

    public Path shoottoPark() {
        return Paths.line(shoottoParkStart, shoottoPark).linear(shoottoParkStart, shoottoPark);
    }
}
*/
