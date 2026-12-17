package org.firstinspires.ftc.teamcode.opmodes.auto.paths.blue;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/*
 * BLUE - preload to garden, shoot, flower pickup, shoot again (2 tips), park.
 * POINT MIRROR of paraducks_red_up_2_tip_park_backup (generated): x -> 141.5 - x, y -> 141.5 - y, heading + 180.
 * The field is point-symmetric (manual Fig 9-2), so every turn goes the same way as on red.
 *
 * Order: preloadToGarden -> gardenToShoot -> shootToFlower -> flowerToShoot -> shootToPark
 * Start the follower at START.
 *
 * Heading in degrees, 0 = +x, counter-clockwise positive. Linear heading takes the shortest turn
 * (Pedro Interpolator.linear uses the signed smallest difference); no turn here is exactly 180 deg.
 */
public class paraducks_blue_up_2_tip_park_backup {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses
    public static final Pose START  = DEG.of(103.75, 135.75,   0);
    public static final Pose GARDEN = DEG.of(132.75, 135.75,   0);
    public static final Pose SHOOT  = DEG.of( 94.75,  16.75, 270);
    public static final Pose FLOWER = DEG.of( 94.75,  11.75, 270);
    public static final Pose PARK   = DEG.of(129.75,  20.75, 180);

    // Bezier control points (heading not used)
    public static final Pose SHOOT_CONTROL_1 = DEG.of(106.75, 118.75, 0);   // garden -> shoot
    public static final Pose SHOOT_CONTROL_2 = DEG.of(130.75,  46.75, 0);   // garden -> shoot
    public static final Pose PARK_CONTROL    = DEG.of(105.75,  22.75, 0);   // shoot -> park

    // 1. start -> garden, holding the start heading
    public static Path preloadToGarden() {
        return Paths.line(START, GARDEN).linear(START, GARDEN);
    }

    // 2. garden -> shoot: hold the garden heading for 10 %, turn to the shoot heading by 20 %, then hold
    public static Path gardenToShoot() {
        return Paths.curve(GARDEN, SHOOT_CONTROL_1, SHOOT_CONTROL_2, SHOOT).heading(Interpolator.piecewise()
                .until(0.1, Interpolator.constant(Math.toRadians(0)))
                .until(0.2, Interpolator.linear(Math.toRadians(0), Math.toRadians(270)))
                .until(1, Interpolator.constant(Math.toRadians(270))));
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
