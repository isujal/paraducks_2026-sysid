package org.firstinspires.ftc.teamcode.opmodes.auto.paths.blue;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/*
 * BLUE - preload shot, garden, flower-shoot spot (shoot 4, flower pickup in place, shoot 4), park.
 * POINT MIRROR of paraducks_red_up_2_tip_park (generated): x -> 141.5 - x, y -> 141.5 - y, heading + 180.
 * The field is point-symmetric (manual Fig 9-2), so every turn goes the same way as on red.
 *
 * Order: preloadToGarden -> gardenToFlowerShoot -> flowerShootToPark
 * Start the follower at START.
 *
 * Heading in degrees, 0 = +x, counter-clockwise positive. Linear heading takes the shortest turn
 * (Pedro Interpolator.linear uses the signed smallest difference); no turn here is exactly 180 deg.
 */
public class paraducks_blue_up_2_tip_park {

    private static final PoseFactory DEG = PoseFactory.degrees();

    // Poses
    public static final Pose START        = DEG.of(103.75, 135.75,   0);
    public static final Pose GARDEN       = DEG.of(132.75, 135.75,   0);
    public static final Pose FLOWER_SHOOT = DEG.of( 94.75,  12.75, 270);
    public static final Pose PARK         = DEG.of(129.75,  20.75, 180);

    // Bezier control points (heading not used)
    public static final Pose FLOWER_SHOOT_CONTROL_1 = DEG.of(105.75, 118.75, 0);   // garden -> flower shoot
    public static final Pose FLOWER_SHOOT_CONTROL_2 = DEG.of(130.75,  46.75, 0);   // garden -> flower shoot
    public static final Pose PARK_CONTROL           = DEG.of(104.75,  22.75, 0);   // flower shoot -> park

    // 1. start -> garden, holding the start heading
    public static Path preloadToGarden() {
        return Paths.line(START, GARDEN).linear(START, GARDEN);
    }

    // 2. garden -> flower shoot: hold the garden heading for 10 %, turn by 20 %, then hold
    public static Path gardenToFlowerShoot() {
        return Paths.curve(GARDEN, FLOWER_SHOOT_CONTROL_1, FLOWER_SHOOT_CONTROL_2, FLOWER_SHOOT).heading(Interpolator.piecewise()
                .until(0.1, Interpolator.constant(Math.toRadians(0)))
                .until(0.2, Interpolator.linear(Math.toRadians(0), Math.toRadians(270)))
                .until(1, Interpolator.constant(Math.toRadians(270))));
    }

    // 3. flower shoot -> park, turning to the park heading
    public static Path flowerShootToPark() {
        return Paths.curve(FLOWER_SHOOT, PARK_CONTROL, PARK).linear(FLOWER_SHOOT, PARK);
    }

}
