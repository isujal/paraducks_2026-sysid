package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * Waits until this many SECONDS have passed since it started - the time version of AtPathFraction
 * (like Eureka's WaitCommand(600) next to a path). Start it together with the PathCommand,
 * inside a ParallelCommandGroup, so the time counts from the start of that path:
 *
 *   new ParallelCommandGroup(
 *       new PathCommand(follower, path, 4.0),
 *       new SequentialCommandGroup(
 *           new ParallelRaceGroup(                                   // whichever comes first:
 *               new AtPathSeconds(0.6),                              //   0.6 s into the path
 *               new WaitUntilCommand(() -> !follower.following())),  //   or the path is over
 *           flowerUp))
 *
 * The race with "path over" matters: if the path finishes sooner than expected, the action still happens.
 */
public class AtPathSeconds extends CommandBase {

    private final double seconds;
    private final ElapsedTime timer = new ElapsedTime();

    public AtPathSeconds(double seconds) {
        this.seconds = seconds;
    }

    @Override
    public void initialize() {
        timer.reset();
    }

    @Override
    public boolean isFinished() {
        return timer.seconds() >= seconds;
    }
}
