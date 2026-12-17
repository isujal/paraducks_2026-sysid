package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;
import com.pedropathing.follower.Follower;

/*
 * Waits until the path the follower is on now is this far done (0..1), e.g. 0.5 = halfway.
 * Use it next to a PathCommand inside a ParallelCommandGroup:
 *
 *   new ParallelCommandGroup(
 *       new PathCommand(follower, path, 4.0),
 *       new SequentialCommandGroup(new AtPathFraction(follower, 0.5), intakeOff))
 *
 * It ignores the first 2 loops, so the completion left over from the PREVIOUS path
 * (= 1.0) can't trigger it before the follower has updated on the new path.
 */
public class AtPathFraction extends CommandBase {

    private final Follower follower;
    private final double fraction;
    private int loops = 0;

    public AtPathFraction(Follower follower, double fraction) {
        this.follower = follower;
        this.fraction = fraction;
    }

    @Override
    public void initialize() {
        loops = 0;
    }

    @Override
    public void execute() {
        loops++;
    }

    @Override
    public boolean isFinished() {
        return loops >= 2 && follower.completion() >= fraction;
    }
}
