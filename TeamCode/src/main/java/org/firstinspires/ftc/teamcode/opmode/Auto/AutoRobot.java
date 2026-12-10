package org.firstinspires.ftc.teamcode.opmode.Auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.opmode.subsystems.Constants.flowerIntakeDown;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.opmode.Auto.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.opmode.Auto.Subsystems.Shooter;

public class AutoRobot {

    private final Shooter shooter;
    private final Intake intake;
    private final Follower follower;

    public AutoRobot(Shooter shooter, Intake intake, Follower follower) {

        this.shooter = shooter;
        this.intake = intake;
        this.follower = follower;

    }

    public Command shoot() {

        return shoot(0);

    }

    // Same, but keeps the gate open extraDelay ms longer so more balls can feed through
    public Command shoot(double extraDelay) {

        return sequential(
                waitMs(AutoConstants.SHOOTING_START_DELAY),
                intake.transferOn(),
                waitMs(AutoConstants.SHOOTING_DELAY + extraDelay),
                intake.closeGate()
        );

    }

    public Command leaveFlower() {

        return sequential(
                waitMs(AutoConstants.LEAVE_FLOWER_UP_DELAY),
                intake.flowerUp(),
                waitMs(200),
                intake.intakeOn()
        );

    }

    public Command followAndIntake(Path path) {

        return parallel(
                follow(follower, path),
                intake.intakeOn()
        );

    }

    public Command followAndFlower(Path path) {

        return parallel(
                follow(follower, path),
                intake.flowerDown()
        );

    }

    // Same as followAndIntake, but turns the intake on delay ms after the path starts
    public Command followAndIntake(Path path, double delay) {

        return parallel(
                follow(follower, path),
                sequential(
                        waitMs(delay),
                        intake.intakeOn()
                )
        );

    }

    // Same as followAndFlower, but drops the flower delay ms after the path starts
    public Command followAndFlower(Path path, double delay) {

        return parallel(
                follow(follower, path),
                sequential(
                        waitMs(delay),
                        intake.flowerDown()
                )
        );

    }

    // Follow the path; if the flower intake is down, raise it (leaveFlower) on the way
    public Command followLeavingFlower(Path path) {

        if (intake.flowerIntake.getPosition() == flowerIntakeDown) {
            return parallel(
                    follow(follower, path),
                    leaveFlower()
            );
        }
        return follow(follower, path);

    }

    // For driving to a shooting spot: intake off as soon as the path starts.
    // If the flower intake is down, raise it LEAVE_FLOWER_UP_DELAY ms into the path
    // (like leaveFlower, but without turning the intake back on).
    public Command followToShootingSpot(Path path) {

        if (intake.flowerIntake.getPosition() == flowerIntakeDown) {
            return parallel(
                    follow(follower, path),
                    intake.intakeOff(),
                    sequential(
                            waitMs(AutoConstants.LEAVE_FLOWER_UP_DELAY),
                            intake.flowerUp()
                    )
            );
        }
        return parallel(
                follow(follower, path),
                intake.intakeOff()
        );

    }

    // Curve from -> control -> to, driven facing front or back (tangent / reverse tangent),
    // whichever is closer to the robot's heading right now, so it never turns all the way around.
    // Build it at the moment you drive it (heading is read when this is called).
    public Path switchPath(Pose from, Pose control, Pose to) {
        // Direction the path starts out in
        double tangentDeg = Math.toDegrees(Math.atan2(control.y() - from.y(), control.x() - from.x()));
        double headingDeg = Math.toDegrees(follower.pose().heading());
        // Smallest angle between heading and the path direction (0..180)
        double diff = Math.abs(((headingDeg - tangentDeg) % 360 + 540) % 360 - 180);
        return diff <= 90
                ? Paths.curve(from, control, to).tangent()          // closer to facing front
                : Paths.curve(from, control, to).reverseTangent();  // closer to facing back
    }

}
