package org.firstinspires.ftc.teamcode.opmode.Auto.Archive;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.opmode.Auto.pedro.Constants;

@Disabled
// Copy of RightAuto that only drives the paths back to back (primary-spot route):
// no shooting, no intake/flower, no waits, no tip detection, no timeout park.
@Autonomous(name = "RightAuto Paths Only")
public class RightAutoPathsOnly extends OpMode {

    // Park side. Pick it during init with gamepad1 or gamepad2 (dpad right = right, dpad left = left).
    private boolean parkRight = true;

    // Pedro
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose primary = poseFactory.of(57, 23, -90);
    private final Pose secondary = poseFactory.of(57, 119, 270);

    private final Pose startPos = poseFactory.of(61.5, 6.5, 180);
    private final Pose intakeLine = poseFactory.of(10, 6.5, 180);

    private final Pose lineToPrimaryControl1 = poseFactory.of(57, 6.8, 0);
    private final Pose primaryToSecondaryReverseControl1 = poseFactory.of(61, 72, 0);

    private final Pose flower1 = poseFactory.of(14, 48, 180);
    private final Pose flower2 = poseFactory.of(48, 130, 90);

    private final Pose primaryToFlower1C1 = poseFactory.of(40, 23, 0);
    private final Pose primaryToFlower1C2 = poseFactory.of(32, 48, 0);

    private final Pose primaryToFlower2C1 = poseFactory.of(70, 85, 0);
    private final Pose primaryToFlower2C2 = poseFactory.of(48, 110, 0);

    private final Pose secondaryToFlower1C1 = poseFactory.of(16, 119, 0);
    private final Pose secondaryToFlower1C2 = poseFactory.of(56, 46, 0);

    private final Pose secondaryToFlower2C1 = poseFactory.of(48, 100, 0);

    private final Pose flower1ToSecondaryC1 = poseFactory.of(50, 46, 0);
    private final Pose flower1ToSecondaryC2 = poseFactory.of(10, 119, 0);

    private final Pose flower2ToPrimaryC1 = poseFactory.of(65, 100, 0);
    private final Pose flower2ToSecondaryC1 = poseFactory.of(48, 100, 0);

    private final Pose primaryToRightPark = poseFactory.of(14, 95, 0);
    private final Pose primaryToRightParkC1 = poseFactory.of(24, 42, 0);

    private final Pose primaryToLeftPark = poseFactory.of(19, 120, 0);
    private final Pose primaryToLeftParkC1 = poseFactory.of(11, 34, 0);
    private final Pose primaryToLeftParkC2 = poseFactory.of(50, 120, 0);

    private final Pose secondaryToRightPark = poseFactory.of(16, 95, 0);
    private final Pose secondaryToRightParkC1 = poseFactory.of(40, 95, 0);

    private final Pose secondaryToLeftPark = poseFactory.of(16, 120, 0);


    public Path intakeLine() {
        return Paths.line(startPos, intakeLine).constant(intakeLine);
    }

    public Path lineToPrimary() {
        return Paths.line(intakeLine, primary).constant(intakeLine);
    }

    public Path primaryToSecondary() {
        return Paths.curve(primary, primaryToSecondaryReverseControl1, secondary).constant(poseFactory.of(0, 0, 290));
    }

    public Path secondaryToPrimary() {
        return Paths.curve(secondary, primaryToSecondaryReverseControl1, primary).constant(poseFactory.of(0, 0, 90));
    }

    public Path primaryToFlower1() {
        return Paths.curve(primary, primaryToFlower1C1, primaryToFlower1C2, flower1).tangent();
    }

    public Path secondaryToFlower1() {
        return Paths.curve(secondary, secondaryToFlower1C1, secondaryToFlower1C2, flower1).tangent();
    }

    public Path flower1ToPrimary() {
        return Paths.line(flower1, primary).linear(flower1, poseFactory.of(0, 0, 270));
    }

    public Path flower1ToSecondary() {
        return Paths.curve(flower1, flower1ToSecondaryC1, flower1ToSecondaryC2, secondary).linear(flower1, poseFactory.of(0, 0, 90));
    }

    public Path primaryToFlower2() {
        return Paths.curve(primary, primaryToFlower2C1, primaryToFlower2C2, flower2).tangent();
    }

    public Path secondaryToFlower2() {
        return Paths.curve(secondary, secondaryToFlower2C1, flower2).constant(poseFactory.of(0, 0, 90));
    }

    public Path flower2ToPrimary() {
        return Paths.curve(flower2, flower2ToPrimaryC1, primary).constant(poseFactory.of(0, 0, 270));
    }

    public Path flower2ToSecondary() {
        return Paths.curve(flower2, flower2ToSecondaryC1, secondary).constant(poseFactory.of(0, 0, 90));
    }

    public Path primaryToRightPark() {
        return Paths.curve(primary, primaryToRightParkC1, primaryToRightPark).tangent();
    }

    public Path primaryToLeftPark() {
        return Paths.curve(primary, primaryToLeftParkC1, primaryToLeftParkC2, primaryToLeftPark).linear(primary, primaryToLeftPark);
    }

    public Path secondaryToRightPark() {
        return Paths.curve(secondary, secondaryToRightParkC1, secondaryToRightPark).constant(secondaryToRightPark);
    }

    public Path secondaryToLeftPark() {
        return Paths.line(secondary, secondaryToLeftPark).constant(secondaryToLeftPark);
    }


    private Command autoRoutine() {
        return sequential(
                follow(follower, intakeLine()),
                follow(follower, lineToPrimary()),

                follow(follower, primaryToFlower1()),
                follow(follower, flower1ToPrimary()),

                follow(follower, primaryToFlower2()),
                follow(follower, flower2ToPrimary()),

                follow(follower, parkRight ? primaryToRightPark() : primaryToLeftPark())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPos);
        follower.update();

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_right || gamepad2.dpad_right) {
            parkRight = true;
        } else if (gamepad1.dpad_left || gamepad2.dpad_left) {
            parkRight = false;
        }

        telemetry.addData("Park side", parkRight ? "right" : "left");
        telemetry.addLine("gamepad1/2: dpad right = right, dpad left = left");
        telemetry.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Path completion", follower.completion());
        telemetry.addData("Distance remaining in path", follower.remainingDistance());
        telemetry.update();
    }
}
