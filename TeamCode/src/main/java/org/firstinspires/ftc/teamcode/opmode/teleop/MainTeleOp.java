package org.firstinspires.ftc.teamcode.opmode.teleop;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import static org.firstinspires.ftc.teamcode.opmode.subsystems.Constants.fiveBallReversalInterval;
import static org.firstinspires.ftc.teamcode.opmode.subsystems.Constants.fiveBallReversalSpeed;
import static org.firstinspires.ftc.teamcode.opmode.subsystems.Constants.flowerAdjustmentStep;
import static org.firstinspires.ftc.teamcode.opmode.subsystems.Constants.powerAdjustmentStep;
import static org.firstinspires.ftc.teamcode.opmode.subsystems.Constants.turretAdjustmentStep;
import static org.firstinspires.ftc.teamcode.opmode.subsystems.Constants.turretFrontCenterPosNectar;
import static org.firstinspires.ftc.teamcode.opmode.subsystems.Constants.turretFrontCenterPosPollen;

import org.firstinspires.ftc.teamcode.opmode.subsystems.Misc;
import org.firstinspires.ftc.teamcode.opmode.subsystems.Robot;
//testing commit
@Config
@TeleOp(name = "Main TeleOp")
public class MainTeleOp extends OpMode {
    private Robot robot;
    public static double turretPositionTestingNectar = turretFrontCenterPosNectar;
    public static double turretPositionTestingPollen = turretFrontCenterPosPollen;
    public static double flywheelSpeedTestingNectar = 2000;
    public static double flywheelSpeedTestingPollen = 1600;
    public static double hoodPositionTestingNectar = 0.36;
    public static double hoodPositionTestingPollen = 0.1;
    public static boolean showServoStates = false;
    public static boolean showCurrentDraw = false;
    public static boolean testingShooter = false;
    public static boolean testingTurret = false;
    public static double turretAdjustmentPollen = 0;
    public static double powerAdjustmentPollen = 0;
    public static double turretAdjustmentNectar = 0;
    public static double powerAdjustmentNectar = 0;
    public static double flowerAdjustment = 0;
    public static double lockSettleSpeed = 2;
    public static double lockSettleTimeoutMs = 500;
    boolean locking = false;
    boolean anchored = false;
    double lastLockX = 0, lastLockY = 0;
    com.qualcomm.robotcore.util.ElapsedTime lockLoopTimer = new com.qualcomm.robotcore.util.ElapsedTime();
    com.qualcomm.robotcore.util.ElapsedTime lockSettleTimer = new com.qualcomm.robotcore.util.ElapsedTime();
    boolean wasIntaking = false;
    boolean reversing = false;
    com.qualcomm.robotcore.util.ElapsedTime reversalTimer = new com.qualcomm.robotcore.util.ElapsedTime();
    boolean flowerOn = false;
    boolean aim = false;
    boolean sotm = false;
    String alliance = "red";
    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new Robot(hardwareMap, telemetry);
        //dont move anything in init
        robot.init(false);
        robot.dt.brake();
        //recalibrate pinpoint imu, keeps position, robot has to be still
        robot.dt.recalibrate();
    }

    @Override
    public void init_loop() {
        robot.initLoop();
        if(gamepad2.dpad_left){
            robot.misc.logging = false;
        }
        telemetry.addData("Current logging", robot.misc.logging ? "ON (gamepad2 dpad left to disable)" : "OFF");
        telemetry.update();
    }

    @Override
    public void start() {
        robot.start();
        robot.misc.stopLimelight();
        robot.misc.startLogging();
    }

    @Override
    public void loop() {
        if(gamepad2.dpadLeftWasReleased()){
            turretAdjustmentPollen -= turretAdjustmentStep;
        }
        if(gamepad2.dpadRightWasReleased()){
            turretAdjustmentPollen += turretAdjustmentStep;
        }
        if(gamepad2.dpadUpWasReleased()){
            powerAdjustmentPollen += powerAdjustmentStep;
        }
        if(gamepad2.dpadDownWasReleased()){
            powerAdjustmentPollen -= powerAdjustmentStep;
        }
        if(gamepad2.left_bumper){
            powerAdjustmentPollen = 0;
        }
        if(gamepad2.left_trigger > 0.7){
            turretAdjustmentPollen = 0;
        }

        if(gamepad2.xWasReleased()){
            turretAdjustmentNectar -= turretAdjustmentStep;
        }
        if(gamepad2.bWasReleased()){
            turretAdjustmentNectar += turretAdjustmentStep;
        }
        if(gamepad2.yWasReleased()){
            powerAdjustmentNectar += powerAdjustmentStep;
        }
        if(gamepad2.aWasReleased()){
            powerAdjustmentNectar -= powerAdjustmentStep;
        }
        if(gamepad2.right_bumper){
            powerAdjustmentNectar = 0;
        }
        if(gamepad2.right_trigger > 0.7){
            turretAdjustmentNectar = 0;
        }

        if(gamepad2.leftStickButtonWasReleased()){
            flowerAdjustment -= flowerAdjustmentStep;
        }
        if(gamepad2.rightStickButtonWasReleased()){
            flowerAdjustment += flowerAdjustmentStep;
        }

        //locks
        if(gamepad2.startWasReleased()){
            testingTurret = !testingTurret;
        }
        if(gamepad2.backWasReleased()){
            testingShooter = !testingShooter;
        }

        robot.turretAdjustmentPollen = turretAdjustmentPollen;
        robot.powerAdjustmentPollen = powerAdjustmentPollen;
        robot.turretAdjustmentNectar = turretAdjustmentNectar;
        robot.powerAdjustmentNectar = powerAdjustmentNectar;
        robot.intake.flowerAdjustment = flowerAdjustment;
        robot.testingShooter = testingShooter;
        robot.testingTurret = testingTurret;
        robot.hoodPositionTestingNectar = hoodPositionTestingNectar;
        robot.hoodPositionTestingPollen = hoodPositionTestingPollen;
        robot.turretPositionTestingNectar = turretPositionTestingNectar;
        robot.turretPositionTestingPollen = turretPositionTestingPollen;
        robot.flywheelSpeedTestingNectar = flywheelSpeedTestingNectar;
        robot.flywheelSpeedTestingPollen = flywheelSpeedTestingPollen;
        robot.misc.showCurrentDraw = showCurrentDraw;
        robot.update(aim, sotm || gamepad1.right_bumper, alliance);
        robot.addTelemetry();
        //sotm filter graphs
        telemetry.addData("raw vel x", robot.dt.rawVelX);
        telemetry.addData("filt vel x", robot.dt.filtVelX);
        telemetry.addData("raw vel y", robot.dt.rawVelY);
        telemetry.addData("filt vel y", robot.dt.filtVelY);
        telemetry.addData("accel x", robot.dt.accelX);
        telemetry.addData("accel y", robot.dt.accelY);
        telemetry.addData("raw omega", robot.dt.rawOmega);
        telemetry.addData("filt omega", robot.dt.filtOmega);
        telemetry.addData("cfg flywheelSpeedTestingNectar", flywheelSpeedTestingNectar);
        telemetry.addData("cfg flywheelSpeedTestingPollen", flywheelSpeedTestingPollen);
        telemetry.addData("Turret locked", testingTurret);
        telemetry.addData("Flower intake", flowerOn);
        telemetry.addData("Flywheel locked", testingShooter);
        if(showServoStates){
            telemetry.addData("Flower intake servo pos", robot.intake.flowerIntake.getPosition());
            telemetry.addData("Nectar hood servo pos", robot.shooter.nectarHood.getPosition());
            telemetry.addData("Pollen hood servo pos", robot.shooter.pollenHood.getPosition());
            telemetry.addData("Stopper servo pos", robot.shooter.stopper.getPosition());
        }
        telemetry.addData("Current log", robot.misc.logStatus);
        telemetry.addData("Intake current (A)", robot.misc.intakeCurrent);
        telemetry.addData("Intake full", robot.misc.intakeFull);
        if(robot.misc.led != null){
            telemetry.addData("LED", robot.misc.led.getPosition());
        }
        if(showCurrentDraw){
            telemetry.addData("Total current (A)", robot.misc.totalCurrent);
            if(robot.misc.floodgate != null){
                telemetry.addData("Floodgate voltage (V)", robot.misc.floodgate.getVoltage());
            }
            for (int i = 0; i < Misc.MOTOR_NAMES.length; i++) {
                telemetry.addData(Misc.MOTOR_NAMES[i] + " current (A)", robot.misc.currents[i]);
            }
        }
        telemetry.update();
        if(gamepad1.right_bumper){
            if(!anchored){
                double x = robot.dt.getRobotPos().getX(DistanceUnit.INCH);
                double y = robot.dt.getRobotPos().getY(DistanceUnit.INCH);
                if(!locking){
                    locking = true;
                    lockSettleTimer.reset();
                    lockLoopTimer.reset();
                    robot.dt.brake();
                    robot.dt.LF.setPower(0);
                    robot.dt.LB.setPower(0);
                    robot.dt.RF.setPower(0);
                    robot.dt.RB.setPower(0);
                }else{
                    double dt = Math.max(lockLoopTimer.seconds(), 1e-3);
                    double speed = Math.hypot(x - lastLockX, y - lastLockY) / dt;
                    lockLoopTimer.reset();
                    if(speed < lockSettleSpeed || lockSettleTimer.milliseconds() >= lockSettleTimeoutMs){
                        robot.dt.setAnchor();
                        anchored = true;
                        robot.dt.runLockedPos();
                    }
                }
                lastLockX = x;
                lastLockY = y;
            }else{
                robot.dt.runLockedPos();
            }
        }else{
            locking = false;
            anchored = false;
            robot.dt.driveRobot(gamepad1);
        }

        if(gamepad1.backWasReleased()){
            //toggle aiming (turrets + shooters)
            aim = !aim;
        }

        if(gamepad1.leftBumperWasPressed()){
            flowerOn = !flowerOn;
        }

        if(gamepad1.left_trigger > 0.7){
            //shoot, so stop blocking and run transfer
            robot.intake.transferBalls();
            wasIntaking = false;
            reversing = false;
        }else if(gamepad1.right_trigger > 0.7){
            //run intake
            robot.intake.runIntake();
            robot.shooter.block();
            wasIntaking = true;
            reversing = false;
        }else if(flowerOn){
            //run intake with flower intake down
            robot.intake.runIntake();
            robot.shooter.block();
            wasIntaking = true;
            reversing = false;
        }else if(gamepad1.a){
            //run intake in reverse
            robot.intake.reverseIntake();
            wasIntaking = false;
            reversing = false;
        }else{
            if(wasIntaking){
                wasIntaking = false;
                reversing = true;
                reversalTimer.reset();
            }
            if(reversing && reversalTimer.milliseconds() < fiveBallReversalInterval){
                robot.intake.reverseIntake(fiveBallReversalSpeed);
            }else{
                reversing = false;
                robot.intake.stopIntake();
            }
            robot.intake.flowerIntakeUp();
            robot.shooter.block();
        }

        boolean shooting = (gamepad1.left_trigger > 0.7) && aim;
        boolean reverseIntaking = gamepad1.a && !(gamepad1.left_trigger > 0.7) && !(gamepad1.right_trigger > 0.7) && !flowerOn;
        if(shooting || reverseIntaking){
            robot.shooter.release();
        }else{
            robot.shooter.block();
        }

        if(flowerOn){
            robot.intake.flowerIntakeDown();
        }


        if(gamepad1.yWasPressed()){
            //toggle sotm
            sotm = !sotm;
        }
        robot.shooter.setFlywheelBrake(gamepad1.dpad_up);
        if(gamepad1.x){
            alliance = "blue";
        }
        if(gamepad1.b){
            alliance = "red";
        }
        if(gamepad1.dpadLeftWasPressed()){
            robot.dt.relocalize(alliance, true);
        }
        if(gamepad1.dpadRightWasPressed()){
            robot.dt.relocalize(alliance, false);
        }

        if(gamepad1.startWasReleased()){
            //recalibration
            robot.dt.recalibrate();
        }
    }

    @Override
    public void stop() {
        robot.stop();
    }
}
