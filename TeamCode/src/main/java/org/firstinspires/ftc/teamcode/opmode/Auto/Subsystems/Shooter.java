package org.firstinspires.ftc.teamcode.opmode.Auto.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotorControllerEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.opmode.subsystems.Misc;
import org.firstinspires.ftc.teamcode.opmode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.opmode.subsystems.Turret;

public class Shooter {

    private final org.firstinspires.ftc.teamcode.opmode.subsystems.Shooter shooter;
    private final Turret nectarTurret, pollenTurret;
    private final Misc misc;
    private final Robot robot;

    public Shooter(HardwareMap hwmap, Robot robot) {
        this.robot = robot;
        this.shooter = robot.shooter;
        this.nectarTurret = robot.nectarTurret;
        this.pollenTurret = robot.pollenTurret;
        this.misc = new Misc(hwmap);
    }

    public void init() {
        shooter.init();
        nectarTurret.init();
        pollenTurret.init();
        misc.init();
        misc.start();
    }

    // Nectar flywheel stays off (turret still aims normally). Call after init().
    // Swaps the nectar motor for one that always sends 0 power, so whatever the
    // flywheel PID asks for, the motor never gets power. Velocity reads still work.
    public void disableNectar() {
        shooter.nectarShooter = new ZeroPowerMotor(shooter.nectarShooter);
        shooter.nectarShooter.setPower(0);
    }

    // Same motor port, but setPower always sends 0
    private static class ZeroPowerMotor extends DcMotorImplEx {
        ZeroPowerMotor(DcMotorEx motor) {
            super((DcMotorControllerEx) motor.getController(), motor.getPortNumber(),
                    motor.getDirection(), motor.getMotorType());
        }

        @Override
        public synchronized void setPower(double power) {
            super.setPower(0);
        }
    }

    // Throws if the Limelight isn't in the config, or isn't talking to the Control Hub
    // ("not attached"). Call it from init_loop after giving the Limelight a moment to connect.
    public void checkLimelight() {
        if (misc.limelight == null) {
            throw new RuntimeException("Limelight not in the robot config (needs to be named \"limelight\")");
        }
        if (!misc.limelight.isConnected()) {
            throw new RuntimeException("Limelight not connected (\"not attached\"): check the blue USB 3.0 port, cable and power, then rescan the config");
        }
    }

    // Debug: what the Limelight is reporting right now (for telemetry)
    public String getLimelightDebug() {
        com.qualcomm.hardware.limelightvision.Limelight3A ll = misc.limelight;
        if (ll == null) return "NOT IN CONFIG (canShoot always true)";
        StringBuilder sb = new StringBuilder();
        sb.append("connected=").append(ll.isConnected())
          .append(" running=").append(ll.isRunning());
        com.qualcomm.hardware.limelightvision.LLResult r = ll.getLatestResult();
        if (r == null) return sb.append(" result=null").toString();
        sb.append(" valid=").append(r.isValid())
          .append(" pipeline=").append(r.getPipelineIndex())
          .append(" staleMs=").append(r.getStaleness())
          .append(" tags=[");
        for (com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult t : r.getFiducialResults()) {
            sb.append(t.getFiducialId()).append(' ');
        }
        return sb.append(']').toString();
    }

    public boolean canShoot(String alliance) {

        return misc.canShoot(alliance);

    }

    public double getNectarMotorSpeed() {
        return shooter.nectarShooter.getVelocity();
    }

    public double getPollenMotorSpeed() {
        return shooter.pollenShooter.getVelocity();
    }

    public double getNectarMotorPower() {
        return shooter.nectarShooter.getPower();
    }

    public double getPollenMotorPower() {
        return shooter.pollenShooter.getPower();
    }

    // Same distances the flywheels/hoods use
    public double getNectarTargetDistance(double robotX, double robotY, double headingDeg) {
        shooter.calculateTargetDists(robotX, robotY, headingDeg);
        return shooter.targetDistNectar;
    }

    public double getPollenTargetDistance(double robotX, double robotY, double headingDeg) {
        shooter.calculateTargetDists(robotX, robotY, headingDeg);
        return shooter.targetDistPollen;
    }

    // Same velocity lookups the flywheels use for a given distance
    public double getNectarTargetVelocity(double targetDistance) {
        return shooter.calculateShotSpeedNectar(targetDistance);
    }

    public double getPollenTargetVelocity(double targetDistance) {
        return shooter.calculateShotSpeedPollen(targetDistance);
    }

    public int getShotZone() {
        return shooter.shotZone + 1;
    }

    public String getShotTableErrorNectar() {
        return shooter.shotTableErrorNectar;
    }

    public String getShotTableErrorPollen() {
        return shooter.shotTableErrorPollen;
    }

    public double getNectarHoodPosition() {
        return shooter.nectarHood.getPosition();
    }

    public double getPollenHoodPosition() {
        return shooter.pollenHood.getPosition();
    }

    public double getNectarTurretServoPosition() {
        return nectarTurret.frontTurret.getPosition();
    }

    public double getPollenTurretServoPosition() {
        return pollenTurret.frontTurret.getPosition();
    }

    // Goal the turrets are aiming at (raw field coords in)
    public double[] getTurretGoal(double robotY) {
        return nectarTurret.calculateGoalPos(robotY);
    }

    public void updateTurret(double robotX, double robotY, double robotAngleUnsigned) {
        nectarTurret.update(robotX, robotY, robotAngleUnsigned);
        pollenTurret.update(robotX, robotY, robotAngleUnsigned);
    }

    public void updateFlywheel(double robotX, double robotY, double headingDeg) {
        shooter.update(robotX, robotY, headingDeg);
    }
}
