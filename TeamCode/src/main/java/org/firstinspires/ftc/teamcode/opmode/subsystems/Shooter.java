package org.firstinspires.ftc.teamcode.opmode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import static org.firstinspires.ftc.teamcode.opmode.subsystems.Constants.*;

import org.apache.commons.math3.analysis.polynomials.PolynomialFunction;
import org.apache.commons.math3.fitting.PolynomialCurveFitter;
import org.apache.commons.math3.fitting.WeightedObservedPoints;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.Arrays;

@Config
public class Shooter {
    public HardwareMap hwmap;
    public DcMotorEx nectarShooter, pollenShooter;
    public ServoImplEx nectarHood, pollenHood, stopper;
    Robot robot;

    public static String[] shotPointsNectar = {
            "20,1300", "30,1350", "40,1390", "50,1450", "60,1540", "70,1630", "80,1740", "90,1820", "100,1900",
            "0,0", "25,1320", "0,0", "0,0", "0,0", "0,0", "0,0"
    };
    public static String[] shotPointsPollen = {
            "20,1170", "30,1235", "40,1270", "50,1330", "60,1420", "70,1500", "80,1600", "90,1660", "100,1720",
            "0,0", "0,0", "0,0", "0,0", "0,0", "0,0", "0,0"
    };
    public static int maxShotCurveDegreeNectar = 5;
    public static int maxShotCurveDegreePollen = 5;

    ShotTable shotTableNectar = new ShotTable();
    ShotTable shotTablePollen = new ShotTable();
    public String shotTableErrorNectar = "table not parsed yet";
    public String shotTableErrorPollen = "table not parsed yet";
    public int shotZone = 0;

    PIDFController flywheelPIDFNectar, flywheelPIDFPollen;

    public double targetXNectar = 0, targetYNectar = 0, targetDistNectar = 0;
    public double targetXPollen = 0, targetYPollen = 0, targetDistPollen = 0;
    public double hoodDistNectar = 0, hoodDistPollen = 0;
    public double nectarVelocity = 0, pollenVelocity = 0;
    public double targetVelocityNectar = 0, targetVelocityPollen = 0;
    public double velocityErrorNectar = 0, velocityErrorPollen = 0;
    public double launchAngleNectar = 0, launchAnglePollen = 0;
    public double hoodAngleNectar = 0, hoodAnglePollen = 0;

    VoltageSensor voltageSensor;
    ElapsedTime voltageTimer = new ElapsedTime();
    public double batteryVoltage = nominalVoltage;

    static class ShotTable {
        String[] parsedPoints = null;
        int parsedDegree = -1;
        PolynomialFunction curve = null;
        String error = "table not parsed yet";

        void refresh(String[] shotPoints, int maxDegree){
            if(Arrays.equals(shotPoints, parsedPoints) && maxDegree == parsedDegree){
                return;
            }
            parsedPoints = shotPoints.clone();
            parsedDegree = maxDegree;
            try{
                WeightedObservedPoints points = new WeightedObservedPoints();
                int count = 0;
                for (int i = 0; i < shotPoints.length; i++) {
                    String[] parts = shotPoints[i].split(",");
                    if(parts.length != 2){
                        throw new IllegalArgumentException("point " + i + " should be distance,velocity but is \"" + shotPoints[i] + "\"");
                    }
                    double dist = Double.parseDouble(parts[0].trim());
                    double vel = Double.parseDouble(parts[1].trim());
                    if(dist == 0 && vel == 0){
                        continue;
                    }
                    points.add(dist, vel);
                    count++;
                }
                if(count < 2){
                    throw new IllegalArgumentException("need at least 2 points");
                }
                int degree = Math.max(1, Math.min(maxDegree, count - 1));
                curve = new PolynomialFunction(PolynomialCurveFitter.create(degree).fit(points.toList()));
                error = null;
            }catch(Exception e){
                curve = null;
                error = e.getMessage();
            }
        }

        double speed(double distanceFromTarget){
            if(error != null){
                return 0;
            }
            return Math.max(0, curve.value(distanceFromTarget));
        }
    }

    void updateBatteryVoltage(){
        if(voltageTimer.milliseconds() > 250){
            double reading = voltageSensor.getVoltage();
            if(reading > 0){
                batteryVoltage = 0.8 * batteryVoltage + 0.2 * reading;
            }
            voltageTimer.reset();
        }
    }

    double compensateVoltage(double power){
        return Math.max(-1.0, Math.min(1.0, power * nominalVoltage / batteryVoltage));
    }

    void refreshShotTables(){
        shotTableNectar.refresh(shotPointsNectar, maxShotCurveDegreeNectar);
        shotTablePollen.refresh(shotPointsPollen, maxShotCurveDegreePollen);
        shotTableErrorNectar = shotTableNectar.error;
        shotTableErrorPollen = shotTablePollen.error;
    }

    public double calculateShotSpeedNectar(double distanceFromTarget){
        return shotTableNectar.speed(distanceFromTarget);
    }

    public double calculateShotSpeedPollen(double distanceFromTarget){
        return shotTablePollen.speed(distanceFromTarget);
    }

    double entryLaunchAngle(double d, double hoodMin){
        if(d <= 0){
            return 90 - hoodMin;
        }
        double h = hiveHeight - shooterHeight;
        double slope = 2 * h / d - Math.tan(Math.toRadians(entryAngle));
        return Math.toDegrees(Math.atan(slope));
    }

    double hoodAngleFor(double launchAngle, double hoodMin, double hoodMax){
        return Math.max(hoodMin, Math.min(hoodMax, 90 - launchAngle));
    }

    double hoodServoPosition(double hoodAngle, double hoodMin, double hoodMax, double hoodUp, double hoodDown){
        double t = (hoodAngle - hoodMin) / (hoodMax - hoodMin);
        return hoodDown + t * (hoodUp - hoodDown);
    }

    public double awayFraction = 0.5, flywheelLagNectar = 0, flywheelLagPollen = 0;

    //each turret gets its own virtual pose, flywheel uses shooterLag and hood uses hoodLag
    //flywheel speeds up slower than it slows down so driving away gets its own lag
    void calculateTargetDistsSotm(){
        Turret n = robot.nectarTurret, p = robot.pollenTurret;
        double[] goal = n.calculateGoalPos(robot.dt.getRobotPos());
        awayFraction = robot.dt.awayFraction(goal[0], goal[1]);
        flywheelLagNectar = shooterLagNectarToward + awayFraction * (shooterLagNectarAway - shooterLagNectarToward);
        flywheelLagPollen = shooterLagToward + awayFraction * (shooterLagAway - shooterLagToward);
        setTargets(goal,
                n.calculateTurretPos(robot.dt.getRobotPos(flywheelLagNectar, n.offsetFromCenter, true)),
                p.calculateTurretPos(robot.dt.getRobotPos(flywheelLagPollen, p.offsetFromCenter, false)));
        double[] nectarHoodPos = n.calculateTurretPos(robot.dt.getRobotPos(hoodLagNectar, n.offsetFromCenter, true));
        double[] pollenHoodPos = p.calculateTurretPos(robot.dt.getRobotPos(hoodLag, p.offsetFromCenter, false));
        hoodDistNectar = Math.hypot(goal[0] - nectarHoodPos[0], goal[1] - nectarHoodPos[1]);
        hoodDistPollen = Math.hypot(goal[0] - pollenHoodPos[0], goal[1] - pollenHoodPos[1]);
    }

    public void calculateTargetDists(double robotX, double robotY, double headingDeg){
        double[] goal = robot.nectarTurret.calculateGoalPos(robotY);
        double[] nectarPos = robot.nectarTurret.calculateTurretPos(robotX - 72, robotY - 72, headingDeg);
        double[] pollenPos = robot.pollenTurret.calculateTurretPos(robotX - 72, robotY - 72, headingDeg);
        setTargets(goal, nectarPos, pollenPos);
    }

    void setTargets(double[] goal, double[] nectarPos, double[] pollenPos){
        targetXNectar = goal[0];
        targetYNectar = goal[1];
        targetXPollen = goal[0];
        targetYPollen = goal[1];
        targetDistNectar = Math.hypot(goal[0] - nectarPos[0], goal[1] - nectarPos[1]);
        targetDistPollen = Math.hypot(goal[0] - pollenPos[0], goal[1] - pollenPos[1]);
        hoodDistNectar = targetDistNectar;
        hoodDistPollen = targetDistPollen;
    }

    double runFlywheel(PIDFController pid, DcMotorEx motor, double currentVelocity, double targetVelocity,
                       double kP, double kI, double kD, double kS, double kV){
        //re-read gains every loop so FTC Dashboard edits apply live
        pid.setPID(kP, kI, kD);
        pid.setFeedforward(kS, kV);
        pid.setMaxIntegralPower(maxIntegralPower);
        pid.setTargetVelocity(targetVelocity);
        double power = compensateVoltage(pid.update(currentVelocity));
        motor.setPower(power);
        return power;
    }

    void stopFlywheel(PIDFController pid, DcMotorEx motor){
        pid.reset();
        pid.setTargetVelocity(0);
        motor.setPower(0);
    }

    boolean flywheelBrake = false;
    public void setFlywheelBrake(boolean brake){
        if(brake == flywheelBrake) return;
        flywheelBrake = brake;
        DcMotor.ZeroPowerBehavior zpb = brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT;
        nectarShooter.setZeroPowerBehavior(zpb);
        pollenShooter.setZeroPowerBehavior(zpb);
    }

    public Shooter(HardwareMap hwmap, Robot robot){
        this.hwmap = hwmap;
        this.robot = robot;
    }

    public void release(){
        stopper.setPosition(releaseBall);
    }

    public void block(){
        stopper.setPosition(blockBall);
    }

    public void init(){
        init(true);
    }

    public void init(boolean moveHoods){
        nectarShooter = hwmap.get(DcMotorEx.class, "nectarShooter");
        pollenShooter = hwmap.get(DcMotorEx.class, "pollenShooter");
        nectarShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelBrake = false;
        nectarHood = hwmap.get(ServoImplEx.class, "nectarHood");
        pollenHood = hwmap.get(ServoImplEx.class, "pollenHood");
        stopper = hwmap.get(ServoImplEx.class, "stopper");
        nectarHood.setPwmRange(new PwmControl.PwmRange(500, 2500));
        pollenHood.setPwmRange(new PwmControl.PwmRange(500, 2500));
        stopper.setPwmRange(new PwmControl.PwmRange(500, 2500));
        flywheelPIDFNectar = new PIDFController(0, kPNectar, kINectar, kDNectar, kSNectar, kVNectar);
        flywheelPIDFPollen = new PIDFController(0, kPPollen, kIPollen, kDPollen, kSPollen, kVPollen);
        voltageSensor = hwmap.voltageSensor.iterator().next();
        batteryVoltage = voltageSensor.getVoltage();
        if(batteryVoltage <= 0){
            batteryVoltage = nominalVoltage;
        }
        voltageTimer.reset();
        nectarShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        pollenShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        nectarHood.setDirection(Servo.Direction.REVERSE);
        //teleop skips this so nothing moves in init
        if(moveHoods){
            nectarHood.setPosition(hoodUpNectar);
            pollenHood.setPosition(hoodUpPollen);
        }
    }

    public void initLoop(){

    }

    public void start(){

    }

    public void stop(){

    }

    void aimHoods(){
        launchAngleNectar = entryLaunchAngle(hoodDistNectar, hoodMinAngleNectar);
        launchAnglePollen = entryLaunchAngle(hoodDistPollen, hoodMinAnglePollen);
        hoodAngleNectar = hoodAngleFor(launchAngleNectar, hoodMinAngleNectar, hoodMaxAngleNectar);
        hoodAnglePollen = hoodAngleFor(launchAnglePollen, hoodMinAnglePollen, hoodMaxAnglePollen);
        nectarHood.setPosition(hoodServoPosition(hoodAngleNectar, hoodMinAngleNectar, hoodMaxAngleNectar, hoodUpNectar, hoodDownNectar));
        pollenHood.setPosition(hoodServoPosition(hoodAnglePollen, hoodMinAnglePollen, hoodMaxAnglePollen, hoodUpPollen, hoodDownPollen));
    }

    void runFlywheels(boolean spin, double testingVelocityNectar, double testingVelocityPollen){
        if(spin && (robot.testingShooter || shotTableErrorNectar == null)){
            targetVelocityNectar = robot.testingShooter ? testingVelocityNectar
                    : Math.max(0, calculateShotSpeedNectar(targetDistNectar) + robot.powerAdjustmentNectar);
            runFlywheel(flywheelPIDFNectar, nectarShooter, nectarVelocity, targetVelocityNectar,
                    kPNectar, kINectar, kDNectar, kSNectar, kVNectar);
        }else{
            targetVelocityNectar = 0;
            stopFlywheel(flywheelPIDFNectar, nectarShooter);
        }

        if(spin && (robot.testingShooter || shotTableErrorPollen == null)){
            targetVelocityPollen = robot.testingShooter ? testingVelocityPollen
                    : Math.max(0, calculateShotSpeedPollen(targetDistPollen) + robot.powerAdjustmentPollen);
            runFlywheel(flywheelPIDFPollen, pollenShooter, pollenVelocity, targetVelocityPollen,
                    kPPollen, kIPollen, kDPollen, kSPollen, kVPollen);
        }else{
            targetVelocityPollen = 0;
            stopFlywheel(flywheelPIDFPollen, pollenShooter);
        }

        velocityErrorNectar = nectarVelocity - targetVelocityNectar;
        velocityErrorPollen = pollenVelocity - targetVelocityPollen;
    }

    void readVelocities(){
        nectarVelocity = nectarShooter.getVelocity();
        pollenVelocity = pollenShooter.getVelocity();
    }

    public void update(boolean aim){
        refreshShotTables();
        updateBatteryVoltage();

        //target and distance are always calculated so they show in telemetry
        calculateTargetDistsSotm();
        readVelocities();

        if(robot.testingShooter){
            nectarHood.setPosition(robot.hoodPositionTestingNectar);
            pollenHood.setPosition(robot.hoodPositionTestingPollen);
        }else if(aim){
            aimHoods();
        }else{
            nectarHood.setPosition(hoodUpNectar);
            pollenHood.setPosition(hoodUpPollen);
        }

        runFlywheels(aim, robot.flywheelSpeedTestingNectar, robot.flywheelSpeedTestingPollen);
    }

    public void update(double robotX, double robotY, double headingDeg){
        refreshShotTables();
        updateBatteryVoltage();

        //target and distance are always calculated so they show in telemetry
        calculateTargetDists(robotX, robotY, headingDeg);
        readVelocities();

        if(robot.testingShooter){
            nectarHood.setPosition(robot.hoodPositionTestingNectar);
            pollenHood.setPosition(robot.hoodPositionTestingPollen);
        }else{
            aimHoods();
        }

        runFlywheels(true, robot.flywheelSpeedTestingNectar - 60, robot.flywheelSpeedTestingPollen - 60);
    }
}
