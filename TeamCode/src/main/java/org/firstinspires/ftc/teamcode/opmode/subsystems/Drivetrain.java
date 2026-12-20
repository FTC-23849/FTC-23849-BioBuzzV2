package org.firstinspires.ftc.teamcode.opmode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.Arrays;
import static org.firstinspires.ftc.teamcode.opmode.subsystems.Constants.*;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

public class Drivetrain {
    public HardwareMap hwmap;
    public Robot robot;
    public DcMotorEx LF, RF, LB, RB;
    public GoBildaPinpointDriver pinpoint;
    public boolean sotm = false;
    public double tofNectar = 0, tofPollen = 0;
    ElapsedTime accelTimer = new ElapsedTime();
    public double accelX = 0, accelY = 0;
    public double filtVelX = 0, filtVelY = 0;
    public double filtOmega = 0;
    public double rawVelX = 0, rawVelY = 0, rawOmega = 0;
    double anchorX, anchorY, anchorHeading;
    double lastXErrorLocked = 0, lastYErrorLocked = 0, lastHeadingErrorLocked = 0;
    ElapsedTime lockTimer = new ElapsedTime();

    public Drivetrain(HardwareMap hwmap){
        this.hwmap = hwmap;
    }

    public void driveRobot(Gamepad gamepad) {

        double y = -gamepad.left_stick_y;
        double x = gamepad.left_stick_x * 1.1;
        double rx = gamepad.right_stick_x;

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        LF.setPower((y + x + rx) / denominator);
        LB.setPower((y - x + rx) / denominator);
        RF.setPower((y - x - rx) / denominator);
        RB.setPower((y + x - rx) / denominator);
    }

    public void relocalize(String alliance, boolean leftCorner){
        double x = 72 - robotBackToCenter;
        double y = 72 - robotSideToCenter;
        if(alliance.equals("blue")) {
            pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, x, leftCorner ? -y : y, AngleUnit.DEGREES, 180));
        } else {
            pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, -x, leftCorner ? y : -y, AngleUnit.DEGREES, 0));
        }
    }
    public void recalibrate(){
        pinpoint.recalibrateIMU();
    }

    //real robot center, no prediction
    public Pose2D getRobotPos(){
        return pinpoint.getPosition();
    }

    static double ramp(double value, double low, double high) {
        if (high <= low) return value >= high ? 1 : 0;
        return Math.max(0, Math.min(1, (value - low) / (high - low)));
    }

    //0 = driving toward the goal, 1 = driving away, fades in between
    public double awayFraction(double goalX, double goalY) {
        if (!sotm) return 0.5;
        Pose2D pos = pinpoint.getPosition();
        double dx = pos.getX(DistanceUnit.INCH) - goalX;
        double dy = pos.getY(DistanceUnit.INCH) - goalY;
        double d = Math.hypot(dx, dy);
        if (d < 1e-6) return 0.5;
        double radial = (filtVelX * dx + filtVelY * dy) / d;
        return ramp(radial, -sotmVelDeadband, sotmVelDeadband);
    }

    double getOmega() {
        return filtOmega * ramp(Math.abs(filtOmega), sotmOmegaDeadbandLow, sotmOmegaDeadband);
    }

    //virtual robot center for a turret L seconds ahead
    //lever = that turret's offset along the heading, prediction is done at the turret
    //then turned back into a center pose so calculateTurretPos still works
    //nectar picks which tof table to use
    public Pose2D getRobotPos(double L, double lever, boolean nectar){
        Pose2D pos = pinpoint.getPosition();
        double heading = pos.getHeading(AngleUnit.DEGREES);
        if (!sotm) {
            return pos;
        }
        double velocityX = filtVelX;
        double velocityY = filtVelY;
        double k = ramp(Math.hypot(velocityX, velocityY), sotmVelDeadbandLow, sotmVelDeadband);
        velocityX *= k;
        velocityY *= k;

        //constant accel, clamped, never predicts past stopping
        double ax = accelX * k;
        double ay = accelY * k;
        double aMag = Math.hypot(ax, ay);
        if (aMag > sotmMaxAccel) {
            ax *= sotmMaxAccel / aMag;
            ay *= sotmMaxAccel / aMag;
            aMag = sotmMaxAccel;
        }
        double Le = L;
        double dot = velocityX * ax + velocityY * ay;
        if (dot < 0 && aMag > 1e-6) {
            Le = Math.min(L, -dot / (aMag * aMag));
        }
        double velX = velocityX + ax * Le;
        double velY = velocityY + ay * Le;
        double dispX = velocityX * Le + 0.5 * ax * Le * Le;
        double dispY = velocityY * Le + 0.5 * ay * Le * Le;

        double omega = getOmega();
        double releaseHeading = heading + omega * L;
        double rx = lever * Math.cos(Math.toRadians(releaseHeading));
        double ry = lever * Math.sin(Math.toRadians(releaseHeading));

        double releaseX = pos.getX(DistanceUnit.INCH) + dispX + rx;
        double releaseY = pos.getY(DistanceUnit.INCH) + dispY + ry;
        double releaseVelX = (velX - Math.toRadians(omega) * ry) * sotmVelScale;
        double releaseVelY = (velY + Math.toRadians(omega) * rx) * sotmVelScale;

        double tof = sotmTimeOfFlight;
        double predX = releaseX + releaseVelX * tof;
        double predY = releaseY + releaseVelY * tof;
        if (robot != null && robot.alliance != null) {
            TofTable table = nectar ? nectarTof : pollenTof;
            for (int i = 0; i < sotmIterations; i++) {
                double[] goal = robot.nectarTurret.calculateGoalPos(new Pose2D(DistanceUnit.INCH, predX, predY, AngleUnit.DEGREES, 0));
                tof = table.interpolate(Math.hypot(goal[0] - predX, goal[1] - predY));
                predX = releaseX + releaseVelX * tof;
                predY = releaseY + releaseVelY * tof;
            }
        }
        if (nectar) tofNectar = tof;
        else tofPollen = tof;

        //back out the lever so the turret lands on the predicted spot
        return new Pose2D(DistanceUnit.INCH, predX - rx, predY - ry,
                AngleUnit.DEGREES, releaseHeading);
    }

    public double getRobotAngle(double L){
        double angle = getRobotAngle();
        if (sotm) {
            angle += getOmega() * L;
        }
        return ((angle % 360) + 360) % 360;
    }

    //one table per shooter, distance -> time of flight
    static class TofTable {
        final boolean nectar;
        String[] parsedPoints = null;
        double[] dist = null;
        double[] time = null;

        TofTable(boolean nectar) {
            this.nectar = nectar;
        }

        //only reparses when the table changes so dashboard edits apply live
        void refresh() {
            String[] points = nectar ? sotmTofPointsNectar : sotmTofPointsPollen;
            if (dist != null && Arrays.equals(points, parsedPoints)) return;
            try {
                int n = points.length;
                double[] d = new double[n];
                double[] t = new double[n];
                for (int i = 0; i < n; i++) {
                    String[] parts = points[i].split(",");
                    d[i] = Double.parseDouble(parts[0].trim());
                    t[i] = Double.parseDouble(parts[1].trim());
                }
                dist = d;
                time = t;
            } catch (Exception e) {
                dist = new double[]{0};
                time = new double[]{sotmTimeOfFlight};
            }
            parsedPoints = points.clone();
        }

        //distances have to be in order
        double interpolate(double x) {
            refresh();
            double[] d = dist;
            double[] t = time;
            int n = d.length;
            if (n == 1 || x <= d[0]) return t[0];
            if (x >= d[n - 1]) return t[n - 1];
            for (int i = 0; i < n - 1; i++) {
                if (x <= d[i + 1]) {
                    double f = (x - d[i]) / (d[i + 1] - d[i]);
                    return t[i] + f * (t[i + 1] - t[i]);
                }
            }
            return t[n - 1];
        }
    }

    static final TofTable nectarTof = new TofTable(true);
    static final TofTable pollenTof = new TofTable(false);

    public double getRobotAngle(){
        double signedAngle = pinpoint.getHeading(AngleUnit.DEGREES);
        double unsignedAngle = signedAngle;
        if (unsignedAngle < 0) {
            unsignedAngle+=360;
        }
        return  unsignedAngle;
    }

    public void init(){
        LF = hwmap.get(DcMotorEx.class, "LF");
        RF = hwmap.get(DcMotorEx.class, "RF");
        LB = hwmap.get(DcMotorEx.class, "LB");
        RB = hwmap.get(DcMotorEx.class, "RB");
        LF.setDirection(DcMotorEx.Direction.REVERSE);
        LB.setDirection(DcMotorEx.Direction.REVERSE);
        brake();
        pinpoint = hwmap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(3.0447688065175935, 3.9758411918099474, DistanceUnit.INCH);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.setEncoderResolution(encoderResolution, DistanceUnit.MM);
        appliedResolution = encoderResolution;
    }

    double appliedResolution = -1;

    public void brake(){
        LF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setAnchor(){
        Pose2D pos = pinpoint.getPosition();
        anchorX = pos.getX(DistanceUnit.CM);
        anchorY = pos.getY(DistanceUnit.CM);
        anchorHeading = pos.getHeading(AngleUnit.DEGREES);
        lastXErrorLocked = 0;
        lastYErrorLocked = 0;
        lastHeadingErrorLocked = 0;
        lockTimer.reset();
    }

    public void runLockedPos(){
        double dt = lockTimer.seconds();
        lockTimer.reset();
        if (dt <= 0) dt = 0.001;

        Pose2D pos = pinpoint.getPosition();
        double heading = pos.getHeading(AngleUnit.DEGREES);

        double headingError = anchorHeading - heading;
        if (headingError > 180) headingError -= 360;
        else if (headingError < -180) headingError += 360;
        double headingD = (headingError - lastHeadingErrorLocked) / dt;
        double kPRot = Math.abs(headingError) < RotLockDeadband ? kPRot_Lock_Small : kPRot_Lock;
        double rotPower = kPRot * Math.signum(headingError) * Math.sqrt(Math.abs(headingError)) + kDRot_Lock * headingD;
        lastHeadingErrorLocked = headingError;

        double ex = anchorX - pos.getX(DistanceUnit.CM);
        double ey = anchorY - pos.getY(DistanceUnit.CM);
        double h = Math.toRadians(heading);
        double yError = ex * Math.cos(h) + ey * Math.sin(h);
        double xError = ex * Math.sin(h) - ey * Math.cos(h);
        double dist = Math.hypot(ex, ey);

        double xD = (xError - lastXErrorLocked) / dt;
        double yD = (yError - lastYErrorLocked) / dt;
        double kPLock = dist < PIDDeadband ? kP_Lock_Small : kP_Lock;
        double xPower = kPLock * Math.signum(xError) * Math.sqrt(Math.abs(xError)) + kD_Lock * xD;
        double yPower = kPLock * Math.signum(yError) * Math.sqrt(Math.abs(yError)) + kD_Lock * yD;
        lastXErrorLocked = xError;
        lastYErrorLocked = yError;

        LF.setPower(Math.max(-1, Math.min(1, yPower + xPower - rotPower)));
        RF.setPower(Math.max(-1, Math.min(1, yPower - xPower + rotPower)));
        LB.setPower(Math.max(-1, Math.min(1, yPower - xPower - rotPower)));
        RB.setPower(Math.max(-1, Math.min(1, yPower + xPower + rotPower)));
    }

    public void initLoop(){

    }

    public void start(){

    }

    public void stop(){

    }

    public void update(boolean sotm){
        this.sotm = sotm;
        if (encoderResolution != appliedResolution) {
            pinpoint.setEncoderResolution(encoderResolution, DistanceUnit.MM);
            appliedResolution = encoderResolution;
        }
        pinpoint.update();

        double velX = pinpoint.getVelX(DistanceUnit.INCH);
        double velY = pinpoint.getVelY(DistanceUnit.INCH);
        rawVelX = velX;
        rawVelY = velY;
        double dt = Math.min(accelTimer.seconds(), 0.2);
        accelTimer.reset();
        double steps = dt / sotmBaseDt;
        //alpha-beta filter for velocity and accel
        if (dt > 0) {
            double alpha = scaleGain(sotmVelAlpha, steps);
            double beta = scaleGain(sotmVelBeta, steps);
            double predVelX = filtVelX + accelX * dt;
            double predVelY = filtVelY + accelY * dt;
            double resX = velX - predVelX;
            double resY = velY - predVelY;
            filtVelX = predVelX + alpha * resX;
            filtVelY = predVelY + alpha * resY;
            accelX += (beta / dt) * resX;
            accelY += (beta / dt) * resY;
        }
        double omega = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        rawOmega = omega;
        filtOmega += scaleGain(sotmOmegaFilter, steps) * (omega - filtOmega);
    }

    //gain tuned at sotmBaseDt, applied steps times
    static double scaleGain(double gain, double steps) {
        double g = Math.max(0, Math.min(1, gain));
        return 1 - Math.pow(1 - g, steps);
    }
}
