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
    public double tof = 0;
    ElapsedTime accelTimer = new ElapsedTime();
    double accelX = 0, accelY = 0;
    double filtVelX = 0, filtVelY = 0;
    double filtOmega = 0;
    //locked pos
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

    // Robot pushed into a corner with its back against the end wall and its side against the side wall.
    // Center is (back-to-center) from the end wall and (side-to-center) from the side wall.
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

    double getOmega() {
        return filtOmega * ramp(Math.abs(filtOmega), sotmOmegaDeadbandLow, sotmOmegaDeadband);
    }

    //virtual robot center for a turret L seconds ahead
    //lever = that turret's offset along the heading, prediction is done at the turret
    //then turned back into a center pose so calculateTurretPos still works
    public Pose2D getRobotPos(double L, double lever){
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

        double predX = releaseX + releaseVelX * sotmTimeOfFlight;
        double predY = releaseY + releaseVelY * sotmTimeOfFlight;
        if (robot != null && robot.alliance != null) {
            for (int i = 0; i < sotmIterations; i++) {
                double[] goal = robot.nectarTurret.calculateGoalPos(new Pose2D(DistanceUnit.INCH, predX, predY, AngleUnit.DEGREES, 0));
                tof = interpolateTof(Math.hypot(goal[0] - predX, goal[1] - predY));
                predX = releaseX + releaseVelX * tof;
                predY = releaseY + releaseVelY * tof;
            }
        } else {
            tof = sotmTimeOfFlight;
        }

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

    private static String[] parsedTofPoints = null;
    private static double[] tofDist = null;
    private static double[] tofTime = null;

    //only reparses when the table changes so dashboard edits apply live
    private static void refreshTofTable() {
        String[] points = useBackupTof ? sotmTofPointsBackup : sotmTofPoints;
        if (tofDist != null && Arrays.equals(points, parsedTofPoints)) return;
        try {
            int n = points.length;
            double[] d = new double[n];
            double[] t = new double[n];
            for (int i = 0; i < n; i++) {
                String[] parts = points[i].split(",");
                d[i] = Double.parseDouble(parts[0].trim());
                t[i] = Double.parseDouble(parts[1].trim());
            }
            tofDist = d;
            tofTime = t;
        } catch (Exception e) {
            tofDist = new double[]{0};
            tofTime = new double[]{sotmTimeOfFlight};
        }
        parsedTofPoints = points.clone();
    }

    //distances have to be in order
    public static double interpolateTof(double dist) {
        refreshTofTable();
        double[] d = tofDist;
        double[] t = tofTime;
        int n = d.length;
        if (n == 1 || dist <= d[0]) return t[0];
        if (dist >= d[n - 1]) return t[n - 1];
        for (int i = 0; i < n - 1; i++) {
            if (dist <= d[i + 1]) {
                double f = (dist - d[i]) / (d[i + 1] - d[i]);
                return t[i] + f * (t[i + 1] - t[i]);
            }
        }
        return t[n - 1];
    }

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
        // x offset = forward pod's sideways distance from center (left +)
        // y offset = strafe pod's forward distance from center (forward +)
        // values from the Pedro Pinpoint tuner, keep in sync with pedro/Constants.localizerConfig
        pinpoint.setOffsets(3.0447688065175935, 3.9758411918099474, DistanceUnit.INCH);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.setEncoderResolution(encoderResolution, DistanceUnit.MM);
        appliedResolution = encoderResolution;
    }

    // last resolution sent to pinpoint
    double appliedResolution = -1;

    public void brake(){
        LF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    //save where we are now as the lock spot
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

    //pid back to the anchor, same math as v1
    public void runLockedPos(){
        double dt = lockTimer.seconds();
        lockTimer.reset();
        if (dt <= 0) dt = 0.001;

        Pose2D pos = pinpoint.getPosition();
        double heading = pos.getHeading(AngleUnit.DEGREES);

        //heading error, ccw positive
        double headingError = anchorHeading - heading;
        if (headingError > 180) headingError -= 360;
        else if (headingError < -180) headingError += 360;
        double headingD = (headingError - lastHeadingErrorLocked) / dt;
        double kPRot = Math.abs(headingError) < RotLockDeadband ? kPRot_Lock_Small : kPRot_Lock;
        double rotPower = kPRot * Math.signum(headingError) * Math.sqrt(Math.abs(headingError)) + kDRot_Lock * headingD;
        lastHeadingErrorLocked = headingError;

        //field error turned into robot frame (cm)
        double ex = anchorX - pos.getX(DistanceUnit.CM);
        double ey = anchorY - pos.getY(DistanceUnit.CM);
        double h = Math.toRadians(heading);
        double yError = ex * Math.cos(h) + ey * Math.sin(h);  //forward
        double xError = ex * Math.sin(h) - ey * Math.cos(h);  //right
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
        // resend resolution only when dashboard changes it
        if (encoderResolution != appliedResolution) {
            pinpoint.setEncoderResolution(encoderResolution, DistanceUnit.MM);
            appliedResolution = encoderResolution;
        }
        pinpoint.update();

        double velX = pinpoint.getVelX(DistanceUnit.INCH);
        double velY = pinpoint.getVelY(DistanceUnit.INCH);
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
        filtOmega += scaleGain(sotmOmegaFilter, steps) * (omega - filtOmega);
    }

    //gain tuned at sotmBaseDt, applied steps times
    static double scaleGain(double gain, double steps) {
        double g = Math.max(0, Math.min(1, gain));
        return 1 - Math.pow(1 - g, steps);
    }
}
