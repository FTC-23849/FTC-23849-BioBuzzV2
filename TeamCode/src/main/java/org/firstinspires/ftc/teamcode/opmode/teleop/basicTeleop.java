package org.firstinspires.ftc.teamcode.opmode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Mecanum Drive", group = "Basic")
public class basicTeleop extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotor fl = hardwareMap.get(DcMotor.class, "frontLeft");
        DcMotor bl = hardwareMap.get(DcMotor.class, "backLeft");
        DcMotor fr = hardwareMap.get(DcMotor.class, "frontRight");
        DcMotor br = hardwareMap.get(DcMotor.class, "backRight");

        // Reverse left side so positive power = forward on all wheels.
        // If robot drives wrong, flip these to the right side instead.
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);

        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        waitForStart();

        while (opModeIsActive()) {
            double y  = -gamepad1.left_stick_y;       // forward/back (stick y is inverted)
            double x  =  gamepad1.left_stick_x * 1.1; // strafe (1.1 counters imperfect strafing)
            double rx =  gamepad1.right_stick_x;      // turn

            double denom = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);

            fl.setPower((y + x + rx) / denom);
            bl.setPower((y - x + rx) / denom);
            fr.setPower((y - x - rx) / denom);
            br.setPower((y + x - rx) / denom);

            telemetry.addData("y/x/rx", "%.2f / %.2f / %.2f", y, x, rx);
            telemetry.update();
        }
    }
}