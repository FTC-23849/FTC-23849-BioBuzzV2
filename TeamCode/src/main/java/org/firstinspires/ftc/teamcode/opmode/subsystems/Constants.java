package org.firstinspires.ftc.teamcode.opmode.subsystems;

import com.acmerobotics.dashboard.config.Config;

@Config
public class Constants {
    // Drivetrain
    public static double encoderResolution = 19.89436789;
    public static double turretLag = 0.05;
    public static double hoodLag = 0.2;
    public static double shooterLagAway = 1.32;
    public static double shooterLagToward = 0.44;
    public static double hoodLagNectar = 0.2;
    public static double shooterLagNectarAway = 0.35;
    public static double shooterLagNectarToward = 0.35;
    public static double sotmTimeOfFlight = 0.5;
    public static String[] sotmTofPointsNectar = {"25,0.604", "30,0.630", "40,0.659", "50,0.736", "60,0.810", "70,0.872", "80,0.965", "90,0.994"};
    public static String[] sotmTofPointsPollen = {"25,0.517", "30,0.544", "40,0.579", "50,0.653", "60,0.722", "70,0.778", "80,0.863", "90,0.892"};
    public static int sotmIterations = 3;
    public static double sotmVelAlpha = 0.4;
    public static double sotmVelBeta = 0.2;
    public static double sotmVelScale = 0.85;
    public static double sotmOmegaFilter = 0.3;
    public static double sotmOmegaDeadband = 9;
    public static double sotmOmegaDeadbandLow = 6;
    public static double sotmVelDeadband = 3.7;
    public static double sotmVelDeadbandLow = 0.7;
    public static double sotmBaseDt = 0.04;
    public static double sotmMaxAccel = 150;
    public static double kP_Lock = 0.21;
    public static double kP_Lock_Small = 0.12;
    public static double kD_Lock = 0.0007;
    public static double PIDDeadband = 3;
    public static double kPRot_Lock = 0.15;
    public static double kPRot_Lock_Small = 0.03;
    public static double kDRot_Lock = 0.0002;
    public static double RotLockDeadband = 5;

    // Intake
    public static double transferSpeed = 1.0;
    public static double transferSpeedAuto = 1.0;
    public static double
            intakePower = 1.000;
    public static double reverseIntakePower = -1.000;
    public static double fiveBallReversalInterval = 30;
    public static double fiveBallReversalSpeed = 0.3;
    public static double flowerIntakeDown = 0;
    public static double flowerIntakeUp = 0.41;
    // Misc

    // Shooter
    public static double blockBall = 0.83;
    public static double releaseBall = 0.57;

    public static double kPNectar = 0.0055;
    public static double kINectar = 0.0;
    public static double kDNectar = 0.0;
    public static double kSNectar = 0.05;
    public static double kVNectar = 0.00030;

    public static double kPPollen = 0.00655;
    public static double kIPollen = 0.0;
    public static double kDPollen = 0.0;
    public static double kSPollen = 0.06;
    public static double kVPollen = 0.00030;

    public static double nominalVoltage = 13.2;
    public static double maxIntegralPower = 0.2;

    public static double hoodUpNectar = 0.46;
    public static double hoodDownNectar = 0.74;
    public static double hoodDownPollen = 0.896;
    public static double hoodUpPollen = 0.966;
    public static double hoodMinAngleNectar = 2;
    public static double hoodMaxAngleNectar = 17;
    public static double hoodMinAnglePollen = 5;
    public static double hoodMaxAnglePollen = 20;

    public static double shooterHeight = 15.5;
    public static double hiveHeight = 60;
    public static double entryAngle = -30;


    // Turret
    public static double nectarTurretOffset = 130.03936/ 25.4;
    public static double pollenTurretOffset = -79.06003 / 25.4;

    public static double robotSideToCenter = 175 / 25.4; // used to be 165/25.4 added 10 cm to account for the metal thing in the corner
    public static double robotBackToCenter = 198.27613 / 25.4;

    public static double turretFrontCenterPosNectar = 0.52;
    public static double turretFrontCenterPosPollen = 0.495;
    public static double turretServoDifferenceNectar = 0;
    public static double turretServoDifferencePollen = 0;
    public static double turretTrimNectar = 0;
    public static double turretTrimPollen = 0;
    public static double rightLimitNectar = 0;
    public static double leftLimitNectar = 1;
    public static double rightLimitPollen = 0;
    public static double leftLimitPollen = 1;

    public static double turretAdjustmentStep = 0.01;
    public static double powerAdjustmentStep = 10;
    public static double flowerAdjustmentStep = 0.01;
    public static double turretRangeDeg = 350 * (60.0/20) * (42.0/115);
}
