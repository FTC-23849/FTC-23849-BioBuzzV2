package org.firstinspires.ftc.teamcode.opmode.subsystems;

import com.acmerobotics.dashboard.config.Config;

@Config
public class Constants {
    // Drivetrain
    public static double turretLag = 0.1;
    public static double hoodLag = 0.2;
    public static double shooterLag = 0.2;
    public static double sotmTimeOfFlight = 0.5;
    public static String[] sotmTofPoints = {"20,0.38", "35,0.69", "50,0.675", "60,0.80", "75,0.76", "89,0.79"};
    public static String[] sotmTofPointsBackup = {"20,0.36", "35,0.59", "50,0.675", "60,0.74", "75,0.76", "89,0.78"};
    public static boolean useBackupTof = false;
    public static int sotmIterations = 3;
    public static double sotmVelAlpha = 0.6;
    public static double sotmVelBeta = 0.023;
    public static double sotmVelScale = 0.7;
    public static double sotmOmegaFilter = 0.3;
    public static double sotmOmegaDeadband = 5.73;
    public static double sotmOmegaDeadbandLow = 2;
    public static double sotmVelDeadband = 6;
    public static double sotmVelDeadbandLow = 2;
    public static double sotmBaseDt = 0.04;
    public static double sotmMaxAccel = 150;

    // Intake
    public static double transferSpeed = 1.0;
    public static double transferSpeedAuto = 1.0;
    public static double
            intakePower = 1.000;
    public static double reverseIntakePower = -1.000;
    public static double flowerIntakeDown = 0.71;
    public static double flowerIntakeUp = 0.97;
    // Misc

    // Shooter
    public static double blockBall = 0.71;
    public static double releaseBall = 0.53;

    public static double kPNectar = 0.01;
    public static double kINectar = 0.0;
    public static double kDNectar = 0.0;
    public static double kSNectar = 0.05;
    public static double kVNectar = 0.00030;

    public static double kPPollen = 0.0045;
    public static double kIPollen = 0.0;
    public static double kDPollen = 0.0;
    public static double kSPollen = 0.06;
    public static double kVPollen = 0.00030;

    public static double nominalVoltage = 13.2;
    public static double maxIntegralPower = 0.2;

    public static double hoodUpNectar = 0.36;
    public static double hoodDownNectar = 0.56;
    public static double hoodUpPollen = 0.06;
    public static double hoodDownPollen = 0.26;
    public static double hoodMinAngle = 5;
    public static double hoodMaxAngle = 20;
    //linear hood distances (inches)
    public static double hoodLinearMinDist = 20;
    public static double hoodLinearMaxDist = 90;

    public static double shooterHeight = 369 / 25.4;
    public static double hiveHeight = 60;
    public static double entryAngle = -30;
    public static double hoodLogicDistThreshold = 60;
    public static double closeShotDist = 25;
    public static double closeLaunchAngle = 70.1;


    // Turret
    public static double nectarTurretOffset = 95.645732/ 25.4;
    public static double pollenTurretOffset = -94.02523 / 25.4;

    public static double robotSideToCenter = 208.728 / 25.4;
    public static double robotBackToCenter = 172.35 / 25.4;

    public static double turretFrontCenterPosNectar = 0.515;
    public static double turretFrontCenterPosPollen = 0.5;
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
    public static double turretRangeDeg = 350 * (60.0/20) * (42.0/115);
}
