package org.firstinspires.ftc.teamcode.opmode.Auto;

public class AutoConstants {

    public static final double INITIAL_WAIT_TIME = 1000;
    public static final double SHOOTING_START_DELAY = 500;
    public static final double SHOOTING_DELAY = 1000;
    // Extra time the gate stays open in shootWhileFlower (feeding from the flower is slower)
    public static final double FLOWER_SHOOTING_EXTRA_DELAY = 1000;

    // Delay before the flower intake comes up when parking (park and timeout park)
    public static final double PARK_FLOWER_UP_DELAY = 1000;
    public static final double LEAVE_FLOWER_UP_DELAY = 2000;
    public static final double FLOWER_WAIT_TIME = 1500;
    // How long shootWhileFlower watches for the hive before giving up (shoots as soon as it's seen)
    public static final double FLOWER_TIP_CHECK_TIME = 1000;
    public static final double INTAKE_WAIT_TIME = 500;

    public static final double TIP_DETECTION_WAIT_TIME = 500;
    public static final double TIP_DELAY = 1000;

    // Auto period length and when to give up on the routine and park (seconds, not ms)
    public static final double AUTO_DURATION_SECONDS = 30;
    public static final double PARK_TIME_LEFT_SECONDS = 3;

}
