package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.config.Config;

// Values you can edit from the Dashboard (separate class from the OpMode)
@Config
public class TunePIDFConfig {
    // SAVED AUTO VALUES (tuned): RPM 2400 | kS 0.15 | kV 0.000295 | kP 0.00069
    // servo closed 0 / open 0.5
    public static double TICKS_PER_REV = 28;
    public static double TARGET_RPM = 2400;
    public static double kS = 0.15;       // fixed power to beat friction
    public static double kV = 0.000295;  // power per tick/s (starting point: the old kF)
    public static double kP = 0.00069;    // proportional: adjust during the test
    public static double MAX_POWER = 1.0; // safety cap
    public static boolean SPIN_ONLY = false;    // true = only spin the shooter, no servo/intT
    public static double TRIGGER_THRESHOLD = 0.1;  // trigger above this = shoot
    public static double SPINUP_TIME = 2.5;    // seconds waiting for the shooter to speed up
    public static double SERVO_CLOSED = 0;  // calibrate on the robot
    public static double SERVO_OPEN = 0.5;    // calibrate on the robot
    public static double STEP_KS = 0.005;
    public static double STEP_KV = 0.000005;
    public static double STEP_KP = 0.00001;
    public static double STEP_RPM = 20;
}
