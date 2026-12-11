package org.firstinspires.ftc.teamcode.Subsystems;


import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Actions;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class Shooter {
    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private Servo servoShooter;
    private IntT intT;

    // ---------- SHOOTER ----------
    public static double TICKS_PER_REV = 28;
    public static double MAX_POWER = 1.0; // safety cap

    // BATTERY COMPENSATION
    // kS/kV/kP below were tuned with the battery at TUNE_VOLTAGE. When the battery is
    // weaker, the power gets multiplied by TUNE_VOLTAGE / current voltage.
    // When you retune in TunePIDF, write down the "Battery" voltage it shows and put it here.
    public static boolean BATTERY_COMP = true;
    public static double TUNE_VOLTAGE = 13.6;
    public static double MIN_VOLTAGE = 9.0;      // below this we ignore the reading (bad read / short dip)
    public static double MAX_COMP = 1.3;         // cap on the compensation factor
    public static double VOLTAGE_READ_INTERVAL = 0.25; // seconds between voltage reads (the read is slow)

    // AUTO (tuned, don't touch)
    public static double AUTO_RPM = 2400;
    public static double AUTO_kS = 0.15;
    public static double AUTO_kV = 0.000295;
    public static double AUTO_kP = 0.00069;

    // TELEOP (higher RPM: retune in TunePIDF and paste here)
    public static double TELEOP_RPM = 2440;
    public static double TELEOP_kS = 0.15;
    public static double TELEOP_kV = 0.000260;
    public static double TELEOP_kP = 0.00064;

    // values in use (the mode picks which set applies). Default = auto.
    public static double TARGET_RPM = AUTO_RPM;
    public static double kS = AUTO_kS;
    public static double kV = AUTO_kV;
    public static double kP = AUTO_kP;

    public void autoMode() {
        TARGET_RPM = AUTO_RPM; kS = AUTO_kS; kV = AUTO_kV; kP = AUTO_kP;
    }

    public void teleopMode() {
        TARGET_RPM = TELEOP_RPM; kS = TELEOP_kS; kV = TELEOP_kV; kP = TELEOP_kP;
    }

    // ---------- SHOOTING SEQUENCE ----------
    public static boolean SPIN_ONLY = false;        // true = TunePIDF only spins the shooter, no servo/intT
    public static double TRIGGER_THRESHOLD = 0.1;   // trigger above this = shoot
    public static double SPINUP_TIME = 2.5;         // seconds waiting for the shooter to speed up
    public static double SERVO_CLOSED = 0;          // calibrate on the robot
    public static double SERVO_OPEN = 0.5;          // calibrate on the robot

    private enum State { idle, spinningUp, firing }
    private State state = State.idle;
    private ElapsedTime shotTimer = new ElapsedTime();

    private VoltageSensor voltageSensor;
    private ElapsedTime voltageTimer = new ElapsedTime();
    private double voltage = TUNE_VOLTAGE;

    private double targetRPM = 0;
    private double power = 0;

    public Shooter(HardwareMap hardwareMap) {
        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        servoShooter = hardwareMap.get(Servo.class, "servoShooter");
        intT = new IntT(hardwareMap);
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        voltage = voltageSensor.getVoltage();

        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        servoShooter.setPosition(SERVO_CLOSED);
        servoShooter.setDirection(Servo.Direction.REVERSE);
        autoMode(); // default is auto. TeleOp calls teleopMode().
    }

    // ---------- COMMANDS: they only change the target ----------
    public void turnOn() {
        targetRPM = TARGET_RPM;
    }

    public void turnOff() {
        targetRPM = 0;
    }

    // ---------- SEQUENCE: call every loop with gamepad.right_trigger ----------
    // spin up the shooter -> wait SPINUP_TIME -> open the gate + start intT
    // letting go of the trigger at any step undoes everything
    public void shoot(double trigger) {
        boolean pressed = trigger > TRIGGER_THRESHOLD;

        switch (state) {
            case idle:
                if (pressed) {
                    turnOn();
                    shotTimer.reset();
                    state = State.spinningUp;
                }
                break;

            case spinningUp:
                if (!pressed) {
                    stop();
                } else if (shotTimer.seconds() >= SPINUP_TIME) {
                    servoShooter.setPosition(SERVO_OPEN);
                    intT.turnOn();
                    state = State.firing;
                }
                break;

            case firing:
                if (!pressed) {
                    stop();
                }
                break;
        }
    }

    private void stop() {
        turnOff();
        servoShooter.setPosition(SERVO_CLOSED);
        intT.turnOff();
        state = State.idle;
    }

    // true while the sequence owns intT (TeleOp shouldn't touch it)
    public boolean isBusy() {
        return state != State.idle;
    }

    // ---------- PIDF: the only place that drives the shooter motors ----------
    public void update() {
        // STEP 1: measure (same encoder TunePIDF uses)
        double currentTPS = shooter1.getVelocity();

        // STEP 2: decide the power
        if (targetRPM > 0) {
            targetRPM = TARGET_RPM; // telemetry follows the Dashboard
            double targetTPS = TARGET_RPM / 60.0 * TICKS_PER_REV; // read live, so you can change it from the Dashboard while it spins
            double error = targetTPS - currentTPS;

            power = kS * Math.signum(targetTPS) + kV * targetTPS + kP * error;
            power *= batteryFactor();
            power = Range.clip(power, 0.0, MAX_POWER);
        } else {
            power = 0;
        }

        // STEP 3: apply
        shooter1.setPower(power);
        shooter2.setPower(power);
    }

    // factor = TUNE_VOLTAGE / current voltage (above 1 with a weak battery).
    // Reads the voltage every VOLTAGE_READ_INTERVAL seconds.
    private double batteryFactor() {
        if (voltageTimer.seconds() >= VOLTAGE_READ_INTERVAL) {
            voltage = voltageSensor.getVoltage();
            voltageTimer.reset();
        }
        if (!BATTERY_COMP || voltage < MIN_VOLTAGE) return 1.0;
        return Range.clip(TUNE_VOLTAGE / voltage, 1.0 / MAX_COMP, MAX_COMP);
    }

    // ---------- READINGS (telemetry) ----------
    public double getVoltage() {
        return voltage;
    }

    public double getRPM() {
        return shooter1.getVelocity() / TICKS_PER_REV * 60.0;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getPower() {
        return power;
    }

    public Action shootFor(double seconds) {

        return new Action() {

            private double startTime = -1;

            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                if (startTime < 0) {
                    startTime = Actions.now();
                }
                shoot(1.0);
                update();
                if (Actions.now() - startTime < seconds) return true;
                shoot(0);
                update();
                return false;
            }
        };
    }

    // Two bursts: the shooter keeps spinning the whole time (no new spin-up), only the gate and intT stop during the pause.
    // Ex: shootInBursts(3.5, 0.5, 1.5) = 0 to 3.5 s (2.5 s spin-up + 1 s firing), 0.5 s paused, 1.5 s firing. 5.5 s total.
    public Action shootInBursts(double burst1, double pause, double burst2) {
        return new Action() {
            private double startTime = -1;

            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                if (startTime < 0) {
                    startTime = Actions.now();
                }
                double t = Actions.now() - startTime;

                if (t < burst1 + pause + burst2) {
                    turnOn();
                    boolean firing = (t >= SPINUP_TIME && t < burst1) || t >= burst1 + pause;
                    servoShooter.setPosition(firing ? SERVO_OPEN : SERVO_CLOSED);
                    if (firing) {
                        intT.turnOn();
                    } else {
                        intT.turnOff();
                    }
                    update();
                    return true;
                }
                stop();
                update();
                return false;
            }
        };
    }
}
