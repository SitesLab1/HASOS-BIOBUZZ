package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Subsystems.IntT;

@TeleOp(name = "Tune PIDF Shooter", group = "Test")
public class TunePIDF extends LinearOpMode {

    // ---------- SHOOTER (adjustable from the Dashboard or the gamepad) ----------



    // ---------- SHOOTING SEQUENCE ----------

    // ---------- STEP SIZE PER PRESS ----------

    private enum State { idle, spinningUp, firing }

    // previous button states (to catch the press, not the hold)
    private boolean pUp, pDown, pLeft, pRight, pY, pA, pB, pX;

    @Override
    public void runOpMode() throws InterruptedException {
        // ---------- HARDWARE ----------
        DcMotorEx shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        DcMotorEx shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        Servo servoShooter = hardwareMap.get(Servo.class, "servoShooter");
        IntT intT = new IntT(hardwareMap);
        com.qualcomm.robotcore.hardware.VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        servoShooter.setDirection(Servo.Direction.REVERSE); // igual ao Shooter.java
        servoShooter.setPosition(TunePIDFConfig.SERVO_CLOSED);

        // ---------- STATE ----------
        State state = State.idle;
        ElapsedTime shotTimer = new ElapsedTime();
        ElapsedTime timer = new ElapsedTime();
        double targetRPM = 0;   // 0 = off
        double power = 0;

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        telemetry.addLine("Ready. Press START.");
        telemetry.update();
        waitForStart();
        timer.reset();

        while (opModeIsActive()) {
            // ---------- ADJUST WITH THE GAMEPAD ----------
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
            boolean y = gamepad1.y, a = gamepad1.a, b = gamepad1.b, x = gamepad1.x;

            if (up && !pUp) TunePIDFConfig.kV += TunePIDFConfig.STEP_KV;
            if (down && !pDown) TunePIDFConfig.kV -= TunePIDFConfig.STEP_KV;
            if (right && !pRight) TunePIDFConfig.kP += TunePIDFConfig.STEP_KP;
            if (left && !pLeft) TunePIDFConfig.kP -= TunePIDFConfig.STEP_KP;
            if (y && !pY) TunePIDFConfig.TARGET_RPM += TunePIDFConfig.STEP_RPM;
            if (a && !pA) TunePIDFConfig.TARGET_RPM -= TunePIDFConfig.STEP_RPM;
            if (b && !pB) TunePIDFConfig.kS += TunePIDFConfig.STEP_KS;
            if (x && !pX) TunePIDFConfig.kS -= TunePIDFConfig.STEP_KS;

            pUp = up; pDown = down; pLeft = left; pRight = right;
            pY = y; pA = a; pB = b; pX = x;

            // no negative values
            TunePIDFConfig.kS = Math.max(0, TunePIDFConfig.kS);
            TunePIDFConfig.kV = Math.max(0, TunePIDFConfig.kV);
            TunePIDFConfig.kP = Math.max(0, TunePIDFConfig.kP);
            TunePIDFConfig.TARGET_RPM = Math.max(0, TunePIDFConfig.TARGET_RPM);

            // ---------- SHOOTER: only changes the target ----------
            boolean pressed = gamepad1.right_trigger > TunePIDFConfig.TRIGGER_THRESHOLD;

            if (TunePIDFConfig.SPIN_ONLY) {
                targetRPM = pressed ? TunePIDFConfig.TARGET_RPM : 0;
            } else {
                // spin up -> wait SPINUP_TIME -> open the gate + start intT
                // letting go of the trigger at any step undoes everything
                switch (state) {
                    case idle:
                        if (pressed) {
                            targetRPM = TunePIDFConfig.TARGET_RPM;
                            shotTimer.reset();
                            state = State.spinningUp;
                        }
                        break;

                    case spinningUp:
                        if (!pressed) {
                            targetRPM = 0;
                            servoShooter.setPosition(TunePIDFConfig.SERVO_CLOSED);
                            intT.turnOff();
                            state = State.idle;
                        } else if (shotTimer.seconds() >= TunePIDFConfig.SPINUP_TIME) {
                            servoShooter.setPosition(TunePIDFConfig.SERVO_OPEN);
                            intT.turnOn();
                            state = State.firing;
                        }
                        break;

                    case firing:
                        if (!pressed) {
                            targetRPM = 0;
                            servoShooter.setPosition(TunePIDFConfig.SERVO_CLOSED);
                            intT.turnOff();
                            state = State.idle;
                        }
                        break;
                }
            }

            // ---------- PIDF: the only place that drives the shooter motors ----------
            double currentTPS = shooter1.getVelocity(); // shooter1's encoder doesn't work, read shooter2

            if (targetRPM > 0) {
                targetRPM = TunePIDFConfig.TARGET_RPM; // follows the Dashboard while the shooter spins
                double targetTPS = TunePIDFConfig.TARGET_RPM / 60.0 * TunePIDFConfig.TICKS_PER_REV;
                double error = targetTPS - currentTPS;

                power = TunePIDFConfig.kS * Math.signum(targetTPS)
                        + TunePIDFConfig.kV * targetTPS
                        + TunePIDFConfig.kP * error;
                power = Range.clip(power, 0.0, TunePIDFConfig.MAX_POWER);
            } else {
                power = 0;
            }

            shooter1.setPower(power);
            shooter2.setPower(power);

            // ---------- INTAKE/TRANSFER ----------
            if (state == State.idle) {
                if (gamepad1.left_trigger > TunePIDFConfig.TRIGGER_THRESHOLD) intT.turnOn();
                else intT.turnOff();
            }

            // ---------- TELEMETRY ----------
            telemetry.addData("TEST v2 - STEP_RPM read now", TunePIDFConfig.STEP_RPM);
            telemetry.addData("Target RPM", TunePIDFConfig.TARGET_RPM);
            telemetry.addData("Actual RPM", currentTPS / TunePIDFConfig.TICKS_PER_REV * 60.0);
            telemetry.addData("Power", power);
            telemetry.addData("Battery (V) -> write it in Shooter.TUNE_VOLTAGE", String.format("%.2f", battery.getVoltage()));
            telemetry.addData("kS", String.format("%.6f", TunePIDFConfig.kS));
            telemetry.addData("kV", String.format("%.6f", TunePIDFConfig.kV));
            telemetry.addData("kP", String.format("%.6f", TunePIDFConfig.kP));
            telemetry.update();
        }

        // ---------- END ----------
        shooter1.setPower(0);
        shooter2.setPower(0);
        servoShooter.setPosition(TunePIDFConfig.SERVO_CLOSED);
        intT.turnOff();
    }
}
