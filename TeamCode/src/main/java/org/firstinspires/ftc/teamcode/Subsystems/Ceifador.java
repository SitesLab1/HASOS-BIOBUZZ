package org.firstinspires.ftc.teamcode.Subsystems;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Actions;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class Ceifador {

    // ---------- Ceifador (the reaper arm) ---------
    private Servo servoLeft;
    private Servo servoRight;
    private boolean down = false;
    private boolean prevButton = false;
    private double lastPos = -1; // last position we sent to the servos

    // Editable live on the Dashboard (Config tab > Ceifador)
    public static double POS_UP = 1;     // calibrate on the robot
    public static double POS_DOWN = 0.4; // calibrate on the robot
    public static double TRAVEL_TIME = 0.40; // seconds until the arm gets there

    public Ceifador(HardwareMap hardwareMap) {
        servoLeft  = hardwareMap.get(Servo.class, "servoLeft");
        servoRight = hardwareMap.get(Servo.class, "servoRight");
        servoLeft.setDirection(Servo.Direction.REVERSE); // mirrored side
        raise();
    }

    public void raise() {
        servoLeft.setPosition(POS_UP);
        servoRight.setPosition(POS_UP);
        lastPos = POS_UP;
        down = false;
    }

    public void lower() {
        servoLeft.setPosition(POS_DOWN);
        servoRight.setPosition(POS_DOWN);
        lastPos = POS_DOWN;
        down = true;
    }

    public void toggle() {
        if (down) raise();
        else lower();
    }

    // Call every TeleOp loop: toggles only on the click
    public void control(boolean button) {
        if (button && !prevButton) toggle();
        prevButton = button;
    }

    // Call every TeleOp loop, passing the gamepad (ex: ceifador.adjust(gamepad1)).
    public void adjust(Gamepad gamepad) {
        // D-pad up/down: adjusts the RAISED position (+0.1 / -0.1)
        if (gamepad.dpadUpWasPressed())    POS_UP += 0.1;
        if (gamepad.dpadDownWasPressed())  POS_UP -= 0.1;

        // D-pad right/left: adjusts the LOWERED position (+0.1 / -0.1)
        if (gamepad.dpadRightWasPressed()) POS_DOWN += 0.1;
        if (gamepad.dpadLeftWasPressed())  POS_DOWN -= 0.1;

        refresh();
    }

    // Reapplies the current position (clamped to 0..1),
    // so whatever you edit on the Dashboard or with the D-pad takes effect right away.
    public void refresh() {
        POS_UP = Math.max(0, Math.min(1, Math.round(POS_UP * 100) / 100.0));
        POS_DOWN = Math.max(0, Math.min(1, Math.round(POS_DOWN * 100) / 100.0));
        double pos = down ? POS_DOWN : POS_UP;
        if (pos == lastPos) return; // only talk to the servo when the value changes
        lastPos = pos;
        servoLeft.setPosition(pos);
        servoRight.setPosition(pos);
    }

    public boolean isDown() { return down; }

    // ---------- Actions (Road Runner) ---------
    public Action raiseAction()  { return move(false); }

    public Action lowerAction() { return move(true); }

    private Action move(boolean toDown) {
        return new Action() {
            private double startTime = -1;

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                if (startTime < 0) {
                    startTime = Actions.now();
                    if (toDown) lower();
                    else raise();
                }
                if (Actions.now() - startTime < TRAVEL_TIME) return true;
                return false;
            }
        };
    }
}
