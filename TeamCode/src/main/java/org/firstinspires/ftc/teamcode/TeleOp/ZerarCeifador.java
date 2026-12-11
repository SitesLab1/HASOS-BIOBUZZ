package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

// Holds both ceifador servos at position 0 so you can mount/adjust the arm.
// How to use: with the arm OFF the servo, run this OpMode, fit the arm at the
// position you want to call "zero" and tighten the screw. Then tune
// POS_UP and POS_DOWN on the Dashboard starting from that zero.
@TeleOp(name = "Zerar Ceifador", group = "Test")
public class ZerarCeifador extends LinearOpMode {

    @Override
    public void runOpMode() {
        Servo servoLeft = hardwareMap.get(Servo.class, "servoLeft");
        Servo servoRight = hardwareMap.get(Servo.class, "servoRight");
        servoLeft.setDirection(Servo.Direction.REVERSE); // same mirrored side as Ceifador.java

        telemetry.addLine("Servos go to 0 as soon as you press PLAY.");
        telemetry.addLine("A = position 0 | B = position 0.5 (middle, to check)");
        telemetry.update();

        waitForStart();

        double pos = 0;
        while (opModeIsActive()) {
            if (gamepad1.a) pos = 0;
            if (gamepad1.b) pos = 0.5;

            servoLeft.setPosition(pos);
            servoRight.setPosition(pos);

            telemetry.addData("Servo position: ", pos);
            telemetry.update();
        }
    }
}
