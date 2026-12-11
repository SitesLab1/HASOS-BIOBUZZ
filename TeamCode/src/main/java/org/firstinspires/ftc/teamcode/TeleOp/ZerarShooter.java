package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Sends the shooter servo to position 0 and holds it there.
 * Same direction (REVERSE) that Shooter.java uses, so the 0 here is the same 0 as on the robot.
 * Use it to mount/adjust the servo horn at position zero.
 */
@TeleOp(name = "ZerarShooter", group = "Test")
public class ZerarShooter extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        Servo servoShooter = hardwareMap.get(Servo.class, "servoShooter");
        servoShooter.setDirection(Servo.Direction.REVERSE);

        telemetry.addLine("Press PLAY to zero the shooter servo");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            servoShooter.setPosition(0);
            telemetry.addData("servoShooter", "position 0 (zeroed)");
            telemetry.update();
        }
    }
}
