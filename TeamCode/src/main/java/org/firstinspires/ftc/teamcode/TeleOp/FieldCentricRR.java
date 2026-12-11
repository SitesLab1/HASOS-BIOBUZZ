package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Ceifador;
import org.firstinspires.ftc.teamcode.Subsystems.IntT;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

@TeleOp(name = "FieldCentric RR")
public class FieldCentricRR extends LinearOpMode {

    private static final double TRIGGER_THRESHOLD = 0.1;

    // Turn power limit (0 to 1). Turning pulls a lot of current: lower = less brownout.
    private static final double TURN_LIMIT = 0.7;

    @Override
    public void runOpMode() throws InterruptedException {

        // ---------- SUBSYSTEMS ----------
        Shooter shooter = new Shooter(hardwareMap);
        shooter.teleopMode();
        IntT intT = new IntT(hardwareMap);
        Ceifador ceifador = new Ceifador(hardwareMap);

        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        double offset = 0;

        waitForStart();

        // ---------- LOOP ----------
        while (opModeIsActive()) {

            // ---------- DRIVER ----------
            drive.updatePoseEstimate();

            if (gamepad1.options) {offset = drive.localizer.getPose().heading.toDouble();}

            Vector2d input = new Vector2d(-gamepad1.left_stick_y, -gamepad1.left_stick_x);

            Rotation2d botHeading = Rotation2d.exp(drive.localizer.getPose().heading.toDouble() - offset);

            Vector2d rotated = botHeading.inverse().times(input);

            drive.setDrivePowers(new PoseVelocity2d(rotated, -gamepad1.right_stick_x * TURN_LIMIT));

            // ---------- SHOOTER ----------
            shooter.shoot(gamepad1.right_trigger); // spin up, wait 2s, open the gate + intT
            shooter.update(); // every loop, always

            // ---------- INTAKE/TRANSFER (manual, only outside the shooting sequence) ----------
            if (!shooter.isBusy()) {
                if (gamepad1.left_trigger > TRIGGER_THRESHOLD) intT.turnOn();
                else intT.turnOff();
            }

            // ---------- CEIFADOR ----------
            ceifador.control(gamepad1.right_bumper);
            ceifador.adjust(gamepad1); // D-pad: up/down = UP position, right/left = DOWN position (±0.1)

            // ---------- TELEMETRY ----------
            telemetry.addData("Target RPM: ", Shooter.TARGET_RPM);
            telemetry.addData("Current RPM: ", shooter.getRPM());
            telemetry.addData("Shooter power: ", shooter.getPower());
            telemetry.addData("Ceifador UP: ", Ceifador.POS_UP);
            telemetry.addData("Ceifador DOWN: ", Ceifador.POS_DOWN);
            telemetry.addData("Heading: ", Math.toDegrees(botHeading.toDouble()));
            telemetry.addData("Battery (V): ", drive.voltageSensor.getVoltage());
            telemetry.update();
        }

        // ---------- END ----------
        shooter.turnOff();
        shooter.update();
        intT.turnOff();
    }
}