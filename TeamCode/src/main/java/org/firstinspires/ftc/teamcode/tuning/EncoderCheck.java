package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.MecanumDrive;

// Mostra os 4 encoders separados. Empurre o robo a mao PARA FRENTE:
// os 4 tem que AUMENTAR (positivo). Se algum diminuir, o encoder dele esta invertido.
@TeleOp(name = "EncoderCheck", group = "tuning")
public class EncoderCheck extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Usa o mesmo MecanumDrive do tune (mesmas direcoes de motor)
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        int lf0 = drive.leftFront.getCurrentPosition();
        int lb0 = drive.leftBack.getCurrentPosition();
        int rb0 = drive.rightBack.getCurrentPosition();
        int rf0 = drive.rightFront.getCurrentPosition();

        waitForStart();

        while (opModeIsActive()) {
            telemetry.addLine("Empurre o robo PARA FRENTE: os 4 tem que ficar POSITIVOS");
            telemetry.addData("leftFront  (ticks)", drive.leftFront.getCurrentPosition() - lf0);
            telemetry.addData("leftBack   (ticks)", drive.leftBack.getCurrentPosition() - lb0);
            telemetry.addData("rightBack  (ticks)", drive.rightBack.getCurrentPosition() - rb0);
            telemetry.addData("rightFront (ticks)", drive.rightFront.getCurrentPosition() - rf0);
            telemetry.update();
        }
    }
}
