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

    private static final double LIMIAR_TRIGGER = 0.1;

    // ---------- RAMPA DE POTÊNCIA (anti-brownout) ----------
    // Unidade: "potência por segundo". 4.0 = vai de 0 a 100% em 0,25 s.
    // Quanto MENOR, mais suave (e menos pico de corrente). Teste: 3 -> 5 -> 8.
    private static final double RAMPA_SUBIDA  = 4.0; // acelerando
    private static final double RAMPA_DESCIDA = 8.0; // soltando / freando
    private static final double RAMPA_GIRO    = 5.0; // rotação

    @Override
    public void runOpMode() throws InterruptedException {

        // ---------- SUBSYSTEMS ----------
        Shooter shooter = new Shooter(hardwareMap);
        IntT intT = new IntT(hardwareMap);
        Ceifador ceifador = new Ceifador(hardwareMap);

        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        double offset = 0;

        // Última potência enviada às rodas (frente, lado, giro)
        double lastX = 0, lastY = 0, lastW = 0;
        long lastNanos = System.nanoTime();

        waitForStart();

        // ---------- LOOP ----------
        while (opModeIsActive()) {

            // ---------- DRIVER ----------
            drive.updatePoseEstimate();

            if (gamepad1.options) {offset = drive.localizer.getPose().heading.toDouble();}

            Vector2d input = new Vector2d(-gamepad1.left_stick_y, -gamepad1.left_stick_x);

            Rotation2d botHeading = Rotation2d.exp(drive.localizer.getPose().heading.toDouble() - offset);

            Vector2d rotated = botHeading.inverse().times(input);

            // Rampa: limita o quanto a potência pode mudar neste loop
            long now = System.nanoTime();
            double dt = Math.min((now - lastNanos) / 1e9, 0.1); // trava dt p/ não dar salto após travada
            lastNanos = now;

            double alvoX = rotated.x, alvoY = rotated.y, alvoW = -gamepad1.right_stick_x;

            // Translação: limita o vetor (x,y) inteiro, assim a direção não entorta
            double dx = alvoX - lastX, dy = alvoY - lastY;
            double dist = Math.hypot(dx, dy);
            boolean acelerando = Math.hypot(alvoX, alvoY) > Math.hypot(lastX, lastY);
            double maxPasso = (acelerando ? RAMPA_SUBIDA : RAMPA_DESCIDA) * dt;
            if (dist > maxPasso && dist > 0) {
                lastX += dx / dist * maxPasso;
                lastY += dy / dist * maxPasso;
            } else {
                lastX = alvoX;
                lastY = alvoY;
            }

            // Giro
            double maxGiro = RAMPA_GIRO * dt;
            lastW += Math.max(-maxGiro, Math.min(maxGiro, alvoW - lastW));

            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(lastX, lastY), lastW));

            // ---------- SHOOTER ----------
            shooter.atirar(gamepad1.right_trigger); // liga, espera 2s, abre portinha + intT
            shooter.update(); // todo loop, sempre

            // ---------- INTAKE/TRANSFER (manual, só fora da sequência de tiro) ----------
            if (!shooter.ocupado()) {
                if (gamepad1.left_trigger > LIMIAR_TRIGGER) intT.ligar();
                else intT.desligar();
            }

            // ---------- CEIFADOR ----------
            ceifador.controlar(gamepad1.right_bumper);

            // ---------- TELEMETRIA ----------
            telemetry.addData("RPM alvo: ", Shooter.TARGET_RPM);
            telemetry.addData("RPM atual: ", shooter.getRPM());
            telemetry.addData("Potência shooter: ", shooter.getPower());
            telemetry.addData("Ângulação: ", Math.toDegrees(botHeading.toDouble()));
            telemetry.addData("Bateria (V): ", drive.voltageSensor.getVoltage());
            telemetry.update();
        }

        // ---------- FIM ----------
        shooter.desligar();
        shooter.update();
        intT.desligar();
    }
}