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

@TeleOp(name = "Tune PIDF Shooter", group = "Teste")
public class TunePIDF extends LinearOpMode {

    // ---------- SHOOTER (ajustáveis pelo Dashboard ou pelo controle) ----------



    // ---------- SEQUÊNCIA DE TIRO ----------

    // ---------- TAMANHO DO PASSO DE CADA APERTO ----------

    private enum Estado { parado, acelerando, atirando }

    // estado anterior dos botões (pra detectar só o aperto, não o segurar)
    private boolean pUp, pDown, pLeft, pRight, pY, pA, pB, pX;

    @Override
    public void runOpMode() throws InterruptedException {
        // ---------- HARDWARE ----------
        DcMotorEx shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        DcMotorEx shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        Servo servoShooter = hardwareMap.get(Servo.class, "servoShooter");
        IntT intT = new IntT(hardwareMap);

        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        servoShooter.setPosition(TunePIDFConfig.SERVO_FECHADO);

        // ---------- ESTADO ----------
        Estado estado = Estado.parado;
        ElapsedTime timerTiro = new ElapsedTime();
        ElapsedTime timer = new ElapsedTime();
        double targetRPM = 0;   // 0 = desligado
        double power = 0;

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        telemetry.addLine("Pronto. Aperte START.");
        telemetry.update();
        waitForStart();
        timer.reset();

        while (opModeIsActive()) {
            // ---------- AJUSTE PELO CONTROLE ----------
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
            boolean y = gamepad1.y, a = gamepad1.a, b = gamepad1.b, x = gamepad1.x;

            if (up && !pUp) TunePIDFConfig.kV += TunePIDFConfig.PASSO_KV;
            if (down && !pDown) TunePIDFConfig.kV -= TunePIDFConfig.PASSO_KV;
            if (right && !pRight) TunePIDFConfig.kP += TunePIDFConfig.PASSO_KP;
            if (left && !pLeft) TunePIDFConfig.kP -= TunePIDFConfig.PASSO_KP;
            if (y && !pY) TunePIDFConfig.TARGET_RPM += TunePIDFConfig.PASSO_RPM;
            if (a && !pA) TunePIDFConfig.TARGET_RPM -= TunePIDFConfig.PASSO_RPM;
            if (b && !pB) TunePIDFConfig.kS += TunePIDFConfig.PASSO_KS;
            if (x && !pX) TunePIDFConfig.kS -= TunePIDFConfig.PASSO_KS;

            pUp = up; pDown = down; pLeft = left; pRight = right;
            pY = y; pA = a; pB = b; pX = x;

            // sem valores negativos
            TunePIDFConfig.kS = Math.max(0, TunePIDFConfig.kS);
            TunePIDFConfig.kV = Math.max(0, TunePIDFConfig.kV);
            TunePIDFConfig.kP = Math.max(0, TunePIDFConfig.kP);
            TunePIDFConfig.TARGET_RPM = Math.max(0, TunePIDFConfig.TARGET_RPM);

            // ---------- SHOOTER: só muda o alvo ----------
            boolean apertado = gamepad1.right_trigger > TunePIDFConfig.LIMIAR_TRIGGER;

            if (TunePIDFConfig.SO_GIRAR) {
                targetRPM = apertado ? TunePIDFConfig.TARGET_RPM : 0;
            } else {
                // liga shooter -> espera TunePIDFConfig.TEMPO_SPINUP -> abre portinha + liga intT
                // soltar o gatilho em qualquer etapa desfaz tudo
                switch (estado) {
                    case parado:
                        if (apertado) {
                            targetRPM = TunePIDFConfig.TARGET_RPM;
                            timerTiro.reset();
                            estado = Estado.acelerando;
                        }
                        break;

                    case acelerando:
                        if (!apertado) {
                            targetRPM = 0;
                            servoShooter.setPosition(TunePIDFConfig.SERVO_FECHADO);
                            intT.desligar();
                            estado = Estado.parado;
                        } else if (timerTiro.seconds() >= TunePIDFConfig.TEMPO_SPINUP) {
                            servoShooter.setPosition(TunePIDFConfig.SERVO_ABERTO);
                            intT.ligar();
                            estado = Estado.atirando;
                        }
                        break;

                    case atirando:
                        if (!apertado) {
                            targetRPM = 0;
                            servoShooter.setPosition(TunePIDFConfig.SERVO_FECHADO);
                            intT.desligar();
                            estado = Estado.parado;
                        }
                        break;
                }
            }

            // ---------- PIDF: único lugar que mexe nos motores do shooter ----------
            double currentTPS = shooter1.getVelocity(); // encoder do shooter1 não funciona, lê do shooter2

            if (targetRPM > 0) {
                targetRPM = TunePIDFConfig.TARGET_RPM; // acompanha o Dashboard com o shooter girando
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
            if (estado == Estado.parado) {
                if (gamepad1.left_trigger > TunePIDFConfig.LIMIAR_TRIGGER) intT.ligar();
                else intT.desligar();
            }

            // ---------- TELEMETRIA ----------
            telemetry.addData("TESTE v2 - PASSO_RPM lido agora", TunePIDFConfig.PASSO_RPM);
            telemetry.addData("Target RPM", TunePIDFConfig.TARGET_RPM);
            telemetry.addData("Actual RPM", currentTPS / TunePIDFConfig.TICKS_PER_REV * 60.0);
            telemetry.addData("Power", power);
            telemetry.addData("kS", String.format("%.5f", TunePIDFConfig.kS));
            telemetry.addData("kV", String.format("%.5f", TunePIDFConfig.kV));
            telemetry.addData("kP", String.format("%.5f", TunePIDFConfig.kP));
            telemetry.update();
        }

        // ---------- FIM ----------
        shooter1.setPower(0);
        shooter2.setPower(0);
        servoShooter.setPosition(TunePIDFConfig.SERVO_FECHADO);
        intT.desligar();
    }
}
