package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.config.Config;

// Variaveis ajustaveis pelo Dashboard (classe separada do OpMode)
@Config
public class TunePIDFConfig {
    public static double TICKS_PER_REV = 28;
    public static double TARGET_RPM = 2580;
    public static double kS = 0.14;       // potência fixa pra vencer o atrito
    public static double kV = 0.00035;  // potência por tick/s (ponto de partida: antigo kF)
    public static double kP = 0.0002;    // proporcional: ajustar no teste
    public static double MAX_POWER = 1.0; // trava de segurança
    public static boolean SO_GIRAR = false;     // true = só gira o shooter, sem servo/intT
    public static double LIMIAR_TRIGGER = 0.1;  // gatilho acima disso = atirar
    public static double TEMPO_SPINUP = 3.0;    // segundos esperando o shooter acelerar
    public static double SERVO_FECHADO = 0.24;  // calibrar no robô
    public static double SERVO_ABERTO = 0.0;    // calibrar no robô
    public static double PASSO_KS = 0.005;
    public static double PASSO_KV = 0.00002;
    public static double PASSO_KP = 0.00002;
    public static double PASSO_RPM = 20;
}
