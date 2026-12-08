package org.firstinspires.ftc.teamcode.Autonomous;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Ceifador;
import org.firstinspires.ftc.teamcode.Subsystems.IntT;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

@Autonomous(name = "Bside", group = "Autonomous")
public class BSide extends LinearOpMode {
    //Mesmos números do RSide, com o campo girado 180° (Blue = Red rotacionado)
    private static Pose2d visualizer(double x, double y, double headingDeg) {
        return new Pose2d(72 - y, x - 72, Math.toRadians(headingDeg + 90));
    }

    // Pontos do Pedro (x, y, heading em graus), copiados na mesma ordem.
    //Robo ENCOSTADO na parede (o shooter e o angulo dele sao fixos), mas deslizado 1,4" pela parede
    //(x=60.0 em vez de 58.63) para nao comecar em cima da flower: folga de ~0,7" dela (mais perto = o tiro continua acertando a hive).
    //path1 e point2Start usam o mesmo x, para a re inicial continuar reta.
    private final Pose2d start       = visualizer(60.0, 133.1619, 90);
    private final Pose2d path1       = visualizer(60.0, 113.1131, 90);
    private final Pose2d point2Start = visualizer(60.0, 113.1131, 180); // gira parado 90 -> 180
    private final Pose2d point2      = visualizer(46.5952, 112.8554, 180);
    private final Pose2d point3Start = visualizer(46.5952, 112.8554, 90);  // gira parado 180 -> 90
    private final Pose2d point3      = visualizer(46.6687, 128.4537, 90);
    private final Pose2d point4      = visualizer(47.2613, 126.3053, 105.4223);
    private final Pose2d point5      = visualizer(10.2604, 108.6079, -154.4384);

    @Override
    public void runOpMode() {

//        Sistemas
        MecanumDrive drive = new MecanumDrive(hardwareMap, start);
        Ceifador ceifador = new Ceifador(hardwareMap);
        IntT intT = new IntT(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);

//        Trajetoria
        Action trajetoria = drive.actionBuilder(start)

                .stopAndAdd(shooter.atirarTemp(4))

                .strafeTo(path1.position)

                .turnTo(point2Start.heading.toDouble())
                .strafeTo(point2.position)

                .turnTo(point3Start.heading.toDouble())
                //Ceifador desce enquanto anda ate a flower (sem esperar parado)
                .afterTime(0, ceifador.ceifadorDown())
                .strafeTo(point3.position)

                .turnTo(point4.heading.toDouble())
                .strafeTo(point4.position)
                .stopAndAdd(shooter.atirarTemp(4))

                //Primeiro gira (para longe da flower) e SO DEPOIS sobe o ceifador:
                //subindo virado para a flower ele bate e quebra
                .turnTo(point5.heading.toDouble())
                .stopAndAdd(ceifador.ceifadorUp())
                .strafeTo(point5.position)

                .build();

        waitForStart();
        if (isStopRequested()) return;

        Actions.runBlocking(trajetoria);
    }
}
