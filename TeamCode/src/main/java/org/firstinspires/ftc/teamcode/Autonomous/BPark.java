package org.firstinspires.ftc.teamcode.Autonomous;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

@Autonomous(name = "BPark", group = "Autonomous")
public class BPark extends LinearOpMode {

    //Mesmos números do RPark, com o campo girado 180° (Blue = Red rotacionado)
    private static Pose2d visualizer(double x, double y, double headingDeg) {
        return new Pose2d(72 - y, x - 72, Math.toRadians(headingDeg + 90));
    }

    //Pose Inicial/Ponto de Partida (mesmo ponto de partida do RedComp/BlueComp)
    private final Pose2d start = visualizer(56, 8, -90);

    //Rota so com retas no eixo do robo (frente/re) e giros de 90 graus, sem strafe
    //(strafe e diagonal forcam muito as rodas e causam brownout)

    //1) sai da parede de re, para poder girar sem bater
    private final Pose2d p1 = visualizer(56, 16, -90);
    //2) gira e anda reto pela lateral, passando longe da estrutura do meio
    private final Pose2d p2 = visualizer(18, 16, 180);
    //3) gira e anda reto por baixo da flower (hexagono) da borda de cima
    private final Pose2d p3 = visualizer(18, 107, 90);
    //4) gira e anda reto ate a zona de park
    private final Pose2d p4 = visualizer(10, 107, 180);

    @Override
    public void runOpMode() {

//        Sistemas
        MecanumDrive drive = new MecanumDrive(hardwareMap, start);
        Shooter shooter = new Shooter(hardwareMap);

//        Trajetoria
        Action trajetoria = drive.actionBuilder(start)

                .stopAndAdd(shooter.atirarTemp(4))

                .strafeTo(p1.position)

                .turnTo(p2.heading.toDouble())
                .strafeTo(p2.position)

                .turnTo(p3.heading.toDouble())
                .strafeTo(p3.position)

                .turnTo(p4.heading.toDouble())
                .strafeTo(p4.position)

                .build();

        waitForStart();
        if (isStopRequested()) return;

        Actions.runBlocking(trajetoria);
    }
}
