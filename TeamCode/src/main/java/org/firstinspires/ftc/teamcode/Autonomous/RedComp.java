package org.firstinspires.ftc.teamcode.Autonomous;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.Subsystems.Ceifador;
import org.firstinspires.ftc.teamcode.Subsystems.IntT;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

@Autonomous(name = "Red", group = "Autonomous")
public class RedComp extends LinearOpMode {

    //true  = rota completa: 2o tiro (canto) + flower + 3o tiro (fecha o 2o tip) e park, mas leva ~37s e nao cabe nos 30s
    //false = 1 tip e meio: preload (tip, o lado tem 3 nectares) + canto, e estaciona logo depois do 2o tiro (~29s)
    private static final boolean PEGAR_FLOWER = false;

    //Conversão Pedro Visu para Road Runner
    private static Pose2d visualizer(double x, double y, double headingDeg) {
        return new Pose2d(y - 72, 72 - x, Math.toRadians(headingDeg - 90));
    }




//    Pose Inicial/Ponto de Partida
    private final Pose2d start = visualizer(56, 8, -90);

//    Pontos
    private final Pose2d p1  = visualizer(56, 16, 180);
    private final Pose2d p2  = visualizer(56, 9, 180);
    private final Pose2d p3  = visualizer(9, 9, 180);
    private final Pose2d p4a = visualizer(24, 9, 180);   //re reta, ainda na parede
    private final Pose2d p4  = visualizer(23.9, 22, 180); //lateral, longe da parede para girar
    private final Pose2d p5  = visualizer(23.9, 117.7, 90);
    private final Pose2d p6  = visualizer(63, 117.55, 90);
    private final Pose2d p7  = visualizer(63, 133, 90);
    private final Pose2d p8  = visualizer(63, 117.93, 90);
    private final Pose2d p9  = visualizer(48.5, 118, 90);
    private final Pose2d p10 = visualizer(48.5, 128, 90);
    private final Pose2d p11 = visualizer(46.8, 127, 100);
    private final Pose2d p12 = visualizer(11.3, 106.55, -150);
    private final Pose2d p13 = visualizer(9.1, 107, 180);
    //Sem flower: depois do 2o tiro volta de re (reta) ate a altura do park, vira e vai reto.
    //y=110 (e nao 107) para o canto do robo girando nao encostar na estrutura do meio
    private final Pose2d p14 = visualizer(63, 110, 90);
    private final Pose2d p15 = visualizer(9.1, 110, 180);

    @Override
    public void runOpMode() {

//        Sistemas
        MecanumDrive drive = new MecanumDrive(hardwareMap, start);
        Ceifador ceifador = new Ceifador(hardwareMap);
        IntT intT = new IntT(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);

//        Trajetoria
            TrajectoryActionBuilder rota = drive.actionBuilder(start)

                    .stopAndAdd(shooter.atirarTemp(4))
                    //Sai da parede de re (reta, ainda virado para ela) e so gira em p1:
                    //o robo comeca encostado na parede e girando ali o canto bate nela
                    .strafeTo(p1.position)
                    .turnTo(p1.heading.toDouble())

                    .strafeTo(p2.position)
                    .stopAndAdd(intT.ligarIntT())
                    .strafeTo(p3.position)
                    .waitSeconds(1.5)
                    .stopAndAdd(intT.desligarIntT())
                    //Sem diagonal: primeiro de re em linha reta, depois so lateral
                    .strafeTo(p4a.position)
                    .strafeTo(p4.position)

                    .turnTo(p5.heading.toDouble())

                    .strafeTo(p5.position)
                    .strafeTo(p6.position)
                    .strafeTo(p7.position)
                    .stopAndAdd(shooter.atirarTemp(4));   //2o tiro: preload (4) + canto (4) = 8 polens

            if (PEGAR_FLOWER) {
                    rota = rota
                            .strafeTo(p8.position)
                            //Ceifador desce enquanto anda ate p9 (sem esperar parado)
                            .afterTime(0, ceifador.ceifadorDown())
                            .strafeTo(p9.position)
                            .stopAndAdd(intT.ligarIntT())
                            .strafeTo(p10.position)

                            .turnTo(p11.heading.toDouble())
                            .strafeTo(p11.position)
                            .stopAndAdd(intT.desligarIntT())
                            .stopAndAdd(shooter.atirarTemp(4))
                            //Primeiro gira (para longe da flower) e SO DEPOIS sobe o ceifador:
                            //subindo virado para a flower ele bate e quebra
                            .turnTo(p12.heading.toDouble())
                            .stopAndAdd(ceifador.ceifadorUp())
                            .strafeTo(p12.position)
                            .turnTo(p13.heading.toDouble())
                            .strafeTo(p13.position);
            } else {
                    rota = rota
                            .strafeTo(p14.position)
                            .turnTo(p15.heading.toDouble())
                            .strafeTo(p15.position);
            }

            Action trajetoria = rota.build();

            waitForStart();
            if (isStopRequested()) return;

            Actions.runBlocking(trajetoria);
    }
}