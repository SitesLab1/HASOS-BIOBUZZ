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

    //true  = full route: 2nd shot (corner) + flower + 3rd shot (closes the 2nd tip) and park, but it takes ~37s and doesn't fit in 30s
    //false = 1 and a half tips: preload (tip, the side has 3 nectars) + corner, and it parks right after the 2nd shot (~29s)
    private static final boolean GRAB_FLOWER = false;

    //Pedro Visualizer to Road Runner conversion
    private static Pose2d visualizer(double x, double y, double headingDeg) {
        return new Pose2d(y - 72, 72 - x, Math.toRadians(headingDeg - 90));
    }




//    Starting pose
    private final Pose2d start = visualizer(56, 8, -90);

//    Points
    private final Pose2d p1  = visualizer(56, 16, 180);
    private final Pose2d p2  = visualizer(56, 9, 180);
    private final Pose2d p3  = visualizer(9, 9, 180);
    private final Pose2d p4a = visualizer(24, 9, 180);   //straight reverse, still on the wall
    private final Pose2d p4  = visualizer(23.9, 22, 180); //sideways, away from the wall to turn
    private final Pose2d p5  = visualizer(23.9, 117.7, 90);
    private final Pose2d p6  = visualizer(63, 117.55, 90);
    private final Pose2d p7  = visualizer(63, 133, 90);
    private final Pose2d p8  = visualizer(63, 117.93, 90);
    private final Pose2d p9  = visualizer(48.5, 118, 90);
    private final Pose2d p10 = visualizer(48.5, 128, 90);
    private final Pose2d p11 = visualizer(46.8, 127, 100);
    private final Pose2d p12 = visualizer(11.3, 106.55, -150);
    private final Pose2d p13 = visualizer(9.1, 107, 180);
    //No flower: after the 2nd shot it reverses (straight) to the park height, turns and goes straight.
    //y=110 (not 107) so the robot's corner doesn't touch the middle structure while turning
    private final Pose2d p14 = visualizer(63, 110, 90);
    private final Pose2d p15 = visualizer(9.1, 110, 180);

    @Override
    public void runOpMode() {

//        Systems
        MecanumDrive drive = new MecanumDrive(hardwareMap, start);
        Ceifador ceifador = new Ceifador(hardwareMap);
        IntT intT = new IntT(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);

//        Trajectory
            TrajectoryActionBuilder route = drive.actionBuilder(start)

                    .stopAndAdd(shooter.shootFor(4))
                    //Leaves the wall in reverse (straight, still facing it) and only turns at p1:
                    //the robot starts touching the wall and turning there makes the corner hit it
                    .strafeTo(p1.position)
                    .turnTo(p1.heading.toDouble())

                    .strafeTo(p2.position)
                    .stopAndAdd(intT.turnOnAction())
                    .strafeTo(p3.position)
                    .waitSeconds(1.5)
                    .stopAndAdd(intT.turnOffAction())
                    //No diagonals: first reverse in a straight line, then only sideways
                    .strafeTo(p4a.position)
                    .strafeTo(p4.position)

                    .turnTo(p5.heading.toDouble())

                    .strafeTo(p5.position)
                    .strafeTo(p6.position)
                    .strafeTo(p7.position)
                    .stopAndAdd(shooter.shootFor(4));   //2nd shot: preload (4) + corner (4) = 8 pollen

            if (GRAB_FLOWER) {
                    route = route
                            .strafeTo(p8.position)
                            //Ceifador goes down while driving to p9 (no waiting while stopped)
                            .afterTime(0, ceifador.lowerAction())
                            .strafeTo(p9.position)
                            .stopAndAdd(intT.turnOnAction())
                            .strafeTo(p10.position)

                            .turnTo(p11.heading.toDouble())
                            .strafeTo(p11.position)
                            .stopAndAdd(intT.turnOffAction())
                            .stopAndAdd(shooter.shootFor(4))
                            //Turn first (away from the flower) and ONLY THEN raise the ceifador:
                            //raising it while facing the flower hits it and breaks it
                            .turnTo(p12.heading.toDouble())
                            .stopAndAdd(ceifador.raiseAction())
                            .strafeTo(p12.position)
                            .turnTo(p13.heading.toDouble())
                            .strafeTo(p13.position);
            } else {
                    route = route
                            .strafeTo(p14.position)
                            .turnTo(p15.heading.toDouble())
                            .strafeTo(p15.position);
            }

            Action trajectory = route.build();

            waitForStart();
            if (isStopRequested()) return;

            Actions.runBlocking(trajectory);
    }
}