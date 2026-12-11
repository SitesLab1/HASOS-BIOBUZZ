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
    //Same numbers as RSide, with the field rotated 180° (Blue = Red rotated)
    private static Pose2d visualizer(double x, double y, double headingDeg) {
        return new Pose2d(72 - y, x - 72, Math.toRadians(headingDeg + 90));
    }

    // Pedro points (x, y, heading in degrees), copied in the same order.
    //Robot TOUCHING the wall (the shooter and its angle are fixed), but slid 1.4" along the wall
    //(x=60.0 instead of 58.63) so it doesn't start on top of the flower: ~0.7" of clearance (closer = the shot still hits the hive).
    //path1 and point2Start use the same x, so the initial reverse stays straight.
    private final Pose2d start       = visualizer(60.0, 133.1619, 90);
    private final Pose2d path1       = visualizer(60.0, 113.1131, 90);
    private final Pose2d point2Start = visualizer(60.0, 113.1131, 180); // turn in place 90 -> 180
    private final Pose2d point2      = visualizer(46.5952, 112.8554, 180);
    private final Pose2d point3Start = visualizer(46.5952, 112.8554, 90);  // turn in place 180 -> 90
    private final Pose2d point3      = visualizer(46.6687, 128.4537, 90);
    private final Pose2d point4      = visualizer(47.2613, 126.3053, 105.4223);
    private final Pose2d point5      = visualizer(10.2604, 108.6079, -154.4384);

    @Override
    public void runOpMode() {

//        Systems
        MecanumDrive drive = new MecanumDrive(hardwareMap, start);
        Ceifador ceifador = new Ceifador(hardwareMap);
        IntT intT = new IntT(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);

//        Trajectory
        Action trajectory = drive.actionBuilder(start)

                .stopAndAdd(shooter.shootFor(4))

                .strafeTo(path1.position)

                .turnTo(point2Start.heading.toDouble())
                .strafeTo(point2.position)

                .turnTo(point3Start.heading.toDouble())
                //Ceifador goes down while driving to the flower (no waiting while stopped)
                .afterTime(0, ceifador.lowerAction())
                .strafeTo(point3.position)

                .turnTo(point4.heading.toDouble())
                .strafeTo(point4.position)
                .stopAndAdd(shooter.shootFor(4))

                //Turn first (away from the flower) and ONLY THEN raise the ceifador:
                //raising it while facing the flower hits it and breaks it
                .turnTo(point5.heading.toDouble())
                .stopAndAdd(ceifador.raiseAction())
                .strafeTo(point5.position)

                .build();

        waitForStart();
        if (isStopRequested()) return;

        Actions.runBlocking(trajectory);
    }
}
