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

    //Same numbers as RPark, with the field rotated 180° (Blue = Red rotated)
    private static Pose2d visualizer(double x, double y, double headingDeg) {
        return new Pose2d(72 - y, x - 72, Math.toRadians(headingDeg + 90));
    }

    //Starting pose (x=60 = middle of the tile; it was 56, stuck in the corner and the shooter angle was bad)
    private final Pose2d start = visualizer(60, 8, -90);

    //Non-stop route: one smooth curve where the robot TURNS while it drives, backwards, facing where it's going
    //(chained splineToSplineHeading is ONE trajectory; chained splineToLinearHeading breaks into two and the robot stops). This way it drives almost everything in a straight line for the robot and almost never strafes (strafing slips and
    //the odometry drifts: it used to stop 40 cm short of the park and almost hit the hive).
    //Clearances: the middle structure sits at x,y from 47 to 97 (Pedro); the wall flower is at (2.5 ; 48).
    private final Pose2d pB = visualizer(28, 30, -50);   //corridor between the wall flower (2.5 ; 48) and the hive (corner 47,47): goes through the middle, about 24 in x at y=48
    private final Pose2d pT = visualizer(7, 116, -90);                         //park zone: center 7 in from the wall (the 16 in robot touches it and sits "leaning"); with 9 and 10 it was too far from the wall

    private static double angle(Pose2d from, Pose2d to) {
        return Math.atan2(to.position.y - from.position.y, to.position.x - from.position.x);
    }

    @Override
    public void runOpMode() {

//        Systems
        MecanumDrive drive = new MecanumDrive(hardwareMap, start);
        Shooter shooter = new Shooter(hardwareMap);

//        Trajectory
        Action trajectory = drive.actionBuilder(start)

                .stopAndAdd(shooter.shootFor(7))

                .setTangent(angle(start, pB))
                .splineToSplineHeading(pB, angle(pB, pT))
                .splineToSplineHeading(pT, angle(pB, pT))

                .build();

        waitForStart();
        if (isStopRequested()) return;

        Actions.runBlocking(trajectory);
    }
}
