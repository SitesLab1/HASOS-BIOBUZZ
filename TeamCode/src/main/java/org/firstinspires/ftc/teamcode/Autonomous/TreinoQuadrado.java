package org.firstinspires.ftc.teamcode.Autonomous;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous(name = "Quadrado", group = "Autonomous")
public class TreinoQuadrado extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        double S = 24;   // side of the square (inches)
        double R = 12;    // radius of the curves (inches), must be smaller than S / 2

        // Start at (R, 0), pointing right (heading 0)
        Pose2d start = new Pose2d(R, 0, 0);
        MecanumDrive drive = new MecanumDrive(hardwareMap, start);

        Action route = drive.actionBuilder(start)
                .setTangent(0)                                          // starts driving right
                .lineToX(S - R)                                         // 1: bottom straight
                .splineTo(new Vector2d(S, R), Math.PI / 2)              // 2: curve, now going up
                .lineToY(S - R)                                         // 3: right straight
                .splineTo(new Vector2d(S - R, S), Math.PI)              // 4: curve, now going left
                .lineToX(R)                                             // 5: top straight
                .splineTo(new Vector2d(0, S - R), -Math.PI / 2)         // 6: curve, now going down
                .lineToY(R)                                             // 7: left straight
                .splineTo(new Vector2d(R, 0), 0)                        // 8: curve, back to the start
                .turnTo(Math.PI)                                        // 9: turn in place to the left
                .build();

        waitForStart();
        if (isStopRequested()) return;

        Actions.runBlocking(route);
    }
}