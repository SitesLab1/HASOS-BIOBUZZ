package com.example.meepmeep;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeRedDark;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

/**
 * Mostra a trajetoria do SplineTest (tuning/SplineTest.java) com os limites reais do MecanumDrive.
 * O robo comeca em (0,0) virado pra +x, igual ao teste. Cada quadradinho do grid = 1 pol.
 * Se mudar o SplineTest, mude os pontos aqui tambem.
 */
public class MeepMeepSpline {

    //Limites do robo de verdade (MecanumDrive.PARAMS): maxWheelVel, maxProfileAccel, maxAngVel, maxAngAccel
    private static final double REAL_VEL = 50;
    private static final double REAL_ACCEL = 50;
    private static final double REAL_ANG_VEL = Math.PI;
    private static final double REAL_ANG_ACCEL = Math.PI;

    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(700);

        RoadRunnerBotEntity bot = new DefaultBotBuilder(meepMeep)
                .setConstraints(REAL_VEL, REAL_ACCEL, REAL_ANG_VEL, REAL_ANG_ACCEL, 15)
                .setDimensions(16, 16)
                .setColorScheme(new ColorSchemeRedDark())
                .build();

        //Mesmos pontos do SplineTest.java
        bot.runAction(bot.getDrive().actionBuilder(new Pose2d(0, 0, 0))
                .splineTo(new Vector2d(30, 30), Math.PI / 2)
                .splineTo(new Vector2d(0, 60), Math.PI)
                .build());

        meepMeep.setBackground(MeepMeep.Background.GRID_GRAY)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(bot)
                .start();
    }
}
