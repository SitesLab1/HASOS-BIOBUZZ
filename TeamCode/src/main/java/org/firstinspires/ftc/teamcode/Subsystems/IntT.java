package org.firstinspires.ftc.teamcode.Subsystems;


import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Actions;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class IntT {

    // ---------- Intake/Transfer ---------
    private DcMotorEx intT;
    static final double intTP = 1.0;
    public IntT(HardwareMap hardwareMap){
        intT = hardwareMap.get(DcMotorEx.class, "intT");
//        intT.setDirection(DcMotorEx.Direction.REVERSE);
    }

    public void turnOn(){
        intT.setPower(intTP);
    }

    public void turnOff(){
        intT.setPower(0.0);
    }

    public Action turnOnAction(){

        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            turnOn();
            return false;
            }
        };
    }

    public Action turnOffAction(){

        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                turnOff();
                return false;
            }
        };
    }

}
