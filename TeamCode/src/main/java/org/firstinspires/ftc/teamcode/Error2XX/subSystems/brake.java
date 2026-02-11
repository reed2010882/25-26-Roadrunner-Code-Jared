package org.firstinspires.ftc.teamcode.Error2XX.subSystems;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class brake {
    public Servo lbrake,rbrake;

    public brake(HardwareMap hardwareMap) {
        lbrake = hardwareMap.get(Servo.class, "lbrake");
        rbrake = hardwareMap.get(Servo.class, "rbrake");
    }



    public class engage implements Action{
        @Override

        public boolean run(@NonNull TelemetryPacket packet){
            lbrake.setPosition(1.0);
            rbrake.setPosition(0);
            return false;
        }
    }

    public Action ENGAGE(){
        return new engage();
    }





    public class disengage implements Action{
        @Override

        public boolean run(@NonNull TelemetryPacket packet){
            lbrake.setPosition(0.25);
            rbrake.setPosition(0.75);
            return false;
        }
    }

    public Action DISENGAGE(){
        return new disengage();
    }

}
