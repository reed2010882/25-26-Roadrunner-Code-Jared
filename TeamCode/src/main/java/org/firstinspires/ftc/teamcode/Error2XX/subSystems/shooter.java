package org.firstinspires.ftc.teamcode.Error2XX.subSystems;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class shooter {
    public Servo shooter;

    public shooter(HardwareMap hardwareMap) {
        shooter = hardwareMap.get(Servo.class, "shooter");
    }



    public class up implements Action{
        @Override

        public boolean run(@NonNull TelemetryPacket packet){
            shooter.setPosition(1);
            return false;
        }
    }

    public Action UP(){
        return new up();
    }





    public class down implements Action{
        @Override

        public boolean run(@NonNull TelemetryPacket packet){
            shooter.setPosition(0);
            return false;
        }
    }

    public Action DOWN(){
        return new down();
    }

}
