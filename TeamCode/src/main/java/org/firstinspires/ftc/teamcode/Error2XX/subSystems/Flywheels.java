package org.firstinspires.ftc.teamcode.Error2XX.subSystems;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Flywheels {
    private DcMotorEx L,R;

    public Flywheels(HardwareMap hardwareMap) {
        L = hardwareMap.get(DcMotorEx.class, "L");
        R = hardwareMap.get(DcMotorEx.class, "R");

        L.setDirection(DcMotorSimple.Direction.REVERSE);

        L.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        R.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        // Set PIDF coefficients (tune as needed)
        L.setVelocityPIDFCoefficients(160.0, 0.1, .5, 12);
        R.setVelocityPIDFCoefficients(160.0, 0.1, .5, 12);

    }



    public class on implements Action{
        @Override

        public boolean run(@NonNull TelemetryPacket packet){
            L.setVelocity(980);
            R.setVelocity(980);
            return false;
        }
    }

    public Action ON(){
        return new on();
    }



    //FixMe Changed the off action to 0 instead of 980
    public class off implements Action{
        @Override
        //
        public boolean run(@NonNull TelemetryPacket packet){
            L.setVelocity(0);
            R.setVelocity(0);
            return false;
        }
    }

    public Action OFF(){
        return new off();
    }

}
