package org.firstinspires.ftc.teamcode.Error2XX.subSystems;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class intake {
    public DcMotor intake;

    public intake(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, "intake");
    }



    public class on implements Action{
        @Override

        public boolean run(@NonNull TelemetryPacket packet){
            intake.setPower(1);
            return false;
        }
    }

    public Action ON(){
        return new on();
    }

    public class off implements Action{
        @Override

        public boolean run(@NonNull TelemetryPacket packet){
            intake.setPower(0);
            return false;
        }
    }

    public Action OFF(){
        return new on();
    }

}
