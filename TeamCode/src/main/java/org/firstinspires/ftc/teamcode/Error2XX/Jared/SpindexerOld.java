//package org.firstinspires.ftc.teamcode.Error2XX.subSystems;
//
//import androidx.annotation.NonNull;
//
//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
//import com.acmerobotics.roadrunner.Action;
//
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//import com.qualcomm.robotcore.hardware.PwmControl;
//import com.qualcomm.robotcore.hardware.ServoImplEx;
//import com.qualcomm.robotcore.hardware.DcMotor;
//
//
//public class circle {
//    private ServoImplEx serv;
//
//    public circle(HardwareMap hardwareMap) {
//        serv = hardwareMap.get(ServoImplEx.class, "circle");
//        serv.setPwmRange(new PwmControl.PwmRange(500, 2500));
//
//    }
//
//    public class zero implements Action{
//        @Override
//
//        public boolean run(@NonNull TelemetryPacket packet){
//            serv.setPosition(.03);
//            return false;
//        }
//    }
//
//    public Action ZERO(){
//        return new zero();
//    }
//
//
//
//
//    public class one implements Action{
//        @Override
//
//        public boolean run(@NonNull TelemetryPacket packet){
//            serv.setPosition(.33);
//            return false;
//        }
//    }
//
//    public Action ONE(){
//        return new one();
//    }
//
//
//
//
//    public class two implements Action{
//        @Override
//
//        public boolean run(@NonNull TelemetryPacket packet){
//            serv.setPosition(.63);
//            return false;
//        }
//    }
//
//    public Action TWO(){
//        return new zero();
//    }
//
//
//
//
//    public class three implements Action{
//        @Override
//
//        public boolean run(@NonNull TelemetryPacket packet){
//            serv.setPosition(.93);
//            return false;
//        }
//    }
//
//    public Action THREE(){
//        return new three();
//    }
//
//
//
//}
