





package org.firstinspires.ftc.teamcode.Error2XX;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;


@TeleOp(name = "circleTest")
public final class CircleTest extends LinearOpMode {
    DcMotorImplEx circle;
    int position = 0;




    @Override
    public void runOpMode() throws InterruptedException {




        int TPI = 583;


        circle = hardwareMap.get(DcMotorImplEx.class, "R");

        circle.setPositionPIDFCoefficients(30);

        boolean leftPressedLast = false;
        boolean rightPressedLast = false;


        waitForStart();
        while (opModeIsActive()) {
            if (isStopRequested()) return;


            // ------------ circle ----------------
            final int TickToDeg = 72;           // 288 ticks per rev/4 = 72 ticks = 90 degrees


            boolean leftPressed = gamepad2.left_bumper;
            boolean rightPressed = gamepad2.right_bumper;

            circle.setTargetPosition(position);
            circle.setMode(DcMotorImplEx.RunMode.RUN_TO_POSITION);
            circle.setPower(1);




            if (rightPressed && !rightPressedLast) {
                position -= TickToDeg; // ~90° forward
            }


            if (leftPressed && !leftPressedLast) {
                position += TickToDeg;
            }




            leftPressedLast = leftPressed;
            rightPressedLast = rightPressed;


            telemetry.addData("position", position);
            telemetry.update();


            // pos  0 1 2 3


            if (gamepad2.dpad_up) {
                position = runTo(0);
            }
            if (gamepad2.dpad_right) {
                position = runTo(1);
            }
            if (gamepad2.dpad_down) {
                position = runTo(2);
            }
            if (gamepad2.dpad_left) {
                position = runTo(3);
            }












        }


    }


    public double getPose(int pos){
        switch (pos){
            case 0:
                return 0;
            case 1:
                return .25;
            case 2:
                return .50;
            case 3:
                return .75;
            default:
                return 0;
        }


    }


    public int runTo(int targetPos){
        double currentPose = (position/288.0)%1; //72/288=.25= pos 1
        double targetPose = (getPose(targetPos)); //144/288=.5= pos 2
        // at position 0.


        if(currentPose==0){
            if(targetPose==.25) position += (72);
            if (targetPose==.5) position += (72*2);
            if (targetPose==.75) position -= (72);
            if (targetPose==0) position = position;
        } else if (currentPose==.25) {
            if(targetPose==.25) position = position;
            if (targetPose==.5) position += (72);
            if (targetPose==.75) position -= (72*2);
            if (targetPose==0) position -= (72);
        } else if (currentPose==.5) {
            if(targetPose==.25) position -= 72;
            if (targetPose==.5) position = position;
            if (targetPose==.75) position += (72);
            if (targetPose==0) position += (72*2);
        }else if (currentPose==.75) {
            if(targetPose==.25) position -= (72*2);
            if (targetPose==.5) position -= (72);
            if (targetPose==.75) position = position;
            if (targetPose==0) position += (72);
        }
        return position;




    }




}













