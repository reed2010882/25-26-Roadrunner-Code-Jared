package org.firstinspires.ftc.teamcode.Error2XX;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@TeleOp
public final class servoCircle extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        ServoImplEx servo = hardwareMap.get(ServoImplEx.class, "circle");
        servo.setPwmRange(new PwmControl.PwmRange(0, 3000));

        double position = 0.3; // Start at 0°

        boolean leftPressedLast = false;
        boolean rightPressedLast = false;
        waitForStart();


        while (opModeIsActive()) {
            if (isStopRequested()) return;

            boolean leftPressed = gamepad2.left_bumper;
            boolean rightPressed = gamepad2.right_bumper;

            telemetry.addData("Circle Pos:", servo.getPosition());
            telemetry.update();
            if (rightPressed && !rightPressedLast) {
                position -= .3; // ~90° forward
                position = Math.max(0.03, position); // Floor at 0°
                servo.setPosition(position);
            }


            if (leftPressed && !leftPressedLast ) {
                position += .3; // ~90° backward
                position = Math.min(.93, position); // Cap at ~180°
                servo.setPosition(position);
            }
            if (position > .93) position = .93;
            if (position < .03) position = .03;

            leftPressedLast = leftPressed;
            rightPressedLast = rightPressed;



            if (gamepad2.dpad_down)servo.setPosition(0);
            if (gamepad2.dpad_up)servo.setPosition(1);

        }
    }
}
