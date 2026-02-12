


package org.firstinspires.ftc.teamcode.Error2XX.Jared;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.teamcode.Error2XX.subSystems.Circle;


@TeleOp(name = "*Pep_Rally")
public final class pepRally extends LinearOpMode {

    DcMotor leftFront;
    DcMotor leftBack;
    DcMotor rightBack;
    DcMotor rightFront;

    DcMotorEx L;
    DcMotorEx R;
    DcMotorImplEx circle;
    DcMotor Intake;
    IMU imu;

    Servo lbrake,rbrake;

    Servo led;

    int position = 0;


    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize Limelight and IMU

        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        );
        imu.initialize(new IMU.Parameters(orientation));

        // Drive motors
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");

        Intake = hardwareMap.get(DcMotor.class,"intake");
        // Flywheel motors
        L = hardwareMap.get(DcMotorEx.class, "L");
        R = hardwareMap.get(DcMotorEx.class, "R");



        led = hardwareMap.get(Servo.class, "led");


        // Other hardware
        //CRServo intake = hardwareMap.get(CRServo.class, "intake");
        //CRServo intake2 = hardwareMap.get(CRServo.class, "intake2");

        Servo shooter = hardwareMap.get(Servo.class, "shooter");

        lbrake = hardwareMap.get(Servo.class, "lbrake");
        rbrake = hardwareMap.get(Servo.class, "rbrake");



        circle = hardwareMap.get(DcMotorImplEx.class, "circle");

        circle.setPositionPIDFCoefficients(30);


        // Unlock full PWM range for max rotation


        boolean leftPressedLast = false;
        boolean rightPressedLast = false;
        double V = 0;

        telemetry.addData("Status", "Ready");
        telemetry.update();


        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        L.setDirection(DcMotorSimple.Direction.REVERSE);

        L.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        R.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        // Set PIDF coefficients (tune as needed)
        L.setVelocityPIDFCoefficients(160.0, 0.1, .5, 12);
        R.setVelocityPIDFCoefficients(160.0, 0.1, .5, 12);

        // Set power to enable velocity control













        telemetry.addData(">", "Ready. Press Play.");
        telemetry.update();




        waitForStart();



        while (opModeIsActive()) {
            if (isStopRequested()) return;


            // ---------------- Mecanum Drive ----------------

                double r = Math.hypot(-gamepad1.left_stick_x, gamepad1.left_stick_y);
                double robotAngle = Math.atan2(gamepad1.left_stick_y, -gamepad1.left_stick_x) - Math.PI / 4;
                double rightX = -gamepad1.right_stick_x;

                double v1 = r * Math.cos(robotAngle) + rightX;
                double v2 = r * Math.sin(robotAngle) - rightX;
                double v3 = r * Math.sin(robotAngle) + rightX;
                double v4 = r * Math.cos(robotAngle) - rightX;


                leftFront.setPower(v1 );
                rightFront.setPower(v2 );
                leftBack.setPower(v3 );
                rightBack.setPower(v4 );



            // ---------------- intake ----------------
            if (gamepad1.left_bumper) {
                Intake.setPower(-1);
            } else {
                Intake.setPower(gamepad1.left_trigger);

            }


            // ------------ circle ----------------

            boolean leftPressed = gamepad2.left_bumper;
            boolean rightPressed = gamepad2.right_bumper;

            final int TickToDeg = 72;           // 288 ticks per rev/4 = 72 ticks = 90 degrees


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


            // ---------------- Shooter ----------------
            shooter.setPosition(gamepad2.right_trigger > 0 ? .55 : .25);

            // ----------------- brake -----------
            telemetry.addData("Fly Wheels",L.getVelocity()+" "+R.getVelocity());
            telemetry.update();
            if (gamepad1.dpad_up){
                L.setVelocity(1000);
                R.setVelocity(1000);
            }else if (gamepad1.dpad_down){
                L.setVelocity(3000);
                R.setVelocity(3000);

            }else{
                L.setVelocity(0);
                R.setVelocity(0);
            }
            // ---------------- Limelight Tag Tracking ----------------






        }
    }
}