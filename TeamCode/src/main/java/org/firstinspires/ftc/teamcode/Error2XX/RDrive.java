


package org.firstinspires.ftc.teamcode.Error2XX;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;


@TeleOp(name = "*RDrive")
public final class RDrive extends LinearOpMode {

    DcMotor leftFront;
    DcMotor leftBack;
    DcMotor rightBack;
    DcMotor rightFront;

    DcMotorEx L;
    DcMotorEx R;
    DcMotor Intake;
    Limelight3A limelight;
    IMU imu;

    Servo lbrake,rbrake;

    Servo led;


    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize Limelight and IMU
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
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
        ServoImplEx servo = hardwareMap.get(ServoImplEx.class, "circle");

        lbrake = hardwareMap.get(Servo.class, "lbrake");
        rbrake = hardwareMap.get(Servo.class, "rbrake");


        // Unlock full PWM range for max rotation
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));

        double position = 0.3; // Start at 0°
        servo.setPosition(position);

        boolean leftPressedLast = false;
        boolean rightPressedLast = false;
        double V = 0;

        telemetry.addData("Status", "Ready");
        telemetry.addData("Position", position * 360 + " deg.");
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






        limelight = hardwareMap.get(Limelight3A.class, "limelight");






        // Configure Limelight
        limelight.start();

        telemetry.addData(">", "Ready. Press Play.");
        telemetry.update();


        waitForStart();



        while (opModeIsActive()) {
            if (isStopRequested()) return;


            // ---------------- Mecanum Drive ----------------
            if (!gamepad1.a) {
                double r = Math.hypot(-gamepad1.left_stick_x, gamepad1.left_stick_y);
                double robotAngle = Math.atan2(gamepad1.left_stick_y, -gamepad1.left_stick_x) - Math.PI / 4;
                double rightX = -gamepad1.right_stick_x;

                double v1 = r * Math.cos(robotAngle) + rightX;
                double v2 = r * Math.sin(robotAngle) - rightX;
                double v3 = r * Math.sin(robotAngle) + rightX;
                double v4 = r * Math.cos(robotAngle) - rightX;

                double slowFactor = 1 - gamepad1.left_trigger * 0.55;
                leftFront.setPower(v1 * slowFactor);
                rightFront.setPower(v2 * slowFactor);
                leftBack.setPower(v3 * slowFactor);
                rightBack.setPower(v4 * slowFactor);
            }


            // ---------------- intake ----------------
            if (gamepad1.left_bumper) {
                Intake.setPower(-1);
            }else{
                Intake.setPower(gamepad1.left_trigger);

            }


            // ------------ circle ----------------

            boolean leftPressed = gamepad2.left_bumper;
            boolean rightPressed = gamepad2.right_bumper;

            telemetry.addData("Circle Pos:", servo.getPosition());
            telemetry.update();
            if (rightPressed && !rightPressedLast && shooter.getPosition()==.25) {
                position -= .3; // ~90° forward
                position = Math.max(0.03, position); // Floor at 0°
                servo.setPosition(position);
            }

            if (leftPressed && !leftPressedLast && shooter.getPosition()==.25) {
                position += .3; // ~90° backward
                position = Math.min(.93, position); // Cap at ~180°
                servo.setPosition(position);
            }
            if (position > .93) position = .93;
            if (position< .03) position = .03;

            leftPressedLast = leftPressed;
            rightPressedLast = rightPressed;


            if (gamepad1.dpad_up) {
                servo.setPosition(.9);
            } else if (gamepad1.dpad_left) {
                servo.setPosition(.61);
            } else if (gamepad1.dpad_down) {
                servo.setPosition(.3);
            } else if (gamepad1.dpad_right) {
                servo.setPosition(0.01);
            }

            // ---------------- Shooter ----------------
            shooter.setPosition(gamepad2.right_trigger>0 ? .55 : .25);

            // ----------------- brake -----------
            // ---------------- Limelight Tag Tracking ----------------

            limelight.pipelineSwitch(3); // RED pipeline
            LLResult llResult = limelight.getLatestResult();

            if (llResult != null && llResult.isValid()) {

                boolean greater = false;
                double totalAngleRad = Math.toRadians(llResult.getTy());
                double distanceInches = 21.75 / Math.tan(totalAngleRad);

                if(distanceInches <= 70){
                    V=4*distanceInches+730;
                    greater = false;
                }else if(distanceInches >=80){
                    V=12*distanceInches+70;
                    greater = true;
                }else{
                    V=0;
                }





                telemetry.addData("Distance", String.format("%.2f inches", distanceInches));
                telemetry.addData("Tx", llResult.getTx());
                telemetry.addData("Ty", llResult.getTy());
                telemetry.addData("Ta", llResult.getTa());
                telemetry.addData("L + R vel ", Double.toString(L.getVelocity())+" "+Double.toString(L.getVelocity()));
                telemetry.update();

                if (gamepad1.right_trigger>0) {

                    alignToTag(greater ? llResult.getTx() +.5 : llResult.getTx());

                    if (Math.abs(llResult.getTx()) < 1 && !greater) {
                        lowerLock();
                    }else if(Math.abs(llResult.getTx()) < 4.5 && greater){
                        lowerLock();
                    }else{
                        raiseLock();
                    }

                    L.setPower(1);
                    R.setPower(1);
                    L.setVelocity(V);
                    R.setVelocity(V);

                    if((L.getVelocity() > V-30&&L.getVelocity() < V+25)&&(R.getVelocity() > V-30&&R.getVelocity() < V+25)){
                        //green
                        led.setPosition(.5);
                        telemetry.addLine("SHOOT");

                    }else{
                        //yellow
                        led.setPosition(.388);
                    }


                } else {
                    //yellow
                    led.setPosition(.388);

                    raiseLock();
                    stopDrive();
//                    L.setPower(0);
//                    R.setPower(0);

                }
            } else {
                telemetry.addLine("No valid target");
                telemetry.update();
                //blue
                led.setPosition(.611);

                stopDrive();

                raiseLock();



                if (gamepad1.right_trigger>0) {
                    L.setPower(1);
                    R.setPower(1);
                    L.setVelocity(V);
                    R.setVelocity(V);
                }else{
                    L.setPower(0);
                    R.setPower(0);
                }

            }

        }

    }

    public void alignToTag(double tx) {
        double kP = 0.1;
        double maxPower = .2;
        double turnPower = Math.max(-maxPower, Math.min(maxPower, kP * tx));

        if (Math.abs(tx) < .5) {
            stopDrive();
        } else {
            setDrivePower(-turnPower,turnPower);
        }



    }

    public void raiseLock(){
        lbrake.setPosition(.25);
        rbrake.setPosition(.75);
    }
    public void lowerLock(){
        lbrake.setPosition(1);
        rbrake.setPosition(0);
    }


    public void driveToTag(double distanceInches) {
        double idealDistance = 80.0;  // Target shooting distance
        double kP = 0.15;
        double maxPower = 1.0;
        double error = distanceInches - idealDistance;
        double drivePower = Math.max(-maxPower, Math.min(maxPower, kP * error));

        if (Math.abs(error) < 0.5) {
            stopDrive();
        } else {
            setDrivePower(drivePower, drivePower);
        }


    }

    public void stopDrive() {
        setDrivePower(0, 0);
    }

    public void setDrivePower(double leftPower, double rightPower) {
        leftFront.setPower(leftPower);
        leftBack.setPower(leftPower);
        rightFront.setPower(rightPower);
        rightBack.setPower(rightPower);
    }
}