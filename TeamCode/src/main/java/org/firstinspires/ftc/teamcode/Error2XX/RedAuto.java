package org.firstinspires.ftc.teamcode.Error2XX;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.List;

@Autonomous(name = "RedAuto", group = "*")
public class RedAuto extends LinearOpMode {

    private Limelight3A limelight;
    private MecanumDrive drive;

    DcMotorEx L;
    DcMotorEx R;

    DcMotor intake;
    Servo shooter,lbrake,rbrake;
    ServoImplEx servo;


    // --- START POSE ---
    Pose2d startPose = new Pose2d(
            -9,
            (70.5 - 9),
            Math.toRadians(270)   // 270° reflected → 270°
    );

    // --- SHOOTING POSE + VECTOR ---
    Vector2d shootVect = new Vector2d(
            -12,
            -12
    );

    Pose2d shootPose = new Pose2d(
            -12,
            -12,
            Math.toRadians(225)   // 315° reflected → 225°
    );

    // --- ROW 1 ---
    Vector2d row1 = new Vector2d(
            -28,
            -12
    );

    Pose2d pose1 = new Pose2d(
            -28,
            -12,
            Math.toRadians(180)   // 0° reflected → 180°
    );
    double y1 = 0;

    // --- ROW 2 ---
    Vector2d row2 = new Vector2d(
            -28,
            20
    );

    Pose2d pose2 = new Pose2d(
            -24,
            14.5,
            Math.toRadians(180)   // 0° reflected → 180°
    );
    double y2 = 14.5;

    // --- ROW 3 ---
    Vector2d row3 = new Vector2d(
            -30,
            36
    );

    Pose2d pose3 = new Pose2d(
            -30,
            36,
            Math.toRadians(180)   // 0° reflected → 180°
    );

    // --- ANGLES ---
    double shootAngle  = Math.toRadians(225);  // 315° → 225°
    double intakeAngle = Math.toRadians(180);  // 0° → 180°

    double staringPosition = .3;        //pos 1

    int intakeTime = 170;


    @Override
    public void runOpMode() throws InterruptedException {
        // Define starting pose




        // Initialize drive and Limelight
        drive = new MecanumDrive(hardwareMap, startPose);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");



        L = hardwareMap.get(DcMotorEx.class, "L");
        R = hardwareMap.get(DcMotorEx.class, "R");

        // Other hardware
        intake = hardwareMap.get(DcMotor.class, "intake");

        shooter = hardwareMap.get(Servo.class, "shooter");
        servo = hardwareMap.get(ServoImplEx.class, "circle");

        lbrake = hardwareMap.get(Servo.class, "lbrake");
        rbrake = hardwareMap.get(Servo.class, "rbrake");

        L.setDirection(DcMotorSimple.Direction.REVERSE);

        L.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        R.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        // Set PIDF coefficients (tune as needed)
        L.setVelocityPIDFCoefficients(160.0, 0.1, .5, 12);
        R.setVelocityPIDFCoefficients(160.0, 0.1, .5, 12);

        // Unlock full PWM range for max rotation
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));



        // Configure Limelight
        limelight.pipelineSwitch(4); // AprilTag pipeline
        limelight.start();

        telemetry.addData(">", "Ready. Press Play.");
        telemetry.update();

        servo.setPosition(staringPosition);     // pos 1

        waitForStart();


        // Get latest tag detection
        LLResult result = limelight.getLatestResult();

        if (result.isValid()) {
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();

            if (!fiducials.isEmpty()) {
                int id = fiducials.get(0).getFiducialId();
                telemetry.addData("AprilTag ID", id);
                telemetry.update();

                // Run trajectory based on tag ID
                switch (id) {
                    case 21:
                        GPP();
                        break;
                    case 22:
                        PGP();
                        break;
                    case 23:
                        PPG();
                        break;
                    default:
                        break;
                }
            } else {
                telemetry.addData("AprilTag", "No tag detected");
                telemetry.update();
                sleep(3000);
            }
        } else {
            telemetry.addData("Limelight", "No valid data");
            telemetry.update();
            sleep(3000);
        }

        limelight.stop();
    }

    public void raiseLock(){
        lbrake.setPosition(.25);
        rbrake.setPosition(.75);
    }
    public void lowerLock(){
        lbrake.setPosition(1);
        rbrake.setPosition(0);
    }
    public void Intake(double power){
        intake.setPower(power);
    }
    public double position(int num) {
        double sum = 0;
        switch (num) {
            case 0:
                return sum = 0.03;
            case 1:
                return sum =.33;
            case 2:
                return sum = .63;
            case 3:
                return sum = .93;
        }
        return sum;
    }

    public void spinFlywheels(){
        L.setVelocity(980);
        R.setVelocity(980);

    }
    public void stopFlywheels(){
        L.setVelocity(0);
        R.setVelocity(0);
    }


    public void shootBall(int pos){
        servo.setPosition(position(pos));     //purple
        sleep(700);
        shooter.setPosition(1);
        sleep(370);
        shooter.setPosition(0);
        sleep(250);
    }



//
//    private void GPP() throws InterruptedException {
//        raiseLock();
//        servo.setPosition(position(1));
//
//        // Go to shooting position
//        spinFlywheels();
//        Actions.runBlocking(
//                drive.actionBuilder(startPose)
//                        .splineToLinearHeading(shootPose, Math.toRadians(270))   // unchanged
//                        .build()
//        );
//
//        shootBall(1);    // g
//        shootBall(0);    // p
//        sleep(300);
//        shootBall(2);    // p
//
//        stopFlywheels();
//
//        // FIRST ROW -------------------------------------------------------------
//
//        Actions.runBlocking(
//                drive.actionBuilder(shootPose)
//                        .splineToLinearHeading(pose1, Math.toRadians(180))   // 0° → 180°
//                        .build()
//        );
//
//        Intake(1);
//        servo.setPosition(position(0));
//
//        Actions.runBlocking(
//                drive.actionBuilder(pose1)
//                        .lineToX(-36)     // 36 → -36
//                        .build()
//        );
//        sleep(intakeTime);
//
//        servo.setPosition(position(1));
//
//        Actions.runBlocking(
//                drive.actionBuilder(new Pose2d(-36, -12, Math.toRadians(180)))
//                        .lineToX(-42)
//                        .build()
//        );
//        sleep(intakeTime);
//
//        servo.setPosition(position(2));
//
//        // RETURN TO SHOOT -------------------------------------------------------
//
//        Actions.runBlocking(
//                drive.actionBuilder(new Pose2d(-42, -12, intakeAngle))
//                        .splineToLinearHeading(shootPose, Math.toRadians(270))   // 180° → 0°
//                        .build()
//        );
//
//        Intake(0);
//        spinFlywheels();
//        sleep(800);
//
//        shootBall(0);
//        shootBall(2);
//        shootBall(3);
//        sleep(100);
//
//        stopFlywheels();
//        Intake(1);
//
//        // SECOND ROW ------------------------------------------------------------
//
//        Actions.runBlocking(
//                drive.actionBuilder(shootPose)
//                        .splineToLinearHeading(pose2, Math.toRadians(270))
//                        .build()
//        );
//
//        servo.setPosition(position(0));
//
//        Actions.runBlocking(
//                drive.actionBuilder(pose2)
//                        .lineToX(-36)
//                        .build()
//        );
//        sleep(intakeTime);
//
//        servo.setPosition(position(1));
//
//        Actions.runBlocking(
//                drive.actionBuilder(new Pose2d(-36, y2, intakeAngle))
//                        .lineToX(-38)
//                        .build()
//        );
//        sleep(intakeTime);
//
//        servo.setPosition(position(2));
//
//        // RETURN TO SHOOT -------------------------------------------------------
//
//        Actions.runBlocking(
//                drive.actionBuilder(new Pose2d(-38, y2, intakeAngle))
//                        .splineToLinearHeading(new Pose2d(-8, -18, Math.toRadians(225)), Math.toRadians(115))
//                        .build()
//        );
//
//        Intake(0);
//        spinFlywheels();
//        sleep(400);
//
//        shootBall(3);
//        shootBall(2);
//       // shootBall(0);
//        servo.setPosition(position(3));     //shootball(3)
//        sleep(700);
//        shooter.setPosition(1);
//
//
//        stopFlywheels();
//
//        Actions.runBlocking(
//                drive.actionBuilder(new Pose2d(-8,-18,Math.toRadians(225)))
//                        .strafeTo(new Vector2d(-12, 0))   // 12 → -12
//                        .build()
//        );
//    }
//
//    private void PGP() throws InterruptedException {
//        raiseLock();
//        servo.setPosition(position(0));
//
//        // Go to shooting position
//        spinFlywheels();
//        Actions.runBlocking(
//                drive.actionBuilder(startPose)
//                        .splineToLinearHeading(shootPose, Math.toRadians(270))
//                        .build()
//        );
//
//        shootBall(0);
//        shootBall(1);
//        sleep(200);
//        shootBall(2);
//
//        stopFlywheels();
//
//        // FIRST ROW -------------------------------------------------------------
//
//        Actions.runBlocking(
//                drive.actionBuilder(shootPose)
//                        .splineToLinearHeading(pose1, Math.toRadians(180))
//                        .build()
//        );
//
//        Intake(1);
//        servo.setPosition(position(0));
//
//        Actions.runBlocking(
//                drive.actionBuilder(pose1)
//                        .lineToX(-36)
//                        .build()
//        );
//        sleep(intakeTime);
//
//        servo.setPosition(position(1));
//
//        Actions.runBlocking(
//                drive.actionBuilder(new Pose2d(-36, -12, Math.toRadians(180)))
//                        .lineToX(-42)
//                        .build()
//        );
//        sleep(intakeTime);
//
//        servo.setPosition(position(2));
//
//        // RETURN TO SHOOT -------------------------------------------------------
//
//        Actions.runBlocking(
//                drive.actionBuilder(new Pose2d(-42, -12, intakeAngle))
//                        .splineToLinearHeading(shootPose, Math.toRadians(270))
//                        .build()
//        );
//
//        Intake(0);
//        spinFlywheels();
//        sleep(800);
//
//        shootBall(2);
//        shootBall(0);
//        shootBall(3);
//        sleep(100);
//
//        stopFlywheels();
//        Intake(1);
//
//        // SECOND ROW ------------------------------------------------------------
//
//        Actions.runBlocking(
//                drive.actionBuilder(shootPose)
//                        .splineToLinearHeading(pose2, Math.toRadians(270))
//                        .build()
//        );
//
//        servo.setPosition(position(0));
//
//        Actions.runBlocking(
//                drive.actionBuilder(pose2)
//                        .lineToX(-36)
//                        .build()
//        );
//        sleep(intakeTime);
//
//        servo.setPosition(position(1));
//
//        Actions.runBlocking(
//                drive.actionBuilder(new Pose2d(-36, y2, intakeAngle))
//                        .lineToX(-38)
//                        .build()
//        );
//        sleep(intakeTime);
//
//        servo.setPosition(position(2));
//
//        // RETURN TO SHOOT -------------------------------------------------------
//
//        Actions.runBlocking(
//                drive.actionBuilder(new Pose2d(-38, y2, intakeAngle))
//                        .splineToLinearHeading(new Pose2d(-8, -18, Math.toRadians(225)), Math.toRadians(115))
//                        .build()
//        );
//
//        Intake(0);
//        spinFlywheels();
//        sleep(400);
//
//        shootBall(2);
//        shootBall(3);
//        //shootBall(0);
//        servo.setPosition(position(0));     //shootball(3)
//        sleep(700);
//        shooter.setPosition(1);
//
//
//        stopFlywheels();
//
//        Actions.runBlocking(
//                drive.actionBuilder(new Pose2d(-8,-18,Math.toRadians(225)))
//                        .strafeTo(new Vector2d(-12, 0))   // 12 → -12
//                        .build()
//        );
//    }








    private void PPG() throws InterruptedException {
        raiseLock();
        servo.setPosition(position(0));

        // Go to shooting position
        spinFlywheels();
        Actions.runBlocking(
                drive.actionBuilder(startPose)
                        .splineToLinearHeading(shootPose, Math.toRadians(270))   // unchanged
                        .build()
        );

        shootBall(0);
        shootBall(2);
        sleep(200);
        shootBall(1);

        stopFlywheels();

        // FIRST ROW -------------------------------------------------------------
        Intake(1);
        servo.setPosition(position(0));
        Actions.runBlocking(
                drive.actionBuilder(shootPose)
                        .splineToLinearHeading(pose1, Math.toRadians(180))   // 0° → 180°
                        .lineToX(-42)     // 36 → -36
                        .build()
        );




        sleep(intakeTime);

        servo.setPosition(position(1));

        sleep(intakeTime);

        servo.setPosition(position(2));

        // RETURN TO SHOOT -------------------------------------------------------

        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(-42, -12, intakeAngle))
                        .splineToLinearHeading(shootPose, Math.toRadians(270))   // 180° → 0°
                        .build()
        );

        Intake(0);
        spinFlywheels();
        sleep(800);

        shootBall(2);
        shootBall(3);
        shootBall(0);
        sleep(100);

        stopFlywheels();
        Intake(1);

        // SECOND ROW ------------------------------------------------------------

        Actions.runBlocking(
                drive.actionBuilder(shootPose)
                        .splineToLinearHeading(pose2, Math.toRadians(270))
                        .build()
        );

        servo.setPosition(position(0));

        Actions.runBlocking(
                drive.actionBuilder(pose2)
                        .lineToX(-36)
                        .build()
        );
        sleep(intakeTime);

        servo.setPosition(position(1));

        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(-36, y2, intakeAngle))
                        .lineToX(-38)
                        .build()
        );
        sleep(intakeTime);

        servo.setPosition(position(2));

        // RETURN TO SHOOT -------------------------------------------------------

        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(-38, y2, intakeAngle))
                        .splineToLinearHeading(new Pose2d(-8, -18, Math.toRadians(225)), Math.toRadians(115))
                        .build()
        );

        Intake(0);
        spinFlywheels();
        sleep(400);

        shootBall(0);
        shootBall(2);
        //shootBall(3);
            servo.setPosition(position(3));     //shootball(3)
            sleep(700);
            shooter.setPosition(.55);
            sleep(200);


        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(-8,-18,0))
                        .strafeTo(new Vector2d(-12, 0))   // 12 → -12
                        .build()
        );
        shooter.setPosition(.25);
    }


    private void PGP() throws InterruptedException {
        raiseLock();
        servo.setPosition(position(0));

        // Go to shooting position
        spinFlywheels();
        Actions.runBlocking(
                drive.actionBuilder(startPose)
                        .splineToLinearHeading(shootPose, Math.toRadians(270))   // unchanged
                        .build()
        );

        shootBall(0);
        shootBall(1);
        sleep(200);
        shootBall(2);

        stopFlywheels();

        // FIRST ROW -------------------------------------------------------------
        Intake(1);
        servo.setPosition(position(0));
        Actions.runBlocking(
                drive.actionBuilder(shootPose)
                        .splineToLinearHeading(pose1, Math.toRadians(180))   // 0° → 180°
                        .lineToX(-42)     // 36 → -36
                        .build()
        );




        sleep(intakeTime);

        servo.setPosition(position(1));

        sleep(intakeTime);

        servo.setPosition(position(2));

        // RETURN TO SHOOT -------------------------------------------------------

        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(-42, -12, intakeAngle))
                        .splineToLinearHeading(shootPose, Math.toRadians(270))   // 180° → 0°
                        .build()
        );

        Intake(0);
        spinFlywheels();
        sleep(800);

        shootBall(2);
        shootBall(3);
        shootBall(0);
        sleep(100);

        stopFlywheels();
        Intake(1);

        // SECOND ROW ------------------------------------------------------------

        Actions.runBlocking(
                drive.actionBuilder(shootPose)
                        .splineToLinearHeading(pose2, Math.toRadians(270))
                        .build()
        );

        servo.setPosition(position(0));

        Actions.runBlocking(
                drive.actionBuilder(pose2)
                        .lineToX(-36)
                        .build()
        );
        sleep(intakeTime);

        servo.setPosition(position(1));

        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(-36, y2, intakeAngle))
                        .lineToX(-38)
                        .build()
        );
        sleep(intakeTime);

        servo.setPosition(position(2));

        // RETURN TO SHOOT -------------------------------------------------------

        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(-38, y2, intakeAngle))
                        .splineToLinearHeading(new Pose2d(-8, -18, Math.toRadians(225)), Math.toRadians(115))
                        .build()
        );

        Intake(0);
        spinFlywheels();
        sleep(400);

        shootBall(2);
        shootBall(3);
        //shootBall(3);
        servo.setPosition(position(0));     //shootball(3)
        sleep(700);
        shooter.setPosition(.55);
        sleep(200);


        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(-8,-18,0))
                        .strafeTo(new Vector2d(-12, 0))   // 12 → -12
                        .build()
        );
        shooter.setPosition(.25);
    }


    private void GPP() throws InterruptedException {
        raiseLock();
        servo.setPosition(position(1));

        // Go to shooting position
        spinFlywheels();
        Actions.runBlocking(
                drive.actionBuilder(startPose)
                        .splineToLinearHeading(shootPose, Math.toRadians(270))   // unchanged
                        .build()
        );

        shootBall(1);
        shootBall(0);
        sleep(200);
        shootBall(2);

        stopFlywheels();

        // FIRST ROW -------------------------------------------------------------
        Intake(1);
        servo.setPosition(position(0));
        Actions.runBlocking(
                drive.actionBuilder(shootPose)
                        .splineToLinearHeading(pose1, Math.toRadians(180))   // 0° → 180°
                        .lineToX(-42)     // 36 → -36
                        .build()
        );




        sleep(intakeTime);

        servo.setPosition(position(1));

        sleep(intakeTime);

        servo.setPosition(position(2));

        // RETURN TO SHOOT -------------------------------------------------------

        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(-42, -12, intakeAngle))
                        .splineToLinearHeading(shootPose, Math.toRadians(270))   // 180° → 0°
                        .build()
        );

        Intake(0);
        spinFlywheels();
        sleep(800);

        shootBall(0);
        shootBall(2);
        shootBall(3);
        sleep(100);

        stopFlywheels();
        Intake(1);

        // SECOND ROW ------------------------------------------------------------

        Actions.runBlocking(
                drive.actionBuilder(shootPose)
                        .splineToLinearHeading(pose2, Math.toRadians(270))
                        .build()
        );

        servo.setPosition(position(0));

        Actions.runBlocking(
                drive.actionBuilder(pose2)
                        .lineToX(-36)
                        .build()
        );
        sleep(intakeTime);

        servo.setPosition(position(1));

        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(-36, y2, intakeAngle))
                        .lineToX(-38)
                        .build()
        );
        sleep(intakeTime);

        servo.setPosition(position(2));

        // RETURN TO SHOOT -------------------------------------------------------

        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(-38, y2, intakeAngle))
                        .splineToLinearHeading(new Pose2d(-8, -18, Math.toRadians(225)), Math.toRadians(115))
                        .build()
        );

        Intake(0);
        spinFlywheels();
        sleep(400);

        shootBall(3);
        shootBall(2);
        //shootBall(3);
        servo.setPosition(position(0));     //shootball(3)
        sleep(700);
        shooter.setPosition(.55);
        sleep(200);


        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(-8,-18,0))
                        .strafeTo(new Vector2d(-12, 0))   // 12 → -12
                        .build()
        );
        shooter.setPosition(.25);
    }









}