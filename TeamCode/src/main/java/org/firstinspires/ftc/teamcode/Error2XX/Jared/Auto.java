package org.firstinspires.ftc.teamcode.Error2XX.Jared;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.Error2XX.subSystems.Circle;
import org.firstinspires.ftc.teamcode.Error2XX.subSystems.Flywheels;
import org.firstinspires.ftc.teamcode.Error2XX.subSystems.intake;
import com.acmerobotics.roadrunner.Action;



import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.List;
import java.util.Stack;

@Autonomous(name = "Auto", group = "*")
public class Auto extends LinearOpMode {

    public Action witsec(double seconds) {
        return new com.acmerobotics.roadrunner.SleepAction(seconds);
    }


    private Limelight3A limelight;
    private MecanumDrive drive;

    DcMotorEx L;
    DcMotorEx R;

    DcMotor intake;
    Servo shooter,lbrake,rbrake;
    ServoImplEx servo;


    double intakeDepth = 10;

    Circle circle;



//    Pose2d startPose = new Pose2d(9, (70.5-9), Math.toRadians(270)); //141 field
    Pose2d startPose = new Pose2d(60, 12, Math.toRadians(180));
    Vector2d shootVect = new Vector2d(12,-12);
    Pose2d shootPose = new Pose2d(55,10,Math.toRadians(160));

    Vector2d row1 = new Vector2d(28, -12);
    Pose2d pose1 = new Pose2d(35,33,Math.toRadians(90));
    Pose2d pose1a = new Pose2d(35,33  + intakeDepth,Math.toRadians(90));

    Vector2d row2 = new Vector2d(28, 20);
    Pose2d pose2 = new Pose2d(12,33, Math.toRadians(90));
    Pose2d pose2a = new Pose2d(12,33  + intakeDepth,Math.toRadians(90));

    Vector2d row3 = new Vector2d(30, 36);
    Pose2d pose3 = new Pose2d(-10,33,Math.toRadians(90));
    Pose2d pose3a = new Pose2d(-10,33  + intakeDepth,Math.toRadians(90));

    double shootAngle = Math.toRadians(315);
    double intakeAngle = Math.toRadians(90);

            //pos 1

    int intakeTime = 170;

    Flywheels flywheels;
    intake vortex;


    @Override
    public void runOpMode() throws InterruptedException {



        flywheels = new Flywheels(hardwareMap);
        vortex = new intake(hardwareMap);


        // Define starting pose




        // Initialize drive and Limelight
        drive = new MecanumDrive(hardwareMap, startPose);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");



        L = hardwareMap.get(DcMotorEx.class, "L");
        R = hardwareMap.get(DcMotorEx.class, "R");

        // Other hardware
        intake = hardwareMap.get(DcMotor.class, "intake");

        shooter = hardwareMap.get(Servo.class, "shooter");

        lbrake = hardwareMap.get(Servo.class, "lbrake");
        rbrake = hardwareMap.get(Servo.class, "rbrake");

        L.setDirection(DcMotorSimple.Direction.REVERSE);

        L.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        R.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        // Set PIDF coefficients (tune as needed)
        L.setVelocityPIDFCoefficients(160.0, 0.1, .5, 12);
        R.setVelocityPIDFCoefficients(160.0, 0.1, .5, 12);

        // Unlock full PWM range for max rotation




        // Configure Limelight
        limelight.pipelineSwitch(4); // AprilTag pipeline
        limelight.start();

        telemetry.addData(">", "Ready. Press Play.");
        telemetry.update();


             // pos 1
        circle = new Circle(hardwareMap);

        Actions.runBlocking(circle.ONE());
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


//    public void shootBall(int pos){
//        if (pos == 0){
//            circle.ZERO();
//        } else if (pos == 1) {
//            circle.ONE();
//        } else if (pos == 2) {
//            circle.TWO();
//        } else if (pos == 3) {
//            circle.THREE();
//        }
//        witsec(.7);
//        shooter.setPosition(1);
//        witsec(.370);
//        shooter.setPosition(0);
//        witsec(.250);
//    }

    public Action shootBall(int pos) {
        return new SequentialAction(
                // Move the motor to position
                (pos == 0) ? circle.ZERO() :
                        (pos == 1) ? circle.ONE() :
                                (pos == 2) ? circle.TWO() : circle.THREE(),

                witsec(0.7),                      // Wait for motor to settle
                new Action() {                  // Trigger the servo
                    @Override public boolean run(@NonNull TelemetryPacket packet) {
                        shooter.setPosition(1);
                        return false;
                    }
                },
                witsec(0.37),                     // Wait for flick
                new Action() {                  // Reset the servo
                    @Override public boolean run(@NonNull TelemetryPacket packet) {
                        shooter.setPosition(0);
                        return false;
                    }
                },
                witsec(0.25)                      // Reset delay
        );
    }



    private void GPP() throws InterruptedException {
        raiseLock();

        //{
        //TODO- go to shooting position
        //Guide: PreLoad Move to shoot line
        Actions.runBlocking(
                new ParallelAction(
                        flywheels.ON(),
                        drive.actionBuilder(startPose)
                                .splineToLinearHeading(shootPose, Math.toRadians(270))
                                .build()

                )
        );
        //Guide: PreLoad Shoot
        Actions.runBlocking(
                new SequentialAction(
                        shootBall(1),
                        shootBall(2),
                        shootBall(3),
                        circle.INTAKE_ONE()
                )
        );



        //Guide: Row 1 Pick Up
        Actions.runBlocking(
                new ParallelAction(
                        flywheels.OFF(),
                        new SequentialAction(
                                witsec(1.5),
                                vortex.ON()
                        ),
                        drive.actionBuilder(shootPose)
                                .splineToLinearHeading(pose1,Math.toRadians(0))
                                .strafeToLinearHeading(pose1a.position,pose1.heading)
                                .build()

                )
        );
        //Guide: Row One Move to shoot line and Sort
        Actions.runBlocking(
                new ParallelAction(
                        new SequentialAction(
                                circle.INTAKE_TWO(),
                                witsec(.25),
                                circle.INTAKE_THREE(),
                                witsec(1),
                                vortex.OFF(),
                                witsec(1.5),
                                flywheels.ON()

                        ),
                        drive.actionBuilder(pose1a)
                                .splineToLinearHeading(shootPose,shootAngle)
                                .build()



                )

        );
        //Guide: Row 1 Shoot
        Actions.runBlocking(
                new SequentialAction(
                        shootBall(1),
                        shootBall(2),
                        shootBall(3),
                        flywheels.OFF()
                )
        );
        //Guide: Row 2 Pick Up
        Actions.runBlocking(
                new ParallelAction(
                        new SequentialAction(
                                witsec(1),
                                circle.INTAKE_ONE(),
                                witsec(3),
                                vortex.ON()
                        ),
                        drive.actionBuilder(drive.localizer.getPose())
                                .splineToLinearHeading(pose2,Math.toRadians(90))
                                .strafeToLinearHeading(pose2a.position,pose2.heading)
                                .build()
                )

        );
        //Guide: Row 2 shoot line move and sorting
        Actions.runBlocking(
                new ParallelAction(
                        new SequentialAction(
                                circle.INTAKE_TWO(),
                                witsec(.25),
                                circle.INTAKE_THREE(),
                                witsec(1),
                                vortex.OFF(),
                                witsec(1.5),
                                flywheels.ON()
                        ),
                        drive.actionBuilder(drive.localizer.getPose())
                                .splineToLinearHeading(shootPose,Math.toRadians(180))
                                .build()
                )

        );
        //Guide: Row 2 Shoot
        Actions.runBlocking(
                new SequentialAction(
                        shootBall(1),
                        shootBall(2),
                        shootBall(3),
                        flywheels.OFF()
                )
        );
        //Guide: ROW 3 Pick Up
        Actions.runBlocking(
                new ParallelAction(
                        new SequentialAction(
                                witsec(1),
                                circle.INTAKE_ONE(),
                                witsec(2),
                                vortex.ON()
                        ),
                        drive.actionBuilder(drive.localizer.getPose())
                                .splineToLinearHeading(pose3,Math.toRadians(90))
                                .strafeToLinearHeading(pose3a.position,pose3.heading)
                                .build()
                )

        );
        //Guide: Row 3 Move to shoot line and Sort
        Actions.runBlocking(
                new ParallelAction(
                        new SequentialAction(
                                circle.INTAKE_TWO(),
                                witsec(.25),
                                circle.INTAKE_THREE(),
                                witsec(1),
                                vortex.OFF(),
                                witsec(1.5),
                                flywheels.ON()
                        ),
                        drive.actionBuilder(drive.localizer.getPose())
                                .splineToLinearHeading(shootPose,Math.toRadians(180))
                                .build()
                )

        );
        //Guide: Row 3 Shoot
        Actions.runBlocking(
                new SequentialAction(
                        shootBall(1),
                        shootBall(2),
                        shootBall(3),
                        flywheels.OFF()
                )
        );
        //Guide
    }









    private void PGP() throws InterruptedException {
        raiseLock();
        servo.setPosition(position(0));
        //{
        //TODO- go to shooting position
        spinFlywheels();
        Actions.runBlocking(
                drive.actionBuilder(startPose)
                        .splineToLinearHeading(shootPose,Math.toRadians(270))
                        .build()
        );
        shootBall(0);    //

        shootBall(1);    //
        sleep(200);
        shootBall(2);   //

        stopFlywheels();

//}

        // TODO! grabs first row                pickup 1-3 = green  0-2 = purple
        //Drive to pickup
        Actions.runBlocking(
                drive.actionBuilder(shootPose)
                        .splineToLinearHeading(pose1,Math.toRadians(0))
                        .build()
        );

        //activate intake
        Intake(1);
        servo.setPosition(position(0));     //2 is p
        //pickup first ball
        Actions.runBlocking(drive.actionBuilder(pose1)
                .lineToX(36)
                .build());
        sleep(intakeTime);

        //pickup 2 and 3
        servo.setPosition(position(1));     //3 is p

        Actions.runBlocking(drive.actionBuilder(new Pose2d(36,-12,0))
                .lineToX(42)
                .build());
        sleep(intakeTime);
        servo.setPosition(position(2));       // 0 is g




//TODO ---------------------------------------------------------------------

        //TODO- go to shooting position
        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(42,-12,intakeAngle))
                        .splineToLinearHeading(shootPose,Math.toRadians(180))
                        .build()
        );
        Intake(0);
        spinFlywheels();
        sleep(800);

        shootBall(2);    // p

        shootBall(0);    // p

        shootBall(3);   // g
        sleep(100);

        stopFlywheels();
        Intake(1);

//}

        // TODO! grabs second row                pickup 1-3 = green  0-2 = purple

        Actions.runBlocking(
                drive.actionBuilder( (shootPose))
                        .splineToLinearHeading(new Pose2d(24,0,(Math.toRadians(180))),Math.toRadians(180))
                        .build()
        );

//        //Drive to pickup
//        Actions.runBlocking(
//                drive.actionBuilder(shootPose)
//                        .splineToLinearHeading(pose2,Math.toRadians(0))
//                        .build()
//        );
//
//        //activate intake
//        servo.setPosition(position(0));
//        //pickup first ball
//        Actions.runBlocking(drive.actionBuilder(pose2)
//                .lineToX(36)
//                .build());
//        sleep(intakeTime);
//
//
//        servo.setPosition(position(1));
//        Actions.runBlocking(drive.actionBuilder(new Pose2d(36, 17, intakeAngle))
//                .lineToX(40)
//                .build());
//        sleep(intakeTime);
//        servo.setPosition(position(2));
//
////Intake(0);
//
//
//
//
//        //TODO ---------------------------------------------------------------------
//
//        //TODO- go to shooting position
//        Actions.runBlocking(
//                drive.actionBuilder(new Pose2d(40,17,intakeAngle))
//                        .splineToLinearHeading(shootPose,Math.toRadians(215))
//                        .build()
//        );
//        Intake(0);
//        spinFlywheels();
//        sleep(400);
//
//        shootBall(2);    //p
//
//        shootBall(3);    //p
//
//        shootBall(0);   //g
//
//        stopFlywheels();
//
//        Actions.runBlocking(
//                drive.actionBuilder(shootPose)
//                        .strafeTo(new Vector2d(12,0))
//                        .build()
//        );
//
////}
    }









    private void PPG() throws InterruptedException {
        raiseLock();
        servo.setPosition(position(0));
        //{
        //TODO- go to shooting position
        spinFlywheels();
        Actions.runBlocking(
                drive.actionBuilder(startPose)
                        .splineToLinearHeading(shootPose,Math.toRadians(270))
                        .build()
        );
        shootBall(0);    //

        shootBall(2);    //
        sleep(200);
        shootBall(1);   //

        stopFlywheels();

//}

        // TODO! grabs first row                pickup 1-3 = green  0-2 = purple
        //Drive to pickup
        Actions.runBlocking(
                drive.actionBuilder(shootPose)
                        .splineToLinearHeading(pose1,Math.toRadians(0))
                        .build()
        );

        //activate intake
        Intake(1);
        servo.setPosition(position(0));     //2 is p
        //pickup first ball
        Actions.runBlocking(drive.actionBuilder(pose1)
                .lineToX(36)
                .build());
        sleep(intakeTime);

        //pickup 2 and 3
        servo.setPosition(position(1));     //3 is p

        Actions.runBlocking(drive.actionBuilder(new Pose2d(36,-12,0))
                .lineToX(42)
                .build());
        sleep(intakeTime);
        servo.setPosition(position(2));       // 0 is g




//TODO ---------------------------------------------------------------------

        //TODO- go to shooting position
        Actions.runBlocking(
                drive.actionBuilder(new Pose2d(42,-12,intakeAngle))
                        .splineToLinearHeading(shootPose,Math.toRadians(180))
                        .build()
        );
        Intake(0);
        spinFlywheels();
        sleep(800);

        shootBall(2);    // p

        shootBall(3);    // p

        shootBall(0);   // h
        sleep(100);

        stopFlywheels();
        Intake(1);

//}

        // TODO! grabs second row                pickup 1-3 = green  0-2 = purple

        Actions.runBlocking(
                drive.actionBuilder( (shootPose))
                        .splineToLinearHeading(new Pose2d(24,0,(Math.toRadians(180))),Math.toRadians(180))
                        .build()
        );
//        //Drive to pickup
//        Actions.runBlocking(
//                drive.actionBuilder(shootPose)
//                        .splineToLinearHeading(pose2,Math.toRadians(0))
//                        .build()
//        );
//
//        //activate intake
//        servo.setPosition(position(0));
//        //pickup first ball
//        Actions.runBlocking(drive.actionBuilder(pose2)
//                .lineToX(36)
//                .build());
//        sleep(intakeTime);
//
//
//        servo.setPosition(position(1));
//        Actions.runBlocking(drive.actionBuilder(new Pose2d(36, 17, intakeAngle))
//                .lineToX(40)
//                .build());
//        sleep(intakeTime);
//        servo.setPosition(position(2));
//
////Intake(0);
//
//
//
//
//        //TODO ---------------------------------------------------------------------
//
//        //TODO- go to shooting position
//        Actions.runBlocking(
//                drive.actionBuilder(new Pose2d(40,17,intakeAngle))
//                        .splineToLinearHeading(shootPose,Math.toRadians(180))
//                        .build()
//        );
//        Intake(0);
//        spinFlywheels();
//        sleep(400);
//
//        shootBall(0);    //green
//
//        shootBall(2);    //purple
//
//        shootBall(3);   //purple
//
//        stopFlywheels();
//
//        Actions.runBlocking(
//                drive.actionBuilder(shootPose)
//                        .strafeTo(new Vector2d(12,0))
//                        .build()
//        );

//}
    }









}