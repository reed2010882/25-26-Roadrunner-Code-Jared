package org.firstinspires.ftc.teamcode.Error2XX;


import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.Error2XX.Subsystems;

import java.util.List;

@Autonomous(name = "NewRedAuto")
public final class NewRedAuto extends LinearOpMode {
    private Limelight3A limelight;
    private MecanumDrive drive;
    private Subsystems all;



    // SAVED POSITIONS
    // --- START POSE ---
    Pose2d startPose = new Pose2d(
            -9,
            (70.5 - 9),
            Math.toRadians(270)   // 270° reflected → 270°
    );

    // --- SHOOTING POSE + VECTOR ---


    Pose2d shootPose = new Pose2d(
            -8,
            -20,
            Math.toRadians(233)   // 315° reflected → 225°
    );
    Pose2d farShootPose = new Pose2d(
            -12,
            (70.5 - 13),
            Math.toRadians(246)   // 270° reflected → 270°
    );


    // --- ROW 1 ---


    Pose2d pose1 = new Pose2d(
            -20,
            -19,
            Math.toRadians(180)   // 0° reflected → 180°
    );

    // --- ROW 2 ---


    Pose2d pose2 = new Pose2d(
            -20,
            8,
            Math.toRadians(180)   // 0° reflected → 180°
    );


    Vector2d gate = new Vector2d(-54,2);

    Pose2d pose3 = new Pose2d(
            -24,
            35,
            Math.toRadians(180)   // 0° reflected → 180°
    );

    double linePos1 = -35;
    double linePos2 = -45;
    double linePos3 = -42;



    // --- ANGLES ---
    double shootAngle  = Math.toRadians(225);  // 315° → 225°
    double intakeAngle = Math.toRadians(180);  // 0° → 180°

    double staringPosition = .3;        //pos 1

    int intakeTime = 170;


    @Override
    public void runOpMode() throws InterruptedException {



        drive = new MecanumDrive(hardwareMap, startPose);
        all = new Subsystems(hardwareMap);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");



        // Configure Limelight
        limelight.pipelineSwitch(4); // AprilTag pipeline
        limelight.start();

        telemetry.addData(">", "Ready. Press Play.");
        telemetry.update();

        all.One();  // moves circle to starting position

        waitForStart();
        if (isStopRequested()) return;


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

    public void GPP(){
        Actions.runBlocking(
                drive.actionBuilder(startPose)
                        .stopAndAdd(all::spinLongFlywheels)
                        .stopAndAdd(all::raiseLock)
                        .stopAndAdd(all::one)

                        //.splineToLinearHeading(farShootPose, Math.toRadians(270))

                        .strafeTo(new Vector2d(-12, (70.5 - 13)))
                        .waitSeconds(.2)
                        .turnTo(Math.toRadians(248))

//                        .stopAndAdd(all.shootBall(1,2,3))

                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .stopAndAdd(all::two)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .stopAndAdd(all::three)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .afterTime(0,all::stopFlywheels)
                        .afterTime(.5,all::zero)                                              //set to zero (first ball)

                        .splineToLinearHeading(pose2,Math.toRadians(180))
                        .stopAndAdd(all::runIntake)
                        .afterTime(1,all::one)
                        .lineToX(linePos2)
                        .afterTime(0,all::two)
                        .stopAndAdd(all::stopIntake)



                        .strafeTo(gate)
                        .waitSeconds(.6)

                        .afterTime(1,all::runIntake)
                        .lineToX(-30)

                        .afterTime(1.5, all::stopIntake)
                        .afterTime(1.5, all::spinLongFlywheels)
                        .splineToLinearHeading(farShootPose,Math.toRadians(45)) //333

                        //.stopAndAdd(all.shootBall(3,2,0)) 0=p 1=g 2=p
                        .stopAndAdd(all::three)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .stopAndAdd(all::two)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .stopAndAdd(all::zero)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .stopAndAdd(all::stopFlywheels)
                        .stopAndAdd(all::runIntake)

                        .stopAndAdd(all::zero)


                        .splineToLinearHeading(pose3,Math.toRadians(180))
                        .afterTime(0,all::runIntake)
                        .afterTime(1,all::one)
                        .lineToX(linePos3)
                        .afterTime(0,all::two)
                        .afterTime(1.5, all::runIntake)
                        .afterTime(1.5, all::spinLongFlywheels)

                        .splineToLinearHeading(farShootPose,Math.toRadians(90))
                        .stopAndAdd(all::stopIntake)

                        //.stopAndAdd(all.shootBall(3,2,0)) 0=g 1=p 2=p
                        .stopAndAdd(all::three)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .stopAndAdd(all::two)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .stopAndAdd(all::zero)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)



                        .splineToLinearHeading(new Pose2d(-20,50,Math.toRadians(225)),Math.toRadians(225))

                        .build()
        );



    }

    public void PGP(){
        Actions.runBlocking(
                drive.actionBuilder(startPose)
                        .stopAndAdd(all::spinLongFlywheels)
                        .stopAndAdd(all::raiseLock)
                        .stopAndAdd(all::one)

                        //.splineToLinearHeading(farShootPose, Math.toRadians(270))

                        .strafeTo(new Vector2d(-12, (70.5 - 13)))
                        .waitSeconds(.2)
                        .turnTo(Math.toRadians(248))

//                        .stopAndAdd(all.shootBall(1,2,3))

                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .stopAndAdd(all::two)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .stopAndAdd(all::three)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .afterTime(0,all::stopFlywheels)
                        .afterTime(.5,all::zero)                                              //set to zero (first ball)

                        .splineToLinearHeading(pose2,Math.toRadians(180))
                        .stopAndAdd(all::runIntake)
                        .afterTime(1,all::one)
                        .lineToX(linePos2)
                        .afterTime(0,all::two)
                        .stopAndAdd(all::stopIntake)



                        .strafeTo(gate)
                        .waitSeconds(.6)

                        .afterTime(1,all::runIntake)
                        .lineToX(-30)

                        .afterTime(1.5, all::stopIntake)
                        .afterTime(1.5, all::spinLongFlywheels)
                        .splineToLinearHeading(farShootPose,Math.toRadians(45)) //333

                        //.stopAndAdd(all.shootBall(3,2,0)) 0=p 1=g 2=p
                        .stopAndAdd(all::zero)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .stopAndAdd(all::three)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .stopAndAdd(all::two)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .stopAndAdd(all::stopFlywheels)
                        .stopAndAdd(all::runIntake)

                        .stopAndAdd(all::zero)


                        .splineToLinearHeading(pose3,Math.toRadians(180))
                        .afterTime(0,all::runIntake)
                        .afterTime(1,all::one)
                        .lineToX(linePos3)
                        .afterTime(0,all::two)
                        .afterTime(1.5, all::runIntake)
                        .afterTime(1.5, all::spinLongFlywheels)

                        .splineToLinearHeading(farShootPose,Math.toRadians(90))
                        .stopAndAdd(all::stopIntake)

                        //.stopAndAdd(all.shootBall(3,2,0)) 0=g 1=p 2=p
                        .stopAndAdd(all::three)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .stopAndAdd(all::two)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)

                        .stopAndAdd(all::zero)
                        .waitSeconds(.7)
                        .stopAndAdd(all::up)
                        .waitSeconds(.37)
                        .stopAndAdd(all::down)
                        .waitSeconds(.25)



                        .splineToLinearHeading(new Pose2d(-20,50,Math.toRadians(225)),Math.toRadians(225))

                        .build()
        );
    }
    public void PPG(){
        Actions.runBlocking(
                drive.actionBuilder(startPose)
                        .stopAndAdd(all.spinLongFlywheels())
                        .stopAndAdd(all.raiseLock())
                        .stopAndAdd(all.one())

                        //.splineToLinearHeading(farShootPose, Math.toRadians(270))

                        .strafeTo(new Vector2d(-12, (70.5 - 13)))
                        .waitSeconds(.2)
                        .turnTo(Math.toRadians(248))

//                        .stopAndAdd(all.shootBall(1,2,3))

                        .stopAndAdd(all.up())
                        .waitSeconds(.37)
                        .stopAndAdd(all.down())
                        .waitSeconds(.25)

                        .stopAndAdd(all.two())
                        .waitSeconds(.7)
                        .stopAndAdd(all.up())
                        .waitSeconds(.37)
                        .stopAndAdd(all.down())
                        .waitSeconds(.25)

                        .stopAndAdd(all.three())
                        .waitSeconds(.7)
                        .stopAndAdd(all.up())
                        .waitSeconds(.37)
                        .stopAndAdd(all.down())
                        .waitSeconds(.25)

                        .afterTime(0,all.stopFlywheels())
                        .afterTime(.5,all.zero())                                              //set to zero (first ball)

                        .splineToLinearHeading(pose2,Math.toRadians(180))
                        .stopAndAdd(all.runIntake())
                        .afterTime(1,all.one())
                        .lineToX(linePos2)
                        .afterTime(0,all.two())
                        .stopAndAdd(all.stopIntake())



                        .strafeTo(gate)
                        .waitSeconds(.6)

                        .afterTime(1,all.runIntake())
                        .lineToX(-30)

                        .afterTime(1.5, all.stopIntake())
                        .afterTime(1.5, all.spinLongFlywheels())
                        .splineToLinearHeading(farShootPose,Math.toRadians(45)) //333

                        //.stopAndAdd(all.shootBall(3,2,0)) 0=p 1=g 2=p
                        .stopAndAdd(all.two())
                        .waitSeconds(.7)
                        .stopAndAdd(all.up())
                        .waitSeconds(.37)
                        .stopAndAdd(all.down())
                        .waitSeconds(.25)

                        .stopAndAdd(all.zero())
                        .waitSeconds(.7)
                        .stopAndAdd(all.up())
                        .waitSeconds(.37)
                        .stopAndAdd(all.down())
                        .waitSeconds(.25)

                        .stopAndAdd(all.three())
                        .waitSeconds(.7)
                        .stopAndAdd(all.up())
                        .waitSeconds(.37)
                        .stopAndAdd(all.down())
                        .waitSeconds(.25)

                        .stopAndAdd(all.stopFlywheels())
                        .stopAndAdd(all.runIntake())

                        .stopAndAdd(all.zero())


                        .splineToLinearHeading(pose3,Math.toRadians(180))
                        .afterTime(0,all.runIntake())
                        .afterTime(1,all.one())
                        .lineToX(linePos3)
                        .afterTime(0,all.two())
                        .afterTime(1.5, all.runIntake())
                        .afterTime(1.5, all.spinLongFlywheels())

                        .splineToLinearHeading(farShootPose,Math.toRadians(90))
                        .stopAndAdd(all.stopIntake())

                        //.stopAndAdd(all.shootBall(3,2,0)) 0=g 1=p 2=p
                        .stopAndAdd(all.three())
                        .waitSeconds(.7)
                        .stopAndAdd(all.up())
                        .waitSeconds(.37)
                        .stopAndAdd(all.down())
                        .waitSeconds(.25)

                        .stopAndAdd(all.zero())
                        .waitSeconds(.9)
                        .stopAndAdd(all.up())
                        .waitSeconds(.37)
                        .stopAndAdd(all.down())
                        .waitSeconds(.25)

                        .stopAndAdd(all.two())
                        .waitSeconds(.7)
                        .stopAndAdd(all.up())
                        .waitSeconds(.37)
                        .stopAndAdd(all.down())
                        .waitSeconds(.25)



                        .splineToLinearHeading(new Pose2d(-20,50,Math.toRadians(225)),Math.toRadians(225))

                        .build()
        );
    }
}

