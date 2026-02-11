package org.firstinspires.ftc.teamcode.Error2XX.Auto;



import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;


import org.firstinspires.ftc.teamcode.Error2XX.subSystems.Flywheels;
import org.firstinspires.ftc.teamcode.Error2XX.subSystems.brake;
import org.firstinspires.ftc.teamcode.Error2XX.subSystems.Circle;
import org.firstinspires.ftc.teamcode.Error2XX.subSystems.intake;
import org.firstinspires.ftc.teamcode.Error2XX.subSystems.shooter;
import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous(name = "TestAuto", group = "A")
public class TestAuto extends LinearOpMode{


    public void runOpMode(){

        Pose2d startPose = new Pose2d(
                -9,
                61,
                Math.toRadians(270)   // 270° reflected → 270°
        );

        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);
        intake intake = new intake(hardwareMap);
        Flywheels flywheels = new Flywheels(hardwareMap);
        //circle circle = new circle(hardwareMap);
        brake brake = new brake(hardwareMap);
        shooter shooter = new shooter(hardwareMap);
//TODO -----------------------------------------------------------------------------------------------------------------------Create Variables and actions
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
                -26,
                -12
        );

        Pose2d pose1 = new Pose2d(
                -28,
                -12,
                Math.toRadians(180)   // 0° reflected → 180°
        );
        Pose2d row1end = new Pose2d(
                -60,
                -12,
                Math.toRadians(180)   // 0° reflected → 180°
        );




        // --- ROW 2 ---
        Vector2d row2 = new Vector2d(
                -26,
                12
        );

        Pose2d pose2 = new Pose2d(
                -26,
                12,
                Math.toRadians(180)   // 0° reflected → 180°
        );
        Pose2d row2end = new Pose2d(
                -60,
                15,
                Math.toRadians(180)   // 0° reflected → 180°
        );



        // --- ROW 3 ---
        Vector2d row3 = new Vector2d(
                -26,
                36
        );

        Pose2d pose3 = new Pose2d(
                -52,
                36,
                Math.toRadians(180)   // 0° reflected → 180°
        );

        Pose2d row3end = new Pose2d(
                -60,
                36,
                Math.toRadians(180)   // 0° reflected → 180°
        );

        // --- ANGLES ---
        double shootAngle  = Math.toRadians(225);  // 315° → 225°
        double intakeAngle = Math.toRadians(180);  // 0° → 180°

        double staringPosition = .3;        //pos 1
        double endRowDist = -60;
        int intakeTime = 170;



        SequentialAction shoot0 = new SequentialAction(
               // circle.ZERO(),
                new SleepAction(.7),
                shooter.UP(),
                new SleepAction(.37),
                shooter.DOWN(),
                new SleepAction(.25)
                );
        SequentialAction shoot1 = new SequentialAction(
                //circle.ONE(),
                new SleepAction(.7),
                shooter.UP(),
                new SleepAction(.37),
                shooter.DOWN(),
                new SleepAction(.25)
        );
        SequentialAction shoot2 = new SequentialAction(
               // circle.TWO(),
                new SleepAction(.7),
                shooter.UP(),
                new SleepAction(.37),
                shooter.DOWN(),
                new SleepAction(.25)
        );
        SequentialAction shoot3 = new SequentialAction(
                //circle.THREE(),
                new SleepAction(.7),
                shooter.UP(),
                new SleepAction(.37),
                shooter.DOWN(),
                new SleepAction(.25)
        );




        SequentialAction collectRow3 =
                new SequentialAction(

                    drive.actionBuilder(shootPose)              // step 1: drive to shooting position
                            //.splineTo(row3,intakeAngle)

                            .splineToSplineHeading(pose3, Math.toRadians(180))
                            .build(),


                    new ParallelAction(                         // step 2 pickup row and turn on intake
                    intake.ON(),

                    drive.actionBuilder(pose3)
                            .lineToX(endRowDist)
                            .build(),

                            new SequentialAction(
                                    //circle.ZERO(),
                                    new SleepAction(1),
                                   // circle.ONE(),
                                    new SleepAction(1)
                                   // circle.TWO()
                            )


                    ),

                        drive.actionBuilder(row3end)               // step 3 return to shoot position
                                .splineTo(shootVect,shootAngle)
                                .build(),



                        intake.OFF()                                // step 4 turn off intake

                );



        SequentialAction collectRow2 =
                new SequentialAction(

                        drive.actionBuilder(shootPose)              // step 1: drive to shooting position
                                .splineTo(row3,intakeAngle)
                                .build(),


                        new ParallelAction(                         // step 2 pickup row and turn on intake
                                intake.ON(),

                                drive.actionBuilder(pose2)
                                        .lineToX(endRowDist)
                                        .build(),

                                new SequentialAction(
                                        //circle.ZERO(),
                                        new SleepAction(1),
                                        //circle.ONE(),
                                        new SleepAction(1)
                                       // circle.TWO()
                                )


                        ),

                        drive.actionBuilder(row2end)               // step 3 return to shoot position
                                .splineTo(shootVect,shootAngle)
                                .build(),



                        intake.OFF()                                // step 4 turn off intake

                );

        SequentialAction collectRow1 =
                new SequentialAction(

                        drive.actionBuilder(shootPose)              // step 1: drive to shooting position
                                .splineTo(row3,intakeAngle)
                                .build(),


                        new ParallelAction(                         // step 2 pickup row and turn on intake
                                intake.ON(),

                                drive.actionBuilder(pose1)
                                        .lineToX(endRowDist)
                                        .build(),

                                new SequentialAction(
                                        //circle.ZERO(),
                                        new SleepAction(1),
                                        //circle.ONE(),
                                        new SleepAction(1)
                                        //circle.TWO()
                                )


                        ),

                        drive.actionBuilder(row1end)               // step 3 return to shoot position
                                .splineTo(shootVect,shootAngle)
                                .build(),



                        intake.OFF()                                // step 4 turn off intake

                );















        telemetry.addData(">", "Ready. Press Play.");
        telemetry.update();
        waitForStart();
//TODO --------------------------------------------------------------------------------------------------------------------------------Auto starts here


        if (isStopRequested()) return;

        Actions.runBlocking(
                new SequentialAction(
                        drive.actionBuilder(startPose)
                                .strafeToSplineHeading(row1,Math.toRadians(180))
                                .waitSeconds(1)
                                .strafeToSplineHeading(row2,Math.toRadians(180))
                                .waitSeconds(1)

                                .strafeToSplineHeading(row3,Math.toRadians(180))

                                .build()
                )
        );






//    Actions.runBlocking(
//            new SequentialAction(
//                    brake.DISENGAGE(),
//                    flywheels.ON(),
//
//                    drive.actionBuilder(startPose)                              //drive to shooting position from START
//                            .strafeToSplineHeading(shootVect,shootAngle)
//                            .build(),
//
//                    shoot0,
//                    shoot1,
//                    shoot2,
//
//                    flywheels.OFF(),
//
//                    collectRow3,
//
//                    flywheels.ON(),
//
//                    shoot2,
//                    shoot1,
//                    shoot0,
//
//                    flywheels.OFF(),
//
//                    collectRow2,
//
//                    flywheels.ON(),
//
//                    shoot2,
//                    shoot1,
//                    shoot0,
//
//                    flywheels.OFF(),
//
//                    collectRow1,
//
//                    flywheels.ON(),
//
//                    shoot2,
//                    shoot1,
//                    shoot0,
//
//                    drive.actionBuilder(shootPose)
//                            .strafeTo(new Vector2d(-30,40))
//                            .build()
//
//
//
//
//            )
//
//            );






















    }




}
