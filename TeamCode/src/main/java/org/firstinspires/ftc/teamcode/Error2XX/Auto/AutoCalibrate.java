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

@Autonomous(name = "AutoCalibrate", group = "A")
public class AutoCalibrate extends LinearOpMode{


    public void runOpMode(){

        Pose2d startPose = new Pose2d(
                0,
                (0),
                Math.toRadians(0)   // 270° reflected → 270°
        );

        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);


        telemetry.addData(">", "Ready. Press Play.");
        telemetry.update();
        waitForStart();
//TODO --------------------------------------------------------------------------------------------------------------------------------Auto starts here


        if (isStopRequested()) return;


        Actions.runBlocking(
                drive.actionBuilder(startPose)
                        .strafeToSplineHeading(new Vector2d(-24,24),Math.toRadians(180))
                        .strafeTo(new Vector2d(24,24))
                        .strafeTo(new Vector2d(24,-24))
                        .strafeTo(new Vector2d(-24,-24))
                        .strafeTo(new Vector2d(0,0))
                        .build());





























    }




}
