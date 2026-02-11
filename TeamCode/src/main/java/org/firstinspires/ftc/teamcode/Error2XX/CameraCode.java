package org.firstinspires.ftc.teamcode.Error2XX;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@TeleOp(name = "AprilTag Pose + Distance", group = "zzz")
public class CameraCode extends LinearOpMode {

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    @Override
    public void runOpMode() throws InterruptedException {

        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagID(true)
                .setDrawTagOutline(true)

                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "cam"))
                .setCameraResolution(new Size(640, 480))
                .addProcessor(aprilTag)
                .build();

        waitForStart();

        while (opModeIsActive() && !isStopRequested()) {
            List<AprilTagDetection> detections = aprilTag.getDetections();

            if (!detections.isEmpty()) {
                AprilTagDetection tag = detections.get(0);

                if (tag.id == 21 || tag.id == 22 || tag.id == 23 || tag.id == 24 || tag.id == 20) {
                    telemetry.addData("Tag Detected", "ID: " + tag.id);
                    telemetry.addData("Distance (m)", (tag.ftcPose.range));
//                    telemetry.addData("X (m)", String.format("%.2f", tag.ftcPose.x));
//                    telemetry.addData("Y (m)", String.format("%.2f", tag.ftcPose.y));
//                    telemetry.addData("Z (m)", String.format("%.2f", tag.ftcPose.z));
//                    telemetry.addData("Yaw (deg)", String.format("%.1f", tag.ftcPose.yaw));
//                    telemetry.addData("Pitch (deg)", String.format("%.1f", tag.ftcPose.pitch));
//                    telemetry.addData("Roll (deg)", String.format("%.1f", tag.ftcPose.roll));
                } else {
                    telemetry.addLine("AprilTag detected, but not ID 21–23.");
                }
            } else {
                telemetry.addLine("No AprilTag detected.");
            }

            telemetry.update();
            sleep(20);
        }
    }
}