package org.firstinspires.ftc.teamcode.Error2XX.Jared;

import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.Error2XX.subSystems.Circle;

@TeleOp(name = "Circle Test", group = "Test")
public class CircleTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize the subsystem
        Circle circle = new Circle(hardwareMap);

        telemetry.addLine("Press CROSS (A) to Calibrate Magnet");
        telemetry.addLine("Press TRIANGLE (Y) for Flywheel Pos 0");
        telemetry.addLine("Press SQUARE (X) for Intake Pos 0");
        telemetry.update();

        waitForStart();

        while (opModeIsActive() && !isStopRequested()) {

            // 1. Test Calibration
            if (gamepad1.a) {
                telemetry.addLine("Calibrating...");
                telemetry.update();
                Actions.runBlocking(circle.calibrate());
            }

            // 2. Test Flywheel Alignment (ZERO)
            if (gamepad1.y) {
                telemetry.addLine("Moving Slot 0 to Flywheels");
                telemetry.update();
                Actions.runBlocking(circle.ZERO());
            }

            // 3. Test Intake Alignment (INTAKE_ZERO)
            if (gamepad1.x) {
                telemetry.addLine("Moving Slot 0 to Intake");
                telemetry.update();
                Actions.runBlocking(circle.INTAKE_ZERO());
            }

            // 4. Manual bump (incase you need to nudge it)
            if (gamepad1.dpad_right) {
                // This is just to see if the motor is responsive
                telemetry.addLine("Manual Check...");
                telemetry.update();
                Actions.runBlocking(circle.ONE());
            }

            telemetry.update();
        }
    }
}