package org.firstinspires.ftc.teamcode.Error2XX.subSystems;

import androidx.annotation.NonNull;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Circle {
    private final DcMotorEx motor;
    private final DigitalChannel magneticSensor;

    // --- CONFIGURATION ---
    private final int TICKS_PER_REV = 288;
    private final int TICKS_PER_SLOT = 72;

    // NEON RED: Fine-tune this if "Zero" isn't perfectly on the flywheels
    private final int MAGNETIC_OFFSET_TICKS = 0;
    private final int INTAKE_OFFSET_SLOTS = 2;

    public Circle(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "circle");
        magneticSensor = hardwareMap.get(DigitalChannel.class, "Magnetic");
        magneticSensor.setMode(DigitalChannel.Mode.INPUT);

        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    // --- CALIBRATION ACTION ---
    public class CalibrateAction implements Action {
        private double startTime = -1;
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (startTime < 0) startTime = System.currentTimeMillis();
            boolean detected = !magneticSensor.getState();

            if (System.currentTimeMillis() - startTime > 5000) {
                motor.setPower(0);
                return false;
            }

            if (!detected) {
                motor.setPower(0.3);
                return true;
            } else {
                motor.setPower(0);
                motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                return false;
            }
        }
    }

    // --- MOVE ACTION ---
    public class MoveSlotToHardware implements Action {
        private final int targetTickGoal;

        public MoveSlotToHardware(int slot, int hardwareOffset) {
            int effectiveSlot = (slot + hardwareOffset) % 4;
            this.targetTickGoal = (effectiveSlot * TICKS_PER_SLOT) + MAGNETIC_OFFSET_TICKS;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            int currentPos = motor.getCurrentPosition();
            int error = (targetTickGoal - (currentPos % TICKS_PER_REV) + TICKS_PER_REV) % TICKS_PER_REV;

            if (error > TICKS_PER_REV / 2) error -= TICKS_PER_REV;

            if (Math.abs(error) < 5) {
                motor.setPower(0);
                return false;
            }

            double power = error * 0.018;
            power = Math.max(-0.4, Math.min(0.4, power));
            motor.setPower(power);
            return true;
        }
    }

    // --- NAVIGATIONAL ACTIONS (CALL THESE IN AUTO) ---

    public Action calibrate() { return new CalibrateAction(); }

    // Flywheel Side
    public Action ZERO()  { return new MoveSlotToHardware(0, 0); }
    public Action ONE()   { return new MoveSlotToHardware(1, 0); }
    public Action TWO()   { return new MoveSlotToHardware(2, 0); }
    public Action THREE() { return new MoveSlotToHardware(3, 0); }

    // Intake Side
    public Action INTAKE_ZERO()  { return new MoveSlotToHardware(0, INTAKE_OFFSET_SLOTS); }
    public Action INTAKE_ONE()   { return new MoveSlotToHardware(1, INTAKE_OFFSET_SLOTS); }
    public Action INTAKE_TWO()   { return new MoveSlotToHardware(2, INTAKE_OFFSET_SLOTS); }
    public Action INTAKE_THREE() { return new MoveSlotToHardware(3, INTAKE_OFFSET_SLOTS); }
}