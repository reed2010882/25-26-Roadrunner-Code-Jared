package org.firstinspires.ftc.teamcode.Error2XX.subSystems;

import androidx.annotation.NonNull;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Circle {
    private final DcMotorEx motor;

    // --- CONFIGURATION ---
    private final int TICKS_PER_REV = 288;
    private final int TICKS_PER_SLOT = 72;

    // Adjust this: How many slots away is the intake from the shooter?
    private final int INTAKE_OFFSET_SLOTS = 2;

    public Circle(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "circle");
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public class MoveSlotToHardware implements Action {
        private final int targetTickGoal;

        public MoveSlotToHardware(int slot, int hardwareOffset) {
            // Apply the offset logic
            int effectiveSlot = (slot + hardwareOffset) % 4;
            this.targetTickGoal = effectiveSlot * TICKS_PER_SLOT;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            int currentPos = motor.getCurrentPosition();

            // Shortest path math
            int error = (targetTickGoal - (currentPos % TICKS_PER_REV) + TICKS_PER_REV) % TICKS_PER_REV;
            if (error > TICKS_PER_REV / 2) {
                error -= TICKS_PER_REV;
            }

            if (Math.abs(error) < 5) {
                motor.setPower(0);
                return false;
            }

            // Smooth P-loop to prevent overshooting
            double power = error * 0.015;
            power = Math.max(-0.35, Math.min(0.35, power));

            motor.setPower(power);
            return true;
        }
    }

    // --- OLD METHODS (Default to Flywheel/Shooter Side) ---
    // These match your existing Auto code so nothing breaks!
    public Action ZERO()  { return new MoveSlotToHardware(0, 0); }
    public Action ONE()   { return new MoveSlotToHardware(1, 0); }
    public Action TWO()   { return new MoveSlotToHardware(2, 0); }
    public Action THREE() { return new MoveSlotToHardware(3, 0); }

    // --- NEW METHODS (Intake Side) ---
    // Use these when you want to specifically align for the intake
    public Action INTAKE_ZERO()  { return new MoveSlotToHardware(0, INTAKE_OFFSET_SLOTS); }
    public Action INTAKE_ONE()   { return new MoveSlotToHardware(1, INTAKE_OFFSET_SLOTS); }
    public Action INTAKE_TWO()   { return new MoveSlotToHardware(2, INTAKE_OFFSET_SLOTS); }
    public Action INTAKE_THREE() { return new MoveSlotToHardware(3, INTAKE_OFFSET_SLOTS); }
}