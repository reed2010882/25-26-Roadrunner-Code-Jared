package org.firstinspires.ftc.teamcode.Error2XX;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

public class Subsystems {
    private ServoImplEx servo;
    private Servo shooter;
    private DcMotorEx L;
    private DcMotorEx R;
    private DcMotor intake;
    private Servo lbrake;
    private Servo rbrake;

    public Subsystems(HardwareMap hardwareMap) {
        // Initialize each device by its configured name
        servo = hardwareMap.get(ServoImplEx.class, "circle");
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));

        shooter = hardwareMap.get(Servo.class, "shooter");

        L = hardwareMap.get(DcMotorEx.class, "L");
        R = hardwareMap.get(DcMotorEx.class, "R");

        intake = hardwareMap.get(DcMotor.class, "intake");

        lbrake = hardwareMap.get(Servo.class, "lbrake");
        rbrake = hardwareMap.get(Servo.class, "rbrake");



        L.setDirection(DcMotorSimple.Direction.REVERSE);

        L.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        R.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        // Set PIDF coefficients (tune as needed)
        L.setVelocityPIDFCoefficients(160.0, 0.1, .5, 12);
        R.setVelocityPIDFCoefficients(160.0, 0.1, .5, 12);
    }

    public Action spinLongFlywheels(){
        return new InstantAction(()-> {
            L.setVelocity(1080);                 //980 for close
            R.setVelocity(1080);
        });
    }
    public Action spinFlywheels(){
        return new InstantAction(()-> {
            L.setVelocity(980);                 //980 for close
            R.setVelocity(980);
        });
    }
    public Action stopFlywheels(){
        return new InstantAction(()-> {
            L.setVelocity(0);                 //980 for close
            R.setVelocity(0);
        });
    }
    public Action runIntake(){
        return new InstantAction(()-> {
            intake.setPower(.8);
        });
    }


    public Action stopIntake(){
        return new InstantAction(()-> {
            intake.setPower(0);
        });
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

    public Action up(){
        return new InstantAction(()-> {
            shooter.setPosition(1);
        });
    }


    public Action down(){
        return new InstantAction(()-> {
            shooter.setPosition(0);
        });
    }

    public SequentialAction shootBall(int pos1, int pos2, int pos3) {
        return new SequentialAction(
                new InstantAction(() -> servo.setPosition(position(pos1))),
                new SleepAction(0.7),
                new InstantAction(() -> shooter.setPosition(1)),
                new SleepAction(0.37),
                new InstantAction(() -> shooter.setPosition(0)),
                new SleepAction(0.25),

                new InstantAction(() -> servo.setPosition(position(pos2))),
                new SleepAction(0.7),
                new InstantAction(() -> shooter.setPosition(1)),
                new SleepAction(0.37),
                new InstantAction(() -> shooter.setPosition(0)),
                new SleepAction(0.25),

                new InstantAction(() -> servo.setPosition(position(pos3))),
                new SleepAction(0.7),
                new InstantAction(() -> shooter.setPosition(1)),
                new SleepAction(0.37),
                new InstantAction(() -> shooter.setPosition(0)),
                new SleepAction(0.25)
        );
    }







    public Action raiseLock(){
        return new InstantAction(()-> {
            lbrake.setPosition(.25);
            rbrake.setPosition(.75);
        });
    }
    public Action lowerLock(){
        return new InstantAction(()-> {
            lbrake.setPosition(1);
            rbrake.setPosition(0);
        });
    }






    public Action zero(){
        return new InstantAction(()-> {
            servo.setPosition(0.03);

        });
    }
    public Action one(){
        return new InstantAction(()-> {
            servo.setPosition(0.33);

        });
    }
    public Action two(){
        return new InstantAction(()-> {
            servo.setPosition(0.63);

        });
    }
    public Action three(){
        return new InstantAction(()-> {
            servo.setPosition(0.93);

        });
    }

    public void Zero(){
            servo.setPosition(0.03);


    }
    public void One(){
            servo.setPosition(0.33);

    }
    public void Two(){
            servo.setPosition(0.63);

    }
    public void Three(){
            servo.setPosition(0.93);

    }



























}