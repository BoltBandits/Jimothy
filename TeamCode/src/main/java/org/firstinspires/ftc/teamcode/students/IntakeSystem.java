package org.firstinspires.ftc.teamcode.students;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ElapsedTime;

/** Reusable controller for the intake motor. */
public class IntakeSystem {
    private final DcMotor intake;

    public IntakeSystem(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, "intake_motor");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stopIntake();
    }
    public boolean runIntake(LinearOpMode opMode, double power, double seconds) {
        intake.setPower(Range.clip(power, -1.0, 1.0));

        ElapsedTime timer = new ElapsedTime();
        while (opMode.opModeIsActive() && timer.seconds() < seconds) {
            opMode.idle();
        }

        stopIntake();
        return opMode.opModeIsActive();
    }
    public void startIntake(double power){
        intake.setPower(Range.clip(power, -1.0, 1.0));
    }

    public void stopIntake() {
        intake.setPower(0.0);
    }
}
