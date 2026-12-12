package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Red 4 - Just Park Left Side", group = "1 Red")
public class JimothyJustParkLeftSide extends LinearOpMode {
    private static final double CENTER_TICKS_PER_INCH = 510.30;
    private static final double LEFT_TICKS_PER_INCH = 509.66;
    private static final double STRAFE_POWER = 0.30;
    private static final double BACKWARD_POWER = -0.50;

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    @Override
    public void runOpMode() {
        frontLeft = hardwareMap.get(DcMotor.class, RobotHookups.Names.FRONT_LEFT);
        frontRight = hardwareMap.get(DcMotor.class, RobotHookups.Names.FRONT_RIGHT);
        backLeft = hardwareMap.get(DcMotor.class, RobotHookups.Names.BACK_LEFT);
        backRight = hardwareMap.get(DcMotor.class, RobotHookups.Names.BACK_RIGHT);
        DcMotor centerPod = hardwareMap.get(DcMotor.class, "odo_center");
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotor motor : new DcMotor[] {frontLeft, frontRight, backLeft, backRight}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setPower(0.0);
        }

        String side = parksOnRight() ? "right" : "left";
        telemetry.addData("Route", "1 inch %s, then 8 inches backward", side);
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) return;

        double rightPower = parksOnRight() ? STRAFE_POWER : -STRAFE_POWER;
        boolean strafed = driveSegment("Strafe " + side, centerPod, CENTER_TICKS_PER_INCH,
                1.0, 0.0, rightPower, 2.0);
        boolean parked = strafed && driveSegment("Drive backward", frontLeft, LEFT_TICKS_PER_INCH,
                8.0, BACKWARD_POWER, 0.0, 12.0);
        while (opModeIsActive()) {
            telemetry.addData("Step", parked ? "PARKED" : strafed ? "BACKWARD MOVE TIMED OUT"
                    : "SIDESTEP TIMED OUT");
            telemetry.update();
            idle();
        }
    }

    protected boolean parksOnRight() {
        return false;
    }

    private boolean driveSegment(String step, DcMotor encoder, double ticksPerInch,
                                 double inches, double forward, double right, double timeoutSeconds) {
        int startTicks = encoder.getCurrentPosition();
        int targetTicks = (int) Math.round(inches * ticksPerInch);
        ElapsedTime timer = new ElapsedTime();
        try {
            setDrivePower(forward, right);
            while (opModeIsActive() && timer.seconds() < timeoutSeconds) {
                int traveledTicks = Math.abs(encoder.getCurrentPosition() - startTicks);
                if (traveledTicks >= targetTicks) return true;
                telemetry.addData("Step", step);
                telemetry.addData("Distance", "%.2f / %.2f inches", traveledTicks / ticksPerInch, inches);
                telemetry.update();
                idle();
            }
            return false;
        } finally {
            setDrivePower(0.0, 0.0);
        }
    }

    private void setDrivePower(double forward, double right) {
        frontLeft.setPower(forward + right);
        frontRight.setPower(forward - right);
        backLeft.setPower(forward - right);
        backRight.setPower(forward + right);
    }
}
