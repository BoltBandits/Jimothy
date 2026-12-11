package org.firstinspires.ftc.teamcode.students;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RedTeleOp;

/** Reusable closed-loop shooter and windmill controller for autonomous OpModes. */
public class ShooterSystem {
    private static final double PID_P = 40.0;
    private static final double PID_F = 12.5;
    private static final double WINDMILL_FEED_POWER = -0.20;
    private static final double SPINUP_TIMEOUT_SECONDS = 3.0;
    private static final double CLOSE_DISTANCE_INCHES = 30.0;
    private static final double MID_DISTANCE_INCHES = 34.0;
    private static final double LONG_DISTANCE_INCHES = 40.0;
    private static final double FAR_DISTANCE_INCHES = 120.0;
    private static final double CLOSE_SHOOTER_RPM = 29.0;
    private static final double MID_SHOOTER_RPM = 31.5;
    private static final double LONG_SHOOTER_RPM = 33.0;
    private static final double FAR_SHOOTER_RPM = 34.2;

    private final DcMotorEx shooter;
    private final CRServo windmill;
    private final double maxTicksPerSecond;

    public ShooterSystem(HardwareMap hardwareMap) {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter_motor");
        windmill = hardwareMap.get(CRServo.class, "windmill_servo");

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(PID_P, 0.0, 0.0, PID_F)
        );

        windmill.setDirection(DcMotorSimple.Direction.REVERSE);
        windmill.setPower(0.0);
        shooter.setVelocity(0.0);

        maxTicksPerSecond = shooter.getMotorType().getMaxRPM()
                * shooter.getMotorType().getTicksPerRev() / 60.0;
    }

    public boolean shoot(LinearOpMode opMode, double speedFraction,
                         double readyFraction, double shootSeconds) {
        return shoot(opMode, speedFraction, readyFraction, readyFraction, shootSeconds);
    }

    public boolean shoot(LinearOpMode opMode, double speedFraction,
                         double readyFraction, double pauseFraction, double shootSeconds) {
        double targetVelocity = speedFraction * maxTicksPerSecond;
        return shootAtVelocity(opMode, targetVelocity, readyFraction, pauseFraction, shootSeconds);
    }

    /** Shoots using Red TeleOp's AprilTag-distance-to-RPM calibration. */
    public boolean shootForRange(LinearOpMode opMode, double rangeInches,
                                 double readyFraction, double pauseFraction, double shootSeconds) {
        double targetRpm = shooterRpmForRange(rangeInches) * RedTeleOp.SHOOTER_SPEED_SCALE;
        double targetVelocity = targetRpm * shooter.getMotorType().getTicksPerRev() / 60.0;
        return shootAtVelocity(opMode, targetVelocity, readyFraction, pauseFraction, shootSeconds);
    }

    private boolean shootAtVelocity(LinearOpMode opMode, double targetVelocity,
                                    double readyFraction, double pauseFraction, double shootSeconds) {
        double readyVelocity = readyFraction * targetVelocity;
        double pauseVelocity = pauseFraction * targetVelocity;
        shooter.setVelocity(targetVelocity);

        ElapsedTime spinupTimer = new ElapsedTime();
        while (opMode.opModeIsActive()
                && spinupTimer.seconds() < SPINUP_TIMEOUT_SECONDS) {
            double actualVelocity = Math.abs(shooter.getVelocity());
            if (actualVelocity >= readyVelocity) {
                break;
            }

            opMode.telemetry.addData("Shooter", "%.0f / %.0f ticks/s",
                    actualVelocity, targetVelocity);
            opMode.telemetry.addLine("Waiting for shooter speed");
            opMode.telemetry.update();
            opMode.idle();
        }

        if (!opMode.opModeIsActive()
                || Math.abs(shooter.getVelocity()) < readyVelocity) {
            stop();
            return false;
        }

        ElapsedTime shootTimer = new ElapsedTime();
        boolean readyToFeed = true;
        while (opMode.opModeIsActive() && shootTimer.seconds() < shootSeconds) {
            shooter.setVelocity(targetVelocity);
            double actualVelocity = Math.abs(shooter.getVelocity());
            readyToFeed = actualVelocity >= (readyToFeed ? pauseVelocity : readyVelocity);
            windmill.setPower(readyToFeed ? WINDMILL_FEED_POWER : 0.0);
            opMode.idle();
        }

        stop();
        return true;
    }

    private double shooterRpmForRange(double rangeInches) {
        if (rangeInches <= MID_DISTANCE_INCHES) {
            return interpolate(rangeInches, CLOSE_DISTANCE_INCHES, MID_DISTANCE_INCHES,
                    CLOSE_SHOOTER_RPM, MID_SHOOTER_RPM);
        }
        if (rangeInches <= LONG_DISTANCE_INCHES) {
            return interpolate(rangeInches, MID_DISTANCE_INCHES, LONG_DISTANCE_INCHES,
                    MID_SHOOTER_RPM, LONG_SHOOTER_RPM);
        }
        return interpolate(rangeInches, LONG_DISTANCE_INCHES, FAR_DISTANCE_INCHES,
                LONG_SHOOTER_RPM, FAR_SHOOTER_RPM);
    }

    private double interpolate(double value, double lowInput, double highInput,
                               double lowOutput, double highOutput) {
        double ratio = Range.clip((value - lowInput) / (highInput - lowInput), 0.0, 1.0);
        return lowOutput + ratio * (highOutput - lowOutput);
    }

    public void stop() {
        windmill.setPower(0.0);
        shooter.setVelocity(0.0);
    }
}
