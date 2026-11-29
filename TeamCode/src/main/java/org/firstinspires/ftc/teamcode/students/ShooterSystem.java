package org.firstinspires.ftc.teamcode.students;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

/** Reusable closed-loop shooter and windmill controller for autonomous OpModes. */
public class ShooterSystem {
    private static final double PID_P = 40.0;
    private static final double PID_F = 12.5;
    private static final double WINDMILL_FEED_POWER = -0.20;
    private static final double SPINUP_TIMEOUT_SECONDS = 3.0;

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
        double targetVelocity = speedFraction * maxTicksPerSecond;
        double readyVelocity = readyFraction * targetVelocity;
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
        while (opMode.opModeIsActive() && shootTimer.seconds() < shootSeconds) {
            shooter.setVelocity(targetVelocity);
            boolean readyToFeed = Math.abs(shooter.getVelocity()) >= readyVelocity;
            windmill.setPower(readyToFeed ? WINDMILL_FEED_POWER : 0.0);
            opMode.idle();
        }

        stop();
        return true;
    }

    public void stop() {
        windmill.setPower(0.0);
        shooter.setVelocity(0.0);
    }
}
