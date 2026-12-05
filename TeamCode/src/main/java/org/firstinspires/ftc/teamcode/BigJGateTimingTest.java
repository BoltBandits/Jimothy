package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;

@TeleOp(name = "Big J Gate Timing Test", group = "Big J Tests")
public class BigJGateTimingTest extends OpMode {
    private static final int CYCLE_COUNT = 5;
    private static final double POSITION_SECONDS = 0.15;
    private static final double SPINUP_TIMEOUT_SECONDS = 3.0;
    private Servo gate;
    private DcMotor intake;
    private DcMotorEx shooter;
    private double targetVelocity;
    private boolean spinningUp;
    private double spinupStartedAt;
    private boolean lastUp;
    private boolean gateOpen;
    private int cyclesRemaining;
    private double positionCommandedAt;

    @Override
    public void init() {
        gate = hardwareMap.tryGet(Servo.class, "left_gate_servo");
        intake = hardwareMap.tryGet(DcMotor.class, "intake_motor");
        shooter = hardwareMap.tryGet(DcMotorEx.class, RobotHookups.Names.SHOOTER);
        if (gate == null || intake == null || shooter == null) {
            telemetry.addLine("Configure left_gate_servo, intake_motor and shooter_motor.");
            return;
        }
        intake.setPower(0.0);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setPower(0.0);
        shooter.setDirection(DcMotor.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(40.0, 0.0, 0.0, JimothyUpgradedTeleOp.SHOOTER_FEEDFORWARD_GAIN));
        targetVelocity = JimothyUpgradedTeleOp.NORMAL_SHOOTER_FRACTION
                * shooter.getMotorType().getMaxRPM() * shooter.getMotorType().getTicksPerRev() / 60.0;
        gate.setDirection(Servo.Direction.REVERSE);
        commandGate(false);
        telemetry.addLine("After START, tap Gamepad 2 D-pad Up for five cycles.");
    }

    @Override
    public void start() {
        lastUp = gamepad2.dpad_up;
    }

    @Override
    public void loop() {
        if (gate == null || intake == null || shooter == null) {
            return;
        }
        boolean up = gamepad2.dpad_up;
        if (spinningUp) {
            if (shooter.getVelocity() >= 0.98 * targetVelocity) {
                spinningUp = false;
                cyclesRemaining = CYCLE_COUNT;
                intake.setPower(1.0);
                commandGate(true);
            } else if (getRuntime() - spinupStartedAt >= SPINUP_TIMEOUT_SECONDS) {
                spinningUp = false;
                shooter.setVelocity(0.0);
                RobotLog.ww("BigJGateTiming", "Shooter did not reach speed within three seconds");
            }
        } else if (cyclesRemaining > 0) {
            if (getRuntime() - positionCommandedAt >= POSITION_SECONDS) {
                if (gateOpen) {
                    commandGate(false);
                    cyclesRemaining--;
                    if (cyclesRemaining == 0) {
                        intake.setPower(0.0);
                        shooter.setVelocity(0.0);
                    }
                } else {
                    commandGate(true);
                }
            }
        } else if (up && !lastUp && getRuntime() - positionCommandedAt >= POSITION_SECONDS) {
            spinupStartedAt = getRuntime();
            spinningUp = true;
            shooter.setVelocity(targetVelocity);
        }
        lastUp = up;
        telemetry.addData("Gate command", gateOpen ? "Open" : "Closed");
        telemetry.addData("Cycles remaining", cyclesRemaining);
        telemetry.addData("Shooter", "%.0f / %.0f ticks/s", shooter.getVelocity(), targetVelocity);
        telemetry.addLine("Tap Gamepad 2 D-pad Up for five cycles.");
    }

    @Override
    public void stop() {
        if (gate != null && gateOpen) {
            commandGate(false);
        }
        if (intake != null) intake.setPower(0.0);
        if (shooter != null) shooter.setPower(0.0);
    }

    private void commandGate(boolean open) {
        gate.setPosition(open ? JimothyUpgradedTeleOp.GATE_OPEN_POSITION
                : JimothyUpgradedTeleOp.GATE_CLOSED_POSITION);
        gateOpen = open;
        positionCommandedAt = getRuntime();
        RobotLog.ii("BigJGateTiming", "time_ms=%.1f command=%s", positionCommandedAt * 1000.0,
                open ? "open" : "closed");
    }
}
