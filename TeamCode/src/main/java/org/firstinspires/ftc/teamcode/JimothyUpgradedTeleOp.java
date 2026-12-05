package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

/**
 * Big J driver controls under the existing Driver Station OpMode name.
 */
@TeleOp(name = "Jimothy Upgraded TeleOp", group = "Jimothy")
public class JimothyUpgradedTeleOp extends BioBuzzStarterbotTeleopV6 {
    public static final double NORMAL_SHOOTER_FRACTION = 0.47;
    static final double SHOOTER_FEEDFORWARD_GAIN = 14.0;
    private static final double SHOOTER_LOG_INTERVAL_SECONDS = 0.025;
    private static final double SHOOTER_LOG_RECOVERY_SECONDS = 0.5;
    private double lastGateOpenTime;
    private double lastShooterLogTime;
    static final double GATE_OPEN_POSITION = 0.65;
    static final double GATE_CLOSED_POSITION = 0.85;
    private static final double GATE_PULSE_SECONDS = 0.25;
    private static final double MIN_GATE_CLOSED_SECONDS = 0.65;
    private static final double SHOOTER_READY_FRACTION = 0.98;
    private static final double SHOOTER_READY_SECONDS = 0.05;
    private static final String FLOWER_SERVO_NAME = "expansion_servo_0";
    private static final double SERVO_Y_POSITION = 0.24;
    private static final double SERVO_X_POSITION = 0.83;
    private static final double INTAKE_TOGGLE_THRESHOLD = 0.10;
    private static final double TURRET_DEADZONE = 0.15;
    private static final double TURRET_MAX_POWER = 0.35;

    private Servo leftGate;
    private Servo flowerServo;
    private CRServo turret;
    private boolean lastFlowerDown;
    private boolean lastFlowerUp;
    private String flowerCommand;
    private boolean gateOpen;
    private boolean lastFlowerLeft;
    private boolean lastFlowerRight;
    private double gateChangedAt;
    private double shooterReadySince;
    private boolean shooterEnabled;
    private boolean intakeEnabled;
    private boolean lastShooterToggle;
    private boolean lastIntakeToggle;

    @Override
    public void init() {
        super.init();
        if (launcher != null) {
            launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        }
        leftGate = hardwareMap.tryGet(Servo.class, "left_gate_servo");
        flowerServo = hardwareMap.tryGet(Servo.class, FLOWER_SERVO_NAME);
        turret = hardwareMap.tryGet(CRServo.class, RobotHookups.Names.TURRET);
        if (turret != null) {
            turret.setPower(0.0);
        }
        lastFlowerLeft = gamepad2.dpad_left;
        lastFlowerRight = gamepad2.dpad_right;
        if (leftGate != null) {
            leftGate.setDirection(Servo.Direction.REVERSE);
            setGatePosition(false);
        }
        gateOpen = false;
    }

    @Override
    public void init_loop() {
        boolean leftPressed = gamepad2.dpad_left && !lastFlowerLeft;
        boolean rightPressed = gamepad2.dpad_right && !lastFlowerRight;
        lastFlowerLeft = gamepad2.dpad_left;
        lastFlowerRight = gamepad2.dpad_right;
        if (flowerServo != null && leftPressed != rightPressed && !(lastFlowerLeft && lastFlowerRight)) {
            double position = flowerServo.getPosition();
            if (Double.isNaN(position)) {
                position = SERVO_X_POSITION;
            }
            flowerServo.setPosition(Range.clip(position + (rightPressed ? 0.01 : -0.01), 0.0, 1.0));
        }
        telemetry.addData("Flower arm target", servoPositionLabel(flowerServo));
        telemetry.addLine("Gamepad 2 D-pad Left/Right adjusts the flower arm position by 0.01.");
        telemetry.update();
    }

    @Override
    protected double launcherFeedforwardGain() {
        return SHOOTER_FEEDFORWARD_GAIN;
    }

    private String servoPositionLabel(Servo servo) {
        if (servo == null) {
            return "missing";
        }
        double position = servo.getPosition();
        return Double.isNaN(position) ? "unknown" : String.format(java.util.Locale.US, "%.2f", position);
    }

    @Override
    public void start() {
        super.start();
        lastGateOpenTime = Double.NEGATIVE_INFINITY;
        lastShooterLogTime = Double.NEGATIVE_INFINITY;
        gateChangedAt = Double.NEGATIVE_INFINITY;
        shooterReadySince = Double.NaN;
        lastFlowerDown = gamepad2.x;
        lastFlowerUp = gamepad2.y;
        flowerCommand = "Waiting for X or Y";
        shooterEnabled = true;
        intakeEnabled = true;
        lastShooterToggle = gamepad2.right_bumper;
        lastIntakeToggle = gamepad2.right_trigger > INTAKE_TOGGLE_THRESHOLD;
    }

    @Override
    public void loop() {
        boolean shooterToggle = gamepad2.right_bumper;
        boolean intakeToggle = gamepad2.right_trigger > INTAKE_TOGGLE_THRESHOLD;
        if (shooterToggle && !lastShooterToggle) {
            shooterEnabled = !shooterEnabled;
        }
        if (intakeToggle && !lastIntakeToggle) {
            intakeEnabled = !intakeEnabled;
        }
        lastShooterToggle = shooterToggle;
        lastIntakeToggle = intakeToggle;

        super.loop();
        updateTurret();
        boolean flowerDown = gamepad2.x;
        boolean flowerUp = gamepad2.y;
        if (flowerServo != null && flowerDown != flowerUp
                && ((flowerDown && !lastFlowerDown) || (flowerUp && !lastFlowerUp))) {
            flowerServo.setPosition(flowerUp ? SERVO_Y_POSITION : SERVO_X_POSITION);
            flowerCommand = flowerUp ? "Y up (0.24)" : "X down (0.83)";
        }
        lastFlowerDown = flowerDown;
        lastFlowerUp = flowerUp;
        telemetry.addData("Flower arm target", servoPositionLabel(flowerServo));
        telemetry.addData("Flower arm last command", flowerCommand);
        boolean gateRequested = gamepad2.dpad_up;
        boolean gateChanged = updateShootingGate(gateRequested);
        logShooterSpeed(gateChanged);
        telemetry.addData("Gate target", servoPositionLabel(leftGate));
        telemetry.addData("Gate input (gamepad 2 D-pad Up)", gateRequested);
        telemetry.addData("Shooter forward", shouldRunLauncher() ? "On" : "Off");
        telemetry.addData("Intake forward", requestedIntakePower() > 0 ? "On" : "Off");
        telemetry.update();
    }

    private boolean updateShootingGate(boolean requested) {
        if (leftGate == null) {
            return false;
        }

        double now = getRuntime();
        boolean enabled = requested && launcher != null && shouldRunLauncher();
        boolean nextOpen;
        if (gateOpen) {
            nextOpen = enabled && now - gateChangedAt < GATE_PULSE_SECONDS;
        } else {
            boolean atSpeed = enabled && launcher.getVelocity() >= launcherTargetVelocity * SHOOTER_READY_FRACTION;
            if (!atSpeed) {
                shooterReadySince = Double.NaN;
            } else if (Double.isNaN(shooterReadySince)) {
                shooterReadySince = now;
            }
            nextOpen = now - gateChangedAt >= MIN_GATE_CLOSED_SECONDS
                    && now - shooterReadySince >= SHOOTER_READY_SECONDS;
        }
        if (nextOpen == gateOpen) {
            return false;
        }
        gateOpen = nextOpen;
        gateChangedAt = now;
        shooterReadySince = Double.NaN;
        setGatePosition(gateOpen);
        return true;
    }

    private void logShooterSpeed(boolean gateChanged) {
        double now = getRuntime();
        if (gateOpen) {
            lastGateOpenTime = now;
        }
        if (launcher == null || (!gateChanged && (now - lastGateOpenTime > SHOOTER_LOG_RECOVERY_SECONDS
                || now - lastShooterLogTime < SHOOTER_LOG_INTERVAL_SECONDS))) {
            return;
        }
        lastShooterLogTime = now;
        double actual = launcher.getVelocity();
        double target = shouldRunLauncher() ? launcherTargetVelocity : 0.0;
        double rpmPerTickPerSecond = 60.0 / launcher.getMotorType().getTicksPerRev();
        RobotLog.ii("BigJShooter",
                "time_s=%.3f gate_open=%b actual_ticks_s=%.0f target_ticks_s=%.0f actual_motor_rpm=%.0f target_motor_rpm=%.0f",
                now, gateOpen, actual, target, actual * rpmPerTickPerSecond, target * rpmPerTickPerSecond);
    }

    private void updateTurret() {
        if (turret == null) {
            telemetry.addLine("Turret: configure Expansion Hub servo port 4 as Continuous Rotation Servo named turret.");
            return;
        }

        double stick = gamepad2.right_stick_x;
        double magnitude = Math.max(0.0, Math.abs(stick) - TURRET_DEADZONE);
        double power = Math.copySign(magnitude * TURRET_MAX_POWER / (1.0 - TURRET_DEADZONE), stick);
        turret.setPower(power);
        telemetry.addData("Turret power", "%+.2f", power);
    }

    @Override
    public void stop() {
        if (turret != null) {
            turret.setPower(0.0);
        }
        if (gateOpen) {
            setGatePosition(false);
        }
        super.stop();
    }

    private void setGatePosition(boolean open) {
        double position = open ? GATE_OPEN_POSITION : GATE_CLOSED_POSITION;
        leftGate.setPosition(position);
    }

    @Override
    protected double normalShooterFraction() {
        return NORMAL_SHOOTER_FRACTION;
    }

    @Override
    protected void updateTurbo() {
        launcherTargetVelocity = launcherNormalVelocity;
    }

    @Override
    protected String shooterSettingLabel() {
        return "NORMAL";
    }

    @Override
    protected double launcherEjectVelocity() {
        return 0.0;
    }

    @Override
    protected double leftBumperWindmillPower() {
        return 0.0;
    }

    @Override
    protected double leftTriggerWindmillPower(double trigger) {
        return 0.0;
    }

    @Override
    protected boolean shouldRunLauncher() {
        return shooterEnabled && !gamepad2.left_bumper;
    }

    @Override
    protected boolean allowShootingFeed() {
        return shouldRunLauncher();
    }

    @Override
    protected double requestedIntakePower() {
        if (!intakeEnabled || gamepad2.left_trigger > INTAKE_TOGGLE_THRESHOLD) {
            return 0.0;
        }
        return 1.0;
    }

    @Override
    protected String shooterSettingsDescription() {
        return String.format(java.util.Locale.US, "Shooter starts on at %.0f%%, RB toggles, LB stops",
                NORMAL_SHOOTER_FRACTION * 100);
    }

    @Override
    protected String controlsDescription() {
        return "Gamepad 2: RB/RT toggle shooter/intake, LB/LT stop, hold D-pad Up for paced shots, "
                + "X/Y flower, right stick turret";
    }
}
