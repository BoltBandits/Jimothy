package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Big J driver controls under the existing Driver Station OpMode name.
 */
@TeleOp(name = "Jimothy Upgraded TeleOp", group = "Jimothy")
public class JimothyUpgradedTeleOp extends BioBuzzStarterbotTeleopV6 {
    public static final double NORMAL_SHOOTER_FRACTION = 0.432;
    private static final double GATE_OPEN_POSITION = 0.65;
    private static final double GATE_CLOSED_POSITION = 0.83;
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
        if (leftGate != null) {
            leftGate.setDirection(Servo.Direction.REVERSE);
        }
        gateOpen = false;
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
        if (leftGate != null && gateOpen != gateRequested) {
            gateOpen = gateRequested;
            setGatePosition(gateOpen);
        }
        telemetry.addData("Gate target", servoPositionLabel(leftGate));
        telemetry.addData("Gate input (gamepad 2 D-pad Up)", gateRequested);
        telemetry.addData("Shooter forward", shouldRunLauncher() ? "On" : "Off");
        telemetry.addData("Intake forward", requestedIntakePower() > 0 ? "On" : "Off");
        telemetry.update();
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
        if (gamepad2.left_trigger > INTAKE_TOGGLE_THRESHOLD) {
            return 0.0;
        }
        return intakeEnabled ? 1.0 : 0.0;
    }

    @Override
    protected String shooterSettingsDescription() {
        return String.format(java.util.Locale.US, "Shooter starts on at %.0f%%, RB toggles, LB stops",
                NORMAL_SHOOTER_FRACTION * 100);
    }

    @Override
    protected String controlsDescription() {
        return "Gamepad 2: RB/RT toggle shooter/intake, LB/LT stop, D-pad Up gate, X/Y flower, right stick turret";
    }
}
