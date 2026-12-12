package org.firstinspires.ftc.teamcode;

import android.graphics.Color;
import android.util.Size;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Blinker;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.TimeUnit;

/*
 * StarterBot TeleOp v6: same controls as v5, plus an AprilTag alignment light.
 *
 * The launcher runs at 47.75% of the motor's full speed (v5 used 350 ticks/s).
 * Holding gamepad 2 A (Cross) shoots in TURBO at 61.79976% instead. Each time turbo
 * starts, the Driver Station says "Turbo" and gamepad 2 rumbles (the Control
 * Hub has no speaker of its own).
 *
 * The indicator lights are GREEN only while a RED SCORING or RED AUDIENCE
 * AprilTag is visible and upright within 8 degrees of roll. Otherwise every
 * indicator light remains off. Shooter speed still controls the windmill feed
 * independently of the AprilTag light.
 *
 * "Lights" are the goBILDA RGB light on Expansion Hub 2 servo port 0 (not in
 * the robot config; driven directly), the Control Hub and Expansion Hub LEDs,
 * and gamepad 2's light bar (PS4/PS5-style pads only). When off, the hubs
 * show their normal status pattern.
 *
 * Gamepad 1: left stick drive/strafe, right stick turn.
 * Gamepad 2: right trigger intake, left trigger reverse,
 *            right bumper shoot (launcher, then windmill at speed), left bumper eject,
 *            A (hold) turbo shoot at 61.79976%, X lower arm, Y raise arm.
 */
@TeleOp(name = "Jimothy TeleOp", group = "Jimothy")
public class BioBuzzStarterbotTeleopV6 extends OpMode {
    // Launcher runs at this fraction of the motor's full free speed.
    // v5 used a fixed 350 ticks/s, which is only ~12% of a goBILDA 5202.
    public static final double LAUNCHER_SPEED_FRACTION = 0.4775;
    // Turbo (gamepad 2 A held) runs the launcher at this fraction instead.
    public static final double LAUNCHER_TURBO_SPEED_FRACTION = 0.6179976;
    private static final int TURBO_RUMBLE_MS = 300;
    // Launcher readings go to the match log (tag "TeleopV6") every 0.25 s while
    // shooting, in /sdcard/FIRST/matchlogs/Match-*-Mec_BioBuzz_StarterBot_Teleop_v6.txt.
    private static final String TAG = "TeleopV6";
    private static final double LOG_PERIOD_S = 0.25;
    private static final double DRIVE_DEADZONE = 0.15;
    // Enable the webcam-backed AprilTag alignment system.
    private static final boolean USB_WEBCAM_ENABLED = true;
    private static final double RED_TARGET_UPRIGHT_ROLL_TOLERANCE_DEGREES = 8.0;
    private static final int TARGET_MIN_CLUSTER_VISIBILITY_PERCENT = 50;
    public static final double LAUNCHER_EJECT_VELOCITY = 35;
    // Start/resume feeding near the commanded shooter speed, then pause after a
    // ball if velocity drops far enough to affect shot consistency. Separate
    // thresholds provide hysteresis so the windmill does not rapidly chatter.
    public static final double WINDMILL_FEED_READY_FRACTION_OF_TARGET = 0.97;
    public static final double WINDMILL_FEED_PAUSE_FRACTION_OF_TARGET = 0.92;
    // Give each ball time to settle into a windmill pocket before advancing.
    private static final double WINDMILL_CONTINUOUS_POWER = -0.25;
    // goBILDA RGB Indicator Light (same positions as Light Test / Shooter Test).
    private static final String GOBILDA_LIGHT_HUB = "Expansion Hub 2";
    private static final int GOBILDA_LIGHT_PORT = 0;
    // Y returns the arm to its starting position; X moves it to the down position.
    private static final double ARM_START_POSITION = 0.54;
    private static final double ARM_DOWN_POSITION = 0.05;
    private static final double ARM_CALIBRATION_STEP = 0.1;
    private static final double GOBILDA_OFF = 0.0;
    private static final double GOBILDA_RED = 0.279;
    private static final double GOBILDA_ORANGE = 0.333;
    private static final double GOBILDA_GREEN = 0.500;
    private static final double GOBILDA_BLUE = 0.611;
    private static final List<Blinker.Step> SOLID_OFF =
            Collections.singletonList(new Blinker.Step(Color.BLACK, 1, TimeUnit.SECONDS));
    private static final List<Blinker.Step> SOLID_GREEN =
            Collections.singletonList(new Blinker.Step(Color.GREEN, 1, TimeUnit.SECONDS));
    private static final List<Blinker.Step> SOLID_RED =
            Collections.singletonList(new Blinker.Step(Color.RED, 1, TimeUnit.SECONDS));
    private static final List<Blinker.Step> SOLID_BLUE =
            Collections.singletonList(new Blinker.Step(Color.BLUE, 1, TimeUnit.SECONDS));

    private DcMotor leftFrontDrive;
    private DcMotor rightFrontDrive;
    private DcMotor leftBackDrive;
    private DcMotor rightBackDrive;
    private DcMotor intake;
    protected DcMotorEx launcher;
    private CRServo windmillServo;
    protected AprilTagProcessor aprilTags;
    protected VisionPortal webcamPortal;
    private List<LynxModule> hubs;
    private ServoController gobildaLightServos;
    private Servo flowerArm;
    private Servo secondFlowerArm;
    protected double launcherMaxVelocity;
    protected double launcherNormalVelocity;
    protected double launcherTurboVelocity;
    protected double launcherTargetVelocity;
    protected boolean turbo;
    protected boolean lastTurbo;
    private final ElapsedTime logTimer = new ElapsedTime();

    private double leftFrontPower;
    private double rightFrontPower;
    private double leftBackPower;
    private double rightBackPower;
    private double intakePower;
    private double windmillPower;
    private boolean windmillFeedArmed;
    private double armPosition = Double.NaN;
    private boolean lastArmDpadLeft;
    private boolean lastArmDpadRight;

    protected enum Light { OFF, RED, ORANGE, GREEN, BLUE }
    // null until the first loop so the lights are always set once.
    private Light currentLight = null;

    @Override
    public void init() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, RobotHookups.Names.FRONT_LEFT);
        rightFrontDrive = hardwareMap.get(DcMotor.class, RobotHookups.Names.FRONT_RIGHT);
        leftBackDrive = hardwareMap.get(DcMotor.class, RobotHookups.Names.BACK_LEFT);
        rightBackDrive = hardwareMap.get(DcMotor.class, RobotHookups.Names.BACK_RIGHT);
        // Mechanisms are optional so a drivetrain-only robot can still use TeleOp.
        intake = hardwareMap.tryGet(DcMotor.class, "intake_motor");
        launcher = hardwareMap.tryGet(DcMotorEx.class, RobotHookups.Names.SHOOTER);
        windmillServo = hardwareMap.tryGet(CRServo.class, "windmill_servo");
        WebcamName webcam = USB_WEBCAM_ENABLED
                ? hardwareMap.tryGet(WebcamName.class, "Webcam 1") : null;
        if (USB_WEBCAM_ENABLED && webcam != null) {
            aprilTags = new AprilTagProcessor.Builder()
                    .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                    .build();
            // Maximum image detail for better detection of smaller or farther tags.
            aprilTags.setDecimation(1.0f);
            webcamPortal = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .setCameraResolution(webcamResolution())
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .enableLiveView(false)
                    .addProcessor(aprilTags)
                    .build();
        } else if (USB_WEBCAM_ENABLED) {
            telemetry.addLine("Note: no 'Webcam 1'; AprilTag alignment disabled.");
        } else {
            telemetry.addLine("USB webcam disabled for Robot Controller stability.");
        }
        hubs = hardwareMap.getAll(LynxModule.class);
        gobildaLightServos = hardwareMap.tryGet(ServoController.class, GOBILDA_LIGHT_HUB);
        flowerArm = hardwareMap.tryGet(Servo.class, "flower_arm");
        secondFlowerArm = hardwareMap.tryGet(Servo.class, "flower_arm_2");
        // The dual-arm configuration exposes the Expansion Hub servo controller
        // through its port 1 flower arm, even if the hub name is not a controller alias.
        if (gobildaLightServos == null && flowerArm != null && flowerArm.getPortNumber() == 1) {
            gobildaLightServos = flowerArm.getController();
        }
        if (secondFlowerArm != null) {
            secondFlowerArm.setDirection(Servo.Direction.FORWARD);
        }
        if (flowerArm != null) {
            flowerArm.setDirection(Servo.Direction.REVERSE);
            armPosition = flowerArm.getPosition();
        } else {
            telemetry.addLine("Note: no 'flower_arm'; flower arm disabled.");
        }
        if (gobildaLightServos == null) {
            telemetry.addLine("Note: no '" + GOBILDA_LIGHT_HUB + "' servo controller; goBILDA light disabled.");
        } else {
            RobotLog.ii(TAG, "goBILDA indicator port %d: %s",
                    GOBILDA_LIGHT_PORT, gobildaLightServos.getConnectionInfo());
        }

        leftFrontDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotor motor : new DcMotor[] {leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        if (intake != null) {
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intake.setPower(0.0);
        } else {
            telemetry.addLine("Note: no 'intake_motor'; intake motor disabled.");
        }
        if (launcher != null) {
            launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(40.0, 0.0, 0.0, 12.5));
            // Full free speed from the motor type in the robot config.
            launcherMaxVelocity = launcher.getMotorType().getMaxRPM()
                    * launcher.getMotorType().getTicksPerRev() / 60.0;
        } else {
            launcherMaxVelocity = 1.0;
            telemetry.addLine("Note: no 'shooter_motor'; shooter disabled.");
        }
        launcherNormalVelocity = normalShooterFraction() * launcherMaxVelocity;
        launcherTurboVelocity = turboShooterFraction() * launcherMaxVelocity;
        launcherTargetVelocity = launcherNormalVelocity;
        RobotLog.ii(TAG, "init max=%.0f normal=%.0f turbo=%.0f ticks/s", launcherMaxVelocity,
                launcherNormalVelocity, launcherTurboVelocity);
        if (windmillServo != null) {
            windmillServo.setPower(0.0);
            windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);
        }

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Flower arm commanded position", flowerArm == null
                ? "unavailable" : "%.2f", armPosition);
        telemetry.update();
    }

    @Override
    public void init_loop() {
        double step = initArmCalibrationStep();
        updateArm(step);
        telemetry.addData("Status", "Initialized - waiting for Start");
        if (flowerArm == null || Double.isNaN(armPosition)) {
            telemetry.addData("Flower arm commanded position", "unavailable");
        } else {
            telemetry.addData("Flower arm commanded position", "%.2f", armPosition);
        }
        telemetry.addData("Gamepad 2 D-pad", "Left/right steps arm by %.2f", step);
        telemetry.addData("goBILDA indicator", gobildaLightServos == null
                ? "Servo controller unavailable"
                : gobildaLightServos.getConnectionInfo() + ", servo port " + GOBILDA_LIGHT_PORT);
        telemetry.update();
    }

    protected double initArmCalibrationStep() {
        return ARM_CALIBRATION_STEP;
    }

    protected double armPresetPosition(boolean raised) {
        return raised ? ARM_START_POSITION : ARM_DOWN_POSITION;
    }

    @Override
    public void loop() {
        mecanumDrive(applyDriveDeadzone(-gamepad1.left_stick_y),
                applyDriveDeadzone(gamepad1.left_stick_x),
                assistedRotation(applyDriveDeadzone(gamepad1.right_stick_x)));
        updateArm(ARM_CALIBRATION_STEP);

        if (gamepad2.right_trigger > 0) {
            intakePower = gamepad2.right_trigger;
        } else if (gamepad2.left_trigger > 0) {
            intakePower = -gamepad2.left_trigger;
        } else {
            intakePower = 0.0;
        }

        updateTurbo();
        updateAutomaticShooterTarget();
        launch();
        double launcherVelocity = launcher == null ? 0.0 : launcher.getVelocity();
        double feedReadyVelocity = windmillFeedReadyFraction()
                * launcherTargetVelocity;
        double feedPauseVelocity = windmillFeedPauseFraction()
                * launcherTargetVelocity;
        boolean shooting = (gamepad2.right_bumper || turbo) && allowShootingFeed();
        if (!shooting) {
            windmillFeedArmed = false;
        } else if (windmillFeedArmed && launcherVelocity < feedPauseVelocity) {
            windmillFeedArmed = false;
        } else if (!windmillFeedArmed && launcherVelocity >= feedReadyVelocity) {
            windmillFeedArmed = true;
        }
        if (shooting && logTimer.seconds() >= LOG_PERIOD_S) {
            logTimer.reset();
            RobotLog.ii(TAG, "turbo=%d rb=%d target=%.0f actual=%.0f power=%.2f", turbo ? 1 : 0,
                    gamepad2.right_bumper ? 1 : 0, launcherTargetVelocity, launcherVelocity,
                    launcher == null ? 0.0 : launcher.getPower());
        }

        setIntakePower(intakePower);

        if (shooting) {
            windmillPower = windmillFeedArmed ? shootingWindmillPower() : 0.0;
        } else if (gamepad2.left_bumper) {
            windmillPower = leftBumperWindmillPower();
        } else if (gamepad2.left_trigger > 0) {
            windmillPower = leftTriggerWindmillPower(gamepad2.left_trigger);
        } else {
            windmillPower = idleWindmillPower();
        }
        if (windmillServo != null) windmillServo.setPower(windmillPower);

        telemetry.addData("Motors", "left (%.2f), right (%.2f)", leftFrontPower, rightFrontPower);
        telemetry.addData("Raw drive sticks F / S / R", "%.3f / %.3f / %.3f",
                -gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        telemetry.addData("Drive deadzone", "%.0f%%", DRIVE_DEADZONE * 100.0);
        telemetry.addData("Triggers", "left (%.2f), right (%.2f)", gamepad2.left_trigger, gamepad2.right_trigger);
        telemetry.addData("Launcher", "%.0f / %.0f ticks/s (%.0f%% of max)", launcherVelocity, launcherTargetVelocity,
                100.0 * launcherVelocity / launcherMaxVelocity);
        telemetry.addData("Launcher setting", "%s: %.0f%% of %.0f ticks/s max (%s)",
                shooterSettingLabel(), 100.0 * launcherTargetVelocity / launcherMaxVelocity,
                launcherMaxVelocity, shooterSettingsDescription());
        telemetry.addData("Windmill feed", !shooting ? "-"
                : windmillFeedArmed ? "FEEDING"
                : String.format("WAITING (need %.0f, pause below %.0f)",
                        feedReadyVelocity, feedPauseVelocity));
        telemetry.addData("Intake motor / windmill", "%.2f / %.2f", intakePower, windmillPower);
        telemetry.addData("Flower arm position", flowerArm == null
                ? "unavailable"
                : String.format("%.2f (gp2 D-pad left/right; X=down, Y=up)",
                        armPosition));
        boolean targetAligned = showAprilTags();
        showLight(targetIndicator(targetAligned));
        telemetry.addData("Target indicator", currentLight);
        telemetry.addData("Controls", controlsDescription());
    }

    @Override
    public void stop() {
        showLight(Light.OFF);
        if (webcamPortal != null) {
            webcamPortal.close();
        }
    }

    protected boolean showAprilTags() {
        if (webcamPortal == null || aprilTags == null) {
            telemetry.addData("Webcam", "NOT CONFIGURED");
            return false;
        }
        telemetry.addData("Webcam", webcamPortal.getCameraState());
        List<AprilTagDetection> detections = aprilTags.getDetections();
        telemetry.addData("AprilTags detected", detections.size());
        telemetry.addData("Detected tags", detections.isEmpty() ? "NONE" : "listed below");
        boolean redTargetVisible = false;
        boolean redTargetAligned = false;
        String closestRedTarget = "NONE";
        double closestRoll = Double.NaN;
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                String name = cluster.metadata == null ? "unknown cluster" : cluster.metadata.name;
                boolean redTarget = isTargetCluster(name);
                if (detection.ftcPose == null) {
                    telemetry.addData("Tag cluster", "%s, %d%% visible",
                            name, cluster.percentClusterFound);
                } else {
                    telemetry.addData("Tag cluster",
                            "%s, %d%% visible, range=%.1fin bearing=%+.1f yaw=%+.1f roll=%+.1f",
                            name, cluster.percentClusterFound, detection.ftcPose.range,
                            detection.ftcPose.bearing, detection.ftcPose.yaw,
                            detection.ftcPose.roll);
                    if (redTarget
                            && cluster.percentClusterFound >= TARGET_MIN_CLUSTER_VISIBILITY_PERCENT) {
                        redTargetVisible = true;
                        if (Double.isNaN(closestRoll)
                                || Math.abs(detection.ftcPose.roll) < Math.abs(closestRoll)) {
                            closestRoll = detection.ftcPose.roll;
                            closestRedTarget = name;
                        }
                        redTargetAligned |= Math.abs(detection.ftcPose.roll)
                                <= RED_TARGET_UPRIGHT_ROLL_TOLERANCE_DEGREES;
                    }
                }
                continue;
            }
            AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
            String name = single.metadata == null ? "unknown" : single.metadata.name;
            if (detection.ftcPose == null) {
                telemetry.addData("Tag " + single.id, name);
            } else {
                telemetry.addData("Tag " + single.id,
                        "%s range=%.1fin bearing=%+.1f yaw=%+.1f roll=%+.1f",
                        name, detection.ftcPose.range,
                        detection.ftcPose.bearing, detection.ftcPose.yaw,
                        detection.ftcPose.roll);
                // A single sub-tag has no cluster visibility percentage. Show it in
                // telemetry, but require a cluster detection to activate the light.
            }
        }
        if (redTargetAligned) {
            telemetry.addData(targetAllianceName() + " orientation", "%s UPRIGHT (roll=%+.1f)",
                    closestRedTarget, closestRoll);
        } else if (redTargetVisible) {
            telemetry.addData(targetAllianceName() + " orientation", "%s visible; roll=%+.1f (need ±%.0f)",
                    closestRedTarget, closestRoll,
                    RED_TARGET_UPRIGHT_ROLL_TOLERANCE_DEGREES);
        } else {
            telemetry.addData(targetAllianceName() + " orientation",
                    targetTagDescription() + " not visible");
        }
        telemetry.addData("Light visibility requirement", ">= %d%% of target cluster",
                TARGET_MIN_CLUSTER_VISIBILITY_PERCENT);
        return redTargetAligned;
    }

    protected String targetAllianceName() {
        return "RED";
    }

    protected String targetTagDescription() {
        return "RED SCORING / RED AUDIENCE";
    }

    protected boolean isTargetCluster(String name) {
        return name.equalsIgnoreCase("RED SCORING")
                || name.equalsIgnoreCase("RED AUDIENCE");
    }

    protected boolean isTargetSingleTag(int id) {
        return id >= 30 && id <= 37;
    }

    protected String targetNameForSingleTag(int id) {
        return id <= 33 ? "RED SCORING" : "RED AUDIENCE";
    }

    private void updateArm(double calibrationStep) {
        if (flowerArm == null) return;

        boolean dpadLeftPressed = gamepad2.dpad_left && !lastArmDpadLeft;
        boolean dpadRightPressed = gamepad2.dpad_right && !lastArmDpadRight;
        lastArmDpadLeft = gamepad2.dpad_left;
        lastArmDpadRight = gamepad2.dpad_right;

        if (dpadLeftPressed != dpadRightPressed) {
            if (Double.isNaN(armPosition)) {
                armPosition = flowerArm.getPosition();
                if (Double.isNaN(armPosition)) {
                    armPosition = ARM_START_POSITION;
                }
            }
            armPosition = Range.clip(armPosition
                    + (dpadRightPressed ? calibrationStep : -calibrationStep),
                    0.0, 1.0);
            setFlowerArmPosition();
            return;
        }

        // Ignore contradictory input so pressing both buttons cannot make the arm jump.
        if (gamepad2.x && !gamepad2.y) {
            armPosition = armPresetPosition(false);
            setFlowerArmPosition();
        } else if (gamepad2.y && !gamepad2.x) {
            armPosition = armPresetPosition(true);
            setFlowerArmPosition();
        }
    }

    private void setFlowerArmPosition() {
        flowerArm.setPosition(armPosition);
        if (secondFlowerArm != null) {
            secondFlowerArm.setPosition(armPosition);
        }
    }

    // Keep an explicit pattern on the hubs while TeleOp is active. Restoring their
    // normal status pattern for OFF can look like a camera-positive green light.
    // Position commands enable only their target ports; do not globally enable
    // unconfigured servo ports on the Expansion Hub.
    protected Light targetIndicator(boolean targetAligned) {
        return targetAligned ? Light.GREEN : showRedWhenNotReady() ? Light.RED : Light.OFF;
    }

    protected boolean useAuxiliaryIndicators() {
        return true;
    }

    private void showLight(Light light) {
        boolean changed = light != currentLight;
        boolean hadPattern = currentLight != null;
        Light previousLight = currentLight;
        currentLight = light;
        if (changed) {
            Light auxiliaryLight = useAuxiliaryIndicators() ? light : Light.OFF;
            for (LynxModule hub : hubs) {
                if (hadPattern) {
                    hub.popPattern();
                }
                if (auxiliaryLight == Light.RED) {
                    hub.pushPattern(SOLID_RED);
                } else if (auxiliaryLight == Light.GREEN) {
                    hub.pushPattern(SOLID_GREEN);
                } else if (auxiliaryLight == Light.BLUE) {
                    hub.pushPattern(SOLID_BLUE);
                } else {
                    hub.pushPattern(SOLID_OFF);
                }
            }
            if (auxiliaryLight == Light.RED) {
                gamepad2.setLedColor(1.0, 0.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
            } else if (auxiliaryLight == Light.GREEN) {
                gamepad2.setLedColor(0.0, 1.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
            } else if (auxiliaryLight == Light.BLUE) {
                gamepad2.setLedColor(0.0, 0.0, 1.0, Gamepad.LED_DURATION_CONTINUOUS);
            } else {
                gamepad2.setLedColor(0.0, 0.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
            }
            if ((previousLight == Light.RED || previousLight == Light.ORANGE)
                    && light == Light.GREEN) {
                // Couple driver feedback to the actual displayed transition. A
                // strong, explicit command is more noticeable than rumbleBlips
                // and works independently of the targeting implementation.
                gamepad2.rumble(1.0, 1.0, 750);
                RobotLog.ii(TAG, "GAMEPAD2_READY_FEEDBACK %s_to_green rumble=750ms",
                        previousLight == Light.RED ? "red" : "orange");
            }
        }
        if (gobildaLightServos != null) {
            if (light == Light.OFF) {
                gobildaLightServos.setServoPosition(GOBILDA_LIGHT_PORT, GOBILDA_OFF);
            } else {
                gobildaLightServos.setServoPosition(GOBILDA_LIGHT_PORT,
                        light == Light.RED ? GOBILDA_RED
                                : light == Light.ORANGE ? GOBILDA_ORANGE
                                : light == Light.GREEN ? GOBILDA_GREEN : GOBILDA_BLUE);
            }
        }
    }

    private void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        double max = Math.max(Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower)),
                Math.max(Math.abs(leftBackPower), Math.abs(rightBackPower)));
        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    private double applyDriveDeadzone(double input) {
        double magnitude = Math.abs(input);
        if (magnitude <= DRIVE_DEADZONE) {
            return 0.0;
        }
        return Math.copySign((magnitude - DRIVE_DEADZONE) / (1.0 - DRIVE_DEADZONE), input);
    }

    private void setIntakePower(double motorPower) {
        if (intake != null) intake.setPower(motorPower);
    }

    // Turbo while A is held. The sound and rumble fire once per press (rising
    // edge), not every loop, so holding A doesn't repeat them.
    protected void updateTurbo() {
        turbo = gamepad2.a;
        if (turbo && !lastTurbo) {
            telemetry.speak("Turbo");
            gamepad2.rumble(TURBO_RUMBLE_MS);
        }
        if (turbo != lastTurbo) {
            RobotLog.ii(TAG, "turbo %s (gamepad 2 A), target %.0f ticks/s", turbo ? "ON" : "OFF",
                    turbo ? launcherTurboVelocity : launcherNormalVelocity);
        }
        lastTurbo = turbo;
        launcherTargetVelocity = turbo ? launcherTurboVelocity : launcherNormalVelocity;
    }

    /** Optional per-loop camera-based adjustment used by specialized TeleOps. */
    protected void updateAutomaticShooterTarget() {
    }

    /** Specialized TeleOps may keep the flywheel spinning without feeding. */
    protected boolean shouldRunLauncher() {
        return gamepad2.right_bumper || turbo;
    }

    /** Specialized TeleOps may show red instead of off when targeting is not ready. */
    protected boolean showRedWhenNotReady() {
        return false;
    }

    /** Resolution hook for modes that favor frame rate over long-range detail. */
    protected Size webcamResolution() {
        return new Size(640, 480);
    }

    /** Specialized TeleOps may prevent feeding until their targeting checks pass. */
    protected double commandedWindmillPower() {
        return windmillServo == null ? 0.0 : windmillPower;
    }

    protected double shootingWindmillPower() {
        return WINDMILL_CONTINUOUS_POWER;
    }

    protected double idleWindmillPower() {
        return 0.0;
    }

    protected boolean allowShootingFeed() {
        return true;
    }

    /** Allows specialized modes to provide a driver-requested rotation assist. */
    protected double assistedRotation(double manualRotation) {
        return manualRotation;
    }

    protected double windmillFeedReadyFraction() {
        return WINDMILL_FEED_READY_FRACTION_OF_TARGET;
    }

    protected double windmillFeedPauseFraction() {
        return WINDMILL_FEED_PAUSE_FRACTION_OF_TARGET;
    }

    /** Direction/power for the direct left-bumper windmill control. */
    protected double leftBumperWindmillPower() {
        return WINDMILL_CONTINUOUS_POWER;
    }

    /** Optional legacy windmill control while the reverse-intake trigger is held. */
    protected double leftTriggerWindmillPower(double trigger) {
        return WINDMILL_CONTINUOUS_POWER * trigger;
    }

    protected double normalShooterFraction() {
        return LAUNCHER_SPEED_FRACTION;
    }

    protected double turboShooterFraction() {
        return LAUNCHER_TURBO_SPEED_FRACTION;
    }

    protected String shooterSettingLabel() {
        return turbo ? "TURBO" : "normal";
    }

    protected String shooterSettingsDescription() {
        return String.format("normal %.0f%%, turbo %.0f%% on gp2 A",
                LAUNCHER_SPEED_FRACTION * 100, LAUNCHER_TURBO_SPEED_FRACTION * 100);
    }

    protected String controlsDescription() {
        return "BIOBUZZ v6 - AprilTag alignment lights";
    }

    private void launch() {
        if (launcher == null) return;
        if (shouldRunLauncher()) {
            launcher.setVelocity(launcherTargetVelocity);
        } else if (gamepad2.left_bumper) {
            launcher.setVelocity(-LAUNCHER_EJECT_VELOCITY);
        } else {
            launcher.setVelocity(0.0);
        }
    }
}
