package org.firstinspires.ftc.teamcode;

import android.os.Environment;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.List;
import java.util.Locale;

/**
 * Red-side upgraded TeleOp with a continuously spinning, distance-adjusted shooter.
 * Right bumper remains the driver's command to feed balls with the windmill.
 */
@TeleOp(name = "Red Teleop", group = "Jimothy")
public class RedTeleOp extends JimothyUpgradedTeleOp {
    private static final double[] WINDMILL_FEED_POWERS = {
            -0.16, -0.17, -0.18, -0.19, -0.2025, -0.215, -0.225, -0.235, -0.2425, -0.25
    };
    private static final int DEFAULT_WINDMILL_POWER_INDEX = 4;
    private static final double IDLE_REVERSE_POWER = 0.10;
    private int windmillPowerIndex = DEFAULT_WINDMILL_POWER_INDEX;
    private boolean lastWindmillUp;
    private boolean lastWindmillDown;

    @Override
    protected double shootingWindmillPower() {
        return WINDMILL_FEED_POWERS[windmillPowerIndex];
    }

    static double defaultShootingWindmillPower() {
        return WINDMILL_FEED_POWERS[DEFAULT_WINDMILL_POWER_INDEX];
    }

    static double defaultIdleWindmillPower() {
        return IDLE_REVERSE_POWER;
    }

    private static final String TAG = "RedTeleOpCalibration";
    // Calibrated wheel-RPM anchors. Closed-loop velocity control holds these
    // speeds as battery voltage changes.
    private static final double CLOSE_DISTANCE_INCHES = 30.0;
    private static final double MID_DISTANCE_INCHES = 34.0;
    private static final double LONG_DISTANCE_INCHES = 40.0;
    private static final double FAR_DISTANCE_INCHES = 120.0;
    public static final double SHOOTER_SPEED_SCALE = 0.855;
    private static final double CLOSE_SHOOTER_RPM = 29.0 * SHOOTER_SPEED_SCALE;
    private static final double MID_SHOOTER_RPM = 31.5 * SHOOTER_SPEED_SCALE;
    private static final double LONG_SHOOTER_RPM = 33.0 * SHOOTER_SPEED_SCALE;
    private static final double FAR_SHOOTER_RPM = 34.2 * SHOOTER_SPEED_SCALE;

    // Camera mounting offsets measured with the red scoring target physically
    // upright and the robot aimed correctly at about 30 inches.
    // Successful calibration groups place the target slightly to the camera's
    // right. Interpolate the desired bearing and tolerance by approach angle.
    private static final double NEGATIVE_45_TARGET_BEARING_DEGREES = 2.8;
    private static final double ZERO_TARGET_BEARING_DEGREES = 4.0;
    private static final double POSITIVE_45_TARGET_BEARING_DEGREES = 2.8;
    // The scoring opening appears wider near a head-on approach. Successful
    // front-position shots near -15 degrees support a roughly symmetrical
    // window around the calibrated preferred bearing.
    private static final double NEGATIVE_45_LEFT_TOLERANCE_DEGREES = 4.0;
    private static final double ZERO_LEFT_TOLERANCE_DEGREES = 22.0;
    private static final double POSITIVE_45_LEFT_TOLERANCE_DEGREES = 4.0;
    private static final double NEGATIVE_45_RIGHT_TOLERANCE_DEGREES = 5.0;
    private static final double ZERO_RIGHT_TOLERANCE_DEGREES = 22.0;
    private static final double POSITIVE_45_RIGHT_TOLERANCE_DEGREES = 5.0;
    // Closer than this, the fixed launcher elevation is too flat to clear the
    // lower rim reliably even when wheel speed and horizontal aim are correct.
    private static final double NEGATIVE_45_MIN_DISTANCE_INCHES = 27.0;
    private static final double ZERO_MIN_DISTANCE_INCHES = 24.0;
    private static final double POSITIVE_45_MIN_DISTANCE_INCHES = 27.0;
    private static final double NEAR_MAX_YAW_ERROR_DEGREES = 50.0;
    private static final double FAR_MAX_YAW_ERROR_DEGREES = 20.0;
    // At an oblique approach only one of the four scoring tags may be visible.
    // The cluster identity still guarantees it belongs to the red target.
    private static final int MIN_CLUSTER_VISIBILITY_PERCENT = 25;
    private static final double READY_SPEED_FRACTION = 0.95;
    private static final double TARGET_MEMORY_SECONDS = 3.0;
    private static final double AUTO_AIM_TOLERANCE_DEGREES = 1.5;
    private static final double AUTO_AIM_STOP_ERROR_DEGREES = 0.55;
    private static final double AUTO_AIM_FAR_KP = 0.021;
    private static final double AUTO_AIM_MID_KP = 0.015;
    private static final double AUTO_AIM_NEAR_KP = 0.006;
    private static final double RED_SCORING_MIN_TURN_POWER = 0.14;
    private static final double RED_SCORING_SETTLE_TURN_POWER = 0.075;
    private static final double RED_SCORING_SETTLE_START_DEGREES = 4.0;
    private static final double SIDE_AIM_TRIM_PER_DEGREE = 0.05;
    private static final double MAX_SIDE_AIM_TRIM_DEGREES = 2.0;
    static final double SHOT_AIM_LEFT_DEGREES = 1.0;
    private static final double STEEP_APPROACH_BEARING_TRIM_DEGREES = 1.0;
    private static final double STEEP_LONG_SHOT_SPEED_INCREASE = 0.02;
    private static final double VERY_STEEP_MIDRANGE_SPEED_REDUCTION = 0.04;
    private static final double CLOSE_OBLIQUE_SPEED_REDUCTION = 0.0075;
    private static final double RED_SCORING_LARGE_ERROR_TURN_POWER = 0.24;
    private static final double RED_SCORING_CORNER_MIN_TURN_POWER = 0.14;
    private static final double RED_SCORING_CORNER_BEARING_TRIM_DEGREES = -8.0;
    private static final double RED_SCORING_CORNER_AIM_TOLERANCE_DEGREES = 0.75;
    private static final double RED_SCORING_CORNER_SPEED_SCALE = 1.035;
    private static final double RED_SCORING_OPPOSITE_CORNER_SPEED_SCALE = 0.98;
    private static final double RED_SCORING_FRONT_SPEED_SCALE = 0.90;
    private static final double RED_SCORING_CLOSE_SPEED_SCALE = 0.915;
    private static final double RED_SCORING_CLOSE_TRIAL_INCHES = 43.5;
    private static final double RED_SCORING_FRONT_TRIAL_INCHES = 47.7;
    private static final double RED_SCORING_LONG_LEFT_TRIM_DEGREES = 4.0;
    private static final double RED_SCORING_POSITIVE_ROLL_LEFT_TRIM_DEGREES = 3.0;
    private static final double RED_SCORING_STEEP_ROLL_EXTRA_LEFT_TRIM_DEGREES = 3.0;
    private static final double RED_SCORING_LONG_AIM_TOLERANCE_DEGREES = 0.75;
    private static final double RED_SCORING_CORNER_FEED_RESUME_FRACTION = 0.97;
    private static final double AUTO_AIM_MAX_POWER = 0.32;
    private static final double AUTO_AIM_FILTER_ALPHA = 0.85;
    private static final double LEFT_TICKS_PER_INCH = 503.47;
    private static final double RIGHT_TICKS_PER_INCH = 504.53;
    private static final double CENTER_TICKS_PER_INCH = 510.30;
    private static final double POD_SPACING_INCHES = 12.10;
    private static final double CENTER_POD_X_INCHES = -6.56;
    private static final int MAP_ANCHOR_FRAMES = 15;
    private static final double MAP_CORRECTION_ALPHA = 0.02;
    private static final double MAP_MAX_CORRECTION_ERROR_INCHES = 12.0;
    private static final double VIBRATION_LOG_PERIOD_SECONDS = 0.05;
    private static final double FEED_LOG_PERIOD_SECONDS = 0.01;
    private static final double SHOT_FRAME_INTERVAL_SECONDS = 0.25;
    private static final int MAX_SHOT_FRAMES_PER_BURST = 16;
    private static final int MAX_SHOT_FRAMES_PER_RUN = 160;
    private int feedBurstId;
    private boolean feedWasRunning;
    private double feedStartedAt;
    private long shotCaptureRunId;
    private int shotFramesThisRun;
    private int shotFramesThisBurst;
    private double nextShotFrameAt;
    private final StringBuilder shotFrameLog = new StringBuilder();
    private double burstStartRpm = Double.NaN;
    private double burstLowRpm;

    private TargetObservation target = TargetObservation.none();
    private TargetObservation lastValidTarget = TargetObservation.none();
    private long lastValidTargetNanos;
    private boolean lastReadyToShoot;
    private boolean uprightTagVisible;
    private boolean lastFeedRequested;
    private DcMotor leftPod;
    private DcMotor rightPod;
    private DcMotor centerPod;
    private DcMotor diagnosticLeftFront;
    private DcMotor diagnosticRightFront;
    private DcMotor diagnosticLeftBack;
    private DcMotor diagnosticRightBack;
    private boolean odometryAvailable;
    private int previousLeftTicks;
    private int previousRightTicks;
    private int previousCenterTicks;
    private double odometryX;
    private double odometryY;
    private double odometryHeading;
    private boolean targetMapReady;
    private int mapAnchorFrames;
    private double mapAnchorTargetXSum;
    private double mapAnchorTargetYSum;
    private double mappedTargetX;
    private double mappedTargetY;
    private boolean lastMapResetButton;
    private double filteredAimErrorDegrees = Double.NaN;
    private final ElapsedTime vibrationLogTimer = new ElapsedTime();

    @Override
    public void init() {
        super.init();
        diagnosticLeftFront = hardwareMap.tryGet(DcMotor.class, RobotHookups.Names.FRONT_LEFT);
        diagnosticRightFront = hardwareMap.tryGet(DcMotor.class, RobotHookups.Names.FRONT_RIGHT);
        diagnosticLeftBack = hardwareMap.tryGet(DcMotor.class, RobotHookups.Names.BACK_LEFT);
        diagnosticRightBack = hardwareMap.tryGet(DcMotor.class, RobotHookups.Names.BACK_RIGHT);
        leftPod = hardwareMap.tryGet(DcMotor.class, RobotHookups.Names.FRONT_LEFT);
        rightPod = hardwareMap.tryGet(DcMotor.class, "odo_right");
        centerPod = hardwareMap.tryGet(DcMotor.class, "odo_center");
        odometryAvailable = leftPod != null && rightPod != null && centerPod != null;
        if (odometryAvailable) {
            rightPod.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            centerPod.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            resetOdometryAndMap();
            telemetry.addLine("Odometry mapper ready: start still at farthest 0-deg position");
        } else {
            telemetry.addLine("Odometry mapper disabled: missing odo_right or odo_center");
        }
    }

    @Override
    protected double initArmCalibrationStep() {
        return 0.01;
    }

    @Override
    protected double armPresetPosition(boolean raised) {
        return raised ? 1.0 : 0.57;
    }

    @Override
    public void start() {
        feedBurstId = 0;
        feedWasRunning = false;
        shotCaptureRunId = System.currentTimeMillis();
        shotFramesThisRun = 0;
        shotFrameLog.setLength(0);
        windmillPowerIndex = DEFAULT_WINDMILL_POWER_INDEX;
        lastWindmillUp = gamepad2.dpad_up;
        lastWindmillDown = gamepad2.dpad_down;
        resetOdometryAndMap();
    }

    @Override
    public void loop() {
        boolean feedRequested = gamepad2.right_bumper;
        boolean feedRequestedBeforeLoop = lastFeedRequested;
        updateWindmillFeedPower();
        updateOdometry();
        super.loop();
        updateTargetMap();
        double windmillPower = commandedWindmillPower();
        double sampleTime = getRuntime();
        boolean feedRunning = feedRequested && windmillPower != 0.0;
        boolean feedChanged = feedRunning != feedWasRunning;
        if (feedRequested && !feedRequestedBeforeLoop) {
            feedBurstId++;
            feedStartedAt = sampleTime;
            shotFramesThisBurst = 0;
            nextShotFrameAt = sampleTime;
        }
        if (feedRequested) {
            captureShotFrame(sampleTime, feedRunning);
        } else if (feedRequestedBeforeLoop) {
            saveShotFrameLog();
        }
        double logPeriod = gamepad2.right_bumper || gamepad2.left_bumper
                ? FEED_LOG_PERIOD_SECONDS : VIBRATION_LOG_PERIOD_SECONDS;
        if (feedChanged || vibrationLogTimer.seconds() >= logPeriod) {
            vibrationLogTimer.reset();
            double actualVelocity = launcher == null ? 0.0 : Math.abs(launcher.getVelocity());
            double actualRpm = launcher == null ? 0.0
                    : actualVelocity * 60.0 / launcher.getMotorType().getTicksPerRev();
            RobotLog.ii(TAG,
                    "FLYWHEEL alliance=%s target=%.0f actual=%.0f power=%.3f visible=%d range=%s feed=%d drive=%.3f/%.3f/%.3f/%.3f sticks=%.3f/%.3f/%.3f aim=%d time_s=%.3f windmill=%.4f actual_motor_rpm=%.2f feed_burst=%d feed_running=%d feed_elapsed_s=%.3f",
                    teleOpAllianceName(), launcherTargetVelocity,
                    actualVelocity,
                    launcher == null ? 0.0 : launcher.getPower(),
                    target.visible ? 1 : 0,
                    target.hasRange ? String.format(java.util.Locale.US, "%.2f", target.rangeInches)
                            : "none",
                    gamepad2.right_bumper ? 1 : 0,
                    diagnosticLeftFront == null ? 0.0 : diagnosticLeftFront.getPower(),
                    diagnosticRightFront == null ? 0.0 : diagnosticRightFront.getPower(),
                    diagnosticLeftBack == null ? 0.0 : diagnosticLeftBack.getPower(),
                    diagnosticRightBack == null ? 0.0 : diagnosticRightBack.getPower(),
                    gamepad1.left_stick_y, gamepad1.left_stick_x,
                    gamepad1.right_stick_x, gamepad2.a ? 1 : 0, sampleTime, windmillPower, actualRpm,
                    feedRunning || feedChanged ? feedBurstId : 0, feedRunning ? 1 : 0,
                    feedRunning || feedChanged ? sampleTime - feedStartedAt : 0.0);
        }
        feedWasRunning = feedRunning;
    }

    private void captureShotFrame(double sampleTime, boolean feedRunning) {
        if (sampleTime < nextShotFrameAt || shotFramesThisBurst >= MAX_SHOT_FRAMES_PER_BURST
                || shotFramesThisRun >= MAX_SHOT_FRAMES_PER_RUN || webcamPortal == null
                || webcamPortal.getCameraState() != VisionPortal.CameraState.STREAMING) return;

        nextShotFrameAt = sampleTime + SHOT_FRAME_INTERVAL_SECONDS;
        shotFramesThisRun++;
        String filename = "JimothyTeleOp-" + shotCaptureRunId + "-" + feedBurstId + "-" + (++shotFramesThisBurst);
        webcamPortal.saveNextFrameRaw(filename);

        AprilTagDetection detection = target.detection;
        double actualVelocity = launcher == null ? 0.0 : Math.abs(launcher.getVelocity());
        String entry = String.format(Locale.US,
                "SHOT_FRAME_REQUEST file=%s alliance=%s burst=%d elapsed=%.3f tag=%s tag_frame_ns=%d "
                        + "range=%.2f bearing=%.2f desired=%.2f yaw=%.2f pitch=%.2f roll=%.2f "
                        + "tag_x=%.2f tag_y=%.2f tag_z=%.2f velocity=%.0f target_velocity=%.0f ready=%b aim=%b feeding=%b",
                filename, teleOpAllianceName(), feedBurstId, sampleTime - feedStartedAt, target.name,
                detection == null ? 0L : detection.frameAcquisitionNanoTime,
                target.rangeInches, target.bearingDegrees, target.desiredBearingDegrees, target.yawDegrees,
                detection == null ? Double.NaN : detection.ftcPose.pitch, target.rollDegrees,
                detection == null ? Double.NaN : detection.ftcPose.x,
                detection == null ? Double.NaN : detection.ftcPose.y,
                detection == null ? Double.NaN : detection.ftcPose.z,
                actualVelocity, launcherTargetVelocity, lastReadyToShoot, gamepad2.a, feedRunning);
        shotFrameLog.append(entry).append('\n');
        RobotLog.ii(TAG, "%s", entry);
    }

    private void saveShotFrameLog() {
        if (shotFrameLog.length() == 0) return;
        File file = new File(Environment.getExternalStorageDirectory(),
                "JimothyTeleOp-" + shotCaptureRunId + "-" + feedBurstId + ".txt");
        try (FileWriter writer = new FileWriter(file)) {
            writer.write(shotFrameLog.toString());
        } catch (IOException e) {
            RobotLog.ee(TAG, "Could not save shot frame log %s: %s", file.getName(), e.getMessage());
        } finally {
            shotFrameLog.setLength(0);
        }
    }

    @Override
    public void stop() {
        super.stop();
        saveShotFrameLog();
    }

    private void updateWindmillFeedPower() {
        boolean up = gamepad2.dpad_up;
        boolean down = gamepad2.dpad_down;
        if (!gamepad2.right_bumper && !gamepad2.left_bumper && up != down) {
            if (up && !lastWindmillUp) {
                windmillPowerIndex = Math.min(windmillPowerIndex + 1, WINDMILL_FEED_POWERS.length - 1);
            } else if (down && !lastWindmillDown) {
                windmillPowerIndex = Math.max(windmillPowerIndex - 1, 0);
            }
        }
        lastWindmillUp = up;
        lastWindmillDown = down;
    }

    @Override
    protected void updateTurbo() {
        // Automatic distance control replaces the four manual speed presets in
        // this mode. With no usable tag, retain the current 45% default.
        turbo = false;
        launcherTargetVelocity = NORMAL_SHOOTER_FRACTION * launcherMaxVelocity * SHOOTER_SPEED_SCALE;
    }

    @Override
    protected void updateAutomaticShooterTarget() {
        target = findTargetWithMemory();
        if (target.hasRange) {
            double ticksPerRevolution = launcher == null
                    ? 1.0 : launcher.getMotorType().getTicksPerRev();
            launcherTargetVelocity = shooterVelocityForPose(target.rangeInches,
                    target.calibrationApproachDegrees, target.calibrationYawDegrees,
                    true, ticksPerRevolution);
        }
    }

    static double shooterVelocityForPose(double rangeInches, double rollDegrees,
                                         double yawDegrees, boolean useScoringCalibration,
                                         double ticksPerRevolution) {
        double velocity = shooterRpmForRange(rangeInches) * ticksPerRevolution / 60.0;
        if (!useScoringCalibration) return velocity;
        boolean corner = usesScoringCornerCalibration(rangeInches, rollDegrees);
        velocity *= scoringShooterSpeedScale(rangeInches, rollDegrees, yawDegrees, corner);
        if (corner) return velocity;
        velocity = blendEmpiricalShooterVelocity(rangeInches, rollDegrees, velocity);
        // The steep 61-inch batch ran slightly short. Taper toward the closer makes.
        double longShotWeight = Range.clip(Math.min((rangeInches - 57.0) / 3.0,
                (66.0 - rangeInches) / 5.0), 0.0, 1.0);
        velocity *= 1.0 + STEEP_LONG_SHOT_SPEED_INCREASE
                * steepApproachWeight(rollDegrees) * longShotWeight;
        // Red Scoring at 56–57 inches and -40 to -41 degrees still ran slightly high after the first trim.
        double midrangeWeight = Range.clip((4.0 - Math.abs(rangeInches - 56.5)) / 3.0, 0.0, 1.0);
        double verySteepWeight = Range.clip((-rollDegrees - 37.0) / 3.0, 0.0, 1.0);
        velocity *= 1.0 - VERY_STEEP_MIDRANGE_SPEED_REDUCTION
                * midrangeWeight * verySteepWeight;
        // Trim the 48-inch trial at about -22 degrees of roll and taper away from that pose.
        double closeRangeWeight = Range.clip((3.0 - Math.abs(rangeInches - 48.4)) / 2.0, 0.0, 1.0);
        double closeRollWeight = Range.clip((7.0 - Math.abs(rollDegrees + 22.0)) / 5.0, 0.0, 1.0);
        return velocity * (1.0 - CLOSE_OBLIQUE_SPEED_REDUCTION
                * closeRangeWeight * closeRollWeight);
    }

    private static double steepApproachWeight(double rollDegrees) {
        // The Red Audience trials at +36 degrees map to negative roll in the shared frame.
        return Range.clip((-rollDegrees - 29.0) / 6.0, 0.0, 1.0);
    }

    private static boolean usesScoringCornerCalibration(double rangeInches, double rollDegrees) {
        // The 640x480 corner trial was at 75.3 inches and +38.8 degrees of roll.
        return rangeInches >= 65.0 && rangeInches <= 85.0
                && rollDegrees >= 25.0 && rollDegrees <= 50.0;
    }

    private static double scoringShooterSpeedScale(double rangeInches, double rollDegrees,
                                                   double yawDegrees, boolean corner) {
        if (corner) return RED_SCORING_CORNER_SPEED_SCALE;
        double scale = frontShotSpeedScale(rangeInches, rollDegrees, yawDegrees);
        if (rangeInches >= 55.0 && rangeInches <= 70.0
                && rollDegrees >= -50.0 && rollDegrees <= -25.0) {
            scale = Math.min(scale, RED_SCORING_OPPOSITE_CORNER_SPEED_SCALE);
        }
        return scale;
    }

    private static double blendEmpiricalShooterVelocity(double rangeInches, double rollDegrees,
                                                         double targetVelocity) {
        // Wheel-RPM midpoint from scripts/fit_shooter_rpm_envelope.py, 32 labeled trials.
        double distance = (rangeInches - 52.0) / 10.0;
        double roll = rollDegrees / 30.0;
        double wheelRpm = 2548.7723 + 36.7044 * distance + 31.7261 * Math.abs(roll)
                + 0.3186 * roll + 6.5259 * distance * roll;
        double empiricalTicksPerSecond = wheelRpm * 28.0 / 60.0;
        // Taper the fit at the edges of the measured distance and roll coverage.
        double distanceWeight = Range.clip(Math.min((rangeInches - 43.0) / 2.0,
                (64.0 - rangeInches) / 2.0), 0.0, 1.0);
        double rollWeight = Range.clip((40.0 - Math.abs(rollDegrees)) / 3.0, 0.0, 1.0);
        double adjustment = Range.clip((empiricalTicksPerSecond - targetVelocity) * 0.5,
                -25.0, 25.0);
        return targetVelocity + adjustment * distanceWeight * rollWeight;
    }

    public static double shooterRpmForRange(double rangeInches) {
        if (rangeInches <= MID_DISTANCE_INCHES) {
            double ratio = Range.clip((rangeInches - CLOSE_DISTANCE_INCHES)
                    / (MID_DISTANCE_INCHES - CLOSE_DISTANCE_INCHES), 0.0, 1.0);
            return CLOSE_SHOOTER_RPM + ratio * (MID_SHOOTER_RPM - CLOSE_SHOOTER_RPM);
        }
        if (rangeInches <= LONG_DISTANCE_INCHES) {
            double ratio = Range.clip((rangeInches - MID_DISTANCE_INCHES)
                    / (LONG_DISTANCE_INCHES - MID_DISTANCE_INCHES), 0.0, 1.0);
            return MID_SHOOTER_RPM + ratio * (LONG_SHOOTER_RPM - MID_SHOOTER_RPM);
        }
        double ratio = Range.clip((rangeInches - LONG_DISTANCE_INCHES)
                / (FAR_DISTANCE_INCHES - LONG_DISTANCE_INCHES), 0.0, 1.0);
        return LONG_SHOOTER_RPM + ratio * (FAR_SHOOTER_RPM - LONG_SHOOTER_RPM);
    }

    @Override
    protected boolean shouldRunLauncher() {
        return true;
    }

    @Override
    protected Light targetIndicator(boolean readyToShoot) {
        if (!uprightTagVisible) {
            return Light.RED;
        }
        return readyToShoot ? Light.GREEN : Light.ORANGE;
    }

    @Override
    protected boolean useAuxiliaryIndicators() {
        return false;
    }

    @Override
    protected double windmillFeedReadyFraction() {
        return target.waitForFlywheelRecovery ? RED_SCORING_CORNER_FEED_RESUME_FRACTION : 0.0;
    }

    @Override
    protected double windmillFeedPauseFraction() {
        return target.waitForFlywheelRecovery ? READY_SPEED_FRACTION : 0.0;
    }

    @Override
    protected double leftBumperWindmillPower() {
        return -super.leftBumperWindmillPower();
    }

    @Override
    protected double leftTriggerWindmillPower(double trigger) {
        // The trigger controls the intake without interrupting idle reverse.
        return idleWindmillPower();
    }

    @Override
    protected double idleWindmillPower() {
        return Math.copySign(defaultIdleWindmillPower(), leftBumperWindmillPower());
    }

    @Override
    protected double assistedRotation(double manualRotation) {
        if (!gamepad2.a || Math.abs(manualRotation) > 0.05 || !target.hasRange) {
            filteredAimErrorDegrees = Double.NaN;
            return manualRotation;
        }

        double rawBearingError = target.bearingDegrees - target.desiredBearingDegrees;
        filteredAimErrorDegrees = Double.isNaN(filteredAimErrorDegrees)
                ? rawBearingError
                : AUTO_AIM_FILTER_ALPHA * rawBearingError
                + (1.0 - AUTO_AIM_FILTER_ALPHA) * filteredAimErrorDegrees;
        double aimErrorDegrees = filteredAimErrorDegrees;
        if (Math.abs(rawBearingError) <= AUTO_AIM_STOP_ERROR_DEGREES) {
            return 0.0;
        }
        if (Math.abs(aimErrorDegrees) <= AUTO_AIM_TOLERANCE_DEGREES
                || Math.signum(aimErrorDegrees) != Math.signum(rawBearingError)) {
            aimErrorDegrees = rawBearingError;
        }

        // Positive camera bearing requires the opposite drivetrain rotation
        // sign from the manual right-stick convention.
        double absoluteError = Math.abs(aimErrorDegrees);
        double gain = absoluteError > 15.0 ? AUTO_AIM_FAR_KP
                : absoluteError > 5.0 ? AUTO_AIM_MID_KP
                : AUTO_AIM_NEAR_KP;
        double rotation = Range.clip(-aimErrorDegrees * gain,
                -AUTO_AIM_MAX_POWER, AUTO_AIM_MAX_POWER);
        // Slow down on the latest camera error so the filter cannot delay settling.
        double settleError = Math.min(absoluteError, Math.abs(rawBearingError));
        double settleRatio = Range.clip((settleError - 0.75)
                / (RED_SCORING_SETTLE_START_DEGREES - 0.75), 0.0, 1.0);
        double approachPower = target.useRedScoringCornerCalibration
                ? RED_SCORING_CORNER_MIN_TURN_POWER : RED_SCORING_MIN_TURN_POWER;
        double minimumTurnPower = RED_SCORING_SETTLE_TURN_POWER
                + settleRatio * (approachPower - RED_SCORING_SETTLE_TURN_POWER);
        if (!target.useRedScoringCornerCalibration) {
            double travelRatio = Range.clip((settleError - RED_SCORING_SETTLE_START_DEGREES)
                    / (8.0 - RED_SCORING_SETTLE_START_DEGREES), 0.0, 1.0);
            minimumTurnPower += travelRatio
                    * (RED_SCORING_LARGE_ERROR_TURN_POWER - RED_SCORING_MIN_TURN_POWER);
        }
        if (Math.abs(rotation) < minimumTurnPower) {
            rotation = Math.copySign(minimumTurnPower, rotation);
        }
        return rotation;
    }

    @Override
    protected boolean showAprilTags() {
        // Refresh after the launcher command so readiness uses the latest pose
        // and measured flywheel velocity.
        target = findBestRedScoringTarget(true);
        double actualVelocity = launcher == null ? 0.0 : Math.abs(launcher.getVelocity());
        double ticksPerRevolution = launcher == null
                ? 1.0 : launcher.getMotorType().getTicksPerRev();
        double targetRpm = launcherTargetVelocity * 60.0 / ticksPerRevolution;
        double actualRpm = actualVelocity * 60.0 / ticksPerRevolution;
        boolean atSpeed = launcher != null
                && actualVelocity >= READY_SPEED_FRACTION * launcherTargetVelocity;
        double minimumReadyDistance = minimumReadyDistance(target);
        boolean distanceReady = target.hasRange
                && target.rangeInches >= minimumReadyDistance;
        boolean readyToShoot = isUpright(target.rollDegrees)
                && target.angleReady && distanceReady && atSpeed;
        boolean feedRequested = gamepad2.right_bumper;
        if (feedRequested && !lastFeedRequested) {
            burstStartRpm = Double.NaN;
        }
        if (feedRequested && launcher != null) {
            if (Double.isNaN(burstStartRpm) && commandedWindmillPower() != 0.0) {
                burstStartRpm = actualRpm;
                burstLowRpm = actualRpm;
            }
            if (!Double.isNaN(burstStartRpm)) {
                burstLowRpm = Math.min(burstLowRpm, actualRpm);
            }
        }

        if (readyToShoot && !lastReadyToShoot) {
            RobotLog.ii(TAG, "READY_TRANSITION alliance=%s red_to_green",
                    teleOpAllianceName());
        } else if (!readyToShoot && lastReadyToShoot) {
            RobotLog.ii(TAG, "READY_TRANSITION alliance=%s green_to_red",
                    teleOpAllianceName());
        }
        lastReadyToShoot = readyToShoot;
        if (feedRequested && !lastFeedRequested) {
            RobotLog.ii(TAG,
                    "SHOT range=%.1f minRange=%.1f targetRpm=%.0f actualRpm=%.0f bearing=%.1f bearingTarget=%.1f bearingMin=%.1f bearingMax=%.1f yawError=%.1f yawLimit=%.1f roll=%.1f ready=%d",
                    target.rangeInches, minimumReadyDistance, targetRpm, actualRpm,
                    target.bearingDegrees, target.desiredBearingDegrees,
                    target.allowedMinBearingDegrees, target.allowedMaxBearingDegrees,
                    target.yawFaceErrorDegrees, target.allowedYawErrorDegrees,
                    target.rollDegrees, readyToShoot ? 1 : 0);
            if (odometryAvailable) {
                RobotLog.ii(TAG,
                        "MAP_SHOT odoX=%.2f odoY=%.2f odoHeading=%.1f mapReady=%d mapRange=%.1f mapBearing=%.1f targetX=%.2f targetY=%.2f",
                        odometryX, odometryY, Math.toDegrees(odometryHeading),
                        targetMapReady ? 1 : 0, mappedRange(), mappedBearingDegrees(),
                        mappedTargetX, mappedTargetY);
            }
        }
        lastFeedRequested = feedRequested;

        telemetry.addData(teleOpAllianceName() + " target",
                target.visible ? target.name : "NOT VISIBLE");
        if (target.hasRange) {
            telemetry.addData("Target distance", "%.1f inches", target.rangeInches);
            telemetry.addData("Target angles", "bearing %+.1f, yaw %+.1f, roll %+.1f deg",
                    target.bearingDegrees, target.yawDegrees, target.rollDegrees);
            telemetry.addData("Yaw", "face error %.1f deg (informational)",
                    target.yawFaceErrorDegrees);
            telemetry.addData("Bearing calibration", "%+.1f <= %+.1f <= %+.1f deg; target %+.1f",
                    target.allowedMinBearingDegrees, target.bearingDegrees,
                    target.allowedMaxBearingDegrees, target.desiredBearingDegrees);
            telemetry.addData("Target approach angle", "camera %+.1f / mirrored calibration %+.1f deg",
                    target.rollDegrees, target.calibrationApproachDegrees);
            telemetry.addData("Minimum shooting distance", "%.1f inches (adjusted for target angle)",
                    minimumReadyDistance);
            telemetry.addData("A-button aim assist", "hold gp2 A; bearing error %+.1f deg",
                    target.bearingDegrees - target.desiredBearingDegrees);
        }
        telemetry.addData("Shooter readiness", "%.0f / %.0f ticks/s; %s",
                actualVelocity, launcherTargetVelocity,
                readyToShoot ? "READY - PRESS RB TO FEED" : "NOT READY");
        if (target.hasRange && !readyToShoot) {
            telemetry.addData("Waiting for", !isUpright(target.rollDegrees) ? "upright target"
                    : !target.angleReady ? "bearing alignment"
                    : !distanceReady ? "minimum shot distance" : "flywheel speed");
        }
        telemetry.addData("Shooter motor RPM", "Now %.1f | Target %.1f",
                actualRpm, targetRpm);
        telemetry.addData("Windmill feed power", "%.4f (%d/%d) | GP2 D-pad up/down between bursts",
                shootingWindmillPower(), windmillPowerIndex + 1, WINDMILL_FEED_POWERS.length);
        if (burstStartRpm > 0.0) {
            telemetry.addData("Speed drop this burst", "Start %.1f | Low %.1f | Drop %.0f%%",
                    burstStartRpm, burstLowRpm, 100.0 * (burstStartRpm - burstLowRpm) / burstStartRpm);
        }
        telemetry.addData("RPM calibration", "%.0fin=%.1f, %.0fin=%.1f, %.0fin=%.1f, %.0fin=%.1f",
                CLOSE_DISTANCE_INCHES, CLOSE_SHOOTER_RPM,
                MID_DISTANCE_INCHES, MID_SHOOTER_RPM,
                LONG_DISTANCE_INCHES, LONG_SHOOTER_RPM,
                FAR_DISTANCE_INCHES, FAR_SHOOTER_RPM);
        return readyToShoot;
    }

    private double minimumReadyDistance(TargetObservation observation) {
        return observation.hasRange
                ? interpolateApproachAngle(observation.calibrationApproachDegrees,
                NEGATIVE_45_MIN_DISTANCE_INCHES, ZERO_MIN_DISTANCE_INCHES,
                POSITIVE_45_MIN_DISTANCE_INCHES)
                : ZERO_MIN_DISTANCE_INCHES;
    }

    private static double interpolateApproachAngle(double angleDegrees,
                                                    double negative45Value,
                                                    double zeroValue,
                                                    double positive45Value) {
        double clampedAngle = Range.clip(angleDegrees, -45.0, 45.0);
        if (clampedAngle < 0.0) {
            double ratio = (clampedAngle + 45.0) / 45.0;
            return negative45Value + ratio * (zeroValue - negative45Value);
        }
        double ratio = clampedAngle / 45.0;
        return zeroValue + ratio * (positive45Value - zeroValue);
    }

    private void resetOdometryAndMap() {
        if (!odometryAvailable) return;
        previousLeftTicks = leftPod.getCurrentPosition();
        previousRightTicks = rightPod.getCurrentPosition();
        previousCenterTicks = -centerPod.getCurrentPosition();
        odometryX = 0.0;
        odometryY = 0.0;
        odometryHeading = 0.0;
        targetMapReady = false;
        mapAnchorFrames = 0;
        mapAnchorTargetXSum = 0.0;
        mapAnchorTargetYSum = 0.0;
        mappedTargetX = Double.NaN;
        mappedTargetY = Double.NaN;
        RobotLog.ii(TAG, "MAP_RESET start at farthest 0-degree shooting position");
    }

    private void updateOdometry() {
        if (!odometryAvailable) return;
        int currentLeft = leftPod.getCurrentPosition();
        int currentRight = rightPod.getCurrentPosition();
        int currentCenter = -centerPod.getCurrentPosition();
        double deltaLeft = (currentLeft - previousLeftTicks) / LEFT_TICKS_PER_INCH;
        double deltaRight = (currentRight - previousRightTicks) / RIGHT_TICKS_PER_INCH;
        double deltaCenter = (currentCenter - previousCenterTicks) / CENTER_TICKS_PER_INCH;
        previousLeftTicks = currentLeft;
        previousRightTicks = currentRight;
        previousCenterTicks = currentCenter;

        double deltaHeading = (deltaLeft - deltaRight) / POD_SPACING_INCHES;
        double forward = (deltaLeft + deltaRight) / 2.0;
        double lateral = deltaCenter - CENTER_POD_X_INCHES * deltaHeading;
        double midpointHeading = odometryHeading + deltaHeading / 2.0;
        odometryX += forward * Math.cos(midpointHeading)
                - lateral * Math.sin(midpointHeading);
        odometryY += forward * Math.sin(midpointHeading)
                + lateral * Math.cos(midpointHeading);
        odometryHeading = normalizeRadians(odometryHeading + deltaHeading);
    }

    private void updateTargetMap() {
        if (!odometryAvailable) return;
        boolean resetPressed = gamepad2.back;
        if (resetPressed && !lastMapResetButton) resetOdometryAndMap();
        lastMapResetButton = resetPressed;

        if (target.hasRange) {
            double bearingRadians = Math.toRadians(target.bearingDegrees);
            double relativeForward = target.rangeInches * Math.cos(bearingRadians);
            double relativeLateral = target.rangeInches * Math.sin(bearingRadians);
            double cosHeading = Math.cos(odometryHeading);
            double sinHeading = Math.sin(odometryHeading);
            double observedTargetX = odometryX
                    + relativeForward * cosHeading - relativeLateral * sinHeading;
            double observedTargetY = odometryY
                    + relativeForward * sinHeading + relativeLateral * cosHeading;

            if (!targetMapReady) {
                mapAnchorTargetXSum += observedTargetX;
                mapAnchorTargetYSum += observedTargetY;
                mapAnchorFrames++;
                if (mapAnchorFrames >= MAP_ANCHOR_FRAMES) {
                    mappedTargetX = mapAnchorTargetXSum / mapAnchorFrames;
                    mappedTargetY = mapAnchorTargetYSum / mapAnchorFrames;
                    targetMapReady = true;
                    RobotLog.ii(TAG, "MAP_ANCHORED frames=%d target=(%.2f,%.2f)",
                            mapAnchorFrames, mappedTargetX, mappedTargetY);
                }
            } else {
                double correctionError = Math.hypot(
                        observedTargetX - mappedTargetX,
                        observedTargetY - mappedTargetY);
                if (correctionError <= MAP_MAX_CORRECTION_ERROR_INCHES) {
                    mappedTargetX += MAP_CORRECTION_ALPHA
                            * (observedTargetX - mappedTargetX);
                    mappedTargetY += MAP_CORRECTION_ALPHA
                            * (observedTargetY - mappedTargetY);
                }
            }
        }

        telemetry.addData("Odometry map", targetMapReady
                ? "READY (gp2 BACK resets)" : "ANCHORING %d/%d - hold still",
                mapAnchorFrames, MAP_ANCHOR_FRAMES);
        telemetry.addData("Odometry pose", "x %.1f, y %.1f, heading %+.1f deg",
                odometryX, odometryY, Math.toDegrees(odometryHeading));
        if (targetMapReady) {
            telemetry.addData("Mapped target", "range %.1f, bearing %+.1f deg",
                    mappedRange(), mappedBearingDegrees());
            telemetry.addData("Camera vs map", "range %.1f / %.1f, bearing %+.1f / %+.1f",
                    target.rangeInches, mappedRange(), target.bearingDegrees,
                    mappedBearingDegrees());
        }
    }

    private double mappedRange() {
        if (!targetMapReady) return Double.NaN;
        return Math.hypot(mappedTargetX - odometryX, mappedTargetY - odometryY);
    }

    private double mappedBearingDegrees() {
        if (!targetMapReady) return Double.NaN;
        double deltaX = mappedTargetX - odometryX;
        double deltaY = mappedTargetY - odometryY;
        double relativeForward = Math.cos(odometryHeading) * deltaX
                + Math.sin(odometryHeading) * deltaY;
        double relativeLateral = -Math.sin(odometryHeading) * deltaX
                + Math.cos(odometryHeading) * deltaY;
        return Math.toDegrees(Math.atan2(relativeLateral, relativeForward));
    }

    private static double normalizeRadians(double angle) {
        while (angle > Math.PI) angle -= 2.0 * Math.PI;
        while (angle <= -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }

    private TargetObservation findBestRedScoringTarget(boolean reportDetections) {
        uprightTagVisible = false;
        if (reportDetections) {
            telemetry.addData("Camera", webcamPortal == null
                    ? "Webcam unavailable" : webcamPortal.getCameraState());
        }
        if (aprilTags == null || webcamPortal == null) {
            return TargetObservation.none();
        }

        TargetObservation best = TargetObservation.none();
        List<AprilTagDetection> detections = aprilTags.getDetections();
        if (reportDetections) {
            telemetry.addData("AprilTag detections", detections.size());
        }
        for (AprilTagDetection detection : detections) {
            boolean allianceTarget = false;
            boolean mirroredTarget = false;
            String name = defaultTargetName();
            String identity = detection.getClass().getSimpleName();
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                name = cluster.metadata == null ? "unknown cluster" : cluster.metadata.name;
                if (reportDetections) {
                    identity = name + " (" + cluster.percentClusterFound + "% visible)";
                }
                // The SDK cluster solver returns the cluster-origin pose, not
                // the center of whichever member tag happened to be visible.
                // Its registered member offsets reconstruct the same physical
                // target center at 25%, 50%, 75%, or 100% visibility.
                allianceTarget = isTeleOpTargetCluster(name)
                        && cluster.percentClusterFound >= MIN_CLUSTER_VISIBILITY_PERCENT;
                mirroredTarget = isMirroredTargetCluster(name);
            } else if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                allianceTarget = isTeleOpTargetSingleTag(single.id);
                mirroredTarget = isMirroredTargetSingleTag(single.id);
                name = single.metadata == null
                        ? targetNameForSingleTag(single.id) + " tag " + single.id
                        : single.metadata.name;
                if (reportDetections) {
                    identity = "ID " + single.id + " (" + name + ")";
                }
            }

            boolean hasRange = detection.ftcPose != null
                    && Double.isFinite(detection.ftcPose.range)
                    && detection.ftcPose.range > 0.0
                    && Double.isFinite(detection.ftcPose.bearing)
                    && Double.isFinite(detection.ftcPose.roll)
                    && Double.isFinite(detection.ftcPose.yaw);
            boolean accepted = allianceTarget && hasRange;
            if (reportDetections) {
                String status = !allianceTarget ? "outside target filter"
                        : !hasRange ? "no usable distance" : "eligible for aim";
                if (detection.ftcPose == null) {
                    telemetry.addData("Tag " + identity, "%s | no pose", status);
                } else {
                    telemetry.addData("Tag " + identity,
                            "%s | %.1f in | bearing %+.1f° | roll %+.1f°",
                            status, detection.ftcPose.range, detection.ftcPose.bearing,
                            detection.ftcPose.roll);
                }
            }
            if (!accepted) {
                continue;
            }

            uprightTagVisible |= isUpright(detection.ftcPose.roll);
            double rangeInches = detection.ftcPose.range;
            double rollDegrees = detection.ftcPose.roll;
            TargetObservation candidate = new TargetObservation(name,
                    rangeInches, detection.ftcPose.bearing, detection.ftcPose.yaw,
                    rollDegrees, mirroredTarget, detection);
            if (!best.hasRange
                    || Math.abs(candidate.bearingDegrees) < Math.abs(best.bearingDegrees)) {
                best = candidate;
            }
        }
        return best;
    }

    private static boolean isUpright(double rollDegrees) {
        // Allow angled approaches while rejecting sideways and inverted targets.
        return Math.abs(Math.IEEEremainder(rollDegrees, 360.0)) < 90.0;
    }

    private static double frontShotSpeedScale(double rangeInches, double rollDegrees,
                                              double yawDegrees) {
        // Blend the speed correction out beyond the calibrated distances.
        double distanceWeight = Range.clip(Math.min((rangeInches - 40.0) / 3.0,
                (60.0 - rangeInches) / 5.0), 0.0, 1.0);
        double obliquenessDegrees = Math.max(Math.abs(rollDegrees), yawFaceError(yawDegrees));
        // Trials around 51 inches still overshot at 17.5 and 22 degrees with partial correction.
        double frontWeight = Range.clip((32.0 - obliquenessDegrees) / 10.0, 0.0, 1.0);
        // At 47–57 inches, the angled trials overshot as the front correction faded.
        // Extend the correction across both approach directions and taper beyond the trials.
        double angledDistanceWeight = Range.clip(Math.min((rangeInches - 43.0) / 4.0,
                (60.0 - rangeInches) / 5.5), 0.0, 1.0);
        double angledPoseWeight = Range.clip((45.0 - obliquenessDegrees) / 7.0, 0.0, 1.0);
        double angleWeight = Math.max(frontWeight, 0.90 * angledDistanceWeight * angledPoseWeight);
        // The 43.5-inch bursts hit low at the same speed that cleared at 47.7 inches.
        double distanceRatio = Range.clip((rangeInches - RED_SCORING_CLOSE_TRIAL_INCHES)
                / (RED_SCORING_FRONT_TRIAL_INCHES - RED_SCORING_CLOSE_TRIAL_INCHES), 0.0, 1.0);
        double frontScale = RED_SCORING_CLOSE_SPEED_SCALE
                + distanceRatio * (RED_SCORING_FRONT_SPEED_SCALE - RED_SCORING_CLOSE_SPEED_SCALE);
        // Aligned bursts at 58–63 inches and 32–37 degrees of roll still overshot.
        double longPoseWeight = longObliqueWeight(rangeInches, obliquenessDegrees);
        // The aligned 58-inch trial still overshot at nearly 40 degrees of negative roll.
        double negativeRollWeight = longObliqueWeight(rangeInches, Math.min(-rollDegrees, 38.0))
                * Range.clip((47.0 + rollDegrees) / 6.0, 0.0, 1.0);
        double correctionWeight = Math.max(distanceWeight * angleWeight,
                0.35 * Math.max(longPoseWeight, negativeRollWeight) + 0.20 * negativeRollWeight);
        return 1.0 + correctionWeight * (frontScale - 1.0);
    }

    private static double longObliqueWeight(double rangeInches, double angleDegrees) {
        double distanceWeight = Range.clip(Math.min((rangeInches - 54.0) / 4.0,
                (70.0 - rangeInches) / 6.0), 0.0, 1.0);
        double angleWeight = Range.clip(Math.min((angleDegrees - 25.0) / 7.0,
                (45.0 - angleDegrees) / 7.0), 0.0, 1.0);
        return distanceWeight * angleWeight;
    }

    private static double yawFaceError(double yawDegrees) {
        return Math.abs(Math.IEEEremainder(yawDegrees, 180.0));
    }

    private TargetObservation findTargetWithMemory() {
        TargetObservation liveTarget = findBestRedScoringTarget(false);
        long now = System.nanoTime();
        if (liveTarget.hasRange) {
            lastValidTarget = liveTarget;
            lastValidTargetNanos = now;
            return liveTarget;
        }
        double ageSeconds = (now - lastValidTargetNanos) / 1_000_000_000.0;
        if (lastValidTarget.hasRange && ageSeconds <= TARGET_MEMORY_SECONDS) {
            return lastValidTarget;
        }
        return TargetObservation.none();
    }

    @Override
    protected String controlsDescription() {
        return "RED TELEOP: shooter auto speed; RB feeds; hold gp2 A for nearby aim assist";
    }

    protected String defaultTargetName() {
        return "RED SCORING";
    }

    protected String teleOpAllianceName() {
        return "Red";
    }

    protected boolean isTeleOpTargetCluster(String name) {
        return name.equalsIgnoreCase("RED SCORING")
                || name.equalsIgnoreCase("RED AUDIENCE");
    }

    protected boolean isMirroredTargetCluster(String name) {
        return name.equalsIgnoreCase("RED AUDIENCE");
    }

    protected boolean isTeleOpTargetSingleTag(int id) {
        return id >= 30 && id <= 37;
    }

    protected boolean isMirroredTargetSingleTag(int id) {
        return id >= 34 && id <= 37;
    }

    protected String targetNameForSingleTag(int id) {
        return id <= 33 ? "RED SCORING" : "RED AUDIENCE";
    }

    static double desiredBearingForPose(double rangeInches, double bearingDegrees,
                                        double rollDegrees, double yawDegrees, boolean mirroredTarget) {
        double calibrationApproachDegrees = mirroredTarget ? -rollDegrees : rollDegrees;
        double baseDesiredBearing = interpolateApproachAngle(
                calibrationApproachDegrees,
                NEGATIVE_45_TARGET_BEARING_DEGREES, ZERO_TARGET_BEARING_DEGREES,
                POSITIVE_45_TARGET_BEARING_DEGREES);
        double desiredBearing = baseDesiredBearing;
        double longLeftWeight = longObliqueWeight(rangeInches, -calibrationApproachDegrees);
        double positiveRollTrimWeight = positiveRollAimWeight(rangeInches, calibrationApproachDegrees);
        // The first trim helped near +28 degrees, but at +31 degrees all five still missed right.
        double steepRollWeight = Range.clip((calibrationApproachDegrees - 28.0) / 3.0, 0.0, 1.0)
                * Range.clip((38.0 - calibrationApproachDegrees) / 7.0, 0.0, 1.0);
        if (usesScoringCornerCalibration(rangeInches, calibrationApproachDegrees)) {
            desiredBearing += RED_SCORING_CORNER_BEARING_TRIM_DEGREES;
        } else {
            desiredBearing -= RED_SCORING_LONG_LEFT_TRIM_DEGREES * longLeftWeight;
            desiredBearing -= (RED_SCORING_POSITIVE_ROLL_LEFT_TRIM_DEGREES
                    + RED_SCORING_STEEP_ROLL_EXTRA_LEFT_TRIM_DEGREES * steepRollWeight)
                    * positiveRollTrimWeight;
        }
        // The steep approach missed toward the same side at 54, 57 and 61 inches.
        double steepAimWeight = Range.clip(Math.min((rangeInches - 50.0) / 4.0,
                (66.0 - rangeInches) / 5.0), 0.0, 1.0);
        desiredBearing += STEEP_APPROACH_BEARING_TRIM_DEGREES
                * steepApproachWeight(calibrationApproachDegrees) * steepAimWeight;
        double cameraBearingTarget = mirroredTarget ? -desiredBearing : desiredBearing;
        // Yaw minus bearing measures the approach from the tag's face normal.
        // Positive approach means the robot is on the left and needs less target bearing.
        double sideAimTrim = Range.clip((bearingDegrees - yawDegrees) * SIDE_AIM_TRIM_PER_DEGREE,
                -MAX_SIDE_AIM_TRIM_DEGREES, MAX_SIDE_AIM_TRIM_DEGREES);
        return cameraBearingTarget + sideAimTrim - SHOT_AIM_LEFT_DEGREES;
    }

    private static double positiveRollAimWeight(double rangeInches, double calibrationApproachDegrees) {
        // At 55 inches and +29 degrees all five missed right with bearing on target.
        double nearPositiveRollWeight = Range.clip(Math.min((rangeInches - 50.0) / 4.0,
                (61.0 - rangeInches) / 5.0), 0.0, 1.0)
                * Range.clip((calibrationApproachDegrees - 24.0) / 4.0, 0.0, 1.0);
        // At 64 inches and +35 degrees the first trim had faded and shots landed 3 inches right.
        double farPositiveRollWeight = Range.clip(Math.min((rangeInches - 56.0) / 3.0,
                (70.0 - rangeInches) / 5.0), 0.0, 1.0)
                * Range.clip((calibrationApproachDegrees - 30.0) / 3.0, 0.0, 1.0);
        return Math.max(nearPositiveRollWeight, farPositiveRollWeight);
    }

    private static final class TargetObservation {
        final boolean visible;
        final boolean hasRange;
        final String name;
        final double rangeInches;
        final double bearingDegrees;
        final double yawDegrees;
        final double rollDegrees;
        final double calibrationApproachDegrees;
        final double calibrationYawDegrees;
        final double yawFaceErrorDegrees;
        final double allowedYawErrorDegrees;
        final double desiredBearingDegrees;
        final double allowedMinBearingDegrees;
        final double allowedMaxBearingDegrees;
        final boolean angleReady;
        final boolean useRedScoringCornerCalibration;
        final boolean waitForFlywheelRecovery;
        final AprilTagDetection detection;

        TargetObservation(String name, double rangeInches, double bearingDegrees,
                          double yawDegrees, double rollDegrees,
                          boolean mirroredTarget,
                          AprilTagDetection detection) {
            this.visible = true;
            this.hasRange = true;
            this.name = name;
            this.rangeInches = rangeInches;
            this.bearingDegrees = bearingDegrees;
            this.yawDegrees = yawDegrees;
            this.rollDegrees = rollDegrees;
            this.detection = detection;
            this.calibrationApproachDegrees = mirroredTarget
                    ? -rollDegrees : rollDegrees;
            this.calibrationYawDegrees = mirroredTarget ? -yawDegrees : yawDegrees;
            this.useRedScoringCornerCalibration = usesScoringCornerCalibration(
                    rangeInches, calibrationApproachDegrees);
            this.waitForFlywheelRecovery = useRedScoringCornerCalibration
                    || scoringShooterSpeedScale(rangeInches, calibrationApproachDegrees,
                            calibrationYawDegrees, false) < 1.0;
            this.yawFaceErrorDegrees = yawFaceError(yawDegrees);
            double distanceRatio = Range.clip(
                    (rangeInches - CLOSE_DISTANCE_INCHES)
                            / (FAR_DISTANCE_INCHES - CLOSE_DISTANCE_INCHES),
                    0.0, 1.0);
            this.allowedYawErrorDegrees = NEAR_MAX_YAW_ERROR_DEGREES
                    + distanceRatio * (FAR_MAX_YAW_ERROR_DEGREES
                    - NEAR_MAX_YAW_ERROR_DEGREES);
            this.desiredBearingDegrees = desiredBearingForPose(
                    rangeInches, bearingDegrees, rollDegrees, yawDegrees, mirroredTarget);
            double longLeftWeight = longObliqueWeight(rangeInches, -calibrationApproachDegrees);
            double positiveRollTrimWeight = positiveRollAimWeight(rangeInches, calibrationApproachDegrees);
            double baseLeftTolerance = interpolateApproachAngle(
                    calibrationApproachDegrees,
                    NEGATIVE_45_LEFT_TOLERANCE_DEGREES,
                    ZERO_LEFT_TOLERANCE_DEGREES,
                    POSITIVE_45_LEFT_TOLERANCE_DEGREES);
            double baseRightTolerance = interpolateApproachAngle(
                    calibrationApproachDegrees,
                    NEGATIVE_45_RIGHT_TOLERANCE_DEGREES,
                    ZERO_RIGHT_TOLERANCE_DEGREES,
                    POSITIVE_45_RIGHT_TOLERANCE_DEGREES);
            double leftTolerance = mirroredTarget
                    ? baseRightTolerance : baseLeftTolerance;
            double rightTolerance = mirroredTarget
                    ? baseLeftTolerance : baseRightTolerance;
            if (useRedScoringCornerCalibration) {
                leftTolerance = RED_SCORING_CORNER_AIM_TOLERANCE_DEGREES;
                rightTolerance = RED_SCORING_CORNER_AIM_TOLERANCE_DEGREES;
            } else {
                double tolerance = AUTO_AIM_TOLERANCE_DEGREES
                        + Math.max(longLeftWeight, positiveRollTrimWeight)
                        * (RED_SCORING_LONG_AIM_TOLERANCE_DEGREES - AUTO_AIM_TOLERANCE_DEGREES);
                leftTolerance = Math.min(leftTolerance, tolerance);
                rightTolerance = Math.min(rightTolerance, tolerance);
            }
            this.allowedMinBearingDegrees = desiredBearingDegrees - leftTolerance;
            this.allowedMaxBearingDegrees = desiredBearingDegrees + rightTolerance;
            this.angleReady = bearingDegrees >= allowedMinBearingDegrees
                    && bearingDegrees <= allowedMaxBearingDegrees;
        }

        private TargetObservation() {
            visible = false;
            hasRange = false;
            name = "NONE";
            rangeInches = Double.NaN;
            bearingDegrees = Double.NaN;
            yawDegrees = Double.NaN;
            rollDegrees = Double.NaN;
            calibrationApproachDegrees = Double.NaN;
            calibrationYawDegrees = Double.NaN;
            yawFaceErrorDegrees = Double.NaN;
            allowedYawErrorDegrees = Double.NaN;
            desiredBearingDegrees = Double.NaN;
            allowedMinBearingDegrees = Double.NaN;
            allowedMaxBearingDegrees = Double.NaN;
            angleReady = false;
            useRedScoringCornerCalibration = false;
            waitForFlywheelRecovery = false;
            detection = null;
        }

        static TargetObservation none() {
            return new TargetObservation();
        }
    }
}
