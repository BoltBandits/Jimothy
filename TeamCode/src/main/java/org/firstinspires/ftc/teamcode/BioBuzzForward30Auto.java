package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.students.FlowerArmSystem;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Main autonomous with intake curves imported from the Pedro visualizer. */
@Autonomous(name = "Red 2 - Autonomous Mode", group = "1 Red")
public class BioBuzzForward30Auto extends LinearOpMode {
    private static final String TAG = "JimothyAuto";
    private static final int LIMELIGHT_PIPELINE = 0;
    private static final long LIMELIGHT_MAX_STALENESS_MS = 250;
    // Match the detector pipeline's 20% threshold so the approach log retains
    // the lower-confidence pollen that completes the vertical flower column.
    private static final double LIMELIGHT_MIN_CONFIDENCE = 0.20;
    private static final double LIMELIGHT_MIN_AREA_PERCENT = 0.03;
    private static final double LIMELIGHT_DISTANCE_SCALE = 30.0;
    private static final double LIMELIGHT_CAMERA_RIGHT_INCHES = 6.5;
    // Updated from measured wall-approach runs: +1.5 degrees stops the lateral
    // correction before the robot overshoots to the flower's right side.
    private static final double POLLEN_COLUMN_TARGET_TX_DEGREES = 1.5;
    private static final double POLLEN_COLUMN_MAX_TX_SPREAD_DEGREES = 3.0;
    private static final double POLLEN_COLUMN_MIN_TY_SPREAD_DEGREES = 6.0;
    private static final double POLLEN_COLUMN_MAX_TY_SPREAD_DEGREES = 14.0;
    private static final double POLLEN_COLUMN_MIN_MEMBER_AREA_PERCENT = 0.05;
    private static final double POLLEN_COLUMN_MIN_GUIDANCE_TX_DEGREES = -5.0;
    private static final double POLLEN_COLUMN_MAX_GUIDANCE_TX_DEGREES = 8.0;
    private static final double POLLEN_COLUMN_STRAFE_KP = 0.020;
    private static final double POLLEN_COLUMN_MIN_STRAFE = 0.16;
    private static final double POLLEN_COLUMN_MAX_STRAFE = 0.18;
    private static final long POLLEN_COLUMN_HOLD_MS = 350;
    private static final double POLLEN_ALIGNMENT_TOLERANCE_DEGREES = 0.7;
    private static final int POLLEN_ALIGNMENT_STABLE_FRAMES = 1;
    private static final double POLLEN_ALIGNMENT_TIMEOUT_SECONDS = 4.0;
    // During the second approach, translation previously outran the roughly
    // 170-degree heading change and the flower entered view too late.
    private static final double SECOND_APPROACH_LARGE_HEADING_ERROR_RADIANS =
            Math.toRadians(35.0);
    private static final double SECOND_APPROACH_TRANSLATION_SCALE_WHILE_TURNING = 0.55;
    private static final double SECOND_APPROACH_TURN_KP = 1.35;
    private static final double SECOND_APPROACH_MAX_TURN_POWER = 0.90;
    private static final double LEFT_TICKS_PER_INCH = 503.47;
    private static final double RIGHT_TICKS_PER_INCH = 504.53;
    private static final double CENTER_TICKS_PER_INCH = 510.30;
    private static final double POD_SPACING_INCHES = 12.10;
    private static final double CENTER_POD_X_INCHES = -6.56;

    private static final double TRANSLATION_KP = 0.075;
    private static final double HEADING_KP = 0.90;
    private static final double MAX_FORWARD_POWER = 1.00;
    private static final double MAX_STRAFE_POWER = 1.00;
    private static final double MIN_FORWARD_POWER = 0.10;
    private static final double MIN_STRAFE_POWER = 0.16;
    // Enough authority to overcome drivetrain static friction during final
    // heading corrections without changing any pose target or tolerance.
    private static final double MIN_TURN_POWER = 0.19;
    private static final double MAX_TURN_POWER = 0.70;
    private static final double POSITION_TOLERANCE_INCHES = 1.25;
    private static final double HEADING_TOLERANCE_RADIANS = Math.toRadians(2.0);
    private static final double WAYPOINT_TIMEOUT_SECONDS = 22.0;
    // Tune the two autonomous shooting positions independently.
    private static final double FIRST_SHOOTER_SPEED_FRACTION = 0.48;
    private static final double SECOND_SHOOTER_SPEED_FRACTION = 0.47;
    private static final double RED_DEFAULT_SHOOTER_SPEED_SCALE = 0.95;
    private static final double MAIN_OPENING_NOMINAL_RANGE_INCHES = 26.3;
    private static final double SECOND_SHOT_NOMINAL_RANGE_INCHES = 26.0;
    private static final double SHOOTER_READY_FRACTION_OF_TARGET = 0.97;
    private static final double OPENING_SHOOTER_READY_FRACTION_OF_TARGET = 0.95;
    private static final double SHOOTER_SPINUP_TIMEOUT_SECONDS = 3.0;
    private static final double SHOOTING_SECONDS = 4.0;
    private static final double OPENING_FEED_SECONDS = 3.3;
    private static final double SECOND_SHOT_TAG_TIMEOUT_SECONDS = 2.0;
    private static final double SECOND_SHOT_AIM_WINDOW_SECONDS = 0.75;
    private static final long OPENING_INIT_FRAME_MAX_AGE_NANOS = 400_000_000L;
    private static final double OPENING_INIT_MAX_HEADING_CORRECTION_DEGREES = 5.0;
    private static final double RED_FINAL_SHOT_AIM_WINDOW_SECONDS = 0.85;
    private static final double RED_COLLECTION_AIM_MAX_TURN = 0.18;
    private static final double RED_INTAKE_JOG_MIN_FORWARD_POWER = 0.25;
    private static final double RED_FLOWER_JOG_INCHES = 3.0;
    private static final long RED_COLLECTION_MAX_FRAME_HOLD_NANOS = 200_000_000L;
    private static final double CAMERA_CAPTURE_INTERVAL_SECONDS = 1.0;
    private static final double CAMERA_AIM_CAPTURE_INTERVAL_SECONDS = 0.35;
    private static final int MAX_CAMERA_CAPTURES_PER_RUN = 32;
    private static final long SECOND_SHOT_TURN_PULSE_NANOS = 70_000_000L;
    private static final double CAMERA_AIM_TOLERANCE_DEGREES = 2.0;
    private static final double SECOND_CAMERA_AIM_TOLERANCE_DEGREES = 3.0;
    private static final double TRACKED_SECOND_CAMERA_AIM_TOLERANCE_DEGREES = 2.0;
    private static final double PARK_CAMERA_AIM_TOLERANCE_DEGREES = 0.75;
    private static final double TRACKED_PARK_SHOOTER_SPEED_SCALE = 0.975;
    private static final double TRACKED_SHOT_PAUSE_SPEED_FRACTION = 0.95;
    private static final double TRACKED_SHOT_MAX_SPEED_FRACTION = 1.04;
    private static final double TRACKED_SHOT_PAUSE_HIGH_SPEED_FRACTION = 1.06;
    private static final double TRACKED_SHOT_SPEED_FILTER_ALPHA = 0.25;
    // Gain scheduling gets through large errors quickly but reduces authority
    // near the target, where delayed camera frames previously caused overshoot.
    private static final double CAMERA_AIM_FAR_KP = 0.012;
    private static final double CAMERA_AIM_MID_KP = 0.008;
    private static final double CAMERA_AIM_NEAR_KP = 0.004;
    private static final double CAMERA_AIM_MIN_TURN = 0.080;
    private static final double CAMERA_AIM_MAX_TURN = 0.16;
    private static final double SECOND_CAMERA_AIM_TURN_SCALE = 1.65;
    private static final double SECOND_CAMERA_AIM_MAX_TURN = 0.30;
    private static final int CAMERA_AIM_STABLE_FRAMES = 2;
    private static final int MIN_TARGET_CLUSTER_VISIBILITY_PERCENT = 25;
    private static final double CLOSE_DISTANCE_INCHES = 30.0;
    private static final double MID_DISTANCE_INCHES = 34.0;
    private static final double LONG_DISTANCE_INCHES = 40.0;
    private static final double FAR_DISTANCE_INCHES = 120.0;
    // Slightly reduced after shots consistently landed high. Keep the full
    // AprilTag range interpolation, but subtract 0.5 RPM at every anchor.
    private static final double CLOSE_SHOOTER_RPM = 28.5;
    private static final double MID_SHOOTER_RPM = 31.0;
    private static final double LONG_SHOOTER_RPM = 32.5;
    private static final double FAR_SHOOTER_RPM = 33.7;
    private static final String GOBILDA_LIGHT_HUB = "Expansion Hub 2";
    private static final int GOBILDA_LIGHT_PORT = 0;
    private static final double GOBILDA_OFF = 0.0;
    private static final double GOBILDA_RED = 0.279;
    private static final double GOBILDA_ORANGE = 0.333;
    private static final double GOBILDA_GREEN = 0.500;
    // Originally 25% into the final diagonal leg. Preserve that late arm raise
    // at the equivalent fraction of the combined approach's travel distance.
    private static final double SECOND_INTAKE_ARM_RAISE_PROGRESS = 0.25;
    private static final long ARM_LOWER_SETTLE_MS = 250;
    private static final long ARM_RAISE_SETTLE_MS = 1000;
    private static final double INTAKE_NUDGE_DISTANCE_INCHES = 1.0;
    private static final double SECOND_INTAKE_REPOSITION_DISTANCE_INCHES = 3.0;
    private static final long SECOND_INTAKE_START_DELAY_MS = 2000;
    private static final double INTAKE_NUDGE_POWER = 0.30;
    private static final double FAST_INTAKE_NUDGE_POWER = 0.50;
    private static final double INTAKE_NUDGE_TIMEOUT_SECONDS = 1.0;
    private static final double SECOND_INTAKE_X_INCHES = -121.07;
    private static final double SECOND_INTAKE_Y_INCHES = -15.38;
    private static final double SECOND_INTAKE_HEADING_DEGREES = -170.0;
    private static final double SECOND_SHOOTING_RIGHT_OFFSET_INCHES = 2.0;
    private static final double RED_FIRST_INTAKE_X_INCHES = -9.70;
    private static final double RED_FIRST_INTAKE_Y_INCHES = -47.38;
    private static final double RED_FIRST_INTAKE_HEADING_DEGREES = 2.7;
    private static final double RED_FIRST_INTAKE_FINISH_X_INCHES = -2.16;
    private static final double RED_FIRST_INTAKE_FINISH_Y_INCHES = -47.32;
    private static final double RED_FIRST_INTAKE_FINISH_HEADING_DEGREES = 0.0;
    private static final double RED_FIRST_INTAKE_TIMEOUT_SECONDS = 2.0;
    private static final double RED_SECOND_CAPTURE_X_INCHES = -110.10;
    private static final double RED_SECOND_CAPTURE_Y_INCHES = -8.51;
    private static final double RED_SECOND_CAPTURE_HEADING_DEGREES = -167.4;
    private static final double RED_SECOND_CAPTURE_FORWARD_INCHES = 8.0;
    private static final double RED_FLOWER_PARK_RETREAT_INCHES = 5.0;
    private static final double RED_FLOWER_ARM_CLEARANCE_INCHES = 3.0;
    private static final double RED_FLOWER_LATERAL_SHIFT_INCHES = 5.0;
    private static final double RED_FLOWER_INTAKE_HEADING_DEGREES = 180.0;
    private static final double RED_FLOWER_INTAKE_AIM_TRIM_DEGREES = 4.0;
    private static final double SECOND_SHOOTING_X_INCHES = -120.80;
    private static final double SECOND_SHOOTING_Y_INCHES = -0.90;
    private static final double SECOND_SHOOTING_CAPTURED_HEADING_DEGREES = -180.0;
    private static final double SECOND_SHOOTING_POSE_TIMEOUT_SECONDS = 4.0;
    private static final double RED_SECOND_SHOOTING_DRIVE_TIMEOUT_SECONDS = 7.0;
    private static final double HIVE_APPROACH_SHIFT_INCHES = 5.0;
    // CAD bounds of the near-side hive structure, conservatively treated as a solid.
    private static final double HIVE_NEAR_EDGE_FIELD_X = 46.03692;
    private static final double HIVE_REAR_FOOT_FIELD_Y = 90.15063;
    private static final double HIVE_APPROACH_HALF_FOOTPRINT_INCHES = 10.5;
    private static final double SECOND_SHOOTING_HEADING_TIMEOUT_SECONDS = 2.0;
    // Fresh high-speed curve from the intake area; these are look-ahead points,
    // not stops, and do not replay the hand-pushed recorded route.
    private static final double FAST_SECOND_PATH_WAYPOINT_1_X = -50.58;
    private static final double FAST_SECOND_PATH_WAYPOINT_1_Y = -33.65;
    private static final double FAST_SECOND_PATH_WAYPOINT_1_HEADING = 2.6;
    private static final double FAST_SECOND_PATH_WAYPOINT_2_X = -94.83;
    private static final double FAST_SECOND_PATH_WAYPOINT_2_Y = -18.08;
    private static final double FAST_SECOND_PATH_WAYPOINT_2_HEADING = 130.5;
    private static final double AFTER_SHOOTING_HEADING_DEGREES = -86.4;
    private static final double BACK_AFTER_SHOOTING_INCHES = 6.0;
    // Restored original left-side collection approach after the first shot.
    private static final double AFTER_SHOOTING_X_INCHES = 2.67;
    private static final double AFTER_SHOOTING_Y_INCHES = -71.16;
    private static final double INTAKE_APPROACH_RIGHT_INCHES = 3.0;
    private static final double INTAKE_FORWARD_DISTANCE_INCHES = 6.7;
    private static final double INTAKE_FORWARD_TOLERANCE_INCHES = 0.25;
    private static final double INTAKE_FORWARD_POWER = 0.60;
    private static final double INTAKE_FORWARD_TIMEOUT_SECONDS = 2.0;
    private static final double INTAKE_AFTER_DRIVE_SECONDS = 0.25;
    // Shift the return curve left from the robot's intake-facing perspective
    // to provide more clearance around the flower.
    private static final double FINAL_X_INCHES = 25.23;
    private static final double FINAL_Y_INCHES = 13.53;
    // The pre-wall run centered the robot on the flower at about X=42, leaving
    // the desired left intake wheel roughly 7 inches too far right. Shift the
    // pre-wall and final targets robot-left (approximately field-X negative).
    private static final double SECOND_FINAL_X_INCHES = 31.95;
    private static final double SECOND_FINAL_Y_INCHES = 51.95;
    private static final double SECOND_PREWALL_Y_INCHES = 40.0;
    private static final double SECOND_FINAL_APPROACH_TIMEOUT_SECONDS = 5.0;
    private static final double SECOND_SHOOTING_HEADING_DEGREES = -180.0;
    private static final double SECOND_POSITION_INTAKE_LEAD_SECONDS = 1.0;
    private static final double SECOND_POSITION_CONTACT_FORWARD_POWER = 0.16;
    private static final double SECOND_POSITION_HOLD_FORWARD_POWER = 0.06;
    private static final double SECOND_POSITION_LATERAL_HOLD_KP = 0.04;
    private static final double SECOND_POSITION_MAX_LATERAL_HOLD_POWER = 0.08;
    private static final double SECOND_POSITION_HEADING_HOLD_KP = 1.50;
    private static final double SECOND_POSITION_MAX_HEADING_HOLD_POWER = 0.35;
    private static final double SECOND_SHOOTING_SECONDS = 6.0;
    private static final double WINDMILL_FEED_POWER = -0.20;
    private static final double FINAL_PARK_X_INCHES = -109.93;
    private static final double FINAL_PARK_Y_INCHES = -47.73;
    private static final double FINAL_PARK_HEADING_DEGREES = 90.0;
    private static final double RED_PARK_TARGET_FIELD_X_INCHES = 24.4219;
    private static final double RED_PARK_TARGET_FIELD_Y_INCHES = 114.4305;
    private static final double RED_PARK_TARGET_HEADING_DEGREES = -125.2;
    private static final double RED_PARK_POSITION_TOLERANCE_INCHES = 0.60;
    private static final double RED_PARK_TRANSIT_MAX_TURN = 0.26;
    private static final double RED_PARK_AIM_WINDOW_SECONDS = 1.35;
    private static final double RED_SCORING_TAG_FIELD_X_INCHES = 57.93236;
    private static final double RED_SCORING_TAG_FIELD_Y_INCHES = 82.06828;
    private static final double RED_AUTO_END_SECONDS = 30.0;
    private static final double SHOOTER_P = 40.0;
    private static final double SHOOTER_F = 12.5;

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;
    private DcMotor intakeMotor;
    private DcMotor leftPod;
    private DcMotor rightPod;
    private DcMotor centerPod;
    private DcMotorEx shooter;
    private CRServo windmill;
    private FlowerArmSystem flowerArm;
    private ServoController indicatorLight;
    private Limelight3A limelight;
    private AprilTagProcessor aprilTags;
    private VisionPortal webcamPortal;
    private final ElapsedTime limelightLogTimer = new ElapsedTime();
    private final ElapsedTime pressLogTimer = new ElapsedTime();
    private final ElapsedTime autonomousTimer = new ElapsedTime();
    private static final double FORCED_PARK_TIME_SECONDS = 25.0;
    private static final double TIP_WAIT_PARK_TIME_SECONDS = 24.5;
    private static final double TIP_CAMERA_HEIGHT_INCHES = 12.0;
    private static final double TIP_CAMERA_PITCH_RADIANS = Math.toRadians(45.0);
    // CAD opening centers are approximately 36.9 inches down and 58.1 inches raised.
    private static final double RAISED_OPENING_MIN_HEIGHT_INCHES = 47.5;
    private static final int RAISED_OPENING_STABLE_FRAMES = 3;
    private boolean forcedParkInProgress;
    private boolean runIntakeDuringPath = true;
    private boolean logSecondApproachPollen;
    private double latestPollenColumnTx = Double.NaN;
    private long latestPollenColumnNanos;

    private int previousLeft;
    private int previousRight;
    private int previousCenter;
    private double x;
    private double y;
    private double heading;
    private String shootingState = "IDLE";
    private double shooterVelocity;
    private double secondShooterVelocity;
    private double shooterReadyVelocity;
    private double activeShooterReadyVelocity;
    private double shooterTargetVelocity;
    private boolean cameraTargetReady;
    private String runId = "not-started";
    private int cameraCaptureCount;
    private boolean captureAutonomousFrames;
    private String movingShotPhase;
    private boolean flowerRetreatPending;
    private double intakeJogMinForwardPower = MIN_FORWARD_POWER;
    private long collectionFrameNanos;
    private long collectionFrameSeenNanos;
    private double lastCameraCaptureSeconds = Double.NEGATIVE_INFINITY;

    @Override
    public void runOpMode() {
        frontLeft = hardwareMap.get(DcMotor.class, RobotHookups.Names.FRONT_LEFT);
        frontRight = hardwareMap.get(DcMotor.class, RobotHookups.Names.FRONT_RIGHT);
        backLeft = hardwareMap.get(DcMotor.class, RobotHookups.Names.BACK_LEFT);
        backRight = hardwareMap.get(DcMotor.class, RobotHookups.Names.BACK_RIGHT);
        intakeMotor = hardwareMap.get(DcMotor.class, "intake_motor");
        // The left odometry encoder is connected to Control Hub encoder port 0.
        // That encoder port shares the front-left DcMotor mapping, while the
        // motor's separate power output continues to drive the front-left wheel.
        leftPod = frontLeft;
        rightPod = hardwareMap.get(DcMotor.class, "odo_right");
        centerPod = hardwareMap.get(DcMotor.class, "odo_center");
        shooter = hardwareMap.get(DcMotorEx.class, RobotHookups.Names.SHOOTER);
        double shooterMaxVelocity = shooter.getMotorType().getMaxRPM()
                * shooter.getMotorType().getTicksPerRev() / 60.0;
        double defaultShooterScale = usesCapturedSecondShootingPose()
                ? RED_DEFAULT_SHOOTER_SPEED_SCALE : 1.0;
        shooterVelocity = usesRedTeleOpShooterCalibration()
                ? shooterVelocityForRange(openingNominalRangeInches())
                : FIRST_SHOOTER_SPEED_FRACTION * shooterMaxVelocity * defaultShooterScale;
        secondShooterVelocity = usesRedTeleOpShooterCalibration()
                ? shooterVelocityForRange(SECOND_SHOT_NOMINAL_RANGE_INCHES)
                : SECOND_SHOOTER_SPEED_FRACTION * shooterMaxVelocity * defaultShooterScale;
        shooterReadyVelocity = SHOOTER_READY_FRACTION_OF_TARGET * shooterVelocity;
        activeShooterReadyVelocity = shooterReadyVelocity;
        shooterTargetVelocity = shooterVelocity;
        windmill = hardwareMap.get(CRServo.class, "windmill_servo");
        flowerArm = new FlowerArmSystem(hardwareMap, false);
        indicatorLight = hardwareMap.tryGet(ServoController.class, GOBILDA_LIGHT_HUB);
        if (indicatorLight == null) {
            Servo expansionArm = hardwareMap.tryGet(Servo.class, "flower_arm");
            if (expansionArm != null && expansionArm.getPortNumber() == 1) {
                indicatorLight = expansionArm.getController();
            }
        }
        setIndicator(Indicator.OFF);
        // Limelight is optional; autonomous continues with odometry and the USB
        // webcam when the Limelight is disconnected or absent from the config.
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);
        prepareDriveMotor(frontLeft);
        prepareDriveMotor(frontRight);
        prepareDriveMotor(backLeft);
        prepareDriveMotor(backRight);
        preparePod(intakeMotor);
        preparePod(rightPod);
        preparePod(centerPod);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(SHOOTER_P, 0, 0, SHOOTER_F));
        shooter.setVelocity(0);
        windmill.setDirection(DcMotorSimple.Direction.REVERSE);
        windmill.setPower(0);
        if (limelight != null) {
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.start();
        } else {
            telemetry.addLine("Limelight disconnected; using odometry/webcam only.");
        }
        aprilTags = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .build();
        aprilTags.setDecimation(1.0f);
        WebcamName webcam = hardwareMap.get(WebcamName.class, "Webcam 1");
        RobotLog.ii(TAG, "CAMERA_SETUP camera=%s serial=%s resolution=640x480 format=MJPEG decimation=1.0",
                webcam, webcam.getSerialNumber());
        webcamPortal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(aprilTags)
                .build();
        stopDrive();
        resetPose();

        telemetry.addLine("Auto: local start X=0, Y=0, heading=0");
        telemetry.addData("Pedro field start", "%.4f, %.4f, %.1f deg",
                fieldStartX(), fieldStartY(), fieldStartHeadingDegrees());
        telemetry.addLine("Opening shot, edited intake curves, collection, then park");
        addShootingTelemetry();
        telemetry.update();

        boolean lastCaptureButton = false;
        boolean cameraFrameReady = false;
        boolean openingRangeOnly = useInitRangeOnlyForOpeningShot();
        ShotObservation initOpeningTarget = ShotObservation.none();
        long initOpeningFrameSeen = 0;
        while (opModeInInit()) {
            VisionPortal.CameraState cameraState = webcamPortal.getCameraState();
            if (!cameraFrameReady && cameraState == VisionPortal.CameraState.STREAMING) {
                cameraFrameReady = aprilTags.getFreshDetections() != null;
            }
            telemetry.addData("Webcam", cameraState);
            telemetry.addData("Camera frames", cameraFrameReady ? "Ready" : "Waiting for first frame");
            ShotObservation openingTarget = findShotTarget("OPENING");
            telemetry.addData("Opening AprilTag", openingTarget.valid
                    ? openingTarget.name : "Waiting for " + targetNameForShot("OPENING"));
            if (usesCapturedSecondShootingPose() && !startsAtSecondShot()) {
                if (openingTarget.valid && openingTarget.frameNanos != initOpeningTarget.frameNanos) {
                    initOpeningTarget = openingTarget;
                    initOpeningFrameSeen = System.nanoTime();
                }
                if (openingTarget.valid
                        && System.nanoTime() - initOpeningFrameSeen < OPENING_INIT_FRAME_MAX_AGE_NANOS) {
                    telemetry.addData("Opening target RPM", "%.1f",
                            shooterVelocityForObservation("OPENING", openingTarget) * 60.0
                                    / shooter.getMotorType().getTicksPerRev());
                    telemetry.addData("Opening range", "%.1f in", openingTarget.rangeInches);
                    if (!openingRangeOnly) {
                        telemetry.addData("Opening turn at Start", "%+.1f deg",
                                openingInitHeadingCorrection(openingTarget));
                    }
                }
                if (gamepad1.x && !lastCaptureButton) {
                    captureAutonomousFrames = !captureAutonomousFrames;
                }
                lastCaptureButton = gamepad1.x;
                telemetry.addData("Camera snapshots (Gamepad 1 X)", captureAutonomousFrames ? "ON" : "OFF");
            }
            telemetry.update();
            sleep(50);
        }
        waitForStart();
        if (isStopRequested()) {
            webcamPortal.close();
            if (limelight != null) limelight.stop();
            return;
        }
        runId = Long.toString(System.currentTimeMillis());
        RobotLog.ii(TAG, "CAMERA_AT_START id=%s state=%s init_frame_ready=%b",
                runId, webcamPortal.getCameraState(), cameraFrameReady);
        resetPose();
        autonomousTimer.reset();
        cameraCaptureCount = 0;
        lastCameraCaptureSeconds = Double.NEGATIVE_INFINITY;
        RobotLog.ii(TAG, "RUN_START id=%s target2=(%.2f,%.2f,%.1f)",
                runId, SECOND_FINAL_X_INCHES, SECOND_FINAL_Y_INCHES,
                SECOND_SHOOTING_HEADING_DEGREES);
        RobotLog.ii(TAG, "PATH_GEOMETRY id=%s sha256=%s field_start=(%.4f,%.4f,%.1f)",
                runId, geometrySha256(), fieldStartX(), fieldStartY(),
                fieldStartHeadingDegrees());
        boolean useInitOpeningTarget = usesCapturedSecondShootingPose() && initOpeningTarget.valid
                && System.nanoTime() - initOpeningFrameSeen < OPENING_INIT_FRAME_MAX_AGE_NANOS;
        boolean raisedTargetConfirmed = !startsAtSecondShot();
        try {
            if (!startsAtSecondShot()
                    && !runOpeningAndFirstIntake(initOpeningTarget, useInitOpeningTarget, openingRangeOnly)) return;
            if (opModeIsActive()) {
                // Keep collecting from intake position 1 through the approach
                // to intake position 2, but wait until the second shooting
                // position before spinning the shooter again.
                runIntakeDuringPath = false;

                if (!usesCapturedSecondShootingPose() && !turnInPlaceToHeading(-180.0,
                        "Fast clearance: turn CCW to -180", 3.0)) return;

                keepShooterOffBeforeSecondIntake();
                if (!usesCapturedSecondShootingPose() && !moveToIntakePosition(true)) {
                    return;
                }

                startShooter(secondShotApproachVelocity());
                RobotLog.ii(TAG, "SECOND_SHOT_PRESPIN id=%s velocity=%.0f actual=%.0f",
                        runId, shooterTargetVelocity, Math.abs(shooter.getVelocity()));
                if (!usesCapturedSecondShootingPose()) stopIntake();
                if (!moveToSecondShootingPosition()) {
                    if (opModeIsActive() && usesCapturedSecondShootingPose() && parkAfterMissedSecondShotPose()) {
                        shooter.setVelocity(0);
                        setWindmillFeeding(false);
                        shootingState = "SECOND SHOOTING POSE MISSED - PARKING";
                        if (parkTwoFeetRobotLeft(raisedTargetConfirmed)) {
                            shootingState = "PARKED - SECOND SHOOTING POSE MISSED";
                        }
                    }
                    return;
                }
                if (!keepIntakeRunningThroughSecondShot()) stopIntake();
                if (startsAtSecondShot()) raisedTargetConfirmed = waitForRaisedSecondShotTarget();
                if (!raisedTargetConfirmed) {
                    if (opModeIsActive()) {
                        stopIntake();
                        shooter.setVelocity(0);
                        setWindmillFeeding(false);
                        shootingState = parkTwoFeetRobotLeft(false)
                                ? "PARKED - HIVE NOT TIPPED" : "PARK ATTEMPT INCOMPLETE - HIVE NOT TIPPED";
                    }
                    return;
                }
                cameraTargetReady = targetShotWithCamera("SECOND");
                boolean trackedSecondShot = useTrackedLateShots();
                if (trackedSecondShot ? !cameraTargetReady : !waitForShooterSpinup()) {
                    shootingState = "SECOND SHOT NOT READY - DRIVING TO PARK";
                    if (!parkTwoFeetRobotLeft()) return;
                    shootingState = "PARKED - SHOOTER NOT READY";
                    return;
                }
                if (trackedSecondShot) {
                    setIndicator(Indicator.ORANGE);
                    runTrackedShootingWindow("SECOND", SHOOTING_SECONDS,
                            TRACKED_SECOND_CAMERA_AIM_TOLERANCE_DEGREES);
                } else {
                    setIndicator(cameraTargetReady ? Indicator.GREEN : Indicator.RED);
                    runShooterAndWindmill(true, SHOOTING_SECONDS);
                }
                setIndicator(Indicator.OFF);

                stopIntake();
                shooter.setVelocity(0);
                if (startsAtSecondShot()) {
                    beginLoweringArmForIntake();
                    finishLoweringArmForIntake();
                }
                if (!collectAfterSecondShot()) return;
                if (usesCapturedSecondShootingPose()) {
                    shootingState = parkTwoFeetRobotLeft()
                            ? "PARKED - FINAL SHOT COMPLETE" : "PARK ATTEMPT INCOMPLETE";
                    return;
                }

                shootingState = "FINAL BALLS - SHOOTING";
                startIntake();
                if (!usesCapturedSecondShootingPose()) startShooter(secondShooterVelocity);
                cameraTargetReady = targetShotWithCamera("FINAL");
                boolean finalShooterReady = waitForShooterSpinup();
                if (!finalShooterReady) {
                    RobotLog.ww(TAG, "FINAL_SHOT_FALLBACK_FEED id=%s shooter_not_at_ready_threshold", runId);
                }
                setIndicator(cameraTargetReady && finalShooterReady
                        ? Indicator.GREEN : Indicator.RED);
                runShooterAndWindmill(false, SHOOTING_SECONDS);
                setIndicator(Indicator.OFF);
                stopIntake();
                shooter.setVelocity(0);
                shootingState = "FINAL SHOT COMPLETE - PARKING";
                if (!parkTwoFeetRobotLeft()) return;
                if (!followAdditionalNominalPath()) return;
                shootingState = "PARKED - FINAL SHOT COMPLETE";
            }
        } catch (ForcedParkException ignored) {
            forcedParkInProgress = true;
            stopDrive();
            stopIntake();
            shooter.setVelocity(0);
            setWindmillFeeding(false);
            shootingState = "5 SECONDS REMAINING - FORCED PARK";
            RobotLog.ww(TAG, "FORCED_PARK id=%s elapsed=%.1f", runId,
                    autonomousTimer.seconds());
            telemetry.addLine("5 seconds remain; stopping the sequence and parking now.");
            telemetry.addData("Autonomous elapsed", "%.1f sec",
                    autonomousTimer.seconds());
            addShootingTelemetry();
            telemetry.update();
            shootingState = parkTwoFeetRobotLeft(raisedTargetConfirmed)
                    ? "PARKED - TIME LIMIT" : "PARK ATTEMPT INCOMPLETE - TIME LIMIT";
        } finally {
            RobotLog.ii(TAG, "RUN_END id=%s last_pose=(%.2f,%.2f,%.1f) state=%s",
                    runId, x, y, Math.toDegrees(heading), shootingState);
            stopDrive();
            stopIntake();
            shooter.setVelocity(0);
            windmill.setPower(0);
            setIndicator(Indicator.OFF);
            if (limelight != null) limelight.stop();
            if (webcamPortal != null) webcamPortal.close();
            shootingState = "STOPPED";
        }

        telemetry.addLine("Complete");
        telemetry.addData("Final X / Y", "%.1f / %.1f in", x, y);
        addShootingTelemetry();
        telemetry.update();
        sleep(1000);
    }

    private boolean runOpeningAndFirstIntake(ShotObservation initOpeningTarget,
                                              boolean useInitOpeningTarget, boolean openingRangeOnly) {
        startShooter(useInitOpeningTarget
                ? shooterVelocityForObservation("OPENING", initOpeningTarget) : shooterVelocity);
        setWindmillFeeding(false);
        RobotLog.ii(TAG, "Opening shot at starting pose; init_range_only=%b", openingRangeOnly);
        telemetry.addLine("Opening shot at starting pose; verifying shooter speed");
        addShootingTelemetry();
        telemetry.update();
        // Range-only and no-INIT openers aim from the nominal starting heading.
        if (openingRangeOnly || !useInitOpeningTarget) {
            updatePose();
            if (!driveToPose(x, y, Math.toDegrees(heading) + RedTeleOp.SHOT_AIM_LEFT_DEGREES,
                    "Apply opening left aim offset", 0.75, Math.toRadians(1.5), true, 0.75)) {
                return false;
            }
        }
        if (openingRangeOnly) {
            activeShooterReadyVelocity = OPENING_SHOOTER_READY_FRACTION_OF_TARGET * shooterTargetVelocity;
            cameraTargetReady = useInitOpeningTarget;
            RobotLog.ii(TAG, "OPENING_INIT_RANGE id=%s source=%s range=%.2f velocity=%.0f",
                    runId, useInitOpeningTarget ? "AprilTag" : "fallback",
                    useInitOpeningTarget ? initOpeningTarget.rangeInches : Double.NaN,
                    shooterTargetVelocity);
        } else if (useInitOpeningTarget) {
            double correction = openingInitHeadingCorrection(initOpeningTarget);
            activeShooterReadyVelocity = OPENING_SHOOTER_READY_FRACTION_OF_TARGET * shooterTargetVelocity;
            RobotLog.ii(TAG, "OPENING_INIT_TARGET id=%s range=%.2f turn=%.2f velocity=%.0f",
                    runId, initOpeningTarget.rangeInches, correction, shooterTargetVelocity);
            updatePose();
            double openingHeading = heading + Math.toRadians(correction);
            if (Math.abs(correction) > 1.5
                    && !driveToPose(x, y, Math.toDegrees(openingHeading),
                            "Apply opening heading from INIT", 0.75, Math.toRadians(1.5), true, 0.75)) {
                return false;
            }
            updatePose();
            cameraTargetReady = Math.abs(normalizeRadians(openingHeading - heading))
                    <= Math.toRadians(1.5);
        } else {
            cameraTargetReady = targetShotWithCamera("OPENING");
        }
        if (!waitForShooterSpinup()) return false;
        setIndicator(cameraTargetReady ? Indicator.GREEN : Indicator.RED);
        double openingFeedSeconds = openingFeedSeconds();
        RobotLog.ii(TAG, "OPENING_FEED id=%s seconds=%.2f velocity=%.0f",
                runId, openingFeedSeconds, shooterTargetVelocity);
        runShooterAndWindmill(false, openingFeedSeconds);
        setIndicator(Indicator.OFF);
        shooter.setVelocity(0);
        if (!opModeIsActive()) return false;
        keepShooterOffBeforeSecondIntake();
        startIntake();
        RobotLog.ii(TAG, "INTAKE_START id=%s after_opening_shot=true", runId);
        shootingState = "INTAKE RUNNING - DRIVING TO FIRST INTAKE";
        if (!moveToIntakePosition(false)) return false;
        beginLoweringArmForIntake();
        finishLoweringArmForIntake();
        if (!driveFirstIntakeForward()) return false;
        keepShooterOffBeforeSecondIntake();
        shootingState = "RED INTAKE COLLECTION COMPLETE";
        return true;
    }

    private double openingInitHeadingCorrection(ShotObservation target) {
        return Range.clip(target.bearingDegrees - target.desiredBearingDegrees,
                -OPENING_INIT_MAX_HEADING_CORRECTION_DEGREES, OPENING_INIT_MAX_HEADING_CORRECTION_DEGREES);
    }

    private boolean followFastSecondShootingPath() {
        if (!driveToPose(FAST_SECOND_PATH_WAYPOINT_1_X,
                FAST_SECOND_PATH_WAYPOINT_1_Y,
                FAST_SECOND_PATH_WAYPOINT_1_HEADING,
                "Fast shooting curve 1/2",
                18.0, Math.toRadians(35.0), false)) return false;
        if (!driveToPose(FAST_SECOND_PATH_WAYPOINT_2_X,
                FAST_SECOND_PATH_WAYPOINT_2_Y,
                FAST_SECOND_PATH_WAYPOINT_2_HEADING,
                "Fast shooting curve 2/2",
                18.0, Math.toRadians(35.0), false)) return false;
        if (!driveToPose(SECOND_INTAKE_X_INCHES,
                SECOND_INTAKE_Y_INCHES,
                SECOND_INTAKE_HEADING_DEGREES,
                "Second intake position",
                POSITION_TOLERANCE_INCHES, Math.toRadians(3.0), true,
                SECOND_SHOOTING_POSE_TIMEOUT_SECONDS,
                SECOND_SHOOTING_HEADING_TIMEOUT_SECONDS)) return false;
        return driveToPose(SECOND_SHOOTING_X_INCHES,
                SECOND_SHOOTING_Y_INCHES,
                SECOND_SHOOTING_CAPTURED_HEADING_DEGREES,
                "Fast curve final shooting position",
                POSITION_TOLERANCE_INCHES, Math.toRadians(3.0), true,
                SECOND_SHOOTING_POSE_TIMEOUT_SECONDS,
                SECOND_SHOOTING_HEADING_TIMEOUT_SECONDS);
    }

    protected boolean isBlueAutonomous() {
        return false;
    }

    protected String secondShotTargetName() {
        return isBlueAutonomous() ? "BLUE AUDIENCE" : "RED SCORING";
    }

    protected boolean isSecondShotTargetSingleTag(int id) {
        return isBlueAutonomous() ? id >= 38 && id <= 41 : id >= 30 && id <= 33;
    }

    /** The opening and later shots face the two corresponding alliance targets. */
    protected String targetNameForShot(String shotName) {
        if (!"OPENING".equals(shotName)) return secondShotTargetName();
        return isBlueAutonomous() ? "BLUE SCORING" : "RED AUDIENCE";
    }

    protected boolean isTargetSingleTagForShot(String shotName, int id) {
        if (!"OPENING".equals(shotName)) return isSecondShotTargetSingleTag(id);
        return isBlueAutonomous() ? id >= 42 && id <= 45 : id >= 34 && id <= 37;
    }

    protected AutoBezierCurve firstIntakeCurve() {
        return MainAutoCurves.FIRST_INTAKE;
    }

    protected AutoBezierCurve secondIntakeCurve() {
        return MainAutoCurves.SECOND_INTAKE;
    }

    protected String geometrySha256() {
        return MainAutoCurves.GEOMETRY_SHA256;
    }

    protected double fieldStartX() {
        return MainAutoCurves.FIELD_START_X;
    }

    protected double fieldStartY() {
        return MainAutoCurves.FIELD_START_Y;
    }

    protected double fieldStartHeadingDegrees() {
        return MainAutoCurves.FIELD_START_HEADING_DEGREES;
    }

    protected double finalParkX() {
        return FINAL_PARK_X_INCHES;
    }

    protected double finalParkY() {
        return FINAL_PARK_Y_INCHES;
    }

    protected double finalParkHeadingDegrees() {
        return FINAL_PARK_HEADING_DEGREES;
    }

    protected double secondShootingShiftForward() {
        return 0.0;
    }

    protected double secondShootingShiftLeft() {
        return -SECOND_SHOOTING_RIGHT_OFFSET_INCHES;
    }

    protected boolean usesCapturedSecondShootingPose() {
        return true;
    }

    protected boolean driveFirstIntakeForward() {
        if (!usesCapturedSecondShootingPose()) {
            return driveIntakeNudge(12.0, 0.20);
        }
        startIntake();
        return driveToPose(RED_FIRST_INTAKE_FINISH_X_INCHES, RED_FIRST_INTAKE_FINISH_Y_INCHES,
                RED_FIRST_INTAKE_FINISH_HEADING_DEGREES, "Drive to first intake finish pose",
                0.75, Math.toRadians(4.0), true, firstIntakeFinishTimeoutSeconds());
    }

    protected double firstIntakeFinishTimeoutSeconds() {
        return RED_FIRST_INTAKE_TIMEOUT_SECONDS;
    }

    protected boolean moveToIntakePosition(boolean second) {
        if (!usesCapturedSecondShootingPose()) {
            return second
                    ? followCurve(secondIntakeCurve(), "Second intake approach (edited Bezier)",
                            14.0, SECOND_INTAKE_ARM_RAISE_PROGRESS, 2.0, Math.toRadians(4.0))
                    : followCurve(firstIntakeCurve(), "First intake approach (edited Bezier)",
                            8.0, Double.NaN, POSITION_TOLERANCE_INCHES, HEADING_TOLERANCE_RADIANS);
        }
        return driveToPose(RED_FIRST_INTAKE_X_INCHES, RED_FIRST_INTAKE_Y_INCHES,
                RED_FIRST_INTAKE_HEADING_DEGREES, "Drive to first intake pose",
                POSITION_TOLERANCE_INCHES, HEADING_TOLERANCE_RADIANS, true, 8.0);
    }

    private boolean moveToSecondShootingPosition() {
        if (!usesCapturedSecondShootingPose()) {
            return driveRobotRelative(secondShootingShiftForward(), secondShootingShiftLeft(),
                    SECOND_INTAKE_HEADING_DEGREES, "Shift to second shooting position", true, 2.0);
        }

        shootingState = "DRIVING AROUND HIVE BASE";
        return approachSecondShotViaHiveClearance();
    }

    protected boolean useInitRangeOnlyForOpeningShot() {
        return false;
    }

    protected double openingFeedSeconds() {
        return OPENING_FEED_SECONDS;
    }

    protected double openingNominalRangeInches() {
        return MAIN_OPENING_NOMINAL_RANGE_INCHES;
    }

    protected boolean useTrackedLateShots() {
        return true;
    }

    protected boolean keepIntakeRunningThroughSecondShot() {
        return false;
    }

    protected double secondShotApproachVelocity() {
        return secondShooterVelocity;
    }

    protected double parkShotApproachRangeInches() {
        return Math.hypot(RED_SCORING_TAG_FIELD_X_INCHES - RED_PARK_TARGET_FIELD_X_INCHES,
                RED_SCORING_TAG_FIELD_Y_INCHES - RED_PARK_TARGET_FIELD_Y_INCHES);
    }

    protected double maxReadyShooterFraction() {
        return Double.POSITIVE_INFINITY;
    }

    protected boolean approachSecondShotViaHiveClearance() {
        startIntake();
        double crossingHeading = 90.0 - fieldStartHeadingDegrees();
        return followSecondShotBezier(35.214286, 31.289524, 25.156190, 106.128571,
                crossingHeading, 0.30, 0.80);
    }

    protected boolean startsAtSecondShot() {
        return false;
    }

    protected final boolean followDirectSecondShotApproach() {
        double westLane = 31.0 - fieldStartX();
        double crossingHeading = 90.0 - fieldStartHeadingDegrees();
        // Anchor the shot to the standard Red endpoint, then express it in this start frame.
        double shotFieldX = MainAutoCurves.FIELD_START_X
                + RED_SECOND_CAPTURE_Y_INCHES + HIVE_APPROACH_SHIFT_INCHES;
        double shotFieldY = MainAutoCurves.FIELD_START_Y - RED_SECOND_CAPTURE_X_INCHES;
        double shotFieldHeading = MainAutoCurves.FIELD_START_HEADING_DEGREES
                + RED_SECOND_CAPTURE_HEADING_DEGREES;
        if (!followLineSegment(fieldStartY() - 29.0, westLane, 0.0,
                "Clear the front of the hive", 4.0)) return false;
        updatePose();
        double laneEndX = fieldStartY() - 105.0;
        double dx = laneEndX - x;
        double dy = westLane - y;
        // Pass through field heading 180 to keep the half-turn clockwise despite arrival error.
        AutoBezierCurve westApproach = new AutoBezierCurve(x, y,
                x + dx / 3.0, y + dy / 3.0, x + 2.0 * dx / 3.0, y + 2.0 * dy / 3.0,
                laneEndX, westLane, Math.toDegrees(heading), crossingHeading,
                180.0 - fieldStartHeadingDegrees(), 0.5, 0.5);
        return followCurve(westApproach, "Pass west of the hive base and turn clockwise",
                6.0, Double.NaN, 2.0, Math.toRadians(4.0), 0.8)
                && followLineSegment(fieldStartY() - shotFieldY, shotFieldX - fieldStartX(),
                        shotFieldHeading - fieldStartHeadingDegrees(), "Drive to second shooting pose",
                        3.0, Double.NaN, 0.65, 2.0, true);
    }

    private boolean waitForRaisedSecondShotTarget() {
        stopDrive();
        setWindmillFeeding(false);
        shootingState = "WAITING FOR HIVE TO TIP";
        int consecutiveRaisedFrames = 0;
        long lastFrame = Long.MIN_VALUE;
        while (autonomousTimer.seconds() < TIP_WAIT_PARK_TIME_SECONDS && autonomousMayContinue()) {
            for (AprilTagDetection detection : aprilTags.getDetections()) {
                if (!(detection instanceof AprilTagClusterDetection)) continue;
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                if (cluster.metadata == null || !secondShotTargetName().equalsIgnoreCase(cluster.metadata.name)
                        || cluster.percentClusterFound < MIN_TARGET_CLUSTER_VISIBILITY_PERCENT
                        || cluster.ftcPose == null || cluster.frameAcquisitionNanoTime <= lastFrame) continue;
                lastFrame = cluster.frameAcquisitionNanoTime;
                double height = TIP_CAMERA_HEIGHT_INCHES
                        + cluster.ftcPose.y * Math.sin(TIP_CAMERA_PITCH_RADIANS)
                        + cluster.ftcPose.z * Math.cos(TIP_CAMERA_PITCH_RADIANS);
                consecutiveRaisedFrames = Double.isFinite(height) && height >= RAISED_OPENING_MIN_HEIGHT_INCHES
                        ? consecutiveRaisedFrames + 1 : 0;
                if (consecutiveRaisedFrames >= RAISED_OPENING_STABLE_FRAMES) {
                    RobotLog.ii(TAG, "HIVE_TIP_CONFIRMED id=%s target=%s height=%.1f elapsed=%.2f",
                            runId, secondShotTargetName(), height, autonomousTimer.seconds());
                    return true;
                }
                break;
            }
            if (lastFrame != Long.MIN_VALUE
                    && System.nanoTime() - lastFrame > RED_COLLECTION_MAX_FRAME_HOLD_NANOS) {
                consecutiveRaisedFrames = 0;
            }
            telemetry.addData("Step", shootingState);
            telemetry.addData("Raised target frames", "%d / %d",
                    consecutiveRaisedFrames, RAISED_OPENING_STABLE_FRAMES);
            telemetry.addData("Park deadline", "%.1f sec",
                    TIP_WAIT_PARK_TIME_SECONDS - autonomousTimer.seconds());
            telemetry.update();
            idle();
        }
        RobotLog.ii(TAG, "HIVE_TIP_NOT_CONFIRMED id=%s elapsed=%.2f", runId, autonomousTimer.seconds());
        return false;
    }

    protected boolean parkAfterMissedSecondShotPose() {
        return true;
    }

    protected final boolean followSecondShotBezier(double firstFieldX, double firstFieldY,
                                                   double secondFieldX, double secondFieldY) {
        return followSecondShotBezier(firstFieldX, firstFieldY, secondFieldX, secondFieldY,
                Double.NaN, 0.0, 0.0);
    }

    protected final boolean followSecondShotBezier(double firstFieldX, double firstFieldY,
                                                   double secondFieldX, double secondFieldY,
                                                   double holdHeading, double holdStart, double holdEnd) {
        updatePose();
        // Convert Pedro field control points to the common Red start frame.
        AutoBezierCurve approach = new AutoBezierCurve(x, y,
                fieldStartY() - firstFieldY, firstFieldX - fieldStartX(),
                fieldStartY() - secondFieldY, secondFieldX - fieldStartX(),
                RED_SECOND_CAPTURE_X_INCHES, RED_SECOND_CAPTURE_Y_INCHES,
                Math.toDegrees(heading), RED_SECOND_CAPTURE_HEADING_DEGREES,
                holdHeading, holdStart, holdEnd);
        double midpointX = approach.xAtDistance(approach.length() * 0.5);
        approach = approach.withLateralOffset((localX, localY) -> {
            double enter = Range.clip((midpointX - localX + 6.0) / 6.0, 0.0, 1.0);
            double requested = HIVE_APPROACH_SHIFT_INCHES * smoothStep(enter);
            double fieldX = fieldStartX() + localY;
            double fieldY = fieldStartY() - localX;
            double rearClearance = fieldY - HIVE_REAR_FOOT_FIELD_Y
                    - HIVE_APPROACH_HALF_FOOTPRINT_INCHES;
            double available = HIVE_NEAR_EDGE_FIELD_X - HIVE_APPROACH_HALF_FOOTPRINT_INCHES
                    - fieldX;
            double release = smoothStep(Range.clip(rearClearance / 4.0, 0.0, 1.0));
            return Math.min(requested, available + release * Math.max(0.0, requested - available));
        });
        return followCurve(approach, "Bezier approach to second shooting pose",
                RED_SECOND_SHOOTING_DRIVE_TIMEOUT_SECONDS, Double.NaN, 2.0, Math.toRadians(4.0));
    }

    private static double smoothStep(double fraction) {
        return fraction * fraction * (3.0 - 2.0 * fraction);
    }

    protected final boolean followCenterSecondShotBezier() {
        updatePose();
        double centerFieldX = 66.674;
        double centerY = centerFieldX - fieldStartX();
        double centerHeading = 180.0;
        AutoBezierCurve entry = new AutoBezierCurve(x, y,
                fieldStartY() - 8.76235, 30.17133 - fieldStartX(),
                fieldStartY() - 19.0, centerY, fieldStartY() - 35.0, centerY,
                Math.toDegrees(heading), centerHeading, centerHeading, 0.80, 1.0);
        AutoBezierCurve underHive = new AutoBezierCurve(
                entry.endX(), entry.endY(), fieldStartY() - 59.0, centerY,
                fieldStartY() - 83.0, centerY, fieldStartY() - 107.28842884, centerY,
                centerHeading, centerHeading);
        double shotX = fieldStartY() - 117.86162669950181;
        double shotY = 52.64536832174737 - fieldStartX();
        double controlX = fieldStartY() - 113.3906002;
        // Express the Pedro export's quadratic as an equivalent cubic.
        AutoBezierCurve exit = new AutoBezierCurve(underHive.endX(), underHive.endY(),
                (underHive.endX() + 2.0 * controlX) / 3.0, centerY,
                (shotX + 2.0 * controlX) / 3.0, (shotY + 2.0 * centerY) / 3.0,
                shotX, shotY, centerHeading, 93.0 - fieldStartHeadingDegrees());
        return followCurve(new AutoBezierChain(entry, underHive, exit),
                "Bezier approach to second shooting pose", RED_SECOND_SHOOTING_DRIVE_TIMEOUT_SECONDS,
                Double.NaN, 2.0, Math.toRadians(4.0), 0.80, entry.length());
    }

    protected boolean collectAfterSecondShot() {
        boolean capturedRoute = usesCapturedSecondShootingPose();
        double collectionStartX = Double.NaN;
        double centeredFlowerY = Double.NaN;
        if (!capturedRoute) {
            shootingState = "SECOND SHOT COMPLETE - BACKING UP 10 INCHES";
            if (!driveRobotRelative(-10.0, 0.0, SECOND_INTAKE_HEADING_DEGREES,
                    "Back up 10 inches after second shot", true, 3.0)) return false;
        } else {
            startIntake();
            updatePose();
            collectionStartX = x;
            double secondShotY = y;
            double backoffInches = flowerAlignmentBackoffInches();
            if (backoffInches > 0.0
                    && !driveRobotRelative(-backoffInches, 0.0, Math.toDegrees(heading),
                    "Back away before centering at the flower", true, 0.8)) return false;
            updatePose();
            centeredFlowerY = flowerCenterY(secondShotY);
            if (!driveToPose(flowerAlignmentX(x), centeredFlowerY, RED_FLOWER_INTAKE_HEADING_DEGREES,
                    "Center the intake on the flower", 0.50, Math.toRadians(2.0), true, 1.1)) return false;
        }
        if (!capturedRoute) {
            beginLoweringArmForIntake();
            finishLoweringArmForIntake();
        }
        if (!autonomousMayContinue()) return false;
        startIntake();
        startShooter(capturedRoute ? parkShooterVelocity(shooterVelocityForRange(parkShotApproachRangeInches()))
                : secondShotApproachVelocity());
        if (capturedRoute) {
            updatePose();
            double collectionHeading = RED_FLOWER_INTAKE_HEADING_DEGREES;
            double forwardX = Math.cos(Math.toRadians(collectionHeading));
            double forwardY = Math.sin(Math.toRadians(collectionHeading));
            double flowerX = flowerPickupX(collectionStartX);
            double flowerY = centeredFlowerY;
            boolean holdFlowerHeading = holdHeadingDuringFlowerPickup();
            double pickupHeadingTolerance = Math.toRadians(holdFlowerHeading ? 2.0 : 4.0);
                shootingState = holdFlowerHeading ? "COLLECTING AT FLOWER"
                        : "INTAKING AND AIMING AT " + targetNameForShot("FINAL");
            flowerRetreatPending = true;
            movingShotPhase = holdFlowerHeading ? null : "FINAL";
            collectionFrameNanos = Long.MIN_VALUE;
            try {
                if (!driveToPose(flowerX, flowerY, collectionHeading,
                        "Advance to the flower with the arm down", 0.50, pickupHeadingTolerance, true, 2.0)) {
                    return false;
                }
                double holdSeconds = flowerPickupHoldSeconds();
                if (holdSeconds > 0.0) {
                    return holdFlowerPickup(holdSeconds);
                }
                updatePose();
                // Base the retry on the measured arrival so a short move does not cancel the retreat.
                double overshoot = Math.max(0.0, (x - flowerX) * forwardX + (y - flowerY) * forwardY);
                double retryX = x - overshoot * forwardX;
                double retryY = holdFlowerHeading ? flowerY : y - overshoot * forwardY;
                intakeJogMinForwardPower = RED_INTAKE_JOG_MIN_FORWARD_POWER;
                return driveToPose(retryX - RED_FLOWER_JOG_INCHES * forwardX,
                        retryY - RED_FLOWER_JOG_INCHES * forwardY, collectionHeading,
                        "Back up 3 inches from the flower",
                        0.50, pickupHeadingTolerance, true, 0.75)
                        && driveToPose(retryX, retryY, collectionHeading,
                                "Move forward 3 inches toward the flower",
                                0.50, pickupHeadingTolerance, true, 0.75);
            } finally {
                intakeJogMinForwardPower = MIN_FORWARD_POWER;
                movingShotPhase = null;
                setWindmillFeeding(false);
            }
        }
        shootingState = "SECOND SHOT COMPLETE - INTAKE FORWARD 10, LEFT 1";
        if (!driveRobotRelative(10.0, 1.0, SECOND_INTAKE_HEADING_DEGREES,
                "Intake forward 10 inches and left 1 inch", true, 3.0)) return false;
        shootingState = "FINAL BALLS - SETTLING IN INTAKE";
        sleep(500);
        return driveIntakeNudge(-3.0, 0.60) && driveIntakeNudge(4.5, 0.60);
    }

    // Positive local Y is to the robot's right at the 180-degree flower heading.
    protected double flowerCenterY(double secondShotY) {
        // Preserve the flower pickup line when the shooting endpoint moves toward the hive.
        return secondShotY + RED_FLOWER_LATERAL_SHIFT_INCHES - HIVE_APPROACH_SHIFT_INCHES;
    }

    protected double flowerAlignmentBackoffInches() {
        return RED_FLOWER_ARM_CLEARANCE_INCHES;
    }

    protected double flowerAlignmentX(double currentX) {
        return currentX;
    }

    protected double flowerPickupX(double secondShotX) {
        return secondShotX + RED_SECOND_CAPTURE_FORWARD_INCHES
                * Math.cos(Math.toRadians(RED_FLOWER_INTAKE_HEADING_DEGREES));
    }

    protected boolean holdHeadingDuringFlowerPickup() {
        return false;
    }

    protected double flowerPickupHoldSeconds() {
        return 0.0;
    }

    protected final boolean holdFlowerPickup(double holdSeconds) {
        shootingState = "HOLDING AT FLOWER WITH INTAKE RUNNING";
        RobotLog.ii(TAG, "FLOWER_PICKUP_HOLD id=%s seconds=%.2f", runId, holdSeconds);
        ElapsedTime holdTimer = new ElapsedTime();
        while (holdTimer.seconds() < holdSeconds) {
            if (!autonomousMayContinue()) return false;
            idle();
        }
        return autonomousMayContinue();
    }

    private double aimAndFeedWhileMoving() {
        ShotObservation observation = findShotTarget(movingShotPhase);
        long now = System.nanoTime();
        if (observation.valid && observation.frameNanos != collectionFrameNanos) {
            collectionFrameNanos = observation.frameNanos;
            collectionFrameSeenNanos = now;
        }
        if (!observation.valid || now - collectionFrameSeenNanos >= RED_COLLECTION_MAX_FRAME_HOLD_NANOS) {
            setWindmillFeeding(false);
            return Double.NaN;
        }

        shooterTargetVelocity = shooterVelocityForObservation(movingShotPhase, observation);
        activeShooterReadyVelocity = SHOOTER_READY_FRACTION_OF_TARGET * shooterTargetVelocity;
        shooter.setVelocity(shooterTargetVelocity);
        double bearingError = observation.bearingDegrees - observation.desiredBearingDegrees;
        boolean aligned = Math.abs(bearingError) <= SECOND_CAMERA_AIM_TOLERANCE_DEGREES;
        boolean atSpeed = Math.abs(shooter.getVelocity()) >= activeShooterReadyVelocity;
        setWindmillFeeding(aligned && atSpeed);
        double turnError = aligned ? 0.0 : bearingError;
        if ("FINAL".equals(movingShotPhase)) {
            double headingOffset = Math.toDegrees(normalizeRadians(
                    heading - Math.toRadians(RED_FLOWER_INTAKE_HEADING_DEGREES)));
            turnError = Range.clip(headingOffset + turnError, -RED_FLOWER_INTAKE_AIM_TRIM_DEGREES,
                    RED_FLOWER_INTAKE_AIM_TRIM_DEGREES) - headingOffset;
        }
        if (Math.abs(turnError) < 0.5) return 0.0;
        return Math.copySign(Range.clip(Math.abs(turnError) * CAMERA_AIM_FAR_KP,
                CAMERA_AIM_MIN_TURN, RED_COLLECTION_AIM_MAX_TURN), turnError);
    }

    protected double parkExitForward() {
        return -5.0;
    }

    protected double parkExitLeft() {
        return 0.0;
    }

    /** Optional final visualizer segment used by alternate main routes. */
    protected boolean hasAdditionalNominalPath() {
        return false;
    }

    protected double additionalNominalPathX() {
        return 0.0;
    }

    protected double additionalNominalPathY() {
        return 0.0;
    }

    protected double additionalNominalPathHeadingDegrees() {
        return 0.0;
    }

    /** Optional imported park curve; the original auto retains its line + exit move. */
    protected AutoBezierCurve finalParkCurve() {
        return null;
    }

    private boolean followAdditionalNominalPath() {
        if (!hasAdditionalNominalPath()) return true;
        return followLineSegment(additionalNominalPathX(), additionalNominalPathY(),
                additionalNominalPathHeadingDegrees(),
                "Alternate route: final Pedro segment", 7.0);
    }

    /**
     * Refine a nominal odometry shooting pose with the same range calibration
     * used by Red/Blue TeleOp. Vision is an enhancement, never a reason to
     * abandon the autonomous sequence: timeout or camera loss keeps the
     * caller's calibrated fallback velocity and returns false.
     */
    private boolean targetShotWithCamera(String shotName) {
        stopDrive();
        setIndicator(Indicator.RED);
        shootingState = shotName + " SHOT - CAMERA TARGETING";
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime detectionLogTimer = new ElapsedTime();
        int stableFrames = 0;
        boolean sawTarget = false;
        boolean secondShot = "SECOND".equals(shotName);
        boolean waitForSecondTag = secondShot && usesCapturedSecondShootingPose();
        boolean boundedFinalAim = "FINAL".equals(shotName) && usesCapturedSecondShootingPose();
        boolean parkShot = "PARK".equals(shotName);
        boolean tracked = useTrackedLateShots();
        ElapsedTime alignmentTimer = new ElapsedTime();
        long lastAlignmentFrame = Long.MIN_VALUE;
        long lastAlignmentFrameSeen = 0L;
        double fallbackVelocity = shooterTargetVelocity;
        double fallbackReadyVelocity = activeShooterReadyVelocity;

        while (autonomousMayContinue()
                && (!parkShot || tracked || timer.seconds() < RED_PARK_AIM_WINDOW_SECONDS)
                && (!boundedFinalAim || timer.seconds() < RED_FINAL_SHOT_AIM_WINDOW_SECONDS)
                && (!secondShot || tracked || (waitForSecondTag && !sawTarget)
                        || alignmentTimer.seconds() < SECOND_SHOT_AIM_WINDOW_SECONDS)) {
            ShotObservation observation = findShotTarget(shotName);
            captureCameraFrame(shotName, CAMERA_AIM_CAPTURE_INTERVAL_SECONDS, observation);
            if (!observation.valid) {
                stopDrive();
                stableFrames = 0;
                if (waitForSecondTag || parkShot) setIndicator(Indicator.RED);
                String rawDetections = describeAprilTagDetections();
                if (detectionLogTimer.seconds() >= 0.25) {
                    RobotLog.ii(TAG,
                            "CAMERA_SHOT_SCAN id=%s shot=%s required=%s camera=%s detections=%s",
                            runId, shotName, targetNameForShot(shotName),
                            webcamPortal == null ? "NOT_CONFIGURED"
                                    : webcamPortal.getCameraState(), rawDetections);
                    detectionLogTimer.reset();
                }
                telemetry.addData("Camera targeting", "%s: %s", shotName,
                        waitForSecondTag && !sawTarget
                                ? "Waiting for " + targetNameForShot(shotName) : "Target not visible");
                telemetry.addData("Raw AprilTags", rawDetections);
                telemetry.addData("Webcam", webcamPortal == null
                        ? "NOT CONFIGURED" : webcamPortal.getCameraState());
                addShootingTelemetry();
                telemetry.update();
                idle();
                continue;
            }

            if (waitForSecondTag || parkShot) {
                long now = System.nanoTime();
                if (observation.frameNanos == lastAlignmentFrame) {
                    if (now - lastAlignmentFrameSeen >= SECOND_SHOT_TURN_PULSE_NANOS) {
                        stopDrive();
                    }
                    idle();
                    continue;
                }
                lastAlignmentFrame = observation.frameNanos;
                lastAlignmentFrameSeen = now;
                setIndicator(Indicator.ORANGE);
                if (waitForSecondTag && !sawTarget) {
                    alignmentTimer.reset();
                    RobotLog.ii(TAG, "SECOND_TAG_ACQUIRED id=%s target=%s wait=%.2f",
                            runId, observation.name, timer.seconds());
                }
            }
            sawTarget = true;
            double adjustedVelocity = shooterVelocityForObservation(shotName, observation);
            shooterTargetVelocity = adjustedVelocity;
            double readyFraction = "OPENING".equals(shotName)
                    ? OPENING_SHOOTER_READY_FRACTION_OF_TARGET
                    : SHOOTER_READY_FRACTION_OF_TARGET;
            activeShooterReadyVelocity = readyFraction * adjustedVelocity;
            shooter.setVelocity(adjustedVelocity);

            double bearingError = observation.bearingDegrees
                    - observation.desiredBearingDegrees;
            boolean openingShot = "OPENING".equals(shotName);
            double alignmentTolerance = "OPENING".equals(shotName)
                    ? 5.0
                    : secondShot
                            ? (tracked ? TRACKED_SECOND_CAMERA_AIM_TOLERANCE_DEGREES
                                    : SECOND_CAMERA_AIM_TOLERANCE_DEGREES)
                            : parkShot && tracked ? PARK_CAMERA_AIM_TOLERANCE_DEGREES
                                    : CAMERA_AIM_TOLERANCE_DEGREES;
            double turn = 0.0;
            // Preserve the calibrated starting heading for the opening shot.
            // Vision still selects the target and adjusts shooter speed by range.
            if (openingShot || Math.abs(bearingError) <= alignmentTolerance) {
                stableFrames++;
                stopDrive();
            } else {
                stableFrames = 0;
                turn = cameraAimTurn(shotName, bearingError, secondShot || (parkShot && tracked));
                driveCameraAim(shotName, turn);
                updatePose();
            }

            if (detectionLogTimer.seconds() >= 0.25) {
                RobotLog.ii(TAG,
                        "CAMERA_SHOT_TRACK id=%s shot=%s target=%s range=%.1f bearing=%.2f desired=%.2f error=%.2f turn=%.3f heading=%.1f stable=%d/%d",
                        runId, shotName, observation.name, observation.rangeInches,
                        observation.bearingDegrees, observation.desiredBearingDegrees,
                        bearingError, turn, Math.toDegrees(heading), stableFrames, CAMERA_AIM_STABLE_FRAMES);
                detectionLogTimer.reset();
            }

            telemetry.addData("Camera targeting", "%s: %s", shotName, observation.name);
            telemetry.addData("Range / bearing", "%.1f in / %+.1f deg",
                    observation.rangeInches, observation.bearingDegrees);
            telemetry.addData("Bearing target / error", "%+.1f / %+.1f deg",
                    observation.desiredBearingDegrees, bearingError);
            telemetry.addData("Stable frames", "%d / %d",
                    stableFrames, CAMERA_AIM_STABLE_FRAMES);
            addShootingTelemetry();
            telemetry.update();

            if (stableFrames >= CAMERA_AIM_STABLE_FRAMES) {
                stopDrive();
                RobotLog.ii(TAG,
                        "CAMERA_SHOT_READY id=%s shot=%s target=%s range=%.1f bearing=%.1f desired=%.1f velocity=%.0f elapsed=%.2f",
                        runId, shotName, observation.name, observation.rangeInches,
                        observation.bearingDegrees, observation.desiredBearingDegrees,
                        shooterTargetVelocity, timer.seconds());
                return true;
            }
            idle();
        }

        stopDrive();
        if ((secondShot || boundedFinalAim || parkShot) && opModeIsActive()) {
            boolean useTagRange = (waitForSecondTag || boundedFinalAim || parkShot) && sawTarget;
            if (!useTagRange) {
                shooterTargetVelocity = fallbackVelocity;
                activeShooterReadyVelocity = fallbackReadyVelocity;
            }
            shooter.setVelocity(shooterTargetVelocity);
            RobotLog.ww(TAG, "CAMERA_SHOT_TIMEOUT id=%s shot=%s saw_target=%d speed_source=%s velocity=%.0f elapsed=%.2f",
                    runId, shotName, sawTarget ? 1 : 0, useTagRange ? "TAG_RANGE" : "FALLBACK",
                    shooterTargetVelocity, timer.seconds());
            return false;
        }
        RobotLog.ww(TAG,
                "CAMERA_SHOT_STOPPED id=%s shot=%s reason=opmode_stopped saw_target=%d velocity=%.0f elapsed=%.2f",
                runId, shotName, sawTarget ? 1 : 0,
                shooterTargetVelocity, timer.seconds());
        telemetry.addData("Camera targeting", "%s stopped with OpMode", shotName);
        telemetry.update();
        return false;
    }

    private double cameraAimTurn(String shotName, double bearingError, boolean useFasterTurn) {
        double absoluteError = Math.abs(bearingError);
        if (startsAtSecondShot() && ("PARK".equals(shotName) || "SECOND".equals(shotName))) {
            // Give large errors enough power to turn, then taper on fresh camera frames.
            double settleRatio = Range.clip((absoluteError - 0.75) / 3.25, 0.0, 1.0);
            double minimum = 0.075 + 0.045 * settleRatio;
            double power = Range.clip(absoluteError * 0.022, minimum, 0.27);
            return Math.copySign(power, -bearingError);
        }
        double gain = absoluteError > 15.0 ? CAMERA_AIM_FAR_KP
                : absoluteError > 5.0 ? CAMERA_AIM_MID_KP : CAMERA_AIM_NEAR_KP;
        double scale = useFasterTurn ? SECOND_CAMERA_AIM_TURN_SCALE : 1.0;
        double maximum = useFasterTurn ? SECOND_CAMERA_AIM_MAX_TURN : CAMERA_AIM_MAX_TURN;
        double minimum = useFasterTurn && useTrackedLateShots() ? 0.10 : CAMERA_AIM_MIN_TURN;
        double power = Range.clip(absoluteError * gain * scale, minimum, maximum);
        return Math.copySign(power, -bearingError);
    }

    private void driveCameraAim(String shotName, double turn) {
        if (!startsAtSecondShot() || !"PARK".equals(shotName)) {
            setMecanum(0.0, 0.0, turn);
            return;
        }
        updatePose();
        double errorX = fieldStartY() - RED_PARK_TARGET_FIELD_Y_INCHES - x;
        double errorY = RED_PARK_TARGET_FIELD_X_INCHES - fieldStartX() - y;
        double error = Math.hypot(errorX, errorY);
        // Counter small translation while turning, without extending the stop for tiny errors.
        double correction = error > 0.60 ? Math.min(0.12, 0.12 * (error - 0.60)) / error : 0.0;
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        setMecanum(correction * (errorX * cos + errorY * sin),
                -correction * (-errorX * sin + errorY * cos), turn);
    }

    private String describeAprilTagDetections() {
        if (aprilTags == null) return "PROCESSOR_UNAVAILABLE";
        List<AprilTagDetection> detections = aprilTags.getDetections();
        if (detections.isEmpty()) return "NONE";
        StringBuilder description = new StringBuilder();
        for (AprilTagDetection detection : detections) {
            if (description.length() > 0) description.append(", ");
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                description.append(cluster.metadata == null
                                ? "unknown cluster" : cluster.metadata.name)
                        .append('(').append(cluster.percentClusterFound).append("%)");
            } else if (detection instanceof AprilTagSingleDetection) {
                description.append("tag ")
                        .append(((AprilTagSingleDetection) detection).id);
            } else {
                description.append("unknown detection");
            }
        }
        return description.toString();
    }

    private ShotObservation findShotTarget(String shotName) {
        if (aprilTags == null || webcamPortal == null) return ShotObservation.none();
        ShotObservation best = ShotObservation.none();
        String requiredTargetName = targetNameForShot(shotName);
        for (AprilTagDetection detection : aprilTags.getDetections()) {
            boolean target = false;
            boolean mirrored = false;
            String name = "unknown";
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                name = cluster.metadata == null ? "unknown cluster" : cluster.metadata.name;
                target = name.equalsIgnoreCase(requiredTargetName)
                        && cluster.percentClusterFound >= MIN_TARGET_CLUSTER_VISIBILITY_PERCENT;
                mirrored = name.equalsIgnoreCase("RED AUDIENCE")
                        || name.equalsIgnoreCase("BLUE SCORING");
            } else if (detection instanceof AprilTagSingleDetection) {
                int id = ((AprilTagSingleDetection) detection).id;
                name = "tag " + id;
                target = isTargetSingleTagForShot(shotName, id);
                mirrored = (id >= 34 && id <= 37) || (id >= 42 && id <= 45);
            }
            if (!target || detection.ftcPose == null
                    || !Double.isFinite(detection.ftcPose.range)
                    || detection.ftcPose.range <= 0.0
                    || !Double.isFinite(detection.ftcPose.bearing)
                    || !Double.isFinite(detection.ftcPose.roll)
                    || !Double.isFinite(detection.ftcPose.yaw)) continue;

            double range = detection.ftcPose.range;
            double bearing = detection.ftcPose.bearing;
            double roll = detection.ftcPose.roll;
            double yaw = detection.ftcPose.yaw;
            double desiredBearing = RedTeleOp.desiredBearingForPose(range, bearing, roll, yaw, mirrored);
            ShotObservation candidate = new ShotObservation(name, range, bearing, desiredBearing,
                    mirrored ? -roll : roll, mirrored ? -yaw : yaw,
                    detection.frameAcquisitionNanoTime);
            if (!best.valid
                    || Math.abs(candidate.bearingDegrees - candidate.desiredBearingDegrees)
                    < Math.abs(best.bearingDegrees - best.desiredBearingDegrees)) {
                best = candidate;
            }
        }
        return best;
    }

    private double shooterVelocityForObservation(String shotName, ShotObservation observation) {
        if (!usesRedTeleOpShooterCalibration()) {
            return shooterVelocityForRange(observation.rangeInches);
        }
        double velocity = RedTeleOp.shooterVelocityForPose(observation.rangeInches, observation.rollDegrees,
                observation.yawDegrees, true,
                shooter.getMotorType().getTicksPerRev());
        return "PARK".equals(shotName) ? parkShooterVelocity(velocity) : velocity;
    }

    private double parkShooterVelocity(double velocity) {
        return useTrackedLateShots() ? TRACKED_PARK_SHOOTER_SPEED_SCALE * velocity : velocity;
    }

    protected final double shooterVelocityForRange(double rangeInches) {
        if (usesRedTeleOpShooterCalibration()) {
            return RedTeleOp.shooterVelocityForPose(rangeInches, 0.0, 0.0, true,
                    shooter.getMotorType().getTicksPerRev());
        }
        double rpm;
        if (rangeInches <= MID_DISTANCE_INCHES) {
            double ratio = Range.clip((rangeInches - CLOSE_DISTANCE_INCHES)
                    / (MID_DISTANCE_INCHES - CLOSE_DISTANCE_INCHES), 0.0, 1.0);
            rpm = CLOSE_SHOOTER_RPM + ratio * (MID_SHOOTER_RPM - CLOSE_SHOOTER_RPM);
        } else if (rangeInches <= LONG_DISTANCE_INCHES) {
            double ratio = Range.clip((rangeInches - MID_DISTANCE_INCHES)
                    / (LONG_DISTANCE_INCHES - MID_DISTANCE_INCHES), 0.0, 1.0);
            rpm = MID_SHOOTER_RPM + ratio * (LONG_SHOOTER_RPM - MID_SHOOTER_RPM);
        } else {
            double ratio = Range.clip((rangeInches - LONG_DISTANCE_INCHES)
                    / (FAR_DISTANCE_INCHES - LONG_DISTANCE_INCHES), 0.0, 1.0);
            rpm = LONG_SHOOTER_RPM + ratio * (FAR_SHOOTER_RPM - LONG_SHOOTER_RPM);
        }
        return rpm * shooter.getMotorType().getTicksPerRev() / 60.0;
    }

    protected boolean usesRedTeleOpShooterCalibration() {
        return true;
    }

    private double shootingWindmillPower() {
        return usesRedTeleOpShooterCalibration()
                ? RedTeleOp.defaultShootingWindmillPower() : WINDMILL_FEED_POWER;
    }

    private void setWindmillFeeding(boolean feeding) {
        if (!opModeIsActive()) {
            windmill.setPower(0.0);
        } else {
            double feedPower = shootingWindmillPower();
            windmill.setPower(feeding ? feedPower
                    : Math.copySign(RedTeleOp.defaultIdleWindmillPower(), -feedPower));
        }
    }

    private enum Indicator { OFF, RED, ORANGE, GREEN }

    private void setIndicator(Indicator state) {
        if (indicatorLight == null) return;
        indicatorLight.setServoPosition(GOBILDA_LIGHT_PORT,
                state == Indicator.RED ? GOBILDA_RED
                        : state == Indicator.ORANGE ? GOBILDA_ORANGE
                        : state == Indicator.GREEN ? GOBILDA_GREEN : GOBILDA_OFF);
    }

    private static final class ShotObservation {
        final boolean valid;
        final String name;
        final double rangeInches;
        final double bearingDegrees;
        final double desiredBearingDegrees;
        final double rollDegrees;
        final double yawDegrees;
        final long frameNanos;

        ShotObservation(String name, double rangeInches, double bearingDegrees,
                        double desiredBearingDegrees, double rollDegrees, double yawDegrees,
                        long frameNanos) {
            valid = true;
            this.name = name;
            this.rangeInches = rangeInches;
            this.bearingDegrees = bearingDegrees;
            this.desiredBearingDegrees = desiredBearingDegrees;
            this.rollDegrees = rollDegrees;
            this.yawDegrees = yawDegrees;
            this.frameNanos = frameNanos;
        }

        private ShotObservation() {
            valid = false;
            name = "NONE";
            rangeInches = Double.NaN;
            bearingDegrees = Double.NaN;
            desiredBearingDegrees = Double.NaN;
            rollDegrees = Double.NaN;
            yawDegrees = Double.NaN;
            frameNanos = 0L;
        }

        static ShotObservation none() { return new ShotObservation(); }
    }

    private boolean waitForSecondShotTarget() {
        stopDrive();
        shootingState = "WAITING FOR " + secondShotTargetName() + " APRILTAG";
        ElapsedTime timer = new ElapsedTime();
        while (autonomousMayContinue() && timer.seconds() < SECOND_SHOT_TAG_TIMEOUT_SECONDS) {
            shooter.setVelocity(shooterTargetVelocity);
            String detected = "NONE";
            for (AprilTagDetection detection : aprilTags.getDetections()) {
                boolean target = false;
                if (detection instanceof AprilTagClusterDetection) {
                    AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                    detected = cluster.metadata == null ? "unknown cluster"
                            : cluster.metadata.name;
                    target = detected.equalsIgnoreCase(secondShotTargetName());
                } else if (detection instanceof AprilTagSingleDetection) {
                    int id = ((AprilTagSingleDetection) detection).id;
                    detected = "tag " + id;
                    target = isSecondShotTargetSingleTag(id);
                }
                if (target) {
                    RobotLog.ii(TAG, "SECOND_SHOT_TAG_FOUND id=%s target=%s detected=%s elapsed=%.2f",
                            runId, secondShotTargetName(), detected, timer.seconds());
                    shootingState = secondShotTargetName() + " APRILTAG FOUND";
                    return true;
                }
            }
            telemetry.addData("Step", "Recognizing %s AprilTag", secondShotTargetName());
            telemetry.addData("Detected", detected);
            telemetry.addData("Tag timeout", "%.1f / %.1f sec",
                    timer.seconds(), SECOND_SHOT_TAG_TIMEOUT_SECONDS);
            telemetry.addData("Webcam", webcamPortal.getCameraState());
            addShootingTelemetry();
            telemetry.update();
            idle();
        }
        return false;
    }

    private boolean parkTwoFeetRobotLeft() {
        return parkTwoFeetRobotLeft(true);
    }

    private boolean parkTwoFeetRobotLeft(boolean allowParkShot) {
        if (usesCapturedSecondShootingPose()) {
            forcedParkInProgress = true;
            if (flowerRetreatPending && !backAwayFromFlowerBeforePark()) return false;
            boolean shootAtPark = allowParkShot && shootsFromPark();
            if (shootAtPark) {
                double approachRange = parkShotApproachRangeInches();
                startShooter(parkShooterVelocity(shooterVelocityForRange(approachRange)));
                RobotLog.ii(TAG, "PARK_SHOT_PRESPIN id=%s range=%.1f velocity=%.0f",
                        runId, approachRange, shooterTargetVelocity);
            } else {
                keepShooterOffBeforeSecondIntake();
            }
            shootingState = "CURVING INTO PARK FROM THE CORNER";
            updatePose();
            if (!followCurve(redParkingApproach(), "Bezier park entry from the corner", 4.5,
                    Double.NaN, RED_PARK_POSITION_TOLERANCE_INCHES, Math.toRadians(4.0))) return false;
            if (shootAtPark) shootFromPark();
            return true;
        }
        AutoBezierCurve parkCurve = finalParkCurve();
        if (parkCurve != null) {
            RobotLog.ii(TAG, "CURVED_PARK id=%s start=(%.2f,%.2f,%.1f)",
                    runId, x, y, Math.toDegrees(heading));
            return followCurve(parkCurve, "Bezier park and back away", 7.0,
                    Double.NaN, POSITION_TOLERANCE_INCHES,
                    HEADING_TOLERANCE_RADIANS);
        }
        updatePose();
        RobotLog.ii(TAG,
                "RELATIVE_PARK_LEFT id=%s start=(%.2f,%.2f,%.1f) target=(%.2f,%.2f,%.1f)",
                runId, x, y, Math.toDegrees(heading),
                finalParkX(), finalParkY(), finalParkHeadingDegrees());
        if (!followLineSegment(finalParkX(), finalParkY(),
                finalParkHeadingDegrees(),
                "Segment: park at recorded field position", 7.0)) return false;
        return driveRobotRelative(parkExitForward(), parkExitLeft(),
                finalParkHeadingDegrees(),
                "Final movement after reaching park",
                true, 2.0);
    }

    private boolean backAwayFromFlowerBeforePark() {
        startIntake();
        updatePose();
        double startX = x;
        double startY = y;
        double startHeading = heading;
        if (!driveRobotRelative(-RED_FLOWER_PARK_RETREAT_INCHES, 0.0, Math.toDegrees(startHeading),
                "Back straight away from the flower before parking", true, 1.2)) return false;
        updatePose();
        double retreat = (startX - x) * Math.cos(startHeading)
                + (startY - y) * Math.sin(startHeading);
        if (retreat < RED_FLOWER_PARK_RETREAT_INCHES - 1.5) {
            RobotLog.ww(TAG, "FLOWER_RETREAT_SHORT id=%s backed_up=%.2f target=%.2f",
                    runId, retreat, RED_FLOWER_PARK_RETREAT_INCHES);
            return false;
        }
        flowerRetreatPending = false;
        return true;
    }

    protected AutoBezierCurve redParkingApproach() {
        return new AutoBezierCurve(x, y,
                fieldStartY() - 125.0, 36.0 - fieldStartX(),
                fieldStartY() - 121.0, 26.0 - fieldStartX(),
                fieldStartY() - RED_PARK_TARGET_FIELD_Y_INCHES,
                RED_PARK_TARGET_FIELD_X_INCHES - fieldStartX(),
                Math.toDegrees(heading), RED_PARK_TARGET_HEADING_DEGREES);
    }

    protected boolean shootsFromPark() {
        return true;
    }

    private void shootFromPark() {
        setIndicator(Indicator.OFF);
        if (!autonomousMayContinue()) return;
        startIntake();
        boolean aligned = targetShotWithCamera("PARK");
        if (useTrackedLateShots()) {
            if (aligned) {
                runTrackedShootingWindow("PARK", RED_AUTO_END_SECONDS - autonomousTimer.seconds(),
                        PARK_CAMERA_AIM_TOLERANCE_DEGREES);
            }
        } else if (!Double.isFinite(maxReadyShooterFraction()) || waitForShooterSpinup()) {
            setIndicator(aligned ? Indicator.GREEN : Indicator.RED);
            runShooterAndWindmill(false,
                    Math.max(0.0, RED_AUTO_END_SECONDS - autonomousTimer.seconds()));
        }
        setIndicator(Indicator.OFF);
        stopIntake();
        shooter.setVelocity(0);
    }

    private void runTrackedShootingWindow(String shotName, double shootingSeconds,
                                          double bearingTolerance) {
        ElapsedTime timer = new ElapsedTime();
        boolean windowStarted = !"SECOND".equals(shotName);
        long lastFrame = Long.MIN_VALUE;
        long lastFrameSeen = 0L;
        int stableFrames = 0;
        boolean feeding = false;
        shootingState = shotName + " SHOT - TRACKING AND FEEDING";
        RobotLog.ii(TAG, "TRACKED_SHOT_START id=%s shot=%s actual=%.0f target=%.0f window_started=%b",
                runId, shotName, Math.abs(shooter.getVelocity()), shooterTargetVelocity, windowStarted);
        while (autonomousMayContinue() && (!windowStarted || timer.seconds() < shootingSeconds)) {
            ShotObservation observation = findShotTarget(shotName);
            long now = System.nanoTime();
            if (observation.valid && observation.frameNanos != lastFrame) {
                lastFrame = observation.frameNanos;
                lastFrameSeen = now;
                double error = observation.bearingDegrees - observation.desiredBearingDegrees;
                if (Math.abs(error) <= bearingTolerance) {
                    stableFrames = Math.min(stableFrames + 1, CAMERA_AIM_STABLE_FRAMES);
                    stopDrive();
                    double velocity = shooterVelocityForObservation(shotName, observation);
                    shooterTargetVelocity += TRACKED_SHOT_SPEED_FILTER_ALPHA
                            * (velocity - shooterTargetVelocity);
                } else {
                    stableFrames = 0;
                    driveCameraAim(shotName, cameraAimTurn(shotName, error, true));
                }
            }
            if (!observation.valid || now - lastFrameSeen >= RED_COLLECTION_MAX_FRAME_HOLD_NANOS) {
                stableFrames = 0;
            }
            if (!observation.valid || now - lastFrameSeen >= SECOND_SHOT_TURN_PULSE_NANOS) {
                stopDrive();
            }
            shooter.setVelocity(shooterTargetVelocity);
            activeShooterReadyVelocity = shooterTargetVelocity * (feeding
                    ? TRACKED_SHOT_PAUSE_SPEED_FRACTION : SHOOTER_READY_FRACTION_OF_TARGET);
            double actualVelocity = Math.abs(shooter.getVelocity());
            double upperReadyVelocity = shooterTargetVelocity * (feeding
                    ? TRACKED_SHOT_PAUSE_HIGH_SPEED_FRACTION : TRACKED_SHOT_MAX_SPEED_FRACTION);
            boolean ready = stableFrames >= CAMERA_AIM_STABLE_FRAMES
                    && actualVelocity >= activeShooterReadyVelocity
                    && actualVelocity <= upperReadyVelocity;
            if (ready && !windowStarted) {
                timer.reset();
                windowStarted = true;
                RobotLog.ii(TAG, "TRACKED_SHOT_WINDOW_START id=%s shot=%s seconds=%.2f",
                        runId, shotName, shootingSeconds);
            }
            if (ready != feeding) {
                RobotLog.ii(TAG, "TRACKED_FEED id=%s shot=%s feeding=%b actual=%.0f target=%.0f stable=%d",
                        runId, shotName, ready, actualVelocity, shooterTargetVelocity, stableFrames);
            }
            feeding = ready;
            setWindmillFeeding(feeding);
            setIndicator(feeding ? Indicator.GREEN : Indicator.ORANGE);
            telemetry.addData("Windmill", feeding ? "FEEDING" : "WAITING FOR AIM OR SPEED");
            addShootingTelemetry();
            telemetry.update();
            idle();
        }
        stopDrive();
        setWindmillFeeding(false);
    }

    private void startShooter(double targetVelocity) {
        shootingState = "SHOOTER SPIN-UP";
        shooterTargetVelocity = targetVelocity;
        activeShooterReadyVelocity =
                SHOOTER_READY_FRACTION_OF_TARGET * targetVelocity;
        shooter.setVelocity(shooterTargetVelocity);
        RobotLog.ii(TAG, "Shooter spin-up started");
    }

    private boolean autonomousMayContinue() {
        if (!forcedParkInProgress
                && autonomousTimer.seconds() >= FORCED_PARK_TIME_SECONDS) {
            throw new ForcedParkException();
        }
        if (forcedParkInProgress && usesCapturedSecondShootingPose()
                && autonomousTimer.seconds() >= RED_AUTO_END_SECONDS) return false;
        if (!opModeIsActive()) return false;
        captureCameraFrame("ROUTE", CAMERA_CAPTURE_INTERVAL_SECONDS, null);
        return true;
    }

    private void captureCameraFrame(String phase, double interval, ShotObservation observation) {
        if (!captureAutonomousFrames || cameraCaptureCount >= MAX_CAMERA_CAPTURES_PER_RUN
                || webcamPortal == null || webcamPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            return;
        }
        double elapsed = autonomousTimer.seconds();
        if (elapsed - lastCameraCaptureSeconds < interval) return;
        lastCameraCaptureSeconds = elapsed;
        String filename = "JimothyAuto-" + runId + "-" + (++cameraCaptureCount) + "-" + phase;
        webcamPortal.saveNextFrameRaw(filename);
        RobotLog.ii(TAG,
                "CAMERA_FRAME_REQUEST id=%s file=%s elapsed=%.3f state=%s pose=(%.2f,%.2f,%.1f) detections=%s target=%s range=%.2f bearing=%.2f detection_frame_ns=%d",
                runId, filename, elapsed, shootingState, x, y, Math.toDegrees(heading),
                describeAprilTagDetections(), observation == null ? "NONE" : observation.name,
                observation == null ? Double.NaN : observation.rangeInches,
                observation == null ? Double.NaN : observation.bearingDegrees,
                observation == null ? 0 : observation.frameNanos);
    }

    private static final class ForcedParkException extends RuntimeException {
    }

    private void keepShooterOffBeforeSecondIntake() {
        shooter.setVelocity(0);
        setWindmillFeeding(false);
    }

    private boolean shooterAtReadySpeed(double velocity) {
        return velocity >= activeShooterReadyVelocity
                && velocity <= maxReadyShooterFraction() * shooterTargetVelocity;
    }

    private boolean waitForShooterSpinup() {
        ElapsedTime spinupTimer = new ElapsedTime();
        while (autonomousMayContinue()
                && spinupTimer.seconds() < SHOOTER_SPINUP_TIMEOUT_SECONDS) {
            shooter.setVelocity(shooterTargetVelocity);
            double velocity = Math.abs(shooter.getVelocity());
            if (shooterAtReadySpeed(velocity)) {
                RobotLog.ii(TAG, "Shooter ready at %.0f ticks/s (target %.0f) after %.1f seconds",
                        velocity, shooterTargetVelocity, spinupTimer.seconds());
                return true;
            }
            telemetry.addData("Step", "Shooter spin-up");
            telemetry.addData("Shooter", "%.0f / %.0f ticks/s",
                    velocity, shooterTargetVelocity);
            telemetry.addData("Spin-up timeout", "%.1f / %.1f sec",
                    spinupTimer.seconds(), SHOOTER_SPINUP_TIMEOUT_SECONDS);
            addShootingTelemetry();
            telemetry.update();
            idle();
        }
        if (!opModeIsActive()) return false;
        double velocity = Math.abs(shooter.getVelocity());
        shootingState = "SHOOTER FAILED TO REACH SPEED";
        RobotLog.ee(TAG, "Shooter outside ready range at %.0f ticks/s (target %.0f)",
                velocity, shooterTargetVelocity);
        shooter.setVelocity(0);
        return false;
    }

    private void runShooterAndWindmill(boolean forceWindmillFeed,
                                       double shootingSeconds) {
        shootingState = "SHOOTER + WINDMILL RUNNING";
        ElapsedTime shootingTimer = new ElapsedTime();
        RobotLog.ii(TAG, forceWindmillFeed
                        ? "Windmill forced to full feed for second four-ball shot"
                        : "Windmill feeds at full power while the shooter is in its ready range");
        while (autonomousMayContinue() && shootingTimer.seconds() < shootingSeconds) {
            // Hold one velocity for every ball; do not reduce the target late
            // in the cycle while the windmill is still feeding.
            shooter.setVelocity(shooterTargetVelocity);
            double actualVelocity = Math.abs(shooter.getVelocity());
            boolean readyToFeed = shooterAtReadySpeed(actualVelocity);
            // -1.0 is the CR servo's maximum available software speed.
            boolean feeding = forceWindmillFeed || readyToFeed;
            setWindmillFeeding(feeding);
            telemetry.addData("Step", "Continuous shooting");
            telemetry.addData("Shooting time", "%.1f / %.1f sec",
                    shootingTimer.seconds(), shootingSeconds);
            telemetry.addData("Windmill", feeding
                    ? "FULL SPEED" : "WAITING FOR SHOOTER SPEED");
            addShootingTelemetry();
            telemetry.update();
            idle();
        }

        setWindmillFeeding(false);
        shootingState = "SHOOTER RUNNING - DRIVING TO COLLECTION";
        RobotLog.ii(TAG, "Windmill returned to idle; shooter remains at full speed");
    }

    private boolean runSecondShootingCycleWithIntake() {
        stopDrive();
        shootingState = "SECOND POSITION - INTAKE PRELOAD";
        int pressCenterTarget = readCenter();
        updatePose();
        // Always press at the calibrated flower-contact heading rather than
        // preserving a small arrival error that wall contact can amplify.
        double pressHeadingTarget = Math.toRadians(SECOND_SHOOTING_HEADING_DEGREES);
        pressLogTimer.reset();
        RobotLog.ii(TAG, "PRESS_START id=%s pose=(%.2f,%.2f,%.1f) center=%d heading=%.1f",
                runId, x, y, Math.toDegrees(heading), pressCenterTarget,
                Math.toDegrees(pressHeadingTarget));
        intakeMotor.setPower(1.0);

        ElapsedTime intakeLeadTimer = new ElapsedTime();
        while (autonomousMayContinue()
                && intakeLeadTimer.seconds() < SECOND_POSITION_INTAKE_LEAD_SECONDS) {
            // Hold a straight, repeatable press so the left intake wheel's
            // contact point can be calibrated against the lower pollen.
            holdStraightIntakePress(pressCenterTarget, pressHeadingTarget,
                    SECOND_POSITION_CONTACT_FORWARD_POWER);
            shooter.setVelocity(shooterTargetVelocity);
            telemetry.addData("Step", "Straight forward intake press");
            telemetry.addData("Intake lead", "%.2f / %.2f sec",
                    intakeLeadTimer.seconds(), SECOND_POSITION_INTAKE_LEAD_SECONDS);
            telemetry.addData("Press forward / turn", "%+.2f / 0.00",
                    SECOND_POSITION_CONTACT_FORWARD_POWER);
            addShootingTelemetry();
            telemetry.update();
            idle();
        }
        if (!opModeIsActive()) {
            stopIntake();
            return false;
        }

        stopDrive();
        shootingState = "SECOND SHOOTING - INTAKE RUNNING";
        setWindmillFeeding(true);
        ElapsedTime timer = new ElapsedTime();

        while (autonomousMayContinue() && timer.seconds() < SECOND_SHOOTING_SECONDS) {
            // Do not run odometry pose correction here: the powered intake
            // shares the left odometry encoder channel. Keep a simple forward
            // press while intake, shooter, and windmill feed together.
            holdStraightIntakePress(pressCenterTarget, pressHeadingTarget,
                    SECOND_POSITION_HOLD_FORWARD_POWER);
            shooter.setVelocity(shooterTargetVelocity);
            telemetry.addData("Step", "Second shooting + forward intake press");
            telemetry.addData("Shooting time", "%.1f / %.1f sec",
                    timer.seconds(), SECOND_SHOOTING_SECONDS);
            addShootingTelemetry();
            telemetry.update();
            idle();
        }

        setWindmillFeeding(false);
        stopIntake();
        stopDrive();
        shootingState = "SECOND SHOOTING COMPLETE";
        RobotLog.ii(TAG, "Second shooting cycle with intake complete");
        return opModeIsActive();
    }

    private void holdStraightIntakePress(int centerTargetTicks,
                                         double headingTargetRadians,
                                         double forwardPower) {
        double lateralError = (centerTargetTicks - readCenter())
                / CENTER_TICKS_PER_INCH;
        updatePose();
        double currentHeading = heading;
        double headingError = normalizeRadians(headingTargetRadians - currentHeading);

        double leftCorrection = Range.clip(
                lateralError * SECOND_POSITION_LATERAL_HOLD_KP,
                -SECOND_POSITION_MAX_LATERAL_HOLD_POWER,
                SECOND_POSITION_MAX_LATERAL_HOLD_POWER);
        double turnCorrection = Range.clip(
                headingError * SECOND_POSITION_HEADING_HOLD_KP,
                -SECOND_POSITION_MAX_HEADING_HOLD_POWER,
                SECOND_POSITION_MAX_HEADING_HOLD_POWER);

        if (pressLogTimer.milliseconds() >= 100) {
            pressLogTimer.reset();
            RobotLog.ii(TAG, "PRESS_HOLD id=%s state=%s pose=(%.2f,%.2f,%.1f) "
                            + "center=%d target_center=%d lateral_error=%.3f "
                            + "heading=%.2f target_heading=%.2f heading_error=%.2f "
                            + "cmd=(F=%.2f,L=%.3f,T=%.3f)",
                    runId, shootingState, x, y, Math.toDegrees(heading),
                    readCenter(), centerTargetTicks, lateralError,
                    Math.toDegrees(currentHeading), Math.toDegrees(headingTargetRadians),
                    Math.toDegrees(headingError), forwardPower,
                    leftCorrection, turnCorrection);
        }

        // Drivetrain mounting reverses logical left and CCW commands.
        setMecanum(forwardPower,
                -leftCorrection, -turnCorrection);
        telemetry.addData("Press lateral / heading error", "%.2f in / %+.1f deg",
                lateralError, Math.toDegrees(headingError));
        telemetry.addData("Press correction L / T", "%+.2f / %+.2f",
                leftCorrection, turnCorrection);
    }

    private void recordPostShootingPickupPose() {
        stopDrive();
        stopIntake();
        shooter.setVelocity(0);
        windmill.setPower(0);
        shootingState = "PUSH TO RED INTAKE POSITION";

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        syncPodBaselines();

        ElapsedTime pathTimer = new ElapsedTime();
        ElapsedTime pathLogTimer = new ElapsedTime();
        RobotLog.ii(TAG, "RED INTAKE PATH START id=%s pose=(%.2f,%.2f,%.1f)",
                runId, x, y, Math.toDegrees(heading));

        while (autonomousMayContinue() && !gamepad1.b) {
            updatePose();
            stopDrive();
            if (pathLogTimer.milliseconds() >= 100) {
                RobotLog.ii(TAG,
                        "RED INTAKE PATH id=%s time=%.2f x=%.2f y=%.2f heading=%.1f",
                        runId, pathTimer.seconds(), x, y, Math.toDegrees(heading));
                pathLogTimer.reset();
            }
            telemetry.addData("Mode", "PUSH ROBOT TO RED INTAKE POSITION");
            telemetry.addData("X forward", "%+.2f in", x);
            telemetry.addData("Y left", "%+.2f in", y);
            telemetry.addData("Heading CCW", "%+.1f deg", Math.toDegrees(heading));
            telemetry.addLine("Press B to capture this pose");
            telemetry.addLine("No timeout - waits until B or Stop");
            telemetry.update();
            idle();
        }
        if (!opModeIsActive()) return;

        updatePose();
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        stopDrive();
        RobotLog.ii(TAG,
                "RED INTAKE POSE id=%s time=%.2f x=%.2f y=%.2f heading=%.1f",
                runId, pathTimer.seconds(), x, y, Math.toDegrees(heading));
        while (autonomousMayContinue()) {
            stopDrive();
            telemetry.addData("Mode", "RED INTAKE POSE CAPTURED");
            telemetry.addData("RECORDED X forward", "%+.2f in", x);
            telemetry.addData("RECORDED Y left", "%+.2f in", y);
            telemetry.addData("RECORDED heading CCW", "%+.1f deg",
                    Math.toDegrees(heading));
            telemetry.update();
            idle();
        }
    }

    private void holdSecondShootingPose() {
        updatePose();
        double targetHeading = Math.toRadians(SECOND_SHOOTING_HEADING_DEGREES);
        double errorX = SECOND_FINAL_X_INCHES - x;
        double errorY = SECOND_FINAL_Y_INCHES - y;
        double positionError = Math.hypot(errorX, errorY);
        double headingError = normalizeRadians(targetHeading - heading);

        double forward = 0;
        double left = 0;
        if (positionError > POSITION_TOLERANCE_INCHES) {
            double cos = Math.cos(heading);
            double sin = Math.sin(heading);
            double robotForwardError = errorX * cos + errorY * sin;
            double robotLeftError = -errorX * sin + errorY * cos;
            if (Math.abs(robotForwardError) > 0.75) {
                forward = minimumPower(
                        Range.clip(robotForwardError * TRANSLATION_KP, -0.25, 0.25),
                        MIN_FORWARD_POWER, robotForwardError);
            }
            if (Math.abs(robotLeftError) > 0.75) {
                left = minimumPower(
                        Range.clip(robotLeftError * TRANSLATION_KP, -0.30, 0.30),
                        MIN_STRAFE_POWER, robotLeftError);
            }
        }

        double turn = 0;
        if (Math.abs(headingError) > HEADING_TOLERANCE_RADIANS) {
            turn = Range.clip(headingError * HEADING_KP, -0.30, 0.30);
            if (Math.abs(turn) < MIN_TURN_POWER) {
                turn = Math.copySign(MIN_TURN_POWER, turn);
            }
        }

        // Map pose-controller commands to the updated drivetrain mounting.
        setMecanum(forward, -left, -turn);
        telemetry.addData("Shooting pose error", "%.2f in / %+.1f deg",
                positionError, Math.toDegrees(headingError));
        telemetry.addData("Pose correction", "%s",
                forward == 0 && left == 0 && turn == 0 ? "HOLDING" : "CORRECTING");
    }

    private void recordPositionMode() {
        shootingState = "OFF - RECORDING POSE";
        shooter.setVelocity(0);
        windmill.setPower(0);
        stopDrive();

        // Wait for the A press used to enter this mode to be released.
        while (autonomousMayContinue() && gamepad1.a) idle();

        while (autonomousMayContinue() && !gamepad1.b) {
            updatePose();

            // Reduced manual power makes final positioning easier and safer.
            setMecanum(
                    -gamepad1.left_stick_y * 0.40,
                    gamepad1.left_stick_x * 0.40,
                    gamepad1.right_stick_x * 0.35);

            telemetry.addData("Mode", "NEW INTAKE + SHOOTING POSITION");
            telemetry.addData("X forward", "%+.2f in", x);
            telemetry.addData("Y left", "%+.2f in", y);
            telemetry.addData("Heading CCW", "%+.1f deg", Math.toDegrees(heading));
            telemetry.addLine("Gamepad 1 sticks move robot; press B to capture");
            telemetry.addLine("No software timeout - waits until B or Stop");
            addShootingTelemetry();
            telemetry.update();
            idle();
        }

        stopDrive();
        updatePose();
        RobotLog.ii(TAG, "RECORDED POSE x=%.2f y=%.2f heading=%.1f",
                x, y, Math.toDegrees(heading));

        while (autonomousMayContinue()) {
            telemetry.addData("Mode", "POSE CAPTURED");
            telemetry.addData("RECORDED X forward", "%+.2f in", x);
            telemetry.addData("RECORDED Y left", "%+.2f in", y);
            telemetry.addData("RECORDED heading CCW", "%+.1f deg",
                    Math.toDegrees(heading));
            telemetry.addLine("Write down these values, then press STOP");
            addShootingTelemetry();
            telemetry.update();
            idle();
        }
    }

    private boolean driveThroughPose(double targetX, double targetY,
                                     double targetHeadingDegrees, String step) {
        // This is a look-ahead waypoint, not a stopping target. Hand off to the
        // next target while the robot still has useful speed so the route forms
        // one continuous curve instead of slowing and re-accelerating here.
        return driveToPose(targetX, targetY, targetHeadingDegrees, step,
                18.0, Math.toRadians(35.0), false);
    }

    private boolean driveForwardWithIntake(double distanceInches) {
        int startingRightTicks = readRight();
        ElapsedTime timer = new ElapsedTime();
        double distanceTraveled = 0.0;
        boolean targetReached = false;
        intakeMotor.setPower(1.0);

        while (autonomousMayContinue()
                && timer.seconds() < INTAKE_FORWARD_TIMEOUT_SECONDS) {
            distanceTraveled =
                    (readRight() - startingRightTicks) / RIGHT_TICKS_PER_INCH;
            if (distanceTraveled
                    >= distanceInches - INTAKE_FORWARD_TOLERANCE_INCHES) {
                targetReached = true;
                break;
            }

            setMecanum(INTAKE_FORWARD_POWER, 0, 0);
            telemetry.addData("Step", "Forward %.0f inches with intake", distanceInches);
            telemetry.addData("Distance", "%.1f / %.1f in",
                    distanceTraveled, distanceInches);
            telemetry.addData("Intake drive time", "%.1f / %.1f sec",
                    timer.seconds(), INTAKE_FORWARD_TIMEOUT_SECONDS);
            telemetry.update();
            idle();
        }

        stopDrive();
        if (!opModeIsActive()) {
            stopIntake();
            return false;
        }

        // A timeout no longer cancels the rest of autonomous. Continue using
        // the measured distance so the following pose targets remain accurate.
        distanceTraveled =
                (readRight() - startingRightTicks) / RIGHT_TICKS_PER_INCH;
        if (!targetReached) {
            RobotLog.ww(TAG,
                    "Intake approach timed out at %.1f / %.1f inches; continuing",
                    distanceTraveled, distanceInches);
        }

        ElapsedTime intakeTimer = new ElapsedTime();
        while (autonomousMayContinue()
                && intakeTimer.seconds() < INTAKE_AFTER_DRIVE_SECONDS) {
            telemetry.addData("Step", targetReached
                    ? "Stopped; intake still running"
                    : "Intake drive timed out; continuing after hold");
            telemetry.addData("Distance", "%.1f / %.1f in",
                    distanceTraveled, distanceInches);
            telemetry.addData("Intake time", "%.1f / %.1f sec",
                    intakeTimer.seconds(), INTAKE_AFTER_DRIVE_SECONDS);
            telemetry.update();
            idle();
        }

        // Keep all intake components running through the entire second
        // approach. Its motor now has a separate encoder port from all three
        // odometry pods, so normal three-pod localization remains valid.
        x += distanceTraveled * Math.cos(heading);
        y += distanceTraveled * Math.sin(heading);
        syncPodBaselines();
        RobotLog.ii(TAG, "INTAKE_CONTINUOUS id=%s pose=(%.2f,%.2f,%.1f) "
                        + "using=left+right+center",
                runId, x, y, Math.toDegrees(heading));
        return opModeIsActive();
    }

    /** Overridden only by the calibration OpMode that records the next waypoint. */
    protected boolean captureNextPositionAfterIntake() {
        return false;
    }

    private void stopIntake() {
        intakeMotor.setPower(0);
    }

    protected final void startIntake() {
        intakeMotor.setPower(1.0);
    }

    private void beginLoweringArmForIntake() {
        flowerArm.lowerFlowerArm();
        RobotLog.ii(TAG, "ARM_LOWERED id=%s position=%.2f", runId, flowerArm.downPosition());
    }

    private void finishLoweringArmForIntake() {
        sleep(ARM_LOWER_SETTLE_MS);
    }

    private void raiseArmForParking() {
        flowerArm.raiseFlowerArm();
        RobotLog.ii(TAG, "ARM_RAISED id=%s position=%.2f", runId, flowerArm.upPosition());
        sleep(ARM_RAISE_SETTLE_MS);
    }

    private boolean driveIntakeNudge(double distanceInches) {
        return driveIntakeNudge(distanceInches, INTAKE_NUDGE_POWER);
    }

    private boolean driveIntakeNudge(double distanceInches, double nudgePower) {
        int startingRightTicks = readRight();
        double direction = Math.signum(distanceInches);
        double targetDistance = Math.abs(distanceInches);
        double timeoutSeconds = Math.max(INTAKE_NUDGE_TIMEOUT_SECONDS,
                targetDistance / 3.0);
        ElapsedTime timer = new ElapsedTime();
        while (autonomousMayContinue() && timer.seconds() < timeoutSeconds) {
            startIntake();
            double signedDistance =
                    (readRight() - startingRightTicks) / RIGHT_TICKS_PER_INCH;
            if (signedDistance * direction
                    >= targetDistance - INTAKE_FORWARD_TOLERANCE_INCHES) break;
            setMecanum(direction * nudgePower, 0, 0);
            telemetry.addData("Step", "Intake nudge %s %.1f inches",
                    direction > 0 ? "forward" : "backward", targetDistance);
            telemetry.update();
            idle();
        }
        stopDrive();
        updatePose();
        double traveled = direction * (readRight() - startingRightTicks) / RIGHT_TICKS_PER_INCH;
        RobotLog.ii(TAG, "INTAKE_NUDGE_END id=%s elapsed=%.2f traveled=%.2f target=%.2f power=%.2f",
                runId, timer.seconds(), traveled, targetDistance, nudgePower);
        return opModeIsActive();
    }

    private boolean recordSecondShootingPathAfterIntake() {
        stopDrive();
        stopIntake();
        shooter.setVelocity(0);
        windmill.setPower(0);
        shootingState = "PUSH TO SECOND SHOOTING POSITION";

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        syncPodBaselines();

        ElapsedTime pathTimer = new ElapsedTime();
        ElapsedTime pathLogTimer = new ElapsedTime();
        RobotLog.ii(TAG, "SECOND_SHOOTING_PATH_START id=%s pose=(%.2f,%.2f,%.1f)",
                runId, x, y, Math.toDegrees(heading));

        while (autonomousMayContinue() && !gamepad1.b) {
            updatePose();
            stopDrive();
            if (pathLogTimer.milliseconds() >= 100) {
                RobotLog.ii(TAG,
                        "SECOND_SHOOTING_PATH id=%s time=%.2f x=%.2f y=%.2f heading=%.1f",
                        runId, pathTimer.seconds(), x, y, Math.toDegrees(heading));
                pathLogTimer.reset();
            }
            telemetry.addData("Mode", "PUSH TO SECOND SHOOTING POSITION");
            telemetry.addData("X forward", "%+.2f in", x);
            telemetry.addData("Y left", "%+.2f in", y);
            telemetry.addData("Heading CCW", "%+.1f deg", Math.toDegrees(heading));
            telemetry.addLine("Press B to capture the final pose");
            telemetry.addLine("No timeout - waits until B or Stop");
            telemetry.update();
            idle();
        }
        if (!opModeIsActive()) return false;

        updatePose();
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        stopDrive();
        RobotLog.ii(TAG,
                "SECOND_SHOOTING_POSE id=%s time=%.2f x=%.2f y=%.2f heading=%.1f",
                runId, pathTimer.seconds(), x, y, Math.toDegrees(heading));

        while (autonomousMayContinue()) {
            stopDrive();
            telemetry.addData("Mode", "SECOND SHOOTING POSE CAPTURED");
            telemetry.addData("RECORDED X forward", "%+.2f in", x);
            telemetry.addData("RECORDED Y left", "%+.2f in", y);
            telemetry.addData("RECORDED heading CCW", "%+.1f deg",
                    Math.toDegrees(heading));
            telemetry.addLine("Write down these values, then press Stop");
            telemetry.update();
            idle();
        }
        return false;
    }

    private boolean alignToPollenColumn() {
        if (limelight == null) {
            RobotLog.ii(TAG, "VISION_ALIGN_SKIPPED id=%s Limelight disconnected", runId);
            telemetry.addLine("Limelight disconnected; skipping pollen alignment.");
            telemetry.update();
            return true;
        }
        final double targetHeading = Math.toRadians(SECOND_SHOOTING_HEADING_DEGREES);
        final double holdY = y;
        ElapsedTime timer = new ElapsedTime();
        long processedDetectionNanos = 0;
        int stableFrames = 0;
        double filteredTx = Double.NaN;

        latestPollenColumnTx = Double.NaN;
        latestPollenColumnNanos = 0;
        limelightLogTimer.reset();
        RobotLog.ii(TAG, "VISION_ALIGN_START id=%s pose=(%.2f,%.2f,%.1f) target_tx=%.2f",
                runId, x, y, Math.toDegrees(heading), POLLEN_COLUMN_TARGET_TX_DEGREES);

        while (autonomousMayContinue() && timer.seconds() < POLLEN_ALIGNMENT_TIMEOUT_SECONDS) {
            startIntake();
            updatePose();
            logSecondApproachPollen();

            double headingError = normalizeRadians(targetHeading - heading);
            boolean newColumn = latestPollenColumnNanos != 0
                    && latestPollenColumnNanos != processedDetectionNanos;
            if (newColumn) {
                processedDetectionNanos = latestPollenColumnNanos;
                filteredTx = Double.isNaN(filteredTx)
                        ? latestPollenColumnTx
                        : 0.5 * latestPollenColumnTx + 0.5 * filteredTx;
                if (Math.abs(headingError) <= Math.toRadians(4.0)
                        && Math.abs(latestPollenColumnTx - POLLEN_COLUMN_TARGET_TX_DEGREES)
                        <= POLLEN_ALIGNMENT_TOLERANCE_DEGREES) {
                    stableFrames++;
                } else {
                    stableFrames = 0;
                }
            }

            if (stableFrames >= POLLEN_ALIGNMENT_STABLE_FRAMES) {
                stopDrive();
                RobotLog.ii(TAG, "VISION_ALIGN_LOCK id=%s elapsed=%.2f "
                                + "filtered_tx=%.2f frames=%d pose=(%.2f,%.2f,%.1f)",
                        runId, timer.seconds(), filteredTx, stableFrames,
                        x, y, Math.toDegrees(heading));
                return true;
            }

            double txError = Double.isNaN(filteredTx)
                    ? 0 : filteredTx - POLLEN_COLUMN_TARGET_TX_DEGREES;
            double robotLeft = 0;
            if (!Double.isNaN(filteredTx) && pollenColumnRecentlyVisible()
                    && Math.abs(headingError) <= Math.toRadians(6.0)) {
                // Run data shows this camera mounting mirrors horizontal tx:
                // negative tx occurred while the robot was physically left of
                // the flower. Therefore negative error must command robot-right.
                robotLeft = Range.clip(txError * POLLEN_COLUMN_STRAFE_KP,
                        -POLLEN_COLUMN_MAX_STRAFE, POLLEN_COLUMN_MAX_STRAFE);
                if (Math.abs(txError) > POLLEN_ALIGNMENT_TOLERANCE_DEGREES
                        && Math.abs(robotLeft) < POLLEN_COLUMN_MIN_STRAFE) {
                    robotLeft = Math.copySign(POLLEN_COLUMN_MIN_STRAFE, robotLeft);
                }
            }

            double errorY = holdY - y;
            double forward = Range.clip(errorY * Math.sin(heading) * TRANSLATION_KP,
                    -0.12, 0.12);
            double turn = Range.clip(headingError * HEADING_KP, -0.20, 0.20);
            setMecanum(forward, -robotLeft, -turn);

            telemetry.addData("Step", "Slow Limelight flower alignment");
            telemetry.addData("Column raw / filtered / target", "%+.2f / %+.2f / %+.2f",
                    latestPollenColumnTx, filteredTx, POLLEN_COLUMN_TARGET_TX_DEGREES);
            telemetry.addData("Stable frames", "%d / %d",
                    stableFrames, POLLEN_ALIGNMENT_STABLE_FRAMES);
            telemetry.addData("Vision strafe", "%+.2f", robotLeft);
            telemetry.update();
            idle();
        }

        stopDrive();
        if (!opModeIsActive()) return false;
        RobotLog.ww(TAG, "VISION_ALIGN_TIMEOUT id=%s filtered_tx=%s frames=%d "
                        + "locking_odom_x=%.2f pose=(%.2f,%.2f,%.1f)",
                runId, Double.isNaN(filteredTx) ? "none"
                        : String.format(Locale.US, "%.2f", filteredTx),
                stableFrames, x, x, y, Math.toDegrees(heading));
        return true;
    }

    private boolean driveToPose(double targetX, double targetY,
                                double targetHeadingDegrees, String step) {
        return driveToPose(targetX, targetY, targetHeadingDegrees, step,
                POSITION_TOLERANCE_INCHES, HEADING_TOLERANCE_RADIANS, true);
    }

    private boolean driveToPose(double targetX, double targetY,
                                double targetHeadingDegrees, String step,
                                double positionTolerance, double headingTolerance,
                                boolean stopAtTarget) {
        return driveToPose(targetX, targetY, targetHeadingDegrees, step,
                positionTolerance, headingTolerance, stopAtTarget,
                WAYPOINT_TIMEOUT_SECONDS);
    }

    private boolean driveToPose(double targetX, double targetY,
                                double targetHeadingDegrees, String step,
                                double positionTolerance, double headingTolerance,
                                boolean stopAtTarget, double timeoutSeconds) {
        return driveToPose(targetX, targetY, targetHeadingDegrees, step,
                positionTolerance, headingTolerance, stopAtTarget,
                timeoutSeconds, Double.POSITIVE_INFINITY);
    }

    private boolean driveRobotRelative(double forwardInches, double leftInches,
                                       double headingDegrees, String step,
                                       boolean stopAtTarget, double timeoutSeconds) {
        updatePose();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double targetX = x + forwardInches * cos - leftInches * sin;
        double targetY = y + forwardInches * sin + leftInches * cos;
        return driveToPose(targetX, targetY, headingDegrees, step,
                0.75, Math.toRadians(4.0), stopAtTarget, timeoutSeconds);
    }

    private boolean turnInPlaceToHeading(double targetHeadingDegrees,
                                         String step, double timeoutSeconds) {
        return turnCounterClockwiseBy(180.0, step, timeoutSeconds);
    }

    private boolean turnCounterClockwiseBy(double rotationDegrees,
                                           String step, double timeoutSeconds) {
        final double tolerance = Math.toRadians(3.0);
        final double turnKp = 1.25;
        final double maxPower = 0.90;
        final double minPower = 0.22;
        ElapsedTime timer = new ElapsedTime();
        updatePose();
        double previousHeading = heading;
        double counterClockwiseRotation = 0.0;
        final double requestedRotation = Math.toRadians(rotationDegrees);

        while (autonomousMayContinue() && timer.seconds() < timeoutSeconds) {
            updatePose();
            // Accumulate the measured CCW rotation instead of calculating the
            // shortest path to -180. At exactly 180 degrees, tiny noise around
            // zero otherwise flips the shortest path between CW and CCW.
            // Direction is fixed by the motor command below. Accumulate the
            // magnitude so an encoder-sign mismatch cannot prevent stopping.
            counterClockwiseRotation += Math.abs(
                    normalizeRadians(heading - previousHeading));
            previousHeading = heading;
            double remaining = requestedRotation - counterClockwiseRotation;
            if (remaining <= tolerance) {
                stopDrive();
                RobotLog.ii(TAG, "TURN_REACHED id=%s step=%s elapsed=%.2f heading=%.1f",
                        runId, step, timer.seconds(), Math.toDegrees(heading));
                return true;
            }

            // Keep one fixed physical direction for the entire half-turn.
            double turn = Range.clip(remaining * turnKp, minPower, maxPower);
            setMecanum(0.0, 0.0, -turn);
            telemetry.addData("Step", step);
            telemetry.addData("CCW rotation", "%.1f / %.1f deg",
                    Math.toDegrees(counterClockwiseRotation), rotationDegrees);
            telemetry.addData("Turn power", "%+.2f", -turn);
            telemetry.update();
            idle();
        }

        stopDrive();
        RobotLog.ww(TAG, "TURN_TIMEOUT id=%s step=%s heading=%.1f rotation=%.1f",
                runId, step, Math.toDegrees(heading), rotationDegrees);
        return false;
    }

    private boolean driveStraightForward(double distanceInches,
                                         String step, double timeoutSeconds) {
        updatePose();
        final double targetHeading = heading;
        final double forwardPower = 0.75;
        final double headingKp = 1.20;
        final double maxHeadingCorrection = 0.45;
        int startLeft = readLeft();
        int startRight = readRight();
        ElapsedTime timer = new ElapsedTime();

        while (autonomousMayContinue() && timer.seconds() < timeoutSeconds) {
            updatePose();
            double leftDistance = Math.abs(readLeft() - startLeft)
                    / LEFT_TICKS_PER_INCH;
            double rightDistance = Math.abs(readRight() - startRight)
                    / RIGHT_TICKS_PER_INCH;
            double traveled = (leftDistance + rightDistance) / 2.0;
            if (traveled >= distanceInches) {
                stopDrive();
                RobotLog.ii(TAG,
                        "STRAIGHT_REACHED id=%s step=%s elapsed=%.2f distance=%.1f pose=(%.2f,%.2f,%.1f)",
                        runId, step, timer.seconds(), traveled,
                        x, y, Math.toDegrees(heading));
                return true;
            }

            // Isolate the feedback loops: hold only the heading here. X/Y and
            // lateral corrections stay disabled so they cannot fight forward
            // travel. Reduced forward power preserves turning authority.
            double headingError = normalizeRadians(targetHeading - heading);
            double headingCorrection = Range.clip(
                    headingError * headingKp,
                    -maxHeadingCorrection, maxHeadingCorrection);
            // Negative mixer turn produces positive/CCW odometry heading.
            setMecanum(forwardPower, 0.0, -headingCorrection);
            telemetry.addData("Step", step);
            telemetry.addData("Straight distance", "%.1f / %.1f in",
                    traveled, distanceInches);
            telemetry.addData("Heading hold", "%+.1f / %+.1f deg",
                    Math.toDegrees(heading), Math.toDegrees(targetHeading));
            telemetry.addData("Heading correction", "%+.2f", -headingCorrection);
            telemetry.update();
            idle();
        }

        stopDrive();
        RobotLog.ww(TAG, "STRAIGHT_TIMEOUT id=%s step=%s pose=(%.2f,%.2f,%.1f)",
                runId, step, x, y, Math.toDegrees(heading));
        return false;
    }

    private boolean followLineSegment(double targetX, double targetY,
                                      double targetHeadingDegrees,
                                      String step, double timeoutSeconds) {
        return followLineSegment(targetX, targetY, targetHeadingDegrees,
                step, timeoutSeconds, Double.NaN);
    }

    private boolean followLineSegment(double targetX, double targetY,
                                      double targetHeadingDegrees,
                                      String step, double timeoutSeconds,
                                      double armRaiseProgressFraction) {
        return followLineSegment(targetX, targetY, targetHeadingDegrees, step, timeoutSeconds,
                armRaiseProgressFraction, 0.95);
    }

    private boolean followLineSegment(double targetX, double targetY,
                                      double targetHeadingDegrees,
                                      String step, double timeoutSeconds,
                                      double armRaiseProgressFraction, double maxTranslation) {
        return followLineSegment(targetX, targetY, targetHeadingDegrees, step, timeoutSeconds,
                armRaiseProgressFraction, maxTranslation, 2.0);
    }

    private boolean followLineSegment(double targetX, double targetY,
                                      double targetHeadingDegrees,
                                      String step, double timeoutSeconds,
                                      double armRaiseProgressFraction, double maxTranslation,
                                      double positionTolerance) {
        return followLineSegment(targetX, targetY, targetHeadingDegrees, step, timeoutSeconds,
                armRaiseProgressFraction, maxTranslation, positionTolerance, false);
    }

    private boolean followLineSegment(double targetX, double targetY,
                                      double targetHeadingDegrees,
                                      String step, double timeoutSeconds,
                                      double armRaiseProgressFraction, double maxTranslation,
                                      double positionTolerance, boolean rotateAlongSegment) {
        updatePose();
        final double startX = x;
        final double startY = y;
        final double segmentX = targetX - startX;
        final double segmentY = targetY - startY;
        final double segmentLength = Math.hypot(segmentX, segmentY);
        if (segmentLength < 0.01) return true;

        // A cubic with collinear, evenly spaced controls is exactly a line.
        double startHeadingDegrees = rotateAlongSegment ? Math.toDegrees(heading) : targetHeadingDegrees;
        AutoBezierCurve line = new AutoBezierCurve(startX, startY,
                startX + segmentX / 3.0, startY + segmentY / 3.0,
                startX + segmentX * 2.0 / 3.0, startY + segmentY * 2.0 / 3.0,
                targetX, targetY, startHeadingDegrees, targetHeadingDegrees);
        return followCurve(line, step, timeoutSeconds, armRaiseProgressFraction,
                positionTolerance, Math.toRadians(4.0), maxTranslation);
    }

    /** Follow imported geometry using our measured three-wheel odometry and drive mixer. */
    protected final boolean followCurve(AutoDrivePath curve, String step, double timeoutSeconds,
                                       double armRaiseProgressFraction,
                                       double positionTolerance, double headingTolerance) {
        return followCurve(curve, step, timeoutSeconds, armRaiseProgressFraction,
                positionTolerance, headingTolerance, 0.95);
    }

    private boolean followCurve(AutoDrivePath curve, String step, double timeoutSeconds,
                                double armRaiseProgressFraction,
                                double positionTolerance, double headingTolerance,
                                double maxTranslation) {
        return followCurve(curve, step, timeoutSeconds, armRaiseProgressFraction,
                positionTolerance, headingTolerance, maxTranslation, Double.POSITIVE_INFINITY);
    }

    private boolean followCurve(AutoDrivePath curve, String step, double timeoutSeconds,
                                double armRaiseProgressFraction,
                                double positionTolerance, double headingTolerance,
                                double maxTranslation, double hiveEntryDistance) {
        final double targetX = curve.endX();
        final double targetY = curve.endY();
        final double segmentLength = curve.length();
        final double finalHeading = curve.headingAtDistance(segmentLength);
        final double lookaheadInches = 10.0;
        final double minTranslation = 0.20;
        final double rampDistance = 14.0;
        final double headingKp = 1.15;
        final double maxTurn = 0.50;
        final boolean parkingTransit = forcedParkInProgress && usesCapturedSecondShootingPose();
        final boolean leadParkHeading = parkingTransit && startsAtSecondShot();
        final double parkTurnHeadroom = leadParkHeading ? RED_PARK_TRANSIT_MAX_TURN : 0.12;
        ElapsedTime timer = new ElapsedTime();
        boolean armRaised = false;
        double progress = 0.0;

        while (autonomousMayContinue() && timer.seconds() < timeoutSeconds) {
            updatePose();
            // Arc-length progress drives lookahead, heading and mechanism timing.
            progress = Math.max(progress, curve.closestDistance(x, y));
            double crossTrack = Math.hypot(curve.xAtDistance(progress) - x,
                    curve.yAtDistance(progress) - y);
            double remaining = Math.hypot(targetX - x, targetY - y);
            double headingProgress = leadParkHeading ? Math.min(progress + lookaheadInches, segmentLength) : progress;
            double targetHeading = curve.headingAtDistance(headingProgress);
            double headingError = normalizeRadians(targetHeading - heading);
            double finalHeadingError = normalizeRadians(finalHeading - heading);
            if (progress >= hiveEntryDistance && progress <= hiveEntryDistance + lookaheadInches
                    && (Math.abs(headingError) > Math.toRadians(10.0) || crossTrack > 2.0)) {
                stopDrive();
                RobotLog.ww(TAG, "HIVE_ENTRY_MISALIGNED id=%s cross=%.2f heading_error=%.1f",
                        runId, crossTrack, Math.toDegrees(headingError));
                return false;
            }

            if (!armRaised && !Double.isNaN(armRaiseProgressFraction)
                    && progress >= segmentLength * armRaiseProgressFraction) {
                flowerArm.raiseFlowerArm();
                armRaised = true;
                RobotLog.ii(TAG,
                        "ARM_RAISED_WHILE_DRIVING id=%s position=%.2f progress=%.1f/%.1f",
                        runId, flowerArm.upPosition(), progress, segmentLength);
            }

            if (remaining <= positionTolerance
                    && (parkingTransit || Math.abs(finalHeadingError) <= headingTolerance)) {
                stopDrive();
                RobotLog.ii(TAG,
                        "SEGMENT_REACHED id=%s step=%s elapsed=%.2f remaining=%.2f cross=%.2f pose=(%.2f,%.2f,%.1f)",
                        runId, step, timer.seconds(), remaining, crossTrack,
                        x, y, Math.toDegrees(heading));
                return true;
            }

            double lookaheadProgress = Range.clip(
                    progress + lookaheadInches, 0.0, segmentLength);
            double aimX = curve.xAtDistance(lookaheadProgress);
            double aimY = curve.yAtDistance(lookaheadProgress);
            if (segmentLength - progress <= lookaheadInches) {
                aimX = targetX;
                aimY = targetY;
            }
            double aimErrorX = aimX - x;
            double aimErrorY = aimY - y;
            double aimLength = Math.max(0.001, Math.hypot(aimErrorX, aimErrorY));

            double rampUp = Range.clip((progress + 3.0) / rampDistance, 0.35, 1.0);
            double rampDown = Range.clip(remaining / rampDistance, 0.0, 1.0);
            double translation = Range.clip(maxTranslation * Math.min(rampUp, rampDown),
                    minTranslation, maxTranslation);
            if (!parkingTransit) {
                double headingScale = Range.clip(
                        1.0 - Math.abs(headingError) / Math.toRadians(100.0),
                        0.25, 1.0);
                translation *= headingScale;
            }
            if (remaining <= positionTolerance) {
                // Finish heading without creeping around an already reached endpoint.
                translation = 0.0;
                headingError = finalHeadingError;
            }

            double fieldForwardX = translation * aimErrorX / aimLength;
            double fieldForwardY = translation * aimErrorY / aimLength;
            double cos = Math.cos(heading);
            double sin = Math.sin(heading);
            double robotForward = fieldForwardX * cos + fieldForwardY * sin;
            double robotLeft = -fieldForwardX * sin + fieldForwardY * cos;
            double headingCorrection = Range.clip(
                    headingError * headingKp, -maxTurn, maxTurn);
            if (Math.abs(headingError) > headingTolerance
                    && Math.abs(headingCorrection) < MIN_TURN_POWER) {
                headingCorrection = Math.copySign(MIN_TURN_POWER, headingError);
            }
            double mixerTurn = -headingCorrection;

            double translationWheelMax = Math.max(
                    Math.abs(robotForward + robotLeft),
                    Math.abs(robotForward - robotLeft));
            // Parking keeps the requested translation and uses spare wheel power to turn.
            double availableForTranslation = parkingTransit
                    ? 1.0 - Math.min(parkTurnHeadroom, Math.abs(mixerTurn))
                    : Math.max(0.20, 1.0 - Math.abs(mixerTurn));
            if (translationWheelMax > availableForTranslation) {
                double scale = availableForTranslation / translationWheelMax;
                robotForward *= scale;
                robotLeft *= scale;
            }
            if (parkingTransit) {
                double availableForTurn = Math.min(RED_PARK_TRANSIT_MAX_TURN,
                        1.0 - Math.min(availableForTranslation, translationWheelMax));
                mixerTurn = Range.clip(mixerTurn, -availableForTurn, availableForTurn);
            }

            setMecanum(robotForward, -robotLeft, mixerTurn);
            telemetry.addData("Step", step);
            telemetry.addData("Segment progress", "%.1f / %.1f in",
                    progress, segmentLength);
            telemetry.addData("Cross-track / remaining", "%+.1f / %.1f in",
                    crossTrack, remaining);
            telemetry.addData("Heading", "%+.1f / %+.1f deg",
                    Math.toDegrees(heading), Math.toDegrees(targetHeading));
            telemetry.addData("Command F / L / T", "%+.2f / %+.2f / %+.2f",
                    robotForward, robotLeft, mixerTurn);
            telemetry.update();
            idle();
        }

        stopDrive();
        RobotLog.ww(TAG,
                "SEGMENT_TIMEOUT id=%s step=%s pose=(%.2f,%.2f,%.1f) target=(%.2f,%.2f,%.1f)",
                runId, step, x, y, Math.toDegrees(heading),
                targetX, targetY, Math.toDegrees(finalHeading));
        return false;
    }

    private boolean driveFixedVectorToPose(double targetX, double targetY,
                                           double targetHeadingDegrees,
                                           String step, double timeoutSeconds) {
        updatePose();
        final double startX = x;
        final double startY = y;
        final double targetHeading = Math.toRadians(targetHeadingDegrees);
        final double errorX = targetX - x;
        final double errorY = targetY - y;
        final double commandedDistance = Math.hypot(errorX, errorY);
        final double cos = Math.cos(heading);
        final double sin = Math.sin(heading);
        final double robotForward = errorX * cos + errorY * sin;
        final double robotLeft = -errorX * sin + errorY * cos;
        final double vectorLength = Math.max(0.001,
                Math.hypot(robotForward, robotLeft));
        final double translationPower = 0.80;
        final double forwardCommand = translationPower * robotForward / vectorLength;
        final double leftCommand = translationPower * robotLeft / vectorLength;
        ElapsedTime timer = new ElapsedTime();

        while (autonomousMayContinue() && timer.seconds() < timeoutSeconds) {
            updatePose();
            double remaining = Math.hypot(targetX - x, targetY - y);
            double traveled = Math.hypot(x - startX, y - startY);
            if (remaining <= 2.5 || traveled >= commandedDistance) {
                stopDrive();
                RobotLog.ii(TAG,
                        "FIXED_VECTOR_REACHED id=%s step=%s elapsed=%.2f remaining=%.1f pose=(%.2f,%.2f,%.1f)",
                        runId, step, timer.seconds(), remaining,
                        x, y, Math.toDegrees(heading));
                return true;
            }

            double headingError = normalizeRadians(targetHeading - heading);
            double headingCorrection = Range.clip(
                    headingError * 1.20, -0.40, 0.40);
            // Keep the translation vector fixed. Only heading is corrected.
            setMecanum(forwardCommand, -leftCommand, -headingCorrection);
            telemetry.addData("Step", step);
            telemetry.addData("Remaining", "%.1f in", remaining);
            telemetry.addData("Fixed drive F / L", "%+.2f / %+.2f",
                    forwardCommand, leftCommand);
            telemetry.addData("Heading", "%+.1f / %+.1f deg",
                    Math.toDegrees(heading), targetHeadingDegrees);
            telemetry.update();
            idle();
        }

        stopDrive();
        RobotLog.ww(TAG, "FIXED_VECTOR_TIMEOUT id=%s step=%s pose=(%.2f,%.2f,%.1f)",
                runId, step, x, y, Math.toDegrees(heading));
        return false;
    }

    private boolean driveToPose(double targetX, double targetY,
                                double targetHeadingDegrees, String step,
                                double positionTolerance, double headingTolerance,
                                boolean stopAtTarget, double timeoutSeconds,
                                double headingTimeoutSeconds) {
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime headingTimer = new ElapsedTime();
        boolean headingTimerStarted = false;
        double targetHeading = Math.toRadians(targetHeadingDegrees);
        RobotLog.ii(TAG, "WAYPOINT_START id=%s step=%s target=(%.2f,%.2f,%.1f) "
                        + "start=(%.2f,%.2f,%.1f) timeout=%.1f",
                runId, step, targetX, targetY, targetHeadingDegrees,
                x, y, Math.toDegrees(heading), timeoutSeconds);

        while (autonomousMayContinue() && timer.seconds() < timeoutSeconds) {
            // Intake runs along the collection path, but stops after the
            // timed half-second hold before traveling to the next position.
            if (runIntakeDuringPath) startIntake();
            updatePose();
            if (logSecondApproachPollen) logSecondApproachPollen();
            double errorX = targetX - x;
            double errorY = targetY - y;
            double positionError = Math.hypot(errorX, errorY);
            double headingError = normalizeRadians(targetHeading - heading);
            boolean aimingWhileCollecting = "FINAL".equals(movingShotPhase);
            double collectionTurn = aimingWhileCollecting ? aimAndFeedWhileMoving() : Double.NaN;

            if (positionError <= positionTolerance
                    && (aimingWhileCollecting || Math.abs(headingError) <= headingTolerance)) {
                if (stopAtTarget) stopDrive();
                RobotLog.ii(TAG, "WAYPOINT_REACHED id=%s step=%s elapsed=%.2f "
                                + "pose=(%.2f,%.2f,%.1f) error=(%.2f,%.1f)",
                        runId, step, timer.seconds(), x, y, Math.toDegrees(heading),
                        positionError, Math.toDegrees(headingError));
                return true;
            }

            if (positionError <= positionTolerance && !headingTimerStarted) {
                headingTimer.reset();
                headingTimerStarted = true;
                RobotLog.ii(TAG, "HEADING_SETTLE_START id=%s step=%s timeout=%.1f",
                        runId, step, headingTimeoutSeconds);
            }
            if (headingTimerStarted
                    && headingTimer.seconds() >= headingTimeoutSeconds) {
                stopDrive();
                RobotLog.ww(TAG, "HEADING_SETTLE_TIMEOUT id=%s step=%s elapsed=%.2f "
                                + "pose=(%.2f,%.2f,%.1f) heading_error=%.1f; continuing",
                        runId, step, headingTimer.seconds(), x, y,
                        Math.toDegrees(heading), Math.toDegrees(headingError));
                telemetry.addData("Status",
                        "Heading timed out after %.1f sec; continuing",
                        headingTimeoutSeconds);
                telemetry.update();
                return true;
            }

            double cos = Math.cos(heading);
            double sin = Math.sin(heading);
            double robotForwardError = errorX * cos + errorY * sin;
            double robotLeftError = -errorX * sin + errorY * cos;
            // Each axis must remain below this value for the combined radial
            // error to fit inside the requested position tolerance. The old
            // fixed 0.75-inch dead zone made a 0.60-inch tolerance impossible.
            double axisTolerance = positionTolerance / Math.sqrt(2.0);

            // Scale both translation axes together. Clipping them separately
            // turns a shallow diagonal into equal full forward/strafe power,
            // which powers only two wheels and makes the controller hunt.
            double rawForward = robotForwardError * TRANSLATION_KP;
            double rawLeft = robotLeftError * TRANSLATION_KP;
            double translationScale = Math.max(1.0, Math.max(
                    Math.abs(rawForward) / MAX_FORWARD_POWER,
                    Math.abs(rawLeft) / MAX_STRAFE_POWER));
            double forward = minimumPower(rawForward / translationScale,
                    intakeJogMinForwardPower,
                    robotForwardError);
            double left = minimumPower(rawLeft / translationScale,
                    MIN_STRAFE_POWER, robotLeftError);
            double turn = Range.clip(headingError * HEADING_KP,
                    -MAX_TURN_POWER, MAX_TURN_POWER);

            if (logSecondApproachPollen
                    && Math.abs(headingError)
                    > SECOND_APPROACH_LARGE_HEADING_ERROR_RADIANS) {
                // Rotate early enough to expose the flower to the Limelight,
                // while continuing along the same curved odometry path.
                forward *= SECOND_APPROACH_TRANSLATION_SCALE_WHILE_TURNING;
                left *= SECOND_APPROACH_TRANSLATION_SCALE_WHILE_TURNING;
                turn = Range.clip(headingError * SECOND_APPROACH_TURN_KP,
                        -SECOND_APPROACH_MAX_TURN_POWER,
                        SECOND_APPROACH_MAX_TURN_POWER);
            }

            if (Math.abs(robotForwardError) <= axisTolerance) forward = 0;
            if (Math.abs(robotLeftError) <= axisTolerance) left = 0;
            if (Math.abs(headingError) <= headingTolerance) {
                turn = 0;
            } else if (Math.abs(turn) < MIN_TURN_POWER) {
                turn = Math.copySign(MIN_TURN_POWER, turn);
            }

            setMecanum(forward, -left, Double.isFinite(collectionTurn) ? -collectionTurn : -turn);

            telemetry.addData("Step", step);
            telemetry.addData("Target X / Y", "%.1f / %.1f in", targetX, targetY);
            telemetry.addData("Target heading", "%.0f deg", targetHeadingDegrees);
            telemetry.addData("Pose X / Y", "%+.1f / %+.1f in", x, y);
            telemetry.addData("Heading", "%+.1f deg", Math.toDegrees(heading));
            telemetry.addData("Position error", "%.2f in", positionError);
            telemetry.addData("Heading error", "%+.1f deg",
                    Math.toDegrees(headingError));
            telemetry.addData("Waypoint time", "%.1f / %.1f sec",
                    timer.seconds(), timeoutSeconds);
            if (headingTimerStarted && !Double.isInfinite(headingTimeoutSeconds)) {
                telemetry.addData("Heading settle time", "%.1f / %.1f sec",
                        headingTimer.seconds(), headingTimeoutSeconds);
            }
            telemetry.addData("Drive command F / L / T", "%+.2f / %+.2f / %+.2f",
                    forward, left, turn);
            if (logSecondApproachPollen) {
                telemetry.addData("Column tx", "%+.2f", latestPollenColumnTx);
            }
            addShootingTelemetry();
            telemetry.update();
            idle();
        }

        stopDrive();
        if (!opModeIsActive()) return false;

        // Missing a tight pose tolerance should not silently cancel every
        // remaining autonomous action. Stop safely, report the miss, and let
        // the next step continue from the measured pose.
        RobotLog.ww(TAG, "WAYPOINT_TIMEOUT id=%s step=%s pose=(%.2f,%.2f,%.1f) "
                        + "target=(%.2f,%.2f,%.1f)",
                runId, step, x, y, Math.toDegrees(heading),
                targetX, targetY, targetHeadingDegrees);
        telemetry.addData("Status", "Timed out during %s; continuing", step);
        addShootingTelemetry();
        telemetry.update();
        return true;
    }

    private void logSecondApproachPollen() {
        if (limelight == null) return;
        if (limelightLogTimer.milliseconds() < 100) return;
        limelightLogTimer.reset();

        LLResult result = limelight.getLatestResult();
        List<LLResultTypes.DetectorResult> pollenDetections = validPollen(result);
        if (pollenDetections.isEmpty()) {
            RobotLog.dd(TAG, "SECOND_APPROACH_POLLEN id=%s none staleness_ms=%d pose=(%.2f,%.2f,%.1f)",
                    runId,
                    result == null ? -1 : result.getStaleness(),
                    x, y, Math.toDegrees(heading));
            telemetry.addData("Second-approach pollen", "not detected");
            return;
        }

        double columnTx = findPollenColumnTx(pollenDetections);
        if (!Double.isNaN(columnTx)) {
            latestPollenColumnTx = columnTx;
            latestPollenColumnNanos = System.nanoTime();
        }

        LLResultTypes.DetectorResult pollen = pollenDetections.get(0);
        double minTx = Double.POSITIVE_INFINITY;
        double maxTx = Double.NEGATIVE_INFINITY;
        double minTy = Double.POSITIVE_INFINITY;
        double maxTy = Double.NEGATIVE_INFINITY;
        StringBuilder detections = new StringBuilder();
        for (int i = 0; i < pollenDetections.size(); i++) {
            LLResultTypes.DetectorResult detection = pollenDetections.get(i);
            double detectionTx = detection.getTargetXDegrees();
            double detectionTy = detection.getTargetYDegrees();
            minTx = Math.min(minTx, detectionTx);
            maxTx = Math.max(maxTx, detectionTx);
            minTy = Math.min(minTy, detectionTy);
            maxTy = Math.max(maxTy, detectionTy);
            if (i > 0) detections.append(';');
            detections.append(String.format(Locale.US,
                    "#%d(tx=%+.2f,ty=%+.2f,area=%.3f,conf=%.2f)",
                    i, detectionTx, detectionTy, detection.getTargetArea(),
                    detection.getConfidence()));
        }

        double area = pollen.getTargetArea();
        double tx = pollen.getTargetXDegrees();
        double ty = pollen.getTargetYDegrees();
        double estimatedForward = LIMELIGHT_DISTANCE_SCALE
                / Math.sqrt(Math.max(area, LIMELIGHT_MIN_AREA_PERCENT));
        double estimatedRight = LIMELIGHT_CAMERA_RIGHT_INCHES
                + estimatedForward * Math.tan(Math.toRadians(tx));

        RobotLog.ii(TAG, String.format(Locale.US,
                "SECOND_APPROACH_POLLEN id=%s count=%d tx_span=%.2f ty_span=%.2f "
                        + "column_tx=%s column_error=%s forward=%.2f right=%.2f "
                        + "tx=%.2f ty=%.2f area=%.4f "
                        + "confidence=%.3f pose=(%.2f,%.2f,%.1f) detections=%s",
                runId, pollenDetections.size(), maxTx - minTx, maxTy - minTy,
                Double.isNaN(columnTx) ? "none" : String.format(Locale.US, "%+.2f", columnTx),
                Double.isNaN(columnTx) ? "none" : String.format(Locale.US, "%+.2f",
                        columnTx - POLLEN_COLUMN_TARGET_TX_DEGREES),
                estimatedForward, estimatedRight, tx, ty, area,
                pollen.getConfidence(), x, y, Math.toDegrees(heading), detections));
        telemetry.addData("Pollen detections / tx span / ty span", "%d / %.1f / %.1f",
                pollenDetections.size(), maxTx - minTx, maxTy - minTy);
        telemetry.addData("Pollen relative F / R", "%.1f / %+.1f in",
                estimatedForward, estimatedRight);
        telemetry.addData("Pollen tx / ty", "%+.1f / %+.1f deg", tx, ty);
        telemetry.addData("Pollen column tx", Double.isNaN(columnTx)
                ? "not confirmed" : String.format(Locale.US, "%+.2f deg", columnTx));
    }

    private double findPollenColumnTx(
            List<LLResultTypes.DetectorResult> detections) {
        double bestScore = Double.NEGATIVE_INFINITY;
        double bestTx = Double.NaN;
        for (int i = 0; i < detections.size(); i++) {
                LLResultTypes.DetectorResult a = detections.get(i);
            for (int j = i + 1; j < detections.size(); j++) {
                LLResultTypes.DetectorResult b = detections.get(j);
                if (a.getTargetArea() < POLLEN_COLUMN_MIN_MEMBER_AREA_PERCENT
                        || b.getTargetArea() < POLLEN_COLUMN_MIN_MEMBER_AREA_PERCENT) {
                    continue;
                }
                double txSpread = Math.abs(a.getTargetXDegrees()
                        - b.getTargetXDegrees());
                double tySpread = Math.abs(a.getTargetYDegrees()
                        - b.getTargetYDegrees());
                if (txSpread > POLLEN_COLUMN_MAX_TX_SPREAD_DEGREES
                        || tySpread < POLLEN_COLUMN_MIN_TY_SPREAD_DEGREES
                        || tySpread > POLLEN_COLUMN_MAX_TY_SPREAD_DEGREES) {
                    continue;
                }
                double pairTx = (a.getTargetXDegrees()
                        + b.getTargetXDegrees()) / 2.0;
                // The real flower column has consistently appeared near the
                // center of the camera. Far-edge pairs at the 20% threshold
                // are wall/background false positives and must remain log-only.
                if (pairTx < POLLEN_COLUMN_MIN_GUIDANCE_TX_DEGREES
                        || pairTx > POLLEN_COLUMN_MAX_GUIDANCE_TX_DEGREES) {
                    continue;
                }
                double score = a.getConfidence() + b.getConfidence();
                if (score > bestScore) {
                    bestScore = score;
                    bestTx = pairTx;
                }
            }
        }
        return bestTx;
    }

    private boolean pollenColumnRecentlyVisible() {
        return latestPollenColumnNanos != 0
                && (System.nanoTime() - latestPollenColumnNanos) / 1_000_000L
                <= POLLEN_COLUMN_HOLD_MS;
    }

    private LLResultTypes.DetectorResult closestPollen(LLResult result) {
        List<LLResultTypes.DetectorResult> detections = validPollen(result);
        return detections.isEmpty() ? null : detections.get(0);
    }

    private List<LLResultTypes.DetectorResult> validPollen(LLResult result) {
        List<LLResultTypes.DetectorResult> pollen = new ArrayList<>();
        if (result == null || result.getStaleness() > LIMELIGHT_MAX_STALENESS_MS) {
            return pollen;
        }
        for (LLResultTypes.DetectorResult detection : result.getDetectorResults()) {
            String label = detection.getClassName();
            if (label == null
                    || !label.toLowerCase(Locale.US).trim().equals("pollen")
                    || detection.getConfidence() < LIMELIGHT_MIN_CONFIDENCE
                    || detection.getTargetArea() < LIMELIGHT_MIN_AREA_PERCENT) {
                continue;
            }
            pollen.add(detection);
        }
        pollen.sort((a, b) -> Double.compare(b.getTargetArea(), a.getTargetArea()));
        return pollen;
    }

    private void addShootingTelemetry() {
        telemetry.addData("Shooting state", shootingState);
        telemetry.addData("Actual shooter speed", "%.1f ticks/s",
                Math.abs(shooter.getVelocity()));
        telemetry.addData("Shooter target", "%.0f ticks/s", shooterTargetVelocity);
    }

    private double minimumPower(double power, double minimum, double error) {
        if (Math.abs(power) < minimum && Math.abs(error) > 0) {
            return Math.copySign(minimum, error);
        }
        return power;
    }

    private void updatePose() {
        int currentLeft = readLeft();
        int currentRight = readRight();
        int currentCenter = readCenter();
        double deltaRight = (currentRight - previousRight) / RIGHT_TICKS_PER_INCH;
        double deltaCenter = (currentCenter - previousCenter) / CENTER_TICKS_PER_INCH;
        double deltaLeft = (currentLeft - previousLeft) / LEFT_TICKS_PER_INCH;
        previousLeft = currentLeft;
        previousRight = currentRight;
        previousCenter = currentCenter;

        // With the installed pod directions, left-minus-right is positive for
        // a counterclockwise turn.
        double deltaHeading = (deltaLeft - deltaRight) / POD_SPACING_INCHES;
        double forward = (deltaLeft + deltaRight) / 2.0;
        double lateral = deltaCenter - CENTER_POD_X_INCHES * deltaHeading;
        double midpoint = heading + deltaHeading / 2.0;
        x += forward * Math.cos(midpoint) - lateral * Math.sin(midpoint);
        y += forward * Math.sin(midpoint) + lateral * Math.cos(midpoint);
        heading = normalizeRadians(heading + deltaHeading);
    }

    private void resetPose() {
        syncPodBaselines();
        x = 0;
        y = 0;
        heading = 0;
    }

    private void syncPodBaselines() {
        previousLeft = readLeft();
        previousRight = readRight();
        previousCenter = readCenter();
    }

    private void prepareDriveMotor(DcMotor motor) {
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
    }

    private void preparePod(DcMotor pod) {
        pod.setPower(0);
        pod.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    // frontLeft is configured REVERSE, which also reverses its encoder count.
    // That produces the same forward-positive sign as the former -raw reading.
    private int readLeft() { return leftPod.getCurrentPosition(); }
    private int readRight() { return rightPod.getCurrentPosition(); }
    private int readCenter() { return -centerPod.getCurrentPosition(); }

    private void setMecanum(double forward, double left, double turn) {
        if (usesCapturedSecondShootingPose() && (forward != 0.0 || left != 0.0 || turn != 0.0)) {
            startIntake();
        }
        double fl = forward + left + turn;
        double fr = forward - left - turn;
        double bl = forward - left + turn;
        double br = forward + left - turn;
        double scale = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));
        frontLeft.setPower(fl / scale);
        frontRight.setPower(fr / scale);
        backLeft.setPower(bl / scale);
        backRight.setPower(br / scale);
    }

    private void stopDrive() { setMecanum(0, 0, 0); }

    private double normalizeRadians(double angle) {
        while (angle > Math.PI) angle -= 2.0 * Math.PI;
        while (angle <= -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }
}
