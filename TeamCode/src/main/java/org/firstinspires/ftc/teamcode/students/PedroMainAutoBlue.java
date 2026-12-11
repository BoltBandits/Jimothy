package org.firstinspires.ftc.teamcode.students;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

@Disabled
@Autonomous(name = "Pedro Main Auto Blue", group = "PedroTests")
public class PedroMainAutoBlue extends LinearOpMode {
    private static final double TAG_WAIT_SECONDS = 5.0;
    // TODO: Tune this fallback after the distance-based shots are dialed in.
    private static final double FALLBACK_SPEED_FRACTION = 0.48;
    private static final String FIRST_TARGET = "BLUE SCORING";
    private static final String SECOND_AND_FINAL_TARGET = "BLUE AUDIENCE";

    private ShooterSystem shooterSystem;
    private IntakeSystem intakeSystem;
    private FlowerArmSystem flowerArmSystem;
    private CameraSystem cameraSystem;
    Follower follower;
    private double intakePower = 1;
    private CameraSystem.TagInfo latestTag;
    private boolean blueTagSeen;

    @Override
    public void runOpMode() throws InterruptedException {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, Math.toRadians(90)));
        shooterSystem = new ShooterSystem(hardwareMap);
        intakeSystem = new IntakeSystem(hardwareMap);
        flowerArmSystem = new FlowerArmSystem(hardwareMap);
        cameraSystem = new CameraSystem(hardwareMap);

        final PoseFactory poses = PoseFactory.degrees();
        final Pose start = poses.of(55.9219, 7.7305, 270);
        final Pose firstIntake = poses.of(8.5419, 17.4305, 272.7);
        final Pose firstIntakeControl1 = poses.of(42.022799, 18.764742, 0);
        final Pose firstIntakeControl2 = poses.of(24.053606, 11.661314, 0);
        final Pose intakeNudge = poses.of(9.107177, 5.443822, 272.7);
        final Pose clearance = poses.of(14.864984, 10.72091, 270);
        final Pose clearanceApproach = poses.of(25.407897427596687, 41.18884211988771, 270);
        final Pose clearanceControl1 = poses.of(18.598141536349544, 20.958317798384464, 0);
        final Pose clearanceControl2 = poses.of(23.376012175638465, 30.899178110405103, 0);
        final Pose armRaisePoint = poses.of(28.097401732013743, 63.50406430060492, 226.12611451654703);
        final Pose approachControl1 = poses.of(27.209315486739186, 48.442310342759185, 0);
        final Pose approachControl2 = poses.of(27.835876369269684, 55.91959702239608, 0);
        final Pose secondShotApproach = poses.of(40.5419, 128.8005, 100);
        final Pose approachAfterRaiseControl1 = poses.of(28.849219755126352, 85.30745321721119, 0);
        final Pose approachAfterRaiseControl2 = poses.of(26.58433193378663, 107.99659795920408, 0);
        final Pose secondShot = poses.of(42.511516, 129.147796, 100);
        final Pose backAway = poses.of(44.247997, 119.299719, 100);
        final Pose finalCollect = poses.of(41.526708, 128.974148, 100);
        final Pose reverseNudge = poses.of(42.047652, 126.019725, 100);
        final Pose forwardNudge = poses.of(41.526708, 128.974148, 100);
        final Pose park = poses.of(8.1919, 117.6605, 100);
        final Pose parkControl = poses.of(10.669468177090508, 139.18023473803018, 0);

        Path route1 = Paths.path(Paths.curve(start, firstIntakeControl1, firstIntakeControl2, firstIntake).linear(start, firstIntake));
        Path route2 = Paths.path(Paths.line(firstIntake, intakeNudge).constant(intakeNudge));
        Path route3 = Paths.path(Paths.line(intakeNudge, clearance).constant(clearance));
        Path route4 = Paths.path(Paths.curve(clearance, clearanceControl1, clearanceControl2, clearanceApproach).constant(clearanceApproach));
        Path route5BeforeArmRaise = Paths.path(Paths.curve(clearanceApproach, approachControl1, approachControl2, armRaisePoint).linear(clearanceApproach, armRaisePoint));
        Path route5AfterArmRaise = Paths.path(Paths.curve(armRaisePoint, approachAfterRaiseControl1, approachAfterRaiseControl2, secondShotApproach).linear(armRaisePoint, secondShotApproach));
        Path route6 = Paths.path(Paths.line(secondShotApproach, secondShot).constant(secondShot));
        Path route7 = Paths.path(Paths.line(secondShot, backAway).constant(backAway));
        Path route8 = Paths.path(Paths.line(backAway, finalCollect).constant(finalCollect));
        Path route9 = Paths.path(Paths.line(finalCollect, reverseNudge).constant(reverseNudge));
        Path route10 = Paths.path(Paths.line(reverseNudge, forwardNudge).constant(forwardNudge));
        Path route11 = Paths.path(Paths.curve(forwardNudge, parkControl, park).constant(park));

        Thread.sleep(1000);
        waitForStart();
        follower.setPose(start);
        follower.update();

        shootWhenTagAvailable(FIRST_TARGET);
        followPath(route1, true, false);
        flowerArmSystem.lowerFlowerArm();
        Thread.sleep(250);
        followPath(route2, true, false);
        followPath(route3, true, false);
        followPath(route4, true, false);
        followPath(route5BeforeArmRaise, true, false);
        flowerArmSystem.raiseFlowerArm();
        followPath(route5AfterArmRaise, true, false);
        followPath(route6, false, false);
        intakeSystem.stopIntake();

        shootWhenTagAvailable(SECOND_AND_FINAL_TARGET);
        followPath(route7, false, false);
        flowerArmSystem.lowerFlowerArm();
        Thread.sleep(250);
        followPath(route8, true, false);
        Thread.sleep(500);
        followPath(route9, true, false);
        followPath(route10, true, false);

        shootWhenTagAvailable(SECOND_AND_FINAL_TARGET);
        followPath(route11, false, false);
    }

    private void shootWhenTagAvailable(String expectedTag) {
        ElapsedTime tagTimer = new ElapsedTime();
        while (opModeIsActive() && tagTimer.seconds() < TAG_WAIT_SECONDS) {
            CameraSystem.TagInfo tag = cameraSystem.getTagNamed(expectedTag);
            telemetry.addData("Expected AprilTag", expectedTag);
            telemetry.addData("AprilTag", tag.found ? tag.name : "Not Found");
            telemetry.addData("Tag scan", "%.1f / %.1f sec", tagTimer.seconds(), TAG_WAIT_SECONDS);
            telemetry.update();
            if (tag.found) {
                shooterSystem.shootForRange(this, tag.rangeInches, 0.97, 0.93, 4.0);
                return;
            }
            idle();
        }
        shooterSystem.shoot(this, FALLBACK_SPEED_FRACTION, 0.97, 0.93, 4.0);
    }

    /** Drives one Pedro path to completion before the next command begins. */
    private void followPath(Path path, boolean intakeOn, boolean cameraOn) {
        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            if (intakeOn) {
                intakeSystem.startIntake(intakePower);
            }
            telemetry.addData("Intake", intakePower == 0.0 ? "STOPPED" : "RUNNING (%.2f)", intakePower);
            telemetry.update();
            if (cameraOn) {
                latestTag = cameraSystem.getTag();
                if (latestTag.isBlueTarget()) {
                    blueTagSeen = true;
                }
                telemetry.addData("AprilTag", blueTagSeen ? "Found" : "Not Found");
                telemetry.update();
            }
        }
    }
}
