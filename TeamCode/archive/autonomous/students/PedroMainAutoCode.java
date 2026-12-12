package org.firstinspires.ftc.teamcode.students;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

/**
 * Pedro version of Red Autonomous Mode using Pedro-Main-Auto.pp.json.
 * The second intake curve is split at Red Autonomous Mode's 25% arm-raise point.
 */
@Disabled
@Autonomous(name = "Pedro Main Auto Code", group = "PedroTests")
public class PedroMainAutoCode extends LinearOpMode {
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

        final PoseFactory poseFactory = PoseFactory.degrees();

        final Pose start = poseFactory.of(55.9219, 7.7305, 270);
        final Pose firstIntake = poseFactory.of(8.5419, 17.4305, 272.7);
        final Pose firstIntakeControl1 = poseFactory.of(42.022799, 18.764742, 0);
        final Pose firstIntakeControl2 = poseFactory.of(24.053606, 11.661314, 0);
        final Pose intakeNudge = poseFactory.of(9.107177, 5.443822, 272.7);
        final Pose clearance = poseFactory.of(14.864984, 10.72091, 270);
        final Pose clearanceApproach = poseFactory.of(25.407897427596687, 41.18884211988771, 270);
        final Pose clearanceControl1 = poseFactory.of(18.598141536349544, 20.958317798384464, 0);
        final Pose clearanceControl2 = poseFactory.of(23.376012175638465, 30.899178110405103, 0);
        final Pose armRaisePoint = poseFactory.of(28.097401732013743, 63.50406430060492, 226.12611451654703);
        final Pose approachControl1 = poseFactory.of(27.209315486739186, 48.442310342759185, 0);
        final Pose approachControl2 = poseFactory.of(27.835876369269684, 55.91959702239608, 0);
        final Pose secondShotApproach = poseFactory.of(40.5419, 128.8005, 100);
        final Pose approachAfterRaiseControl1 = poseFactory.of(28.849219755126352, 85.30745321721119, 0);
        final Pose approachAfterRaiseControl2 = poseFactory.of(26.58433193378663, 107.99659795920408, 0);
        final Pose secondShot = poseFactory.of(42.511516, 129.147796, 100);
        final Pose backAway = poseFactory.of(44.247997, 119.299719, 100);
        final Pose finalCollect = poseFactory.of(41.526708, 128.974148, 100);
        final Pose reverseNudge = poseFactory.of(42.047652, 126.019725, 100);
        final Pose forwardNudge = poseFactory.of(41.526708, 128.974148, 100);
        final Pose park = poseFactory.of(8.1919, 117.6605, 100);
        final Pose parkControl = poseFactory.of(10.669468177090508, 139.18023473803018, 0);

        Path route1 = Paths.path(Paths.curve(start, firstIntakeControl1, firstIntakeControl2, firstIntake)
                .linear(start, firstIntake));
        Path route2 = Paths.path(Paths.line(firstIntake, intakeNudge).constant(intakeNudge));
        Path route3 = Paths.path(Paths.line(intakeNudge, clearance).constant(clearance));
        Path route4 = Paths.path(Paths.curve(clearance, clearanceControl1, clearanceControl2, clearanceApproach)
                .constant(clearanceApproach));
        Path route5BeforeArmRaise = Paths.path(Paths.curve(clearanceApproach, approachControl1,
                approachControl2, armRaisePoint).linear(clearanceApproach, armRaisePoint));
        Path route5AfterArmRaise = Paths.path(Paths.curve(armRaisePoint, approachAfterRaiseControl1,
                approachAfterRaiseControl2, secondShotApproach).linear(armRaisePoint, secondShotApproach));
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

        // Red Autonomous Mode: opening four-second shot.
        shooterSystem.shoot(this, 0.48, 0.97, 4.0);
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

        // Red Autonomous Mode: second four-second shot.
        shooterSystem.shoot(this, 0.48, 0.97, 4.0);
        followPath(route7, false, false);
        flowerArmSystem.lowerFlowerArm();
        Thread.sleep(250);
        followPath(route8, true, false);
        Thread.sleep(500);
        followPath(route9, true, false);
        followPath(route10, true, false);

        // Red Autonomous Mode: final four-second shot, then park.
        shooterSystem.shoot(this, 0.48, 0.97, 4.0);
        followPath(route11, false, false);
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
