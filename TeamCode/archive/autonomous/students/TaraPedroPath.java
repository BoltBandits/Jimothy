package org.firstinspires.ftc.teamcode.students;


import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.students.Constants;
import static com.pedropathing.api.Paths.line;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.util.ElapsedTime;

@Disabled
@Autonomous(group = "PedroTests")
public class TaraPedroPath extends LinearOpMode {
    double distance = 48;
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
        follower.setPose(new Pose(0,0,Math.toRadians(90)));

        shooterSystem = new ShooterSystem(hardwareMap);
        intakeSystem = new IntakeSystem(hardwareMap);
        flowerArmSystem = new FlowerArmSystem(hardwareMap);
        cameraSystem = new CameraSystem(hardwareMap);

        double distance = 48;
        boolean forward = true;

        final PoseFactory poseFactory = PoseFactory.degrees();

        final Pose start = poseFactory.of(54.9893, 7.5508, 270);
        final Pose path1 = poseFactory.of(4.1167, 14.2135, 270);
        final Pose path1Control1 = poseFactory.of(25.6744, 24.5519, 0);
        final Pose point2Start = poseFactory.of(4.1167, 14.2135, 270);
        final Pose point2 = poseFactory.of(32.2698, 101.5644, 120);
        final Pose point2Control1 = poseFactory.of(21.2772, 0, 0);
        final Pose point3Start = poseFactory.of(32.2698, 101.5644, 120);
        final Pose point3 = poseFactory.of(53.9451, 123.6838, 90);
        final Pose point3Control1 = poseFactory.of(31.0705, 116.3513, 0);
        final Pose point4Start = poseFactory.of(53.9451, 123.6838, 90);
        final Pose point4 = poseFactory.of(47.1129, 126.118, 90);
        final Pose point4Control1 = poseFactory.of(47.098, 103.2398, 0);
        final Pose point5 = poseFactory.of(13.1393, 120.7242, 90);
        final Pose point5Control1 = poseFactory.of(10.2194, 138.5802, 0);



        Path route1 = Paths.path(
                Paths.curve(start, path1Control1, path1).linear(start, path1)
        );
        Path route2 = Paths.path(
                Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2)
        );
        Path route3 = Paths.path(
                Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3)
        );
        Path route4 = Paths.path(
                Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4)
        );
        Path route5 = Paths.path(
                Paths.curve(point4, point5Control1, point5).constant(point5)
        );
        Path route3ToFinal = Paths.path(
                Paths.line(point3, point5).constant(point5)
        );


        Thread.sleep(1000);
        waitForStart();
        follower.setPose(start);
        follower.update();
        shooterSystem.shoot(this, 0.48, 0.97, 3.8);
        followPath(route1, true, false);
        flowerArmSystem.lowerFlowerArm();
        Thread.sleep(500);
        followPath(route2, true, false);
        flowerArmSystem.raiseFlowerArm();
        followPath(route3, true, false);
        searchForBlueThenShoot(route3ToFinal);
        flowerArmSystem.lowerFlowerArm();
        followPath(route4, true, true);
        intakeSystem.runIntake(this, 1.0, 1.0);
        searchForBlueThenShoot(route5);
        flowerArmSystem.raiseFlowerArm();
        followPath(route5, false, false);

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

        private void searchForBlueThenShoot (Path finalpath) {
            latestTag = cameraSystem.getTag();
            blueTagSeen = latestTag.isBlueTarget();
            telemetry.addData("AprilTag", latestTag.found ? latestTag.name : "Not Found");
            telemetry.update();

            if (blueTagSeen) {
                shooterSystem.shoot(this, 0.48, 0.97, 3.8);
            } else {
                ElapsedTime tagTimer = new ElapsedTime();
                while (opModeIsActive() && tagTimer.seconds() < 5 && !blueTagSeen) {

                    latestTag = cameraSystem.getTag();
                    blueTagSeen = latestTag.isBlueTarget();
                    idle();
                }
                if (blueTagSeen) {
                    shooterSystem.shoot(this, 0.48, 0.97, 3.8);
                }
                else {
                    followPath(finalpath, false, false);
                }
            }

        }

    }


