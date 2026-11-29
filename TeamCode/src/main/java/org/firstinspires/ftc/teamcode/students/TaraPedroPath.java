package org.firstinspires.ftc.teamcode.students;


import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.students.Constants;
import static com.pedropathing.api.Paths.line;
import com.pedropathing.paths.interpolator.Interpolator;

@Autonomous(group = "PedroTests")
public class TaraPedroPath extends LinearOpMode {
    double distance = 48;
    private ShooterSystem shooterSystem;
    private IntakeSystem intakeSystem;
    private FlowerArmSystem flowerArmSystem;
    private CameraSystem cameraSystem;
    Follower follower;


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
        final Pose path1 = poseFactory.of(8.1595, 13.652, 270);
        final Pose path1Control1 = poseFactory.of(25.6744, 24.5519, 0);
        final Pose point2Start = poseFactory.of(8.1595, 13.652, 270);
        final Pose point2 = poseFactory.of(7.8827, 1.7051, 270);
        final Pose point3Start = poseFactory.of(7.8827, 1.7051, 270);
        final Pose point3 = poseFactory.of(8.16, 13.65, 270);
        final Pose point4 = poseFactory.of(50.1257, 129.3029, -90);
        final Pose point4Control1 = poseFactory.of(54.9677, 3.5937, 0);
        final Pose point4Control2 = poseFactory.of(15.6037, 127.8593, 0);
        final Pose point4Segment2Start = poseFactory.of(50.1257, 129.3029, -96.5359);
        final Pose point4Segment2End = poseFactory.of(50.1257, 129.3029, 270);
        final Pose point5Start = poseFactory.of(50.1257, 129.3029, 270);
        final Pose point5 = poseFactory.of(47.2252, 135.1021, 270);
        final Pose point5Control1 = poseFactory.of(46.3119, 107.9565, 0);
        final Pose point6 = poseFactory.of(5.2782, 121.1734, -75.4436);
        final Pose point6Control1 = poseFactory.of(0, 141.5, 0);



        Path route1 = Paths.path(
                Paths.curve(start, path1Control1, path1).linear(start, path1)
        );
        Path route2 = Paths.path(
                Paths.line(point2Start, point2).linear(point2Start, point2)
        );
        Path route3 = Paths.path(
                Paths.line(point3Start, point3).linear(point3Start, point3)
        );
        Path route4 = Paths.path(
                Paths.curve(point3, point4Control1, point4Control2, point4).heading(Interpolator.piecewise().until(0.7727, Interpolator.tangent.reverse()).until(1, Interpolator.linear(point4Segment2Start, point4Segment2End)))
        );
        Path route5 = Paths.path(
                Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5)
        );
        Path route6 = Paths.path(
                Paths.curve(point5, point6Control1, point6).tangent()
        );



        Thread.sleep(1000);
        waitForStart();
        follower.setPose(start);
        follower.update();
        shooterSystem.shoot(this, 0.48, 0.97, 4.0);
        followPath(route1);
        followPath(route2);
        followPath(route3);
        followPath(route4);
        CameraSystem.TagInfo tag = cameraSystem.getTag();
        if (tag.isRedTarget()) {
            shooterSystem.shoot(this, 0.48, 0.97, 4.0);
        }
        followPath(route5);
        followPath(route6);
    }

    /** Drives one Pedro path to completion before the next command begins. */
    private void followPath(Path path) {
        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }
    }
}

