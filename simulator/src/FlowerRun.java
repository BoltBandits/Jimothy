package org.firstinspires.ftc.teamcode.studentauto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.*;
import virtual_robot.controller.*;
import static java.lang.Math.*;

@Autonomous(name="Jimothy - Flower Run")
public class FlowerRun extends LinearOpMode implements RobotIO {
    protected JimothyAutoTemplate createAuto() { return new JimothyAutoTemplate(); }
    private JimothyAutoTemplate auto;
    private DcMotor fl, fr, bl, br, collector;
    private DcMotorEx wheel;
    private CRServo windmill, left, right;
    private VirtualBot bot;
    private double target, feeding, start, report, seenAt = -1;
    private boolean collecting, lowered, tracking;
    private int scenario;
    private final String[] tags = {"Visible", "Delayed 1s", "Missing", "Lost after 1s", "Late 3s"};

    @Override public void runOpMode() {
        auto = createAuto();
        bot = VirtualRobotApplication.getControllerHandle().getBot();
        fl = motor("left_front_drive");
        fr = motor("right_front_drive");
        bl = motor("left_back_drive");
        br = motor("right_back_drive");
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        collector = motor("intake_motor");
        wheel = hardwareMap.get(DcMotorEx.class, "shooter_motor");
        windmill = hardwareMap.get(CRServo.class, "windmill_servo");
        left = hardwareMap.get(CRServo.class, "left_intake_servo");
        right = hardwareMap.get(CRServo.class, "right_intake_servo");
        right.setDirection(DcMotorSimple.Direction.REVERSE);
        com.pedropathing.math.Pose startPose = auto.startPose();
        bot.setPracticePose(startPose.x(), startPose.y(), startPose.heading());
        virtual_robot.games.BioBuzzGame game = (virtual_robot.games.BioBuzzGame) virtual_robot.config.Config.GAME;
        game.resetGameElements();
        game.preload(auto.preload);
        tune();
        if (isStopRequested()) return;
        start = System.nanoTime() / 1e9;
        String result = "Parked";
        try { auto.run(this, auto.practiceSeconds); }
        catch (JimothyAutoBase.Halt stop) { result = stop.getMessage(); }
        System.out.printf("Flower Run %s at %.2f,%.2f after %.2fs%n",result,x(),y(),seconds());
        System.out.println("Hive deposits: " + virtual_robot.games.BioBuzzScoreboard.getPollenInHive());
        while (opModeIsActive()) update(result);
    }

    private DcMotor motor(String name) { return hardwareMap.get(DcMotor.class, name); }
    public double seconds() { return System.nanoTime() / 1e9 - start; }
    public boolean stopped() { return isStopRequested() || Thread.currentThread().isInterrupted(); }
    public double x() { return 72 + bot.getX() / VirtualField.PIXELS_PER_INCH; }
    public double y() { return 72 + bot.getY() / VirtualField.PIXELS_PER_INCH; }

    public void drive(double east, double north) {
        drive(east, north, 0);
    }
    public void drive(double east, double north, double turn) {
        double h = bot.getHeadingRadians();
        double f = north * cos(h) - east * sin(h);
        double r = east * cos(h) + north * sin(h);
        double scale = max(1, abs(f) + abs(r) + abs(turn));
        fl.setPower((f+r-turn)/scale);
        br.setPower((f+r+turn)/scale);
        fr.setPower((f-r+turn)/scale);
        bl.setPower((f-r-turn)/scale);
    }
    public double headingDegrees() { return 90 + toDegrees(bot.getHeadingRadians()); }
    public void intake(boolean on) {
        collecting = on;
        collector.setPower(on ? 1 : 0);
        left.setPower(on ? 1 : 0);
        right.setPower(on ? 1 : 0);
    }
    public void arm(boolean down) { lowered = down;
        ((virtual_robot.games.BioBuzzGame) virtual_robot.config.Config.GAME).armDown = down; }
    public void targetRpm(double rpm) {
        target = rpm;
        wheel.setVelocity(rpm * wheel.getMotorType().getTicksPerRev() / 60);
    }
    public double rpm() { return wheel.getVelocity() * 60 / wheel.getMotorType().getTicksPerRev(); }
    public void feed(double power) {
        if (power != feeding) System.out.printf("%.2f feed %.2f rpm %.2f%n",seconds(),power,rpm());
        feeding = power;
        windmill.setPower(-power);
    }
    public boolean freshTarget() {
        if (seenAt < 0) seenAt = seconds();
        double age = seconds() - seenAt;
        return scenario == 0 || scenario == 1 && age >= 1
                || scenario == 3 && age < 1 || scenario == 4 && age >= 3;
    }
    public void track(boolean enabled) { tracking = enabled; }
    public boolean aligned() { return tracking && freshTarget(); }

    private String previous = "";
    public void update(String action) {
        if (!previous.equals(action)) {
            System.out.printf("%.2f %s at %.2f,%.2f heading %.1f hive %d%n",seconds(),action,x(),y(),headingDegrees(),virtual_robot.games.BioBuzzScoreboard.getPollenInHive());
            previous = action;
        }
        if (seconds() >= report) {
            report = seconds() + 0.10;
            telemetry.addData("Action", action);
            telemetry.addData("Seconds left", "%.1f", max(0,auto.practiceSeconds-seconds()));
            telemetry.addData("Field inches", "%.2f, %.2f",x(),y());
            telemetry.addData("RPM actual / target","%.2f / %.2f",rpm(),target);
            telemetry.addData("Feed", feeding > 0 ? "ON" : target == 0 ? "Idle" :
                    abs(rpm()-target)>auto.toleranceRpm ? "Waiting for speed" :
                    tracking && !aligned() ? "Waiting for aim" : "Stable / recovery timer");
            telemetry.addData("Hive deposits", virtual_robot.games.BioBuzzScoreboard.getPollenInHive());
            telemetry.addData("Tag simulation", tags[scenario]);
            telemetry.addData("Intake / arm", (collecting?"ON":"OFF") + (lowered?" / down":" / up"));
            telemetry.update();
        }
        sleep(10);
    }

    private void tune() {
        String[] names = {"Opening RPM","Hive RPM","Parking RPM","RPM tolerance","Stable s",
                "Feed power","Pulse s","Recovery s","Shot s","Tag timeout s","Tag scenario","Practice s"};
        double[] defaults = {auto.openingRpm,auto.hiveRpm,auto.parkingRpm,auto.toleranceRpm,
                auto.stableSeconds,auto.feedPower,auto.pulseSeconds,auto.recoverySeconds,
                auto.shootSeconds,auto.tagTimeout,Integer.getInteger("flower.scenario",0),auto.practiceSeconds};
        double[] values = defaults.clone();
        double[] delta = {0.5,0.5,0.5,0.1,0.05,0.05,0.05,0.05,0.5,0.5,1,5};
        double[] upper = {250,250,250,10,3,1,5,5,15,10,tags.length-1,120};
        int i = 0;
        boolean held = false;
        while (opModeInInit()) {
            int row = gamepad1.dpad_down ? 1 : gamepad1.dpad_up ? -1 : 0;
            int direction = gamepad1.dpad_right ? 1 : gamepad1.dpad_left ? -1 : 0;
            if (!held) {
                i = Math.floorMod(i + row, names.length);
                values[i] = max(0,min(upper[i],values[i]+direction*delta[i]));
                if (gamepad1.y) values = defaults.clone();
            }
            held = row != 0 || direction != 0;
            telemetry.addData("D-pad", "Up/down select, left/right edit, Y reset");
            telemetry.addData("Garden run start", "x %.1f y %.1f",x(),y());
            for (int j=0;j<names.length;j++)
                telemetry.addData((j==i?"> ":"")+names[j],j==10?tags[(int)values[j]]:String.format("%.2f",values[j]));
            telemetry.update();
            sleep(40);
        }
        auto.openingRpm=values[0]; auto.hiveRpm=values[1]; auto.parkingRpm=values[2];
        auto.toleranceRpm=values[3]; auto.stableSeconds=values[4]; auto.feedPower=values[5];
        auto.pulseSeconds=values[6]; auto.recoverySeconds=values[7]; auto.shootSeconds=values[8];
        auto.tagTimeout=values[9]; scenario=(int)values[10]; auto.practiceSeconds=values[11];
    }
}
