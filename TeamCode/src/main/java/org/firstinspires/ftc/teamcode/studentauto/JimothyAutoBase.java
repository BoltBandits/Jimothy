package org.firstinspires.ftc.teamcode.studentauto;

public abstract class JimothyAutoBase {
    public static final class Halt extends RuntimeException {
        public Halt(String reason) { super(reason); }
    }
    protected AutoTime time;
    protected AutoDrive drive;
    protected AutoIntake intake;
    protected AutoShooter shooter;
    protected AutoFeeder feeder;
    protected FlowerArm arm;
    protected AutoCamera camera;
    protected AutoAim aim;
    protected String action = "Start";
    private RobotIO io;

    protected abstract void runAuto();

    public final void run(RobotIO robot, double limitSeconds) {
        io = robot;
        time = new AutoTime(io, limitSeconds, this::tick);
        drive = new AutoDrive(io, this::tick);
        intake = new AutoIntake(io, time);
        shooter = new AutoShooter(io);
        feeder = new AutoFeeder(io);
        arm = new FlowerArm(io);
        camera = new AutoCamera(io, this::tick);
        aim = new AutoAim(io);
        try {
            tick();
            runAuto();
        } finally {
            drive.stop();
            feeder.stop();
            shooter.stop();
            intake.stop();
            arm.raise();
            aim.stop();
        }
    }

    protected final void tick() {
        checkStop();
        feeder.update();
        intake.update();
        io.update(action);
        checkStop();
    }

    private void checkStop() {
        if (io.stopped()) throw new Halt("STOP");
        if (time.remainingSeconds() <= 0) throw new Halt("Time limit");
    }
}
