package org.firstinspires.ftc.teamcode.studentauto;

public final class AutoIntake {
    private final RobotIO io;
    private final AutoTime time;
    private double until;
    AutoIntake(RobotIO io, AutoTime time) { this.io = io; this.time = time; }
    public void start() { startFor(Double.POSITIVE_INFINITY); }
    public void startFor(double seconds) {
        until = time.now() + seconds;
        io.intake(seconds > 0);
    }
    public void runFor(double seconds) { startFor(seconds); time.waitSeconds(seconds); stop(); }
    public void stop() { until = 0; io.intake(false); }
    void update() { if (until > 0 && time.now() >= until) stop(); }
}
