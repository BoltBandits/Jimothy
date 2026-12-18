package org.firstinspires.ftc.teamcode.studentauto;

public final class AutoFeeder {
    private final RobotIO io;
    private double end, lastStop = Double.NEGATIVE_INFINITY;
    private boolean running;
    AutoFeeder(RobotIO io) { this.io = io; }
    public boolean idleFor(double seconds) { return !running && io.seconds() - lastStop >= seconds; }
    public void pulse(double power, double seconds) {
        if (running || seconds <= 0) return;
        running = true;
        end = io.seconds() + seconds;
        io.feed(power);
    }
    public void stop() {
        if (running) lastStop = io.seconds();
        running = false;
        io.feed(0);
    }
    void update() { if (running && io.seconds() >= end) stop(); }
}
