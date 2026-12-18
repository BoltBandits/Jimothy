package org.firstinspires.ftc.teamcode.studentauto;

public final class AutoTime {
    private final RobotIO io;
    private final double end;
    private final Runnable tick;
    AutoTime(RobotIO io, double limit, Runnable tick) {
        this.io = io;
        this.tick = tick;
        end = io.seconds() + limit;
    }
    public double now() { return io.seconds(); }
    public double remainingSeconds() { return Math.max(0, end - now()); }
    public void waitSeconds(double seconds) {
        double deadline = now() + seconds;
        while (now() < deadline) tick.run();
    }
}
