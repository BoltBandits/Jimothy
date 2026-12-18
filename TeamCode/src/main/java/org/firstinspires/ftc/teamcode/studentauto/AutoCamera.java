package org.firstinspires.ftc.teamcode.studentauto;

public final class AutoCamera {
    private final RobotIO io;
    private final Runnable tick;
    AutoCamera(RobotIO io, Runnable tick) { this.io = io; this.tick = tick; }
    public boolean waitForTarget(double seconds) {
        double end = io.seconds() + seconds;
        while (io.seconds() < end) {
            if (io.freshTarget()) return true;
            tick.run();
        }
        return false;
    }
}
