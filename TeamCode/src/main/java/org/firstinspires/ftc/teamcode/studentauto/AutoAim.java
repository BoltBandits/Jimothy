package org.firstinspires.ftc.teamcode.studentauto;

public final class AutoAim {
    private final RobotIO io;
    AutoAim(RobotIO io) { this.io = io; }
    public void trackTarget() { io.track(true); }
    public boolean locked() { return io.freshTarget() && io.aligned(); }
    public void stop() { io.track(false); }
}
