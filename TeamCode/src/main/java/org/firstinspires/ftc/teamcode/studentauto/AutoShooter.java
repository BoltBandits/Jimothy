package org.firstinspires.ftc.teamcode.studentauto;

public final class AutoShooter {
    private final RobotIO io;
    AutoShooter(RobotIO io) { this.io = io; }
    public void setTargetRpm(double rpm) { io.targetRpm(rpm); }
    public double measuredRpm() { return io.rpm(); }
    public void stop() { setTargetRpm(0); }
}
