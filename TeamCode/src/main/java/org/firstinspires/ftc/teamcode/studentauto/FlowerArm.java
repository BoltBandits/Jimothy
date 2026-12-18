package org.firstinspires.ftc.teamcode.studentauto;

public final class FlowerArm {
    private final RobotIO io;
    FlowerArm(RobotIO io) { this.io = io; }
    public void lower() { io.arm(true); }
    public void raise() { io.arm(false); }
}
