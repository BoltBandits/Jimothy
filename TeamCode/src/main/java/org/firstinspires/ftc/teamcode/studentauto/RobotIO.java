package org.firstinspires.ftc.teamcode.studentauto;

/** The simulator supplies this adapter. Coordinates are inches from bottom left. */
public interface RobotIO {
    double seconds();
    boolean stopped();
    void update(String action);
    double x();
    double y();
    void drive(double east, double north);
    void intake(boolean on);
    void arm(boolean down);
    void targetRpm(double rpm);
    double rpm();
    void feed(double power);
    boolean freshTarget();
    boolean aligned();
    void track(boolean enabled);
}
