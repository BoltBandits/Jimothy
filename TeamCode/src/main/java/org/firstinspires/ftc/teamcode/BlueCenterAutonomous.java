package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Runs the center route with the blue alliance's corresponding AprilTags. */
@Autonomous(name = "Blue 1 - Center Autonomous", group = "2 Blue")
public class BlueCenterAutonomous extends RedCenterAutonomous {
    @Override
    protected boolean isBlueAutonomous() {
        return true;
    }
}
