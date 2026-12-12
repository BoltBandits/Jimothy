package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Runs the Red Autonomous Mode route with the corresponding blue AprilTags. */
@Autonomous(name = "Blue 2 - Autonomous Mode", group = "2 Blue")
public class BlueAutonomousMode extends BioBuzzForward30Auto {
    @Override
    protected boolean isBlueAutonomous() {
        return true;
    }
}
