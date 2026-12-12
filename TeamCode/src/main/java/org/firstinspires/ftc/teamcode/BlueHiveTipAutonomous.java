package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue 4 - Hive Tip Autonomous", group = "2 Blue")
public class BlueHiveTipAutonomous extends RedHiveTipAutonomous {
    @Override
    protected boolean isBlueAutonomous() {
        return true;
    }
}
