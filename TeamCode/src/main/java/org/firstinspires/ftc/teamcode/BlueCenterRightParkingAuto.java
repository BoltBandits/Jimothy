package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue 3 - Center Right Parking Auto", group = "2 Blue")
public class BlueCenterRightParkingAuto extends RedCenterRightParkingAuto {
    @Override
    protected boolean isBlueAutonomous() {
        return true;
    }
}
