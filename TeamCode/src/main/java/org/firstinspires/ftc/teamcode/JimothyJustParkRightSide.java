package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue 4 - Just Park Right Side", group = "2 Blue")
public class JimothyJustParkRightSide extends JimothyJustParkLeftSide {
    @Override
    protected boolean parksOnRight() {
        return true;
    }
}
