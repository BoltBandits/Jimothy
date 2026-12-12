package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Just Park Right Side", group = "3 Just Park")
public class JimothyJustParkRightSide extends JimothyJustParkLeftSide {
    @Override
    protected boolean parksOnRight() {
        return true;
    }
}
