package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red 4 - Hive Tip Autonomous", group = "1 Red")
public class RedHiveTipAutonomous extends BioBuzzForward30Auto {
    private static final double FIELD_TILE_PITCH_INCHES = 23.528;

    @Override
    protected double fieldStartX() {
        return super.fieldStartX() - FIELD_TILE_PITCH_INCHES;
    }

    @Override
    protected boolean startsAtSecondShot() {
        return true;
    }

    @Override
    protected boolean approachSecondShotViaHiveClearance() {
        return followDirectSecondShotApproach();
    }

    @Override
    protected boolean parkAfterMissedSecondShotPose() {
        // The normal park curve assumes the robot has cleared the hive base.
        return false;
    }
}
