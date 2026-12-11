package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Red Autonomous Mode route with a BLUE AUDIENCE gate before the second shot. */
@Autonomous(name = "Blue Auto Mode", group = "Jimothy")
public class BlueAutoMode extends BioBuzzForward30Auto {
    @Override
    protected boolean usesCapturedSecondShootingPose() {
        return false;
    }

    @Override
    protected boolean usesRedTeleOpShooterCalibration() {
        return false;
    }

    @Override
    protected String secondShotTargetName() {
        return "BLUE AUDIENCE";
    }

    @Override
    protected boolean isSecondShotTargetSingleTag(int id) {
        return id >= 38 && id <= 41;
    }

    /** Blue is the field-space mirror of Red. */
    @Override
    protected String targetNameForShot(String shotName) {
        return "OPENING".equals(shotName) ? "BLUE SCORING" : "BLUE AUDIENCE";
    }

    @Override
    protected boolean isTargetSingleTagForShot(String shotName, int id) {
        return "OPENING".equals(shotName)
                ? id >= 42 && id <= 45
                : id >= 38 && id <= 41;
    }
}
