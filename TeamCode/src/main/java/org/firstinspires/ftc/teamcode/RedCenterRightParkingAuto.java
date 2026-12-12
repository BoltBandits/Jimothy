package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red 3 - Center Right Parking Auto", group = "1 Red")
public class RedCenterRightParkingAuto extends RedCenterAutonomous {
    private static final double FIRST_INTAKE_POSITION_TOLERANCE_INCHES = 3.0;

    @Override
    protected double fieldStartX() {
        return CenterRightParkingCurves.FIELD_START_X;
    }

    @Override
    protected double fieldStartY() {
        return CenterRightParkingCurves.FIELD_START_Y;
    }

    @Override
    protected double fieldStartHeadingDegrees() {
        return CenterRightParkingCurves.FIELD_START_HEADING_DEGREES;
    }

    @Override
    protected String geometrySha256() {
        return CenterRightParkingCurves.GEOMETRY_SHA256;
    }

    @Override
    protected double openingFeedSeconds() {
        return CenterRightParkingCurves.OPENING_FEED_SECONDS;
    }

    @Override
    protected boolean moveToIntakePosition(boolean second) {
        if (second) return super.moveToIntakePosition(true);
        return followIntakePath(CenterRightParkingCurves.FIRST_INTAKE, "First intake pose", 8.0);
    }

    @Override
    protected boolean driveFirstIntakeForward() {
        return followIntakePath(CenterRightParkingCurves.FIRST_INTAKE_FINISH,
                "Finish first intake", Double.POSITIVE_INFINITY, FIRST_INTAKE_POSITION_TOLERANCE_INCHES);
    }

    @Override
    protected boolean approachSecondShotViaHiveClearance() {
        return followIntakePath(CenterRightParkingCurves.FIRST_INTAKE_BACKUP,
                "Back up in first intake lane", 1.0)
                && followIntakePath(CenterRightParkingCurves.FIRST_INTAKE_RESEAT,
                        "Reseat first intake", 1.0, FIRST_INTAKE_POSITION_TOLERANCE_INCHES)
                && followIntakePath(CenterRightParkingCurves.FIRST_INTAKE_CLEARANCE,
                        "Clear first intake lane", 2.0)
                && followCurve(CenterRightParkingCurves.SECOND_APPROACH,
                        "Main Nominal approach to second shot", 7.0,
                        Double.NaN, 2.0, Math.toRadians(4.0));
    }

    @Override
    protected boolean collectAfterSecondShot() {
        return followIntakePath(CenterRightParkingCurves.FLOWER_ARM_CLEARANCE,
                "Back away before centering at the flower", 1.0)
                && followIntakePath(CenterRightParkingCurves.FLOWER_ALIGNMENT,
                        "Align intake with the flower", 1.3)
                && followIntakePath(CenterRightParkingCurves.FLOWER_PICKUP,
                        "Advance to flower pickup", Double.POSITIVE_INFINITY)
                && holdFlowerPickup(1.0)
                && followIntakePath(CenterRightParkingCurves.FLOWER_BACKUP,
                        "Back up at the flower", 1.0)
                && followIntakePath(CenterRightParkingCurves.FLOWER_RESEAT,
                        "Reseat flower pickup", 1.0)
                && followIntakePath(CenterRightParkingCurves.FLOWER_RETREAT,
                        "Retreat from the flower before parking", 1.3);
    }

    @Override
    protected AutoBezierCurve redParkingApproach() {
        return CenterRightParkingCurves.PARK;
    }

    @Override
    protected boolean shootsFromPark() {
        return false;
    }

    private boolean followIntakePath(AutoBezierCurve curve, String step, double timeoutSeconds) {
        return followIntakePath(curve, step, timeoutSeconds, 0.75);
    }

    private boolean followIntakePath(AutoBezierCurve curve, String step, double timeoutSeconds,
                                     double positionTolerance) {
        startIntake();
        return followCurve(curve, step, timeoutSeconds, Double.NaN, positionTolerance, Math.toRadians(4.0));
    }
}
