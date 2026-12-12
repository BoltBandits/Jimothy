package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red 1 - Center Autonomous", group = "1 Red")
public class RedCenterAutonomous extends BioBuzzForward30Auto {
    // F2 lower-ring bore X in the field frame: CAD X (-23.3924) + 70.674 inches.
    private static final double FLOWER_FIELD_X_INCHES = 47.2816;
    private static final double FLOWER_RIGHT_OFFSET_INCHES = 5.0;
    private static final double FLOWER_ALIGNMENT_FIELD_Y_INCHES = 115.56371712096704;
    // Pickup depth from the center-route export, measured at the robot center.
    private static final double FLOWER_PICKUP_FIELD_Y_INCHES = 125.8305;
    private static final double OPENING_NOMINAL_RANGE_INCHES = 51.7;
    private static final double SECOND_SHOT_APPROACH_RANGE_INCHES = 26.0;
    private static final double PARK_SHOT_APPROACH_RANGE_INCHES = 32.6;
    private static final double MAX_READY_SHOOTER_FRACTION = 1.04;

    @Override
    protected double openingFeedSeconds() {
        return 3.5;
    }

    @Override
    protected double openingNominalRangeInches() {
        return OPENING_NOMINAL_RANGE_INCHES;
    }

    @Override
    protected boolean useTrackedLateShots() {
        return false;
    }

    @Override
    protected boolean useInitRangeOnlyForOpeningShot() {
        return true;
    }

    @Override
    protected double firstIntakeFinishTimeoutSeconds() {
        return 1.7;
    }

    @Override
    protected boolean keepIntakeRunningThroughSecondShot() {
        return true;
    }

    @Override
    protected double secondShotApproachVelocity() {
        return shooterVelocityForRange(SECOND_SHOT_APPROACH_RANGE_INCHES);
    }

    @Override
    protected double parkShotApproachRangeInches() {
        return PARK_SHOT_APPROACH_RANGE_INCHES;
    }

    @Override
    protected double maxReadyShooterFraction() {
        return MAX_READY_SHOOTER_FRACTION;
    }

    @Override
    protected double flowerCenterY(double secondShotY) {
        return FLOWER_FIELD_X_INCHES + FLOWER_RIGHT_OFFSET_INCHES - fieldStartX();
    }

    @Override
    protected double flowerPickupX(double secondShotX) {
        return fieldStartY() - FLOWER_PICKUP_FIELD_Y_INCHES;
    }

    @Override
    protected double flowerAlignmentBackoffInches() {
        return 0.0;
    }

    @Override
    protected double flowerAlignmentX(double currentX) {
        return fieldStartY() - FLOWER_ALIGNMENT_FIELD_Y_INCHES;
    }

    @Override
    protected boolean holdHeadingDuringFlowerPickup() {
        return true;
    }

    @Override
    protected double flowerPickupHoldSeconds() {
        return 0.8;
    }

    @Override
    protected boolean approachSecondShotViaHiveClearance() {
        return followCenterSecondShotBezier();
    }

    @Override
    protected boolean parkAfterMissedSecondShotPose() {
        return false;
    }

}
