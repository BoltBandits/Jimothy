package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Alternate Red main autonomous imported from main-nominal-2.pp. */
@Autonomous(name = "Red Main Autonomous 2", group = "Jimothy")
public class RedMainAutonomous2 extends BioBuzzForward30Auto {
    @Override
    protected boolean usesCapturedSecondShootingPose() {
        return false;
    }

    @Override
    protected AutoBezierCurve firstIntakeCurve() {
        return MainNominal2Curves.FIRST_INTAKE;
    }

    @Override
    protected AutoBezierCurve secondIntakeCurve() {
        return MainNominal2Curves.SECOND_INTAKE;
    }

    @Override
    protected String geometrySha256() {
        return MainNominal2Curves.GEOMETRY_SHA256;
    }

    @Override
    protected double fieldStartX() {
        return MainNominal2Curves.FIELD_START_X;
    }

    @Override
    protected double fieldStartY() {
        return MainNominal2Curves.FIELD_START_Y;
    }

    @Override
    protected double fieldStartHeadingDegrees() {
        return MainNominal2Curves.FIELD_START_HEADING_DEGREES;
    }

    @Override
    protected double finalParkY() {
        return -48.233809523810;
    }

    @Override
    protected double finalParkX() {
        return -125.292857142857;
    }

    @Override
    protected double secondShootingShiftForward() {
        return 1.075157;
    }

    @Override
    protected double secondShootingShiftLeft() {
        return 13.410274;
    }

    @Override
    protected AutoBezierCurve finalParkCurve() {
        return MainNominal2Curves.FINAL_PARK;
    }
}
