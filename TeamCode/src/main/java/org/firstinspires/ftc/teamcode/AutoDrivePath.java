package org.firstinspires.ftc.teamcode;

interface AutoDrivePath {
    double length();
    double endX();
    double endY();
    double closestDistance(double x, double y);
    double xAtDistance(double inches);
    double yAtDistance(double inches);
    double headingAtDistance(double inches);
}
