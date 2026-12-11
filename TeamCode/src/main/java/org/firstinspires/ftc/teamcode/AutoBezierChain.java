package org.firstinspires.ftc.teamcode;

/** Joined cubics measured by one cumulative distance from start to finish. */
final class AutoBezierChain implements AutoDrivePath {
    private final AutoBezierCurve[] curves;
    private final double[] offsets;

    AutoBezierChain(AutoBezierCurve first, AutoBezierCurve second, AutoBezierCurve third) {
        curves = new AutoBezierCurve[] {first, second, third};
        offsets = new double[] {0.0, first.length(), first.length() + second.length()};
    }

    public double length() { return offsets[2] + curves[2].length(); }
    public double endX() { return curves[2].endX(); }
    public double endY() { return curves[2].endY(); }

    public double closestDistance(double x, double y) {
        double bestError = Double.POSITIVE_INFINITY;
        double bestDistance = 0.0;
        for (int i = 0; i < curves.length; i++) {
            AutoBezierCurve curve = curves[i];
            double distance = curve.closestDistance(x, y);
            double error = Math.hypot(x - curve.xAtDistance(distance), y - curve.yAtDistance(distance));
            if (error < bestError) {
                bestError = error;
                bestDistance = offsets[i] + distance;
            }
        }
        return bestDistance;
    }

    public double xAtDistance(double inches) {
        int index = curveIndex(inches);
        return curves[index].xAtDistance(inches - offsets[index]);
    }

    public double yAtDistance(double inches) {
        int index = curveIndex(inches);
        return curves[index].yAtDistance(inches - offsets[index]);
    }

    public double headingAtDistance(double inches) {
        int index = curveIndex(inches);
        return curves[index].headingAtDistance(inches - offsets[index]);
    }

    private int curveIndex(double inches) {
        if (inches >= offsets[2]) return 2;
        if (inches >= offsets[1]) return 1;
        return 0;
    }
}
