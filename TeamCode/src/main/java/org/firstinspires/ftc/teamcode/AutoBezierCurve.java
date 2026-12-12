package org.firstinspires.ftc.teamcode;

import java.util.function.DoubleBinaryOperator;

/** Cubic geometry in the autonomous odometry frame (inches, radians). */
final class AutoBezierCurve implements AutoDrivePath {
    private static final int SAMPLES = 256;
    private final double[] controlX = new double[4];
    private final double[] controlY = new double[4];
    private final double[] sampleX = new double[SAMPLES + 1];
    private final double[] sampleY = new double[SAMPLES + 1];
    private final double[] distance = new double[SAMPLES + 1];
    private final double startHeading;
    private final double headingChange;
    private final double holdHeading;
    private final double holdStart;
    private final double holdEnd;
    private final boolean hasLateralOffset;

    AutoBezierCurve(double startX, double startY, double cp1X, double cp1Y,
                    double cp2X, double cp2Y, double endX, double endY,
                    double startHeadingDegrees, double endHeadingDegrees) {
        this(startX, startY, cp1X, cp1Y, cp2X, cp2Y, endX, endY,
                startHeadingDegrees, endHeadingDegrees, Double.NaN, 0.0, 0.0);
    }

    AutoBezierCurve(double startX, double startY, double cp1X, double cp1Y,
                    double cp2X, double cp2Y, double endX, double endY,
                    double startHeadingDegrees, double endHeadingDegrees,
                    double holdHeadingDegrees, double holdStartParameter, double holdEndParameter) {
        this(startX, startY, cp1X, cp1Y, cp2X, cp2Y, endX, endY, startHeadingDegrees,
                endHeadingDegrees, holdHeadingDegrees, holdStartParameter, holdEndParameter, null);
    }

    private AutoBezierCurve(double startX, double startY, double cp1X, double cp1Y,
                            double cp2X, double cp2Y, double endX, double endY,
                            double startHeadingDegrees, double endHeadingDegrees,
                            double holdHeadingDegrees, double holdStartParameter,
                            double holdEndParameter, DoubleBinaryOperator lateralOffset) {
        hasLateralOffset = lateralOffset != null;
        double[] xs = {startX, cp1X, cp2X, endX};
        double[] ys = {startY, cp1Y, cp2Y, endY};
        System.arraycopy(xs, 0, controlX, 0, 4);
        System.arraycopy(ys, 0, controlY, 0, 4);
        startHeading = Math.toRadians(startHeadingDegrees);
        headingChange = Math.atan2(
                Math.sin(Math.toRadians(endHeadingDegrees - startHeadingDegrees)),
                Math.cos(Math.toRadians(endHeadingDegrees - startHeadingDegrees)));
        for (int i = 0; i <= SAMPLES; i++) {
            double t = (double) i / SAMPLES;
            sampleX[i] = coordinate(controlX, t);
            sampleY[i] = coordinate(controlY, t);
            if (hasLateralOffset) sampleY[i] += lateralOffset.applyAsDouble(sampleX[i], sampleY[i]);
            if (i > 0) {
                distance[i] = distance[i - 1] + Math.hypot(
                        sampleX[i] - sampleX[i - 1], sampleY[i] - sampleY[i - 1]);
            }
        }
        holdHeading = Math.toRadians(holdHeadingDegrees);
        holdStart = distanceAtParameter(holdStartParameter);
        holdEnd = distanceAtParameter(holdEndParameter);
    }

    AutoBezierCurve withLateralOffset(DoubleBinaryOperator lateralOffset) {
        return new AutoBezierCurve(controlX[0], controlY[0], controlX[1], controlY[1],
                controlX[2], controlY[2], controlX[3], controlY[3],
                Math.toDegrees(startHeading), Math.toDegrees(startHeading + headingChange),
                Math.toDegrees(holdHeading), parameterAtDistance(holdStart),
                parameterAtDistance(holdEnd), lateralOffset);
    }

    public double length() { return distance[SAMPLES]; }
    public double endX() { return controlX[3]; }
    public double endY() { return sampleY[SAMPLES]; }

    /** Project onto the sampled curve, returning distance along it in inches. */
    public double closestDistance(double x, double y) {
        double bestSquared = Double.POSITIVE_INFINITY;
        double bestDistance = 0.0;
        for (int i = 1; i <= SAMPLES; i++) {
            double dx = sampleX[i] - sampleX[i - 1];
            double dy = sampleY[i] - sampleY[i - 1];
            double squaredLength = dx * dx + dy * dy;
            double fraction = squaredLength < 1e-12 ? 0.0 : clip(
                    ((x - sampleX[i - 1]) * dx + (y - sampleY[i - 1]) * dy)
                            / squaredLength, 0.0, 1.0);
            double errorX = x - sampleX[i - 1] - fraction * dx;
            double errorY = y - sampleY[i - 1] - fraction * dy;
            double squaredError = errorX * errorX + errorY * errorY;
            if (squaredError < bestSquared) {
                bestSquared = squaredError;
                bestDistance = distance[i - 1]
                        + fraction * (distance[i] - distance[i - 1]);
            }
        }
        return bestDistance;
    }

    public double xAtDistance(double inches) {
        return coordinate(controlX, parameterAtDistance(inches));
    }

    public double yAtDistance(double inches) {
        double parameter = parameterAtDistance(inches);
        if (!hasLateralOffset) return coordinate(controlY, parameter);
        double sample = parameter * SAMPLES;
        int index = Math.min((int) sample, SAMPLES - 1);
        return sampleY[index] + (sample - index) * (sampleY[index + 1] - sampleY[index]);
    }

    /** Match the visualizer's linear heading interpolation by arc length. */
    public double headingAtDistance(double inches) {
        if (!Double.isNaN(holdHeading) && length() > 1e-9) {
            if (inches < holdStart) {
                return interpolateHeading(startHeading, holdHeading, inches / holdStart);
            }
            if (inches <= holdEnd) return holdHeading;
            return interpolateHeading(holdHeading, startHeading + headingChange,
                    (inches - holdEnd) / (length() - holdEnd));
        }
        double fraction = length() < 1e-9 ? 1.0 : clip(inches / length(), 0.0, 1.0);
        return startHeading + fraction * headingChange;
    }

    private double distanceAtParameter(double parameter) {
        double sample = clip(parameter, 0.0, 1.0) * SAMPLES;
        int low = Math.min((int) sample, SAMPLES - 1);
        return distance[low] + (sample - low) * (distance[low + 1] - distance[low]);
    }

    private static double interpolateHeading(double from, double to, double fraction) {
        double delta = to - from;
        return from + clip(fraction, 0.0, 1.0) * Math.atan2(Math.sin(delta), Math.cos(delta));
    }

    private double parameterAtDistance(double inches) {
        if (inches <= 0.0) return 0.0;
        if (inches >= length()) return 1.0;
        int low = 0;
        int high = SAMPLES;
        while (high - low > 1) {
            int mid = (low + high) / 2;
            if (distance[mid] < inches) low = mid;
            else high = mid;
        }
        double span = distance[high] - distance[low];
        double fraction = span < 1e-12 ? 0.0 : (inches - distance[low]) / span;
        return (low + fraction) / SAMPLES;
    }

    private static double coordinate(double[] points, double t) {
        double u = 1.0 - t;
        return u * u * u * points[0] + 3.0 * u * u * t * points[1]
                + 3.0 * u * t * t * points[2] + t * t * t * points[3];
    }

    private static double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
