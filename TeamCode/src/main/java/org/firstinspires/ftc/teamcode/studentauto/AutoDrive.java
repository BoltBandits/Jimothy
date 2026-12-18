package org.firstinspires.ftc.teamcode.studentauto;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Field inches, angles in degrees at the student interface. */
public final class AutoDrive {
    private final RobotIO io;
    private final Runnable tick;
    public double timeout = 8;
    AutoDrive(RobotIO io, Runnable tick) { this.io = io; this.tick = tick; }

    public void follow(Path path) { follow(path, timeout); }

    public void follow(Path path, double seconds) {
        double end = io.seconds() + seconds;
        try {
            for (int i = 0; i <= 100; i++) {
                Pose goal = path.get(i / 100.0);
                while (true) {
                    double dx = goal.x() - io.x(), dy = goal.y() - io.y();
                    double distance = Math.hypot(dx, dy);
                    double error = Math.IEEEremainder(Math.toDegrees(goal.heading()) - io.headingDegrees(), 360);
                    if (distance <= (i == 100 ? 0.55 : 6)
                            && Math.abs(error) <= (i == 100 ? 1.5 : 20)) break;
                    if (io.seconds() >= end) throw new JimothyAutoBase.Halt("Drive timeout");
                    double gain = Math.min(0.8 / distance, 0.14);
                    io.drive(dx * gain, dy * gain, Math.max(-0.6, Math.min(0.6, error * 0.016)));
                    tick.run();
                }
            }
        } finally { stop(); }
    }

    public void follow(double[] curve) { follow(curve, timeout); }
    public void follow(double[] curve, double seconds) {
        if (curve.length < 4 || curve.length % 2 != 0) throw new IllegalArgumentException("Bad curve");
        double end = io.seconds() + seconds;
        double length = 0;
        for (int i = 2; i < curve.length; i += 2)
            length += Math.hypot(curve[i]-curve[i-2], curve[i+1]-curve[i-1]);
        int steps = Math.max(1, (int)Math.ceil(length / 2));
        try {
            for (int step = 0; step <= steps; step++) {
                double t = (double)step / steps;
                double[] p = curve.clone();
                // De Casteljau interpolation supports lines, quadratics and cubics.
                for (int n = p.length - 2; n > 0; n -= 2)
                    for (int i = 0; i < n; i++) p[i] += t * (p[i+2] - p[i]);
                seek(p[0], p[1], step == steps ? 0.55 : 6, end);
            }
        } finally { stop(); }
    }
    private void seek(double x, double y, double tolerance, double end) {
        while (true) {
            double dx = x - io.x(), dy = y - io.y();
            double distance = Math.hypot(dx, dy);
            if (distance <= tolerance) return;
            if (io.seconds() >= end) throw new JimothyAutoBase.Halt("Drive timeout");
            double gain = Math.min(0.8 / distance, 0.14);
            io.drive(dx * gain, dy * gain);
            tick.run();
        }
    }
    /** Field angle in degrees, east = 0, north = 90. */
    public void turnTo(double degrees) {
        double end = io.seconds() + timeout;
        try {
            while (true) {
                double error = Math.IEEEremainder(degrees - io.headingDegrees(), 360);
                if (Math.abs(error) < 1.5) return;
                if (io.seconds() >= end) throw new JimothyAutoBase.Halt("Turn timeout");
                io.turn(Math.max(-0.6, Math.min(0.6, error * 0.016)));
                tick.run();
            }
        } finally { stop(); }
    }

    public void forwardInches(double inches) {
        double h = Math.toRadians(io.headingDegrees());
        try { seek(io.x() + inches * Math.cos(h), io.y() + inches * Math.sin(h), 0.06, io.seconds() + timeout); }
        finally { stop(); }
    }
    public void backwardInches(double inches) { forwardInches(-inches); }
    public void stop() { io.drive(0, 0); }
}
