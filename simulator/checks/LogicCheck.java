import org.firstinspires.ftc.teamcode.studentauto.*;

/** Virtual clock fault injection. Run without JavaFX or a controller. */
public class LogicCheck implements RobotIO {
    double t, power, target, lastStop;
    boolean running, lowered, moving;
    int pulses;
    String fault;
    public double seconds() { return t; }
    public double x() { return 72; }
    public double y() { return 72; }
    public double headingDegrees() { return 90; }
    public void drive(double x, double y, double turn) { moving = x != 0 || y != 0 || turn != 0; }
    public void drive(double x, double y) { moving = x != 0 || y != 0; }
    public void intake(boolean on) { running = on; }
    public void arm(boolean down) { lowered = down; }
    public void targetRpm(double rpm) { target = rpm; }
    public double rpm() {
        if (t < .25 || fault.equals("slow")) return 0;
        if (t >= .55 && t < .8) return target - 3;
        if (t >= .8 && t < 1) return target + 2;
        return target;
    }
    public void feed(double next) {
        if (next > 0) {
            if (rpm() != target || t < .39 || (pulses > 0 && (t < 1.13 || t-lastStop < .299)))
                throw new AssertionError("Unsafe feed at " + t);
            pulses++;
        } else if (power > 0) lastStop = t;
        power = next;
    }
    public void track(boolean on) {}
    public boolean aligned() { return false; }
    public boolean freshTarget() { return false; }
    public boolean stopped() { return fault.equals("stop") && t >= .5; }
    public void update(String action) {
        if (power > 0 && t >= .56 && t < 1) throw new AssertionError("Speed dip ignored");
        t += .01;
    }
    void check(String mode, String reason) {
        fault = mode;
        JimothyAutoTemplate auto = new JimothyAutoTemplate();
        auto.pathTimeout = .25;
        try {
            auto.run(this,60);
            throw new AssertionError("Expected cancellation");
        } catch (JimothyAutoBase.Halt e) {
            if (!reason.equals(e.getMessage())) throw e;
        }
        if (moving || running || lowered || power != 0 || target != 0) throw new AssertionError("Outputs active");
        if (mode.equals("slow") ? pulses != 0 : mode.equals("stop") ? pulses != 1 : pulses < 2)
            throw new AssertionError("Pulse count " + pulses);
        System.out.println("Passed " + mode);
    }
    public static void main(String[] args) {
        // Synthetic geometry only. Verify exported heading modes without driving.
        com.pedropathing.api.PoseFactory factory = com.pedropathing.api.PoseFactory.degrees();
        com.pedropathing.math.Pose a = factory.of(10, 10, 0), b = factory.of(20, 20, 90);
        com.pedropathing.paths.Path curve = com.pedropathing.api.Paths.curve(a, factory.of(20,10,0), b);
        if (Math.abs(curve.linear(a,b).get(0.5).heading() - Math.PI/4) > 0.001
                || Math.abs(curve.tangent().get(1).heading() - Math.PI/2) > 0.001)
            throw new AssertionError("Pedro heading");
        new LogicCheck().check("slow","Drive timeout");
        new LogicCheck().check("stop","STOP");
        new LogicCheck().check("speed recovery","Drive timeout");
    }
}
