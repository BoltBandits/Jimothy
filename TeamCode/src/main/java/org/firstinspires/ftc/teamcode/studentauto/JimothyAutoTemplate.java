package org.firstinspires.ftc.teamcode.studentauto;

public class JimothyAutoTemplate extends JimothyAutoBase {
    protected final FlowerPaths paths = new FlowerPaths();
    public com.pedropathing.math.Pose startPose() { return paths.path1().get(0); }

    // Simulator motor RPM, not flywheel RPM. Tune these during INIT.
    public double openingRpm = 31, hiveRpm = 32.5, parkingRpm = 31;
    public double toleranceRpm = 0.5, stableSeconds = 0.15;
    public double feedPower = 0.8, pulseSeconds = 0.6, recoverySeconds = 0.3;
    public double shootSeconds = 5, tagTimeout = 2, pathTimeout = 8;
    public double pollenInches = 0.5;
    public int trips = 4;
    public double practiceSeconds = 60, parkReserve = 5, collectionBudget = 6;
    public double gardenSeconds = 1.3, parkingAngle = -35;
    public int preload = 4;

    private boolean parked;

    @Override protected void runAuto() {
        parked = false;
        drive.timeout = pathTimeout;
        action = "Opening shot";
        shoot(openingRpm, false);

        action = "Collect garden pollen";
        intake.start();
        drive.follow(paths.path1());
        time.waitSeconds(gardenSeconds);
        intake.stop();

        action = "Flip 180 degrees";
        drive.turnTo(270);
        action = "Pass underneath hive";
        drive.follow(paths.path2());
        drive.follow(paths.path3());

        action = "Check tipped hive";
        boolean tipped = camera.waitForTarget(tagTimeout);
        if (tipped && time.remainingSeconds() >= shootSeconds + collectionBudget + parkReserve) {
            action = "Hive shot";
            shoot(hiveRpm, true);
            action = "Approach north flower";
            drive.follow(paths.path4());
            arm.lower();
            intake.start();
            for (int i = 1; i <= trips && time.remainingSeconds() > parkReserve + 1; i++) {
                action = "Pollen trip " + i;
                drive.forwardInches(pollenInches);
                drive.backwardInches(pollenInches);
            }
            intake.stop();
            arm.raise();
            action = "Curve into red parking";
            drive.follow(paths.path5());
        } else {
            action = "Park directly";
            drive.follow(paths.path6());
        }

        parked = true;
        action = "Aim from parking";
        drive.turnTo(parkingAngle);
        action = "Parking shot";
        shoot(parkingRpm, false);
    }

    // Change this rule to experiment with speed, accuracy and cadence.
    protected void shoot(double targetRpm, boolean requireAim) {
        double end = time.now() + Math.min(shootSeconds, time.remainingSeconds() - (parked ? 0 : parkReserve));
        if (end <= time.now()) return;
        shooter.setTargetRpm(targetRpm);
        double stableSince = time.now();
        try {
            while (time.now() < end) {
                tick();
                if (time.now() >= end) break;
                if (requireAim) aim.trackTarget();
                double error = Math.abs(shooter.measuredRpm() - targetRpm);
                boolean atSpeed = targetRpm > 0 && error <= toleranceRpm;
                boolean aimed = !requireAim || aim.locked();

                if (!atSpeed || !aimed) {
                    feeder.stop();
                    stableSince = time.now();
                } else if (time.now() - stableSince >= stableSeconds
                        && feeder.idleFor(recoverySeconds)
                        && end - time.now() >= pulseSeconds) {
                    feeder.pulse(feedPower, pulseSeconds);
                }
            }
        } finally {
            feeder.stop();
            shooter.stop();
            aim.stop();
        }
    }
}
