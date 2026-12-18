package org.firstinspires.ftc.teamcode.studentauto;

import static org.firstinspires.ftc.teamcode.studentauto.FlowerPaths.*;

public class JimothyAutoTemplate extends JimothyAutoBase {
    // Simulator motor RPM, not flywheel RPM. Tune these during INIT.
    public double openingRpm = 31, hiveRpm = 32.5, returnRpm = 31;
    public double toleranceRpm = 0.5, stableSeconds = 0.15;
    public double feedPower = 0.8, pulseSeconds = 0.6, recoverySeconds = 0.3;
    public double shootSeconds = 5, tagTimeout = 2, pathTimeout = 8;
    public double pollenInches = 0.5;
    public int trips = 4;
    public double practiceSeconds = 60, parkReserve = 6, collectionBudget = 10;

    @Override protected void runAuto() {
        drive.timeout = pathTimeout;
        action = "Opening shot";
        shoot(openingRpm, false);

        action = "1 - Go to east flower";
        drive.follow(CURVE_1);
        intake.start();
        time.waitSeconds(0.4);
        action = "2 - Collect on return";
        drive.follow(CURVE_2);
        intake.stop();

        action = "Find tag";
        if (!camera.waitForTarget(tagTimeout)
                || time.remainingSeconds() < shootSeconds + collectionBudget + parkReserve) {
            action = "3 - Park early";
            drive.follow(CURVE_3);
            return;
        }

        action = "Hive shot";
        shoot(hiveRpm, true);
        arm.lower();
        action = "4 - North flower";
        drive.follow(CURVE_4);
        intake.start();
        for (int i = 1; i <= trips; i++) {
            action = "Pollen trip " + i;
            drive.forwardInches(pollenInches);
            drive.backwardInches(pollenInches);
        }
        intake.stop();
        arm.raise();

        action = "5 - Return to hive";
        drive.follow(CURVE_5);
        action = "Return shot";
        shoot(returnRpm, false);
        action = "6 - Park";
        drive.follow(CURVE_6);
    }

    // Change this rule to experiment with speed, accuracy and cadence.
    protected void shoot(double targetRpm, boolean requireAim) {
        double end = time.now() + Math.min(shootSeconds, time.remainingSeconds() - parkReserve);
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
