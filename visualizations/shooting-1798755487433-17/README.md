# Red TeleOp, December 31, 2026

Run 1798755487433, RB press 17, at 14:19:16 PST. This run predates the 10% target increase and P gain change. The target held at 2,985 RPM. Trigger commands were 80% with synchronized 60% feeder power during RB. On RB release the feeder stayed at 60% with triggers off.

![Flywheel speed and trigger commands](pulse-test.png)

The 168 samples span 4.682 seconds with eight pulses and four separate RPM drops. Their lows were 2,614, 2,571, 2,571 and 2,443 RPM. Mean recovery was 0.362 seconds. Three recoveries were under 0.40 seconds. The fourth took 0.412 seconds.

Times in pulses.csv and recovery.csv start at RB press. RPM assumes 28 ticks per revolution. A major drop starts below 95% of target and reaches 90% or less. Recovery time starts at the first sample at the lowest speed and ends at the first sample back at 95%. These are speed measurements. Individual ball exits were not recorded by a sensor.
