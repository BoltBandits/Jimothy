# Jimothy pulsed feeding | December 30, 2026

Red TeleOp run 1798689735046. The driver reported three bursts of four balls. The three per-loop CSVs contain 590 samples from RB press through release. Trigger power was 80%, with synchronized feeder power of −60%. Green bands show commands, not measured wheel motion.

![Pulsed feeding and recovery](pulse-test.png)

| Burst | Pulses | Major drops | Lowest RPM | Mean completed recovery | RB held |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 | 7 | 4 | 1,586 | 0.581 s (3 complete) | 5.15 s |
| 2 | 10 | 4 | 1,929 | 0.591 s | 7.13 s |
| 3 | 7 | 3 | 1,929 | 0.569 s | 5.50 s |

The fourth drop of burst 1 was still below threshold 0.565 s after its low when RB was released. In burst 3 the wheel dipped to 2,143 RPM at 3.28 s, reached 2,400 RPM, then fell to 1,971 RPM at 3.83 s without a new feed command. The log cannot identify individual ball exits.

## Comparison

The [earlier 80% test without fixed pulses](../shooting-1798688369411/) targeted about 2,539 RPM, close to 2,542 here. Its 9 major drops averaged 0.450 s to recover. The new test recorded 11 drops with 10 completed recoveries averaging 0.581 s. Mean RB hold increased from 3.86 to 5.93 s. Hold duration includes driver release timing. This small sample suggests better separation but slower recovery. The intervening video run used a higher 2,985 RPM target.

## Timing

The median on command was 164 ms. The shortest pause was 301 ms. The longest pulse in burst 1 started at 2.049 s. The loop checked at 2.195 s, just before the 150 ms deadline, then again at 2.273 s. The command therefore lasted 224 ms. Review loop timing before changing motor gains.

A major drop is a continuous interval below 95% of the sampled target that reaches 90% or lower. Recovery runs from the first sample at the minimum to the first sample back at 95%. Each completed interval has equal weight. RPM assumes 28 ticks per revolution. See pulses.csv and recovery.csv for timings from RB press. The supplementary flywheel.log starts late in burst 2. The per-loop CSVs cover all three holds.
