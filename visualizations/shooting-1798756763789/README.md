# Blue TeleOp | December 31, 2026

Run 1798756763789 recorded nine RB presses. Presses 3 and 9 were the two shooting bursts with trigger reversals. The other seven had no reversal. Target speed was 3,283.5 RPM for both bursts.

![Trigger reversals and RPM](reversal.png)

| RB press | Lowest RPM | Spread of four lows | Mean recovery | Longest recovery |
| --- | ---: | ---: | ---: | ---: |
| 3 | 2,657 | 214 RPM | 0.326 s | 0.422 s |
| 9 | 2,829 | 86 RPM | 0.287 s | 0.319 s |

Both bursts had four separate reversal intervals with a return to forward feeding between them. All 138 samples with a trigger command of −25% had zero feeder command. Seven of eight recoveries took less than 0.40 s. Press 9 also met the goal of less than 100 RPM between its highest and lowest minima.

The [previous pulsed run](../shooting-1798755873878/) had three separate recovery intervals and a mean of 0.301 s at the same target. Mean recovery here was 0.306 s. Separation looks better in this small sample. These logs report commands and flywheel speed, so they cannot confirm individual ball exits or physical servo speed.

The original velocity CSVs cover each press through release. The supplementary flywheel.log starts after press 3. The plot and recovery.csv use the per-loop velocity CSVs. RPM assumes 28 ticks per revolution. Each interval starts with the reverse command. Recovery starts at its deepest low and ends at the first sample at or above 95% of target. The additional 60 ms readiness hold and any renewed drops can extend reversal beyond that crossing.
