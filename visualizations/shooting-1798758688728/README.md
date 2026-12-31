# Jimothy Blue TeleOp | December 31, 2026

Bursts 1 and 3 only. This comparison excludes the middle burst in each set. Both tests used 90% trigger forward, 20% reverse, 60% feeder power and a 3,283.5 RPM target.

![Flywheel speed and feed timing for bursts 1 and 3](forward90.png)

| Burst | Intervals between RPM lows | Mean spacing | Mean recovery | Spread of lows |
| --- | --- | ---: | ---: | ---: |
| 1 | 759, 899, 925 ms | 861 ms | 323 ms | 257 RPM |
| 3 | 789, 933, 640 ms | 787 ms | 323 ms | 43 RPM |

The eight dips each recovered to 95% within 400 ms. The feeder command was zero in all 134 reverse samples. Burst 3 met the under-100 RPM consistency goal, although its timing varied. Its 43 RPM spread is one observed encoder step. No individual gap landed in the 700–750 ms band.

Across the two bursts, mean spacing was 824 ms and mean recovery was 323 ms. The [previous set](../shooting-1798758361196/) averaged 821 ms and 323 ms when limited to its first and third full bursts (RB presses 3 and 8).

The two per-loop CSVs cover RB press to release. The text files log camera frame requests. spacing.csv and recovery.csv include the selected bursts from both sets. Time starts at each RB press. RPM assumes 28 ticks per revolution. Recovery runs from the lowest sample during reversal to the first sample back at 95%. RB release ended the final reversal in burst 1. Spacing between major lows estimates shot timing. The logs alone cannot confirm ball passage.
