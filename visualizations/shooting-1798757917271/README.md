# Jimothy Blue TeleOp | December 31, 2026

Run 1798757917271 used 20% trigger reverse, 80% forward, 60% feeder power and a 3,283.5 RPM target. RB presses 2, 4 and 6 were full bursts. Presses 1, 3 and 5 were short holds without major dips. The feeder command was zero in all 217 reverse samples.

![Three bursts at 20% reverse](reversal.png)

| Burst | Gaps between RPM lows (ms) | Mean gap | Mean recovery | Range of lows |
| --- | --- | ---: | ---: | ---: |
| 1 | 749, 934, 988 | 890 ms | 280 ms | 129 RPM |
| 2 | 671, 955, 816 | 814 ms | 304 ms | 129 RPM |
| 3 | 1,096, 1,122, 730 | 983 ms | 293 ms | 86 RPM |

## Comparison with [25% reverse](../shooting-1798757541033/)

| Metric | 25% (2 bursts) | 20% (3 bursts) |
| --- | ---: | ---: |
| Mean gap | 922 ms | 896 ms |
| Median gap | 853 ms | 934 ms |
| Longest gap | 1,352 ms | 1,122 ms |
| Mean recovery | 311 ms | 292 ms |
| Lowest RPM | 2,614 | 2,743 |

The 20% setting preserved four distinct major drops per burst. The mean gap improved slightly but the median rose. The two 25% bursts included a long 1,352 ms gap. These small samples do not establish a consistent speed advantage. Two of nine new gaps landed in the 700–750 ms target range. All twelve recoveries were under 400 ms and three were under 250 ms.

Across the nine gaps, the mean time from the first low to 95% was 278 ms, followed by 136 ms until forward feeding resumed and 482 ms until the next low. The first two gaps in burst 3 spent 636 and 688 ms after the forward restart. Compare those with video of ball position at restart. A separate shallow dip to 3,086 RPM triggered a 120 ms reversal in burst 1.

## Measurement

The plot and tables use complete per-loop velocity CSVs. The supplementary flywheel.log starts after the bursts. The frame request logs are included. Velocity is converted using 28 ticks per revolution. A major reversal reaches 90% of target or lower. Recovery runs from its minimum to the first sample at or above 95%. The 60 ms hold restarts if speed falls below threshold. The overall recovery average includes the fourth low in each burst, while the gap breakdown uses only lows followed by another shot. RPM spacing estimates ball timing. It cannot verify exits or mechanical motion.

recovery.csv includes all reversals, with major = 0 for shallow events. spacing.csv includes only gaps between consecutive major lows within a burst. Both contain the 25% baseline and the 20% test.
