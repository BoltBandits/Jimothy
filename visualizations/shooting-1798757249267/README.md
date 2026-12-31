# Blue TeleOp | December 31, 2026

Run 1798757249267 used P = 50 and a 3,283.5 RPM target. RB press 1 lasted 0.50 s with no reversal. Press 2 lasted 3.45 s and had four distinct drops. The feeder command was zero for all 63 reverse samples. The highest sampled speed during the burst was 3,257 RPM, below target.

![Comparison with the two previous P = 45 bursts](reversal.png)

| Drop | Low RPM | Time back to 95% | Reverse command duration |
| --- | ---: | ---: | ---: |
| 1 | 2,914 | 267 ms | 394 ms |
| 2 | 2,914 | 276 ms | 407 ms |
| 3 | 2,657 | 374 ms | 505 ms |
| 4 | 2,700 | 376 ms | 490 ms until RB release |

Mean recovery was 323 ms across four dips, compared with 306 ms across eight dips in the [two P = 45 bursts](../shooting-1798756763789/). These runs do not establish a gain advantage. The four new lows spanned 257 RPM. No recorded drop reached the 250 ms recovery goal.

Recovery runs from the lowest sampled speed in each reversal to the first sample at or above 95% of target. The controller also requires 60 ms at speed before resuming forward feed. RPM assumes 28 encoder ticks per revolution. Both velocity CSVs span the full RB holds. The supplementary flywheel.log begins after both presses. The chart and recovery.csv use the per-loop velocity CSVs. Commands do not measure actual servo motion.
