# Jimothy Red TeleOp | 80% versus 100% trigger power

The driver reported three four-ball bursts per setting. The [previous test](../shooting-1798687886664/) used 100% trigger power. Run 1798688369411 used 80%. Both averaged about 2,539 RPM target speed. All 382 new samples show the trigger and 60% feeder commands switching together.

![Six bursts at the same scale](comparison.png)

| Trigger power | Separate major drops | Mean recovery | Lowest RPM | Longest interval below 95% |
| --- | ---: | ---: | ---: | ---: |
| 100% | 10 | 0.425 s | 1,757 | 1.259 s |
| 80% | 9 | 0.450 s | 1,714 | 0.864 s |

Only one burst at each setting showed four separate major drops. The first 80% burst met the consistency goal with an 86 RPM spread across four lows, compared with 171 RPM in the first 100% burst. The second 80% burst showed two extended drops, each with a partial rebound before a deeper low. The last drop of burst 3 reached 1,714 RPM about 0.23 seconds after both commands switched off. A zero command does not establish when a wheel stopped or a ball passed.

The shorter worst interval at 80% did not translate to faster average recovery or more distinct dips. Three bursts per setting are insufficient to establish a reliable speed effect. Record slow-motion video of the feed path alongside the next run to see whether a second ball is already entering when the trigger command stops.

## Data and method

The original velocity CSVs cover each full RB press through release. The supplementary flywheel.log excerpt starts partway through burst 2. The plots and comparison.csv use the complete CSVs for both runs. Flywheel RPM equals ticks per second times 60/28. Trigger power is commanded power, with no trigger speed feedback.

A major drop starts below 95% of the sampled target, reaches 90% or lower, and ends at the first sample back at or above 95%. Recovery timing starts at the first sample of the lowest speed within that drop. Averages weight each drop equally. Overlapping dips count together, so these are not per-ball times. Green bands mark simultaneous trigger and feeder commands. Times are relative to each RB press.
