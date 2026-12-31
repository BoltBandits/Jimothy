# Blue TeleOp | Two latest bursts at P = 50

Run 1798757541033, RB presses 3 and 4, December 31, 2026. Both had a 3,283.5 RPM target, a 95% threshold and a 60 ms hold. All 147 reverse samples recorded zero feeder command.

![Speed and feed direction](reversal.png)

| Press | Gaps between major RPM lows (s) | Mean recovery | Spread of lows |
| --- | --- | ---: | ---: |
| 3 | 0.788, 0.881, 0.987 | 284 ms | 86 RPM |
| 4 | 0.699, 1.352, 0.824 | 339 ms | 300 RPM |

Across the six gaps, the flywheel took 294 ms on average to return to 95% after a low. Another 121 ms elapsed until forward feeding resumed, including any resets of the hold timer. The remaining 507 ms ran from the first forward restart to the next low. This includes any additional reversals and the time from initial contact to minimum speed. RPM lows approximate shot spacing. The logs cannot establish exact ball passage times.

The 1.352 s gap in press 4 included 712 ms from restarting forward to the next major dip onset. In press 3, a single reading of 3,086 RPM triggered a 103 ms reversal at 2.565 s. It did not reach 90% of target, so it is excluded from the four major drops.

## Timing options

Replaying the same velocity samples with a 40 ms hold advanced the first eligible restart by 36 ms on average. In one of six gaps, RPM crossed below 95% again before the actual restart. This replay cannot predict how changing feed timing would change the speed trace. A separate test could lower reverse power from 25% to 20% to check whether shorter ball travel speeds up feeding without bringing back overlapping drops.

## Data

recovery.csv includes the [previous P = 50 run](../shooting-1798757249267/) and [P = 45 runs](../shooting-1798756763789/). Mean time from the minimum of each major reversal to the first sample at 95% was 315 ms across twelve P = 50 drops and 306 ms across eight P = 45 drops. These small samples show no clear recovery advantage at P = 50.

spacing.csv contains the six within-burst intervals and hold replays. A recross value of 1 indicates a sub-threshold sample between the simulated and actual restart. The two raw velocity CSVs cover each complete RB hold. RPM assumes 28 encoder ticks per revolution. The supplementary flywheel.log starts near the end of press 4.
