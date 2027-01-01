# Jimothy burst timing | Windmill vs. dual trigger wheels

The December 5 windmill reached its fourth RPM minimum in **1.81 s** on average. The latest three trigger-wheel bursts averaged **2.29 s**, about **0.48 s longer**. Both groups contain only three qualifying bursts. They used different flywheel targets, so this comparison describes recorded performance without isolating the effect of the hardware.

![Burst times across iterations](fourth-dip.png)

[Print chart](fourth-dip.pdf) · [All 37 traces](traces.pdf) · [Burst measurements](bursts.csv) · [Selection log](selection.csv)

## Where the time went

| Group | Target RPM | RB to dip 1 | Dip 1 to 2 | Dip 2 to 3 | Dip 3 to 4 | RB to dip 4 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Windmill at −25% | 2,886 | 445 ms | 277 ms | 556 ms | 531 ms | 1,809 ms |
| Latest dual trigger wheels, 7% boost | 3,284 | 369 ms | 602 ms | 748 ms | 573 ms | 2,292 ms |

The latest trigger wheels reached the first dip 76 ms sooner. The following gaps averaged 641 ms versus 455 ms on the windmill. Most of the difference was between the first and third dips. These intervals include flywheel recovery and ball travel.

The three windmill times were 2.176, 1.528 and 1.723 s. The latest three trigger-wheel times were 2.234, 2.054 and 2.587 s. The latest set is part of the December 31 average. All group means give each qualifying burst equal weight.

## Selection and limits

- The [original two-day analysis](../burst-speed-dec-30-31/) contributes 34 qualifying trigger-wheel bursts. The script checks all four minima against those results.
- The December 5 [first pair](../red-blue-teleop-repeat-bursts.log) and [second pair](../red-blue-teleop-third-pair.log) contain three qualifying windmill bursts. The second hold in the first pair had only three separated dips. The [reduced-speed hold](../jimothy-reduced-speed-burst.log) had no qualifying dips and the [new-wheel log](../jimothy-new-wheel-bursts.log) began mid-hold.
- In the [December 5 controller source](https://github.com/BoltBandits/Jimothy/blob/fbebc8dc619418133c524612caab7a6bd99da2c7/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/RedTeleOp.java), feed records the gamepad 2 right bumper. Start at its first recorded pressed sample. Require exactly four intervals reaching 92% of target or below, with a return to at least 95% between intervals. Use the earliest minimum in each interval. Require a rebound after the fourth minimum. The endpoint is the fourth minimum, before final recovery and button release.
- The [windmill preset study](../windmill-tuning/) reports dip onset and feed shutoff. Its charts lack the target samples needed to verify this rule, so the −20.25% preset is outside this comparison. Sparse camera frame requests also lack continuous velocity sampling. The timing results cannot establish scoring accuracy or ball count.
- Run `python chart.py` with NumPy and Matplotlib from this directory to rebuild the charts and tables. In the trace PDF the dots mark minima, the vertical line marks the endpoint and the horizontal lines mark 92% and 95% of target.

## Windmill consistency and the “popcorn effect”

The team reported that balls moved unpredictably in the windmill, calling this the “windmill popcorn effect.” In the six qualifying bursts compared above, successive RPM lows were closer together on average with the windmill but less evenly spaced. The traces cannot show whether bouncing, compression, grip, launch speed or another difference caused that pattern.

![Spacing and windmill preset ranges](consistency.png)

| Nine intervals per system | Windmill | Latest trigger wheels |
| --- | ---: | ---: |
| Shortest to longest gap | 244–813 ms | 462–942 ms |
| Mean gap | 455 ms | 641 ms |
| Standard deviation of observed gaps | 185 ms | 127 ms |
| Standard deviation / mean | 41% | 20% |

The spread relative to the mean was roughly halved. The longest single gap still occurred on the new setup. These are descriptive statistics across the nine intervals in each set. Intervals within a burst are related, and selecting only clearly separated dips can hide the worst overlap. The windmill sample uses −25% power and does not represent every preset.

[Spacing chart PDF](consistency.pdf) · [All nine intervals per system](spacing.csv) · [Approximate preset ranges and means](preset-estimates.csv)

### What the other windmill experiments show

- The [28 sustained feeds](../windmill-average-burst-timing.png) cover ten settings from 16% to 25% power magnitude. At 20.25%, the two final visible dips began about 0.4 and 1.6 s after feed start. Feed stopped at about 2.1 and 2.3 s. The spread in dip onset was much wider than the spread in release timing. At 22.5%, final onset ranged from about 0.3 to 5.6 s across three trials. An early last visible dip can also mean later loads merged. Do not interpret it as a completed burst.
- The [single trials](../windmill-four-ball-burst-traces.png) and [labeled onset and shutoff graph](../windmill-last-dip-and-feed-off.png) show the original trial per setting. They are already represented in the 28, so they are counted once. The [average RPM traces](../windmill-average-rpm-traces.png) combine trials over shared feed time. Counting dips on an averaged curve can merge events from different trials.
- The lower chart uses approximate marker positions in the original timing graph and the printed single-trial labels. The table rounds to tenths. The lines span observed low to high values. They are not error bars. The highlighted setting is the team's selected 20.25% preset. Use [consistency.py](consistency.py) to render the chart from the transcribed markers and the measured gaps.
- [Eight four-ball trials](../jimothy-latest-four-ball-rpm.png), [two earlier four-ball trials](../red-teleop-four-ball-rpm.png), [three additional holds](../red-blue-teleop-latest-rpm.png) and [two short intervals](../jimothy-latest-flywheel-rpm.png) survive as plots. They show varying dip spacing and partial rebounds. No complete matching sample tables were found for those panels. The [repeat](../red-blue-teleop-repeat-rpm.png) and [third pair](../red-blue-teleop-third-pair-rpm.png) have logs and already contribute to the main analysis.
- [Slower windmill](../jimothy-slower-windmill-rpm.png), [20.25% power](../jimothy-windmill-02025-rpm.png), [extended feeding](../jimothy-latest-feed-rpm.png) and [20-ball test](../jimothy-latest-20-ball-rpm.png) show long holds. Splitting a continuous feed into groups of four would invent new RB starts.
- The 78 tracked camera-request files in the December calibration reports sampled about every 265 ms (median). Only one file had four candidate lows, with the last falling on its final sample. Its [outcome sheet](../../reports/shot-calibration-1797021738813/burst-2-outcomes.csv) records five shots. The 33 outcome sheets describe shot results rather than continuous RPM. [Team-reported success rates](../shooting-comparison/README.md) are a separate measure.
- For a direct test of the team's explanation, record the same target, ball order, battery conditions and starting positions with both mechanisms. Synchronize side video and continuous RPM. Retain every attempted burst, reporting overlaps and stalls alongside timing for the four-dip subset.
