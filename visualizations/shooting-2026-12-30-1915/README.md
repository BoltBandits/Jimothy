# Jimothy four-ball bursts, December 30, 2026

Red TeleOp, run 1798686931868. Times on the plots start at each Gamepad 2 RB press. The operator reported four balls per burst. The controller records trigger commands and flywheel velocity, so ball passage times are inferred.

![Flywheel RPM for both bursts](burst-rpm.png)

## Recovery during burst 2

Target speed was 2,546 RPM. The 95% reference is 2,418 RPM. The wheel did not reach that reference between consecutive dips.

| Dip | Seconds from RB | Lowest RPM | Highest RPM before next dip |
| --- | ---: | ---: | ---: |
| 1 | 0.350 | 2,186 | 2,314 |
| 2 | 0.599 | 2,057 | 2,357 |
| 3 | 1.044 | 2,100 | 2,143 |
| 4 | 1.230 | 1,714 | — |

The first sample back above 95% was at 1.815 seconds, 0.585 seconds after the fourth minimum. RB was released at 2.047 seconds. These timings describe this run. They do not establish a fixed delay that will work under different loads.

## Data and limits

- [Chart data](burst-rpm.csv) uses encoder ticks per second multiplied by 60 and divided by 28. The configured motor RPM field uses a different gear ratio. The chart uses the project flywheel conversion.
- [Burst 1](JimothyTeleOp-1798686931868-1.txt) has eight encoder readings from the saved frame requests. The continuous log starts after this burst. Its lowest recorded sample was 1,843 RPM. The true minimum could be lower. No intermediate values were inferred.
- [Burst 2](JimothyTeleOp-1798686931868-2.txt) includes the original frame requests for reference. The second panel uses the higher-rate [flywheel log](flywheel.log), with all 346 available flywheel lines retained from the match log. The CSV contains the plotted interval only. Subtract 37.422 seconds from time_s to align the second burst to RB.
- [Vector plot](burst-rpm.svg) and [PNG](burst-rpm.png).
