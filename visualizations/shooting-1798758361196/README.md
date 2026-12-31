# Jimothy Blue TeleOp | December 31, 2026

Run 1798758361196. RB presses 3, 6 and 8 were the three full bursts. The five short presses had no reversals. All 364 samples in the full bursts used a target of 3,283.5 RPM. The feeder command was zero across all 195 reverse samples.

![Three bursts with 90% forward power](forward90.png)

| Burst | Gaps between major lows (ms) | Mean recovery to 95% | Lowest RPM | Spread of lows |
| --- | --- | ---: | ---: | ---: |
| 1 | 723, 826, 752 | 320 ms | 2,700 | 214 RPM |
| 2 | 721, 1,037 | 351 ms | 2,486 | 429 RPM |
| 3 | 776, 989, 859 | 326 ms | 2,786 | 129 RPM |

In burst 2, reversal started at 1.777 s. Flywheel speed fell to 2,914 RPM, briefly rose to 2,957, then fell to 2,486 at 2.014 s. The feeder stayed off and the triggers remained in reverse until 2.566 s. This could be overlapping ball contact. The logs cannot confirm how many balls passed.

## Comparison with [80% forward](../shooting-1798757917271/)

Both tests used 20% reverse, 60% feeder power, P = 50 and the same speed target. Each included three bursts.

| Metric | 80% | 90% |
| --- | ---: | ---: |
| Separate major drops | 12 | 11 |
| Mean gap | 896 ms | 836 ms |
| Median gap | 934 ms | 801 ms |
| Gaps in the 700–750 ms band | 2 of 9 | 2 of 8 |
| Mean recovery | 292 ms | 331 ms |
| Recoveries under 400 ms | 12 of 12 | 9 of 11 |
| Lowest RPM | 2,743 | 2,486 |

The shorter gaps came with slower recovery and a deeper worst dip. Test 85% forward as a midpoint if faster cycling is the priority. Keep the other settings fixed and check ball passage on video.

## Method

RPM uses 28 encoder ticks per revolution. A major reversal reaches 90% of target or less. Recovery begins at its lowest sample and ends at the first sample back at 95%. Spacing is measured between successive major lows within a burst. A merged drop yields only one low, so the gaps are estimates of shot spacing. The summary averages individual observed gaps and recoveries.

The original per-loop CSVs cover each full RB hold. The supplementary flywheel.log starts after the last burst. The text files record camera frame requests. recovery.csv and spacing.csv include both settings.
