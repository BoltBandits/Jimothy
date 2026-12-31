# Jimothy Blue TeleOp | 150 ms reverse timer

December 31, 2026. Run 1798759166754 recorded 344 samples in three RB holds. The target was 3,283.5 RPM. Trigger power was 90% forward and 20% reverse. Feeder power was 60% forward and zero throughout all 65 reverse samples and subsequent waits while RB was held.

![Three bursts with limited reversal](timer.png)

| Burst | Intervals between major lows (ms) | Mean interval | Mean recovery | Lowest RPM | Spread of lows |
| --- | --- | ---: | ---: | ---: | ---: |
| 1 | 754, 806, 689 | 750 ms | 288 ms | 2,829 | 43 RPM |
| 2 | 777, 916 | 847 ms | 399 ms | 2,443 | 471 RPM |
| 3 | 695, 748, 869 | 771 ms | 371 ms | 2,657 | 257 RPM |

## Timing and consistency

Mean spacing between major lows was 782 ms across eight gaps, versus 824 ms across six gaps in the [previous comparison using bursts 1 and 3](../shooting-1798758688728/). Mean recovery rose from 323 to 349 ms. Eight of eleven recoveries were under 400 ms. Shorter intervals coincided with a shorter average time from forward restart to the next low, down from 403 to 366 ms.

In burst 2 the last major drop started at 1.943 s. Speed briefly rebounded to 2,914 RPM at 2.045 s, then reached 2,443 RPM at 2.140 s. Reverse ended at 2.101 s. The feeder remained off until 2.830 s. These readings are consistent with overlapping loads but do not establish how many balls passed. A recording of the feed path would help resolve this.

Major reverse commands lasted 151–165 ms, averaging 158 ms. The loop stops reverse on the first check after the timer expires, or earlier if ready. A separate shallow dip to 3,086 RPM in burst 2 cleared early after a 110 ms reversal.

## Measurement

A major drop reaches 90% of target or less between the start of reversal and the next forward command or release. Recovery runs from the lowest sample in this window to the first sample at or above 95%. Each gap and each recovery has equal weight in its respective mean. Multiple balls may share one drop, so low-to-low timing is an estimate. RPM uses 28 ticks per revolution.

The three raw CSVs cover each entire RB hold. Frame request text logs and the partial flywheel.log are supplementary. The latter starts before burst 3. recovery.csv and spacing.csv contain both the selected prior baseline and all three new bursts.
