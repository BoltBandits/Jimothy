# Jimothy Red TeleOp, December 30, 2026

The driver reported three four-ball bursts. Run 1798687886664 recorded 389 samples. In every sample, trigger power of 100% corresponded to feeder power of −60%, and both commands went to zero together.

![Flywheel and synchronized feed timing](bursts.png)

| Run | Major drops | Lowest RPM | Mean recovery | Longest continuous time below 95% |
| --- | ---: | ---: | ---: | ---: |
| [Previous four-ball test](../shooting-2026-12-30-recovery/) | 4 | 1,886 | 0.539 s | 0.650 s |
| Burst 1 | 4 | 2,057 | 0.342 s | 0.466 s |
| Burst 2 | 3 | 1,757 | 0.431 s | 0.728 s |
| Burst 3 | 3 | 1,843 | 0.532 s | 1.259 s |

Only burst 1 had four separate recoveries under 0.40 seconds. Its minima spanned 171 RPM, above the 100 RPM consistency goal. In burst 2 the last drop reached 2,057 RPM, rebounded to 2,143, then fell to 1,757 just 0.21 s after the first low. In burst 3 the first drop reached 2,186 RPM and later 1,843 RPM before recovering. Both commands were already off during those secondary declines. The logs cannot distinguish coasting, a ball already past the trigger wheels or other contact. Check with slow-motion video of the ball path before changing motor gains.

## Measurement

The three original CSVs cover each RB press through release. flywheel.log preserves surrounding controller samples. RPM uses 28 ticks per revolution. Each major drop is a continuous interval below 95% of the sampled target that reaches 90% or lower. Recovery starts at the first sample of the deepest low in that interval and ends at the first sample back at 95%. The 60 ms hold for restarting feed is separate. recovery.csv lists the intervals, with burst 0 for the prior test.

The 10 recovery intervals averaged 0.425 s. This is about 21% shorter than the previous four, but overlapping drops obscure individual ball timing. The target also changed from approximately 2,567 to 2,539 RPM, lowering the 95% threshold from 2,439 to 2,412 RPM. This comparison alone cannot establish the effect of feeder synchronization.
