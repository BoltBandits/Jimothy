# Blue TeleOp | December 31, 2026

Run 1798755873878 recorded two RB presses. The 0.464 s press had no major RPM dip. The 5.562 s press had 202 samples, ten trigger pulses and three distinct intervals below 95% that reached 90% or lower. Both used a 3,283.5 RPM target, a 10% increase from 2,985. Gain labels refer to the deployed code.

![Latest burst and prior run](comparison.png)

Recovery to 95% averaged 0.301 s across three intervals, versus 0.362 s across four in the [prior run](../shooting-1798755487433-17/). The latest final interval lasted 0.711 s in total. Speed fell to 2,829 RPM at 2.20 s, rose to 2,957 and dropped to 2,571 at 2.47 s without another trigger command. The 95% threshold was 3,119 RPM. The log alone cannot confirm ball count. With both gain and target changed, these runs cannot isolate the effect of P.

Recovery is measured from the deepest low in each interval to the first sample back at 95%. RPM assumes 28 encoder ticks per turn. All plotted times are relative to the corresponding RB press. Both raw velocity CSVs and frame request logs are included. The supplementary flywheel.log covers the longer hold. The derived comparison files use only the longer hold and the previous Red TeleOp burst.
