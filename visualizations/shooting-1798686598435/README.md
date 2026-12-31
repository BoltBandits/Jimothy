# Jimothy flywheel recovery, December 30, 2026

Red TeleOp run 1798686598435 recorded two RB presses separated by 0.51 seconds. Each plot starts at its own RB press. Green shading marks commanded trigger power. The feeder was commanded at 60% throughout both holds.

![Measured RPM and trigger commands for both presses](burst-rpm.png)

| RB press | Hold | Trigger on intervals | First low | Second low | Time between lows |
| --- | ---: | --- | ---: | ---: | ---: |
| 1 | 1.93 s | 0.069–0.274 s and 1.044–1.343 s | 2,186 RPM | 2,186 RPM | 1.08 s |
| 2 | 1.66 s | 0.072–0.384 s | 2,186 RPM | 1,929 RPM | 0.55 s |

During the first press, the wheels restarted at 2,443 RPM after a 0.77 s pause. The flywheel reached 2,529 RPM before the second dip. Both lows were about 14% below target.

During the second press, the flywheel reached only 2,357 RPM between dips. The second low came 0.59 s after the trigger command went to zero and was 24% below target. The wheel first crossed 95% again at 1.55 s, just before release.

The trigger command stayed off below 95% in every sample. A second ball may already have passed the trigger wheels, or continued feeder pressure may have advanced it. Logs record commands and speed, so they cannot establish ball count, wheel coast or the cause. Test pausing the feeder with the trigger wheels and compare dip timing at the same target.

## Data

The two original velocity CSVs contain one row per control loop through RB release. The flywheel.log excerpt preserves surrounding samples. Convert actual_ticks_s and target_ticks_s to estimated RPM by multiplying by 60/28. Reference lines approximate the target and 95% threshold. Target varied from 2,545 to 2,551 RPM. Encoder steps of 20 ticks/s correspond to about 43 RPM. Times use the first sample at each minimum.
