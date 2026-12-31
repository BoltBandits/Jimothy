# Flywheel recovery and trigger timing

![Four-ball burst and trigger commands](trigger-timing.png)

Red TeleOp run 1798686881016, December 30. The driver reported four balls. The four distinct RPM minima agree with that count. RB stayed down for 4.92 s.

| Dip | Time from RB | Flywheel low | Highest speed since previous low | Below target |
|---|---:|---:|---:|---:|
| 1 | 0.27 s | 2,186 RPM | 2,571 RPM from start | 15% |
| 2 | 1.09 s | 2,100 RPM | 2,443 RPM | 18% |
| 3 | 2.09 s | 1,886 RPM | 2,486 RPM | 27% |
| 4 | 3.22 s | 1,971 RPM | 2,486 RPM | 23% |

The flywheel crossed 95% of target between each pair of lows. Dips 3 and 4 followed similar peaks but reached different lows. Trigger power returned at 3.865 s and stayed on until release without another major dip. Counting command pulses would overcount balls here.

Both continuous-rotation servos received the same power setting with opposite configured directions. No trigger speed was logged. A zero command cannot establish when each wheel physically stopped. Vertical dotted lines mark flywheel minima, which can lag ball contact.

## All four runs

![Four runs compared](recovery.png)

The previous [two short presses](../shooting-1798686598435/) were separated by 0.51 s. Four lows appear across that whole timeline. We cannot verify four balls per press. The two earlier runs have overlapping dips, so assigning a distinct minimum to every ball would be uncertain.

Times are from the controller clock. Each panel starts near the first RB press. During RB holds the plots use per-loop velocity CSVs. The comparison also uses surrounding FLYWHEEL samples from flywheel.log, including the gap between presses. Flywheel RPM is encoder ticks per second times 60/28. The comparison uses mean target lines. The detailed chart uses sampled targets.
