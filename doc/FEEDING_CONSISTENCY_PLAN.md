# Jimothy four-ball feeding consistency plan

**Status — proposed experiments, December 31, 2026.** Start by logging intake power and comparing normal operation with an intake pause during recovery. Keep the flywheel settings fixed. Stop adding changes once the robot meets the goals below.

## Baseline and goals

Blue TeleOp run `1798762917484` contained three four-dip bursts, recorded as RB holds 2, 4 and 6. The table uses all four dips per burst, including two shallow dips in burst 2.

| Burst | Feed restart to next detected dip (ms) | Mean recovery | Mean spacing | Spread of minimum RPM |
| --- | --- | ---: | ---: | ---: |
| 1 | 327, 408, 350 | 167 ms | 648 ms | 171 |
| 2 | 276, 364, 187 | 193 ms | 539 ms | 257 |
| 3 | 328, 621, 204 | 228 ms | 736 ms | 86 |

The delay from the first 95% reading to forward restart ranged from 61 to 85 ms. The delay from restart to the next detected dip ranged from 187 to 621 ms. Focus on how balls move through the feeder. The old logs lack intake power and ball position, so they cannot tell us whether balls bunched up, slipped or entered at different heights.

| Measure | Baseline | Goal for a three-burst set |
| --- | --- | --- |
| Ball exits and distinct dips | 12 dips, exits unverified | Four confirmed exits and four distinct dips per burst |
| Mean recovery from minimum to first reading at or above 95% | 196 ms | Under 200 ms across all 12 dips |
| Mean spacing between consecutive minima | 641 ms overall | 550–650 ms in each burst |
| Highest minus lowest dip minimum | 86–257 RPM | Under 100 RPM in each burst |

## Test sequence

Use the deployed 7% test build as the starting point. Its local changes may be ahead of the GitHub source. Save a reproducible baseline revision before changing controls. Implement shared behavior in [RedTeleOp.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/RedTeleOp.java). Check Blue TeleOp and both 60% variants inherit it. Use the same OpMode and target throughout a comparison.

Keep the 7% boost, 93% boost cutoff, 200 ms boost timer, 95% readiness for 60 ms, 90% forward trigger power and 20% reverse for up to 150 ms. Leave PIDF and flower controls alone.

### 0. Record the control condition

- [ ] Append intake command, RT and LT inputs, feed state and battery voltage to the per-loop burst CSV. Preserve the existing seven columns in order. Record the run ID, build revision, settings and RB hold number.
- [ ] Log state transitions with the same clock as measured RPM. Distinguish forward trigger start, feeder start, dip detection, reverse end and readiness. Motor commands do not measure actual wheel speed.
- [ ] Record three four-ball bursts with RB and RT held using the current logic. Repeat a short check with RB alone. If the intake was already off, an intake pause cannot explain those delays.

### 1. Pause forward intake during recovery

- [ ] In `updateIntakeAndFeeder`, gate the RT forward command while RB is held. Allow forward intake only when the feeder is advancing. Preserve manual LT reverse and normal collection outside shooting.

| Gamepad 2 state | Intake with RT held | Feeder command | Trigger wheels |
| --- | ---: | ---: | ---: |
| RB released, collecting | 100% | −60% | 0% |
| RB held, waiting for speed | 0% | 0% | 0% |
| RB held, ready and feeding | 100% | −60% | +90% |
| Dip detected, reversing | 0% | 0% | −20% |
| Reverse finished, still recovering | 0% | 0% | 0% |

- [ ] Test RB alone, RT alone, RB plus RT, release during reversal, missing velocity and OpMode stop. RB alone must never force intake on. With RB held and invalid speed, inhibit forward feeding. On stop, clear motor commands and timers.
- [ ] Compare against phase 0. Check whether the spread of restart-to-dip delays shrinks without longer waits, missed balls or overlapping exits.

### 2. Test lower feeder power

- [ ] Change only the shooting feeder command from −60% to −50%. Keep collection at −60%. Check for less crowding and slipping on video. Revert if slower feeding increases stalls, missed exits or spacing variability.

### 3. Give the trigger wheels a head start

- [ ] After readiness, command the trigger wheels forward for 50 ms before starting the feeder and forward intake. Use elapsed time in the control loop without sleeping. If a dip occurs during this interval, run normal recovery immediately. Cancel pending feed on RB release, loss of readiness or stop.
- [ ] Log the actual delay. Compare trigger-start-to-dip and feeder-start-to-dip separately so the delay cannot artificially improve the metric.

### 4. Check entry height and compression

- [ ] Film the feeder and flywheel entrance from the side with a fixed reference for ball center height. Match each exit to the RPM trace. Look for bounce, off-center contact and a second ball pushing the first.
- [ ] With power disconnected, trial a removable guide first. If height still varies, test an adjustable compression roller separately. Mark each setting, check clearance through the full path and restore the previous setting if balls bind or deform.

### 5. Add ball-position sensing if staging remains inconsistent

- [ ] Identify an unused compatible hub input and document its wiring and configuration before installing a beam-break sensor just upstream of the trigger wheels. Start with logging only. Compare blocked and clear edges against video to calibrate debounce and identify gaps between touching balls.
- [ ] Once validated, stop the feeder when a ball is staged. Release it only after flywheel readiness. Require a verified clear transition before staging another ball. On a stuck signal or timeout, stop automatic feeding, show a fault and require operator reset. Test empty, blocked, disconnected and consecutive-ball cases before enabling automatic staging.

## How to decide what to keep

1. Build and replay recorded inputs before each USB deployment. Verify the intended command changes and unchanged recovery rules. Replay cannot predict physical ball motion.
2. Alternate three four-ball bursts per setting with the last accepted setting. Keep ball order, loading, driver inputs, target and robot position consistent. Record battery voltage and video. Repeat a promising result with a second set.
3. Save raw CSVs, plots and a short results table under `visualizations/shooting-<run-id>/`. Use 28 ticks per revolution. Count one minimum per reversal through the next forward restart or RB release. Mark shallow dips above 90% separately and keep them in the all-dip report. Flag missing recovery samples and merged dips. Verify exits on video before claiming four shots.
4. Report the nine spacing intervals, twelve recovery times, per-burst RPM spreads, restart-to-dip range, missed exits and jams. Log exclusions with reasons. Keep a change only if consistency improves on repeat without sacrificing reliable exits or recovery. Otherwise restore the last accepted setting before the next experiment.

| Run and revision | Change | Voltage | Confirmed exits / dips | Mean recovery | Spacing by burst | RPM spread by burst | Restart-to-dip range | Decision |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1798762917484 | 7% boost baseline | Unknown | Unverified / 12 | 196 ms | 648 / 539 / 736 ms | 171 / 257 / 86 | 187–621 ms | Repeat with intake logging |
