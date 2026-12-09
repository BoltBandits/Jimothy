# Jimothee engineering loop

[Open the diagram](index.html), [PNG](engineering-loop.png), or
[editable SVG](engineering-loop.svg).

The visual explains how AI reduces the time between collecting field data,
iterating on the implementation, deploying it to Jimothee, and measuring the
next run. The numbered cycle is:

1. Analyze data.
2. Iterate.
3. Build and deploy.
4. Run and measure.

It shows odometry, camera feeds (AprilTag distance, bearing angle, yaw, and
roll), wheel RPM, and shooting success rate as inputs to the next iteration,
with Codex, Android Studio, Pedro Pathing, adb, and GitHub on the laptop.
The robot and field are illustrative.

The [windmill tuning case study](../windmill-tuning/index.html) applies this
process to choosing the feed preset for a fast, reliable four-ball burst. It
includes the ten-trial RPM graph and the 28-feed average-timing graph, explains
why −0.2025 was selected, and provides PNG/SVG exports.

The page includes a [Jimothy vs BigJ shooting comparison](../shooting-comparison/index.html):
Jimothy on the left and BigJ on the right, with matching success tables for
one through four balls (98/95/93/92% versus 92/63/46/25%). Both robots have
time plots labeled “Measured RPM” and normalized to wheel speed using the
documented encoder conversion. Each robot has a matching 2×2 graph layout;
Jimothy uses four distinct recorded feed intervals. The explanation covers BigJ's faster firing, speed dips,
approximately 200 ms recovery, and difficulty pacing the release mechanisms.

Below the diagram, the page explains all four steps with examples of path
correction, AprilTag aiming calibration, and shooter-speed recovery. An
illustrative before-and-after comparison shows how to evaluate a change
without presenting example numbers as measured team results.

Edit the SVG directly; the HTML displays the same source. The PNG is a
3200 × 2320 export with the same appearance and wording.

To regenerate the PNG with Node 22+ and Chrome running with remote debugging
on port 9330 (or `CHROME_DEBUG_PORT`):

```sh
node scripts/export_engineering_process.cjs
```
