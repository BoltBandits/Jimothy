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
