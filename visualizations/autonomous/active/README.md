# Current autonomous routes

Open these projects in the [Pedro Pathing visualizer](https://visualizer.pedropathing.com/)
using the BioBuzz field map. The links follow the Driver Station menu order.

| Driver Station group | OpMode and Pedro project |
| --- | --- |
| 1 Red | [Red 1 - Center Autonomous](red-1-center-autonomous.pp.json) |
| 1 Red | [Red 2 - Autonomous Mode](red-2-autonomous-mode.pp.json) |
| 1 Red | [Red 3 - Center Right Parking Auto](red-3-center-right-parking-auto.pp.json) |
| 1 Red | [Red 4 - Hive Tip Autonomous](red-4-hive-tip-autonomous.pp.json) |
| 2 Blue | [Blue 1 - Center Autonomous](blue-1-center-autonomous.pp.json) |
| 2 Blue | [Blue 2 - Autonomous Mode](blue-2-autonomous-mode.pp.json) |
| 2 Blue | [Blue 3 - Center Right Parking Auto](blue-3-center-right-parking-auto.pp.json) |
| 2 Blue | [Blue 4 - Hive Tip Autonomous](blue-4-hive-tip-autonomous.pp.json) |
| 3 Just Park | [Just Park Left Side](just-park-left-side.pp.json) |
| 3 Just Park | [Just Park Right Side](just-park-right-side.pp.json) |

Red and Blue use the same command geometry in the shared Red field reference,
with alliance-specific AprilTag labels. The standard autonomous hive approach
uses short connected segments to preview the runtime clearance offset and heading
hold. Standalone park previews use the same illustrative start pose, since their
moves are relative to where the robot starts.

Variable alignment and spin-up appear as labeled zero-duration steps. Camera
corrections, pose tolerances, moving shots, and early parking can change a live run.

The Hive Tip projects show the route when the hive tips. The no-tip branches
are available as separate [Red fallback](red-4-hive-tip-park-fallback.pp.json)
and [Blue fallback](blue-4-hive-tip-park-fallback.pp.json) previews.

Run `python scripts/export_active_auto_routes.py` to regenerate these files.
The Center Right Parking routes use [Main Nominal](../main-nominal.pp.json) as
their editable geometry source.
