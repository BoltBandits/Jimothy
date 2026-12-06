# Jimothee shooting strategy

Open [the strategy page](index.html), or use the standalone
[PNG](shooting-strategy.png) and [SVG](shooting-strategy.svg) poster.

The strategy prioritizes shooting accuracy over firing speed. Odometry,
AprilTag camera data and measured wheel RPM support a repeated cycle:
measure, correct, check readiness, release and recover, then measure again.
Accurate shooting from anywhere on the field is a development goal, expanded
through calibration and field tests at legal, reachable poses with usable target
observations. The diagram describes the intended coordinated control and release
policy; it does not claim that every OpMode currently implements that policy.

The field illustration uses the four cached robot positions, nominal trajectories,
footprints and measured rim profiles from `../shooting/top-view-data.js` and
`../shooting/hive-side-geometry.js`. The side illustration embeds the existing
`../shooting/trajectory-corner-farthest.svg` as vector data. The poster is
self-contained and uses no external image references.

The page also lets viewers select all four existing positions and toggle between
their original top and side diagrams. The closest top view remains **1 inch back**
from the closest side view; the explanatory text calls out this difference.
These are ideal geometric examples rather than measured full-field scoring
coverage. See the [shooting geometry documentation](../shooting/README.md)
for entry-model limitations, camera conventions and calibration cross-checks.
The geometric RPM limits are not deployed control targets.

The **92% Jimothy vs 25% BigJ four-ball success rates**, and BigJ’s approximately
200 ms recovery, come from the team reports documented in the
[shooting comparison](../shooting-comparison/index.html). They are separate
from the RPM recordings. No new measurements or probabilities are generated.

Regenerate the poster from the repository root:

```sh
node scripts/export_strategy.cjs
```

Requires Node 22+ and Chrome with remote debugging on port 9330 (override
with `CHROME_DEBUG_PORT`). The exporter checks visible poster text against the
canvas bounds, writes a 1600 × 1370 SVG and a 3200 × 2740 PNG, and closes its
own browser tab. HTML/CSS and `view.js` provide the responsive local viewer.
