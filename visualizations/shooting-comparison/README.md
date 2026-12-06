# Jimothy vs BigJ shooting comparison

[Open the comparison](index.html), [PNG](shooting-comparison.png), or
[SVG](shooting-comparison.svg). It is also embedded in the
[engineering process page](../engineering/index.html#shooting-results).

The latest team-reported success rates supersede the earlier overall estimates:

| Balls in burst | Jimothy, after reducing windmill speed | BigJ |
| --- | --- | --- |
| 1 | 98% | 92% |
| 2 | 95% | 63% |
| 3 | 93% | 46% |
| 4 | 92% | 25% |

No exact attempt counts were supplied. These are reported results, not
percentages calculated from the RPM recordings.

BigJ shoots much faster, but wheel speed drops during shooting. Releasing
another ball before recovery gives it a different launch speed and trajectory.
The team reports approximately **200 ms** for speed recovery and could not
consistently pace the trigger/release mechanisms to allow that interval.
The recovery estimate is a team observation, not a measurement extracted
from the multi-ball plot images.

Jimothy appears on the left with four distinct recorded bursts in a 2×2
layout, matching BigJ's four-panel arrangement. Bursts 1–2 use
`visualizations/red-blue-teleop-repeat-bursts.log`, the recording behind the
user's reference diagram. Bursts 3–4 use
`visualizations/red-blue-teleop-third-pair.log`. Both are from commit
`fbebc8dc619418133c524612caab7a6bd99da2c7`.

Each panel uses the available samples within 0.5 seconds before its feed
request through 0.8 seconds after feeding stops. Each time axis is aligned to
its own feed request. The four windows contain 124, 142, 101, and 107 samples.
Solid lines convert logged encoder velocity (`actual`, in ticks/s) to wheel
RPM using `actual * 60 / 28`. Dashed lines convert the recorded target in the
same way, about 2,886 RPM. Feeding is shaded green. The logs do not identify
ball counts or scoring outcomes: **Burst 1–4 identify four separate runs**,
not the one- through four-ball cases in the separate success table.

BigJ appears on the right. Its plot interiors are copied from the original
recorded 1–4-ball traces in commit
`3d31eb879eca3dac6b1153dec76b68d98209b12d`. The source PNG is preserved here.
Trace shapes and time axes are preserved; speed axes use wheel RPM.
The fixed target is about 2,786 RPM; minima are about 2,687, 2,488, 2,388,
and 2,289 RPM.

All eight graphs are labeled **Measured RPM** and normalized to wheel speed,
with a shared vertical range of 2,250–3,050 RPM. Jimothy uses measured ticks/s
and the 28 ticks per wheel revolution stated in the newly supplied flywheel
plots. BigJ's logger uses the configured goBILDA 5202 motor type: the local
FTC Hardware 12.0.0 `GoBILDA5202Series` annotation specifies 2,786 ticks/rev
and 99.5 gearing. Convert its plotted motor RPM by `2786 / 28 = 99.5`.

These are encoder-derived wheel-speed estimates under the documented 28-tick
assumption, not independent tachometer measurements. BigJ's physical wheel
coupling is assumed to match that conversion; its source plot contains rounded
integer motor-RPM values, so normalization cannot recover finer precision.
The main graph label is “Measured RPM,” as requested; assumptions remain in
the page's source details and JSON metadata. These recordings were not matched
for distance, target speed, ball count, or battery conditions. Success tables remain separate team reports.

Metadata, source provenance, and reported results are in `comparison-data.json`.
Regenerate the 3240 × 2340 PNG and SVG from the repository root:

```sh
python3 scripts/plot_shooting_comparison.py
```

Requires Matplotlib, NumPy, and Pillow. The SVG embeds raster trace interiors;
labels, speed axes, all four Jimothy traces, tables, and explanations are
vector. Source dimensions and SHA-256 are checked before applying the recorded pixel-to-axis mapping.
