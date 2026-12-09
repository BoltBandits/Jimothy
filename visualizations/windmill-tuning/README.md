# Windmill tuning engineering case study

Open the [visualization](index.html), [PNG](windmill-tuning.png), or
[self-contained SVG](windmill-tuning.svg).

The case study follows the existing engineering loop: analyze data, iterate,
build and deploy, run and measure. Collected RPM/feed logs and field observations
guide windmill tuning to minimize four-ball burst time while preserving accuracy.

Both user-supplied graphs retain their original plotted data and axes:

- [`../windmill-four-ball-burst-traces.png`](../windmill-four-ball-burst-traces.png):
  ten four-ball trials, one per commanded power, with shooter motor RPM and feed
  shutoff. This is one set of trials, not the full repeated-trial dataset.
- [`../windmill-average-burst-timing.png`](../windmill-average-burst-timing.png):
  28 sustained feeds across two Red TeleOp runs, grouped into ten power presets.
  Trial counts range from two to four per preset.

The displayed timing graph adds a dashed vertical marker at **−0.2025** in
both timing panels. Open the marked [PNG](windmill-average-burst-timing-marked.png)
or [SVG](windmill-average-burst-timing-marked.svg). The original source PNG
remains available. Tick centers in `tuning-data.json` place the marker on the
selected preset's categorical x coordinate, guarded by the source graph hash.

The average graph shows the lowest mean on both timing markers at **−0.2025**.
That preset is already the configured default: index 4 in
`RedTeleOp.WINDMILL_FEED_POWERS`. There are two trials at that preset.
“Selected optimum” means best observed average among these tested presets and
conditions; the visualization encourages repeated tests and finer adjustments.
It makes no changes to robot Java code or deployment.

The top timing marker is **last distinct RPM-dip onset**, and the bottom is
**driver feed shutoff**. Neither directly measures final-ball exit. Dips can
overlap or represent multiple shots; direct observation or video confirms burst
completion and scoring outcomes. No exact four-ball completion time, accuracy
rate, improvement percentage, or new numeric mean is inferred from the images.
Original motor-RPM units are preserved. The negative power indicates feed
direction and is a servo command rather than a measured windmill rotation rate.

`tuning-data.json` records the selection, trial counts, graph hashes, provenance,
and interpretation. The original plots entered the repository in commit
`4340d7b238dc4a668b216d391b8e054a5b4a6525`.

Regenerate from the repository root:

```sh
node scripts/export_windmill_tuning.cjs
```

Requires Node 22+ and Chrome remote debugging on port 9330 (override using
`CHROME_DEBUG_PORT`). The exporter verifies the preset/default against code,
checks source graph hashes and poster text bounds, and writes a 1800 × 1700 SVG
and 3600 × 3400 PNG, plus a marked timing-graph SVG/PNG at 1980 × 1386.
It creates and closes its own browser tab. The original graphs remain embedded
raster images; the added labels, vertical markers and engineering loop are
vector. The responsive page also provides expandable graphs and original links.
