# Jimothy | RB press to fourth flywheel minimum

![Chronological comparison](fourth-dip.png)

[Printable chart](fourth-dip.pdf) · [All 34 traces](traces.pdf) · [Individual measurements](bursts.csv) · [Selection log](selection.csv)

The comparison uses 78 saved per-loop velocity CSVs from December 30 and 31, 2026 (Pacific time). It covers the local archive. No new data was available over USB. The sparse frame and partial logcat records in run 1798686931868 do not provide four lows separated by a return to 95% and are outside the CSV inventory.

## Reading the chart

Rows are ordered by session start. Repeat labels distinguish separate runs with similar controls. Each daily mean weights qualifying bursts equally. December 30 included six relatively slow pulsed bursts out of eleven qualifying bursts. The daily difference reflects the mix of tests. It cannot establish the effect of a single setting. The first qualifying burst took 3.218 seconds and the final three averaged 2.292 seconds, a 29% reduction.

## Selection and timing

- Start at the first recorded RB-down sample of each hold. Never join two holds.
- A dip is one continuous interval below 95% of the current normal target that reaches 92% or lower. Require recovery to at least 95% between dips. Ignore smaller fluctuations. Use the first sample at the lowest measured speed within each interval. Stop timing at the fourth minimum, without waiting for release or full recovery. The final drop must show a rebound.
- Require exactly four qualifying dips. Retain the earlier exclusions for run 1798758361196 hold 6, run 1798758688728 hold 2 and run 1798762604280 hold 7. The prior exclusion of burst 3 applied to that earlier session only.
- The 92% cutoff retains clear shallow dips like the two 2957 RPM readings in the last set. Using 90% instead leaves 11 and 20 qualifying bursts, averaging 4.30 and 2.80 seconds, about 35% shorter. Timing precision is limited by the loop sampling interval. RPM dips are evidence of flywheel load, not verified exits.
- In the trace PDF, orange dots mark minima and green lines mark the timing endpoint. Dashed and dotted lines show 95% and 92% of target. The command boost does not change the reference.

The included chart.py uses Python, NumPy and Matplotlib with the original sibling shooting folders. The tables and PDF preserve the timings and selected traces independently of those raw files.
