#!/usr/bin/env python3
"""Export shooting evidence with recorded speeds normalized to wheel RPM."""
import hashlib
import json
from pathlib import Path
import re

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
FOLDER = ROOT / 'visualizations/shooting-comparison'
INK, MUTED, TEAL, GOLD = '#183340', '#536b76', '#087f83', '#b7791f'


def style_axis(axis):
    axis.tick_params(labelsize=9)
    for side in ['top', 'right']:
        axis.spines[side].set_visible(False)
    for side in ['bottom', 'left']:
        axis.spines[side].set_color('#bccbc9')


def load_jimothy_recording(source):
    """Read measured values directly, preserving sample timing and feed state."""
    rows = []
    for line in source.read_text().splitlines():
        if 'FLYWHEEL ' not in line:
            continue
        values = dict(re.findall(r'(\w+)=([^\s]+)', line))
        row = {key: float(values[key]) for key in ['time_s', 'actual', 'target', 'actual_motor_rpm', 'feed']}
        if not all(np.isfinite(v) for v in row.values()) or min(row['actual'], row['target'], row['actual_motor_rpm']) < 0:
            raise ValueError('Invalid Jimothy measurement')
        if row['feed'] not in [0, 1]:
            raise ValueError('Invalid feed state')
        if rows and row['time_s'] <= rows[-1]['time_s']:
            raise ValueError('Jimothy timestamps must increase')
        rows.append(row)
    feeding = [r for r in rows if r['feed']]
    if not feeding:
        raise ValueError('Jimothy recording must contain a feed interval')
    origin = feeding[0]['time_s']
    return rows, origin


def jimothy_burst_windows(data):
    """Select distinct recorded feed intervals with consistent pre/post context."""
    bursts = []
    for recording in data['sources']:
        samples, _ = load_jimothy_recording(ROOT / recording['source'])
        start = None
        intervals = []
        for sample in samples:
            if sample['feed'] and start is None:
                start = sample['time_s']
            elif not sample['feed'] and start is not None:
                intervals.append((start, sample['time_s']))
                start = None
        if start is not None:
            raise ValueError('A complete feed interval is required for burst comparison')
        if not np.allclose(intervals, recording['feed_intervals_s'], rtol=0, atol=.001):
            raise ValueError('Recorded feed intervals changed; review burst selection')
        for start, end in intervals:
            window = [sample for sample in samples
                      if start - data['pre_feed_seconds'] <= sample['time_s']
                      <= end + data['post_feed_seconds']]
            if not window or window[0]['time_s'] >= start or window[-1]['time_s'] <= end:
                raise ValueError('Each burst must retain pre-feed and post-feed measurements')
            bursts.append({'start': start, 'end': end, 'samples': window})
    if len(bursts) != data['display_bursts']:
        raise ValueError('Expected four distinct Jimothy bursts')
    return bursts


def recorded_jimothy_panels(fig, bursts, wheel_ticks):
    """Match BigJ's 2×2 layout using actual encoder samples for four bursts."""
    for index, burst in enumerate(bursts):
        col, row = index % 2, index // 2
        axis = fig.add_axes([.075 + .220 * col, .590 - .171 * row, .192, .132], facecolor='white')
        samples = burst['samples']
        time = np.array([s['time_s'] - burst['start'] for s in samples])
        measured = np.array([s['actual'] * 60 / wheel_ticks for s in samples])
        target = np.array([s['target'] * 60 / wheel_ticks for s in samples])
        axis.axvspan(0, burst['end'] - burst['start'], color='#e2f2ed', label='Feed requested')
        axis.plot(time, measured, color=TEAL, linewidth=1.8, label='Measured')
        axis.plot(time, target, color='#b84c1c', linestyle='--', linewidth=1.5, label='Target')
        axis.set(xlim=(-.5, 4.2), ylim=(2250, 3050))
        axis.set_xticks([0, 1, 2, 3, 4])
        axis.set_yticks([2300, 2500, 2700, 2900])
        axis.set_title(f'Burst {index + 1}', fontsize=12, loc='left', pad=7)
        axis.grid(color='#e3e9e5', linewidth=.8)
        axis.set_axisbelow(True)
        if col:
            axis.tick_params(labelleft=False)
        if not row:
            axis.tick_params(labelbottom=False)
        if index == 0:
            axis.legend(loc='lower right', fontsize=6, framealpha=.95,
                        edgecolor='#dce5df', labelspacing=.15, borderpad=.3)
        style_axis(axis)


def recorded_bigj_panels(fig, source_image, wheel_rpm_multiplier):
    """Re-label preserved raster interiors, without inventing timestamped samples.

    Pixel anchors are tick centers measured from the immutable source PNG.
    Speed axes convert the logger's configured motor RPM to wheel RPM,
    preserving every trace, grid line, and gate-open interval.
    """
    with Image.open(source_image) as source:
        if source.size != (1650, 990):
            raise ValueError('Source dimensions changed; review crop calibration')
        source = source.convert('RGB')
        panels = [(95, 84, 855, 465), (882, 84, 1642, 465),
                  (95, 522, 855, 902), (882, 522, 1642, 902)]
        for index, crop in enumerate(panels):
            col, row = index % 2, index // 2
            axis = fig.add_axes([.552 + .220 * col, .590 - .171 * row, .192, .132])
            # Source ticks: t=0 at x=129/916; t=2.5 at x=811/1598.
            # Logged RPM 29 at y=100/539; RPM 23 at y=447/886.
            xzero, y29 = [129, 916][col], [100, 539][row]
            x0, y0, x1, y1 = crop
            extent = ((x0 - .5 - xzero) / 272.8,
                      (x1 - .5 - xzero) / 272.8,
                      (29 - (y1 - .5 - y29) * 6 / 347) * wheel_rpm_multiplier,
                      (29 - (y0 - .5 - y29) * 6 / 347) * wheel_rpm_multiplier)
            axis.imshow(np.asarray(source.crop(crop)), extent=extent,
                        interpolation='nearest', aspect='auto')
            axis.set(xlim=extent[:2], ylim=(2250, 3050))
            axis.set_xticks([0, .5, 1, 1.5, 2, 2.5])
            axis.set_yticks([2300, 2500, 2700, 2900])
            axis.set_title(f"{index + 1} ball{'s' if index else ''}",
                           fontsize=12, loc='left', pad=7)
            if col:
                axis.tick_params(labelleft=False)
            if not row:
                axis.tick_params(labelbottom=False)
            style_axis(axis)


def main():
    data = json.loads((FOLDER / 'comparison-data.json').read_text())
    success = data['success']
    for robot in ['jimothy', 'bigj']:
        rates = success[f'{robot}_bursts']
        if [r['balls'] for r in rates] != [1, 2, 3, 4]:
            raise ValueError('Expected one success-rate row for each burst size')
        if not all(0 <= r['success_percent'] <= 100 for r in rates):
            raise ValueError('Success rates must be percentages')
    bursts = jimothy_burst_windows(data['jimothy_rpm'])
    normalization = data['rpm_display']
    wheel_ticks = normalization['encoder_ticks_per_wheel_revolution']
    configured_ticks = normalization['configured_encoder_ticks_per_motor_revolution']
    if wheel_ticks <= 0 or configured_ticks <= 0:
        raise ValueError('Encoder ticks per revolution must be positive')
    wheel_rpm_multiplier = configured_ticks / wheel_ticks
    source_image = FOLDER / data['bigj_rpm']['local_source']
    expected_hash = '3838aabbce7d882439332857a8fc3886e434e339dc21c927e7ae9b2eed139954'
    if hashlib.sha256(source_image.read_bytes()).hexdigest() != expected_hash:
        raise ValueError('Recorded source changed; review crop calibration')
    plt.rcParams.update({
        'font.family': 'DejaVu Sans', 'font.size': 12,
        'text.color': INK, 'axes.labelcolor': MUTED,
        'xtick.color': MUTED, 'ytick.color': MUTED,
        'svg.fonttype': 'none', 'axes.titleweight': 'bold',
    })
    fig = plt.figure(figsize=(18, 13), facecolor='#fbfaf7')
    fig.text(.045, .959, 'BOLT BANDITS / FIELD TEST RESULTS', fontsize=11, color=TEAL, weight='bold')
    fig.text(.045, .918, data['title'], fontsize=30, weight='bold')
    fig.text(.045, .883, 'Shooting consistency depends on giving the wheel time to recover', fontsize=16, color=MUTED)
    fig.text(.065, .831, 'JIMOTHY', fontsize=18, weight='bold', color=TEAL)
    fig.text(.205, .831, 'Consistent across longer bursts', fontsize=17, weight='bold', color=TEAL)
    fig.text(.065, .790, success['jimothy_condition'], fontsize=13, color=MUTED)
    fig.text(.552, .831, 'BIGJ', fontsize=18, weight='bold', color=GOLD)
    fig.text(.655, .831, 'Much faster firing, but inconsistent speed', fontsize=16, weight='bold', color=GOLD)
    fig.text(.552, .790, 'Success falls as the burst gets longer — see table below', fontsize=13, color=MUTED)

    fig.text(.075, .754, 'Measured RPM over time', fontsize=16, weight='bold')
    recorded_jimothy_panels(fig, bursts, wheel_ticks)
    fig.text(.040, .570, 'Measured RPM', fontsize=11, rotation=90, ha='center', va='center', color=MUTED)
    fig.text(.285, .381, 'Seconds since feed requested', fontsize=11, ha='center', color=MUTED)
    fig.text(.075, .370, 'Four recorded bursts; ball counts were not logged.',
             fontsize=11, color=MUTED, linespacing=1.6, va='top')
    fig.text(.552, .754, 'Measured RPM during shooting', fontsize=16, weight='bold')
    recorded_bigj_panels(fig, source_image, wheel_rpm_multiplier)
    fig.text(.517, .570, 'Measured RPM', fontsize=11, rotation=90, ha='center', va='center', color=MUTED)
    fig.text(.762, .381, 'Seconds since gate opened', fontsize=11, ha='center', color=MUTED)
    for robot, name, x, color, background in [
        ('jimothy', 'Jimothy', .075, TEAL, '#e8f5f1'),
        ('bigj', 'BigJ', .552, GOLD, '#f5ecdc'),
    ]:
        table_axis = fig.add_axes([x, .190, .412, .142])
        table_axis.axis('off')
        table_axis.set_title(f'{name} success rate by burst size', fontsize=16, loc='left', pad=10)
        table = table_axis.table(
            cellText=[[f"{r['balls']} ball{'s' if r['balls'] > 1 else ''}", f"{r['success_percent']}%"] for r in success[f'{robot}_bursts']],
            colLabels=['Balls in burst', 'Shooting success'],
            cellLoc='left', colLoc='left', bbox=[0, 0, 1, 1])
        table.auto_set_font_size(False)
        table.set_fontsize(12)
        for (row, col), cell in table.get_celld().items():
            cell.set_edgecolor('#e0e5de')
            cell.set_facecolor(background if row == 0 else 'white')
            cell.get_text().set_color(color if row == 0 else INK)
            if row == 0:
                cell.get_text().set_weight('bold')
    fig.add_artist(FancyBboxPatch((.045, .080), .91, .073,
                   boxstyle='round,pad=0.012,rounding_size=0.012',
                   transform=fig.transFigure, facecolor='#e8f5f1', edgecolor='none'))
    recovery = data['feeding_observations']['bigj_recovery_ms_approx']
    fig.text(.065, .128, f'BigJ needs ≈{recovery} ms for the wheel to recover', fontsize=21, weight='bold', color=TEAL)
    fig.text(.065, .101, 'We could not consistently pace the trigger/release mechanisms. Balls released during the RPM dip leave at different speeds, making shots unreliable.',
             fontsize=11.4, color=INK)
    fig.text(.045, .049, 'Team-reported success rates and ≈200 ms recovery. Exact shot counts were not supplied; 25% applies to BigJ’s four-ball test.', fontsize=10, color=MUTED)
    target_wheel_rpm = data['bigj_rpm']['target_logged_rpm'] * wheel_rpm_multiplier
    fig.text(.045, .029, f'All graphs normalized to wheel RPM using 28 encoder ticks/revolution. Shading: feed/gate commanded. BigJ dashed target: {target_wheel_rpm:,.0f} RPM.', fontsize=9, color=MUTED)
    fig.text(.045, .010, 'Sources: Jimothy repeat-burst and third-pair logs, commit fbebc8d; BigJ plots, commit 3d31eb8. Success rates are separate team reports.', fontsize=9, color=MUTED)
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    for text in fig.findobj(match=matplotlib.text.Text):
        if text.get_visible() and text.get_text():
            bounds = text.get_window_extent(renderer)
            if bounds.x0 < -1 or bounds.y0 < -1 or bounds.x1 > fig.bbox.width + 1 or bounds.y1 > fig.bbox.height + 1:
                raise ValueError(f'Text falls outside the exported figure: {text.get_text()}')
    for suffix in ['svg', 'png']:
        output = FOLDER / f'shooting-comparison.{suffix}'
        fig.savefig(output, dpi=180, facecolor=fig.get_facecolor(), metadata={'Title': data['title']})
        if suffix == 'svg':
            output.write_text('\n'.join(line.rstrip() for line in output.read_text().splitlines()) + '\n')
        print(output.relative_to(ROOT))
    plt.close(fig)


if __name__ == '__main__':
    main()
