"""Generate the six-page Task 1 report from scored runs, with no ROS dependency."""

import json
import os
from io import BytesIO
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from reportlab.lib.utils import ImageReader, simpleSplit
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen.canvas import Canvas

root = Path(__file__).resolve().parents[1]
out = root / 'results'
data = json.loads((out / 'metrics.json').read_text())
drives = list(data)[:4]
det = data['detection']

# Use installed Times New Roman fonts or an explicitly supplied font directory.
if os.environ.get('TIMES_NEW_ROMAN_DIR'):
    for file in font_manager.findSystemFonts([os.environ['TIMES_NEW_ROMAN_DIR']]):
        font_manager.fontManager.addfont(file)
family = 'Times New Roman'
if family not in {font.name for font in font_manager.fontManager.ttflist}:
    print('Times New Roman unavailable. Set TIMES_NEW_ROMAN_DIR for the original layout.')
    family = 'Liberation Serif'
for name, weight, style in [('D', 'normal', 'normal'), ('B', 'bold', 'normal'),
                            ('I', 'normal', 'italic')]:
    spec = font_manager.FontProperties(family=family, weight=weight, style=style)
    pdfmetrics.registerFont(TTFont(name, font_manager.findfont(spec, fallback_to_default=False)))

plt.rcParams.update({'font.family': family, 'axes.unicode_minus': False})
ink = '#111111'

# Figure 2: actual and estimated paths on the unrolled tank wall.
fig, axes = plt.subplots(2, 2, figsize=(8, 4.9), layout='constrained')
for ax, name in zip(axes.flat, drives):
    log = np.loadtxt(out / (name.split()[0].lower() + '.csv'), delimiter=',', skiprows=1)
    ax.plot(log[:, 1], log[:, 2] * 1.2, color=ink, lw=3.0, label='True')
    ax.plot(log[:, 6], log[:, 7], color='#d65a27', lw=1.7, ls='--', label='Wheels')
    ax.plot(log[:, 3], log[:, 4], color='#007c80', lw=1.35, label='Fused')
    if name == 'Point':
        ax.add_patch(plt.Circle((2, 1.2 * np.pi / 2), .3, color='#d8adb4', zorder=1))
        ax.text(2.0, 1.2 * np.pi / 2, 'Manhole', ha='center', va='center',
                fontsize=7.5, color='#5a222b')
    ax.set_title(name, loc='left', fontsize=10.5, color=ink, fontweight='bold', pad=5)
    ax.grid(alpha=.18)
    ax.set_xlabel('Depth (m)', fontsize=9)
    ax.set_ylabel('Arc (m)', fontsize=9)
    ax.tick_params(labelsize=8.5)
    ax.spines[['right', 'top']].set_visible(False)
axes[0, 0].legend(frameon=False, fontsize=8.5, loc='upper left')
fig.savefig(out / 'paths.png', dpi=200)
plt.close(fig)

pdf = Canvas(str(out / 'task1.pdf'), pagesize=(595, 842), initialFontName='D')
pdf.setTitle('Task 1: Pressure Vessel Inspection Robot')
left, width = 58, 479


def text(x, y, value, size=11.0, font='D', align='left'):
    pdf.setFont(font, size)
    draw = {'left': pdf.drawString, 'center': pdf.drawCentredString, 'right': pdf.drawRightString}
    draw[align](x, 842 - y, value)


def page(i, title):
    pdf.setFillColorRGB(0, 0, 0)
    pdf.setStrokeColorRGB(0, 0, 0)
    text(297.5, 810, str(i), 10.5, align='center')
    if i == 1:
        text(297.5, 66, title, 18, 'B', 'center')
    else:
        text(left, 64, f'{i}. {title}', 14.5, 'B')


def paragraph(y, body, size=11.0, font='D', justify=True, gap=9):
    lines = simpleSplit(body, font, size, width)
    leading = size * 1.35
    for idx, line in enumerate(lines):
        words = line.split(' ')
        if justify and idx < len(lines) - 1 and len(words) > 1:
            extra = width - pdfmetrics.stringWidth(line, font, size)
            ws = extra / (len(words) - 1)
            if 0 < ws < 10:
                tx = pdf.beginText(left, 842 - y)
                tx.setFont(font, size)
                tx.setWordSpace(ws)
                tx.textOut(line)
                pdf.drawText(tx)
            else:
                text(left, y, line, size, font)
        else:
            text(left, y, line, size, font)
        y += leading
    return y + gap


def block(y, title, body, size=11.0):
    text(left, y, title, 11.8, 'B')
    return paragraph(y + 17, body, size=size, gap=12)


def caption(y, value):
    assert pdfmetrics.stringWidth(value, 'I', 10.0) < width, value
    text(297.5, y, value, 10.0, 'I', 'center')


def table(y, widths, rows, aligns=None, total_row=False, after=19):
    def rule(thickness):
        pdf.setLineWidth(thickness)
        pdf.line(left, 842 - y, left + width, 842 - y)

    if aligns is None:
        aligns = ['left'] + ['right'] * (len(widths) - 1)
    rule(.85)
    for i, row in enumerate(rows):
        if total_row and i == len(rows) - 1:
            rule(.4)
        row_h = 21 if i == 0 else 19
        is_bold = (i == 0) or (total_row and i == len(rows) - 1)
        font = 'B' if is_bold else 'D'
        x = left
        for j, (col, value, align) in enumerate(zip(widths, row, aligns)):
            span = col * width / sum(widths)
            s = str(value)
            assert pdfmetrics.stringWidth(s, font, 10.2) < span - 6, s
            if align == 'left':
                tx = x + 4
            elif align == 'right':
                tx = x + span - 4
            else:
                tx = x + span / 2
            text(tx, y + (14.5 if i == 0 else 13.5), s, 10.2, font, align)
            x += span
        y += row_h
        if i == 0:
            rule(.45)
    rule(.85)
    return y + after


def finish(y):
    print('End of section', pdf.getPageNumber(), round(y))
    assert y < 796, f'Page {pdf.getPageNumber()} overflowed: y={y}'
    pdf.showPage()


# ---- Page 1: Robot and simulation ----
page(1, 'Task 1: Pressure Vessel Inspection Robot')
text(left, 104, '1. Robot and simulation', 14.5, 'B')
y = paragraph(
    127,
    'I chose Task 1 for this internship test: a ROS 2 Jazzy simulation of a magnetic-wheeled '
    'crawler inspecting the inside of a 6 m horizontal steel cylinder with an inner radius of '
    '1.2 m. Moving at up to 5 cm/s, the robot builds a 3D map, routes around a side manhole, '
    'tracks both a longitudinal and a circumferential weld, and drives back to cracks marked by '
    'the operator.'
)
pdf.drawImage(str(root.parent / 'robot_preview.png'), 126.5, 842 - 404, 342, 214)
caption(420, 'Figure 1. Simulated crawler with four steerable wheel modules and a wall-facing camera.')
y = block(
    448,
    'Tank geometry and motion',
    'Depth X runs from the front end cap (0\u00a0m) toward the rear (6\u00a0m), with +Y pointing left and '
    '+Z up. Position around the curved wall is tracked by arc length u starting at the floor '
    '(u = 0) and increasing leftward, giving roll angle a = u / 1.2\u00a0rad and axle centre '
    '(X, 1.1479 sin a, \u22121.1479 cos a)\u00a0m. Keeping the wheels attached in software avoids magnetic '
    'contact physics while preserving the key kinematic constraint: all four wheels steer together '
    'only while rolling, with steering rate bounded by travel distance. The chassis stays aligned '
    'along +X and drives strictly on the cylindrical shell while still mapping both flat end caps.'
)
y = block(
    y,
    'Sensor models',
    'The simulated Livox MID-360 casts 4,096 rays per scan at 10 Hz against the shell, end caps, '
    'and side opening, omitting weld seams as specified in the brief. At the front, a simulated '
    'RealSense D405 renders registered 320 × 240 RGB and depth frames at 10 Hz from roughly 70 mm '
    'above a weld bead, lit only by an onboard light with radial falloff. Wheel encoders and the '
    'built-in IMU run at 50 Hz. Motion loses 3% of commanded travel to wheel slip, and Gaussian '
    'noise is added to LiDAR range (10 mm), depth (0.25 mm), acceleration (0.03 m/s²), gyro '
    '(0.002 rad/s), and encoder readings.'
)
y = block(
    y,
    'Experimental setup',
    'All four evaluation drives start from independent random seeds (42 to 45) and execute the '
    'exact same estimator, controller, and vision code as the live ROS 2 nodes at a 20 ms step, '
    'without network transport delay. Ground-truth trajectories and crack labels are read solely '
    'by the scoring script. The submitted video plays back these runs at 6× speed, whereas the '
    'CPU and memory numbers on page 6 come from a live ROS 2 launch on a laptop.'
)
finish(y)

# ---- Page 2: Localization and map quality ----
page(2, 'Localization and map quality')
y = paragraph(
    90,
    'Both the wheel-only baseline and the fused estimator initialize from the same sensor fix: '
    'gravity from the IMU sets initial roll, and LiDAR end-cap returns set initial depth and yaw. '
    'From there, the baseline integrates wheel speeds and steering alone. The fused estimator '
    'blends wheel and gyro increments, nudges roll toward gravity when linear acceleration is '
    'small, and fits a line across end-cap LiDAR points to correct depth and yaw. Transformed '
    'LiDAR scans accumulate into a 5 cm voxel grid as the robot moves.'
)
pdf.drawImage(str(out / 'paths.png'), left + 6, 842 - 448, width - 12, 282)
caption(463, 'Figure 2. True and estimated paths on the unrolled tank wall (axes scaled per drive).')
rows = [['Drive', 'Wheel pos. (cm)', 'Fused pos. (cm)', 'Wheel yaw (°)', 'Fused yaw (°)']]
for label in drives:
    r = data[label]
    rows.append([label] + [f"{r[method][index]:.3f}" for index in (0, 1)
                           for method in ('wheel', 'fused')])
y = table(481, [104, 103, 101, 90, 88], rows, after=16)
ring_data = data['Ring weld']
p2_note = (
    'Errors in the table are time means across 10 Hz samples, using 3D Euclidean distance at the '
    'axle centre for position and absolute yaw error relative to +X for heading. Every run stays '
    'well inside the 10 cm and 5° targets. Because the crawler never intentionally yaws in this '
    'simulation, the yaw column alone makes orientation look deceptively easy; the real '
    'orientation test is rolling 360° around the cylinder.'
)
if 'wheel_roll_deg' in ring_data and 'fused_roll_deg' in ring_data:
    p2_note += (
        f" On the full ring lap, 3% wheel slip caused wheel-only roll error to average "
        f"{ring_data['wheel_roll_deg'][0]:.2f}° (peaking at {ring_data['wheel_roll_deg'][1]:.1f}°), "
        f"while IMU fusion held roll error to {ring_data['fused_roll_deg'][0]:.2f}°."
    )
y = paragraph(y, p2_note)
y = paragraph(
    y,
    'Those sub-millimetre simulated numbers come with an important caveat. Knowing the exact '
    'cylinder radius and length, plus seeing clean flat end caps from almost everywhere in the '
    'tank, strongly constrains the fit and averages down independent ray noise. A real pressure '
    'vessel with dished heads, correlated LiDAR noise, or occluded ends will be much harder, and '
    'this model-assisted mapper does not yet include general-purpose SLAM or loop closure.'
)
finish(y)

# ---- Page 3: Navigation and inspection coverage ----
page(3, 'Navigation and inspection coverage')
fig3_w, fig3_h = 446, 300
fig3_x = left + (width - fig3_w) / 2
pdf.drawImage(str(out / 'point.png'), fig3_x, 842 - 380, fig3_w, fig3_h)
pdf.setStrokeColorRGB(0.78, 0.82, 0.85)
pdf.setLineWidth(0.5)
pdf.rect(fig3_x, 842 - 380, fig3_w, fig3_h, stroke=1, fill=0)
pdf.setStrokeColorRGB(0, 0, 0)
caption(395, 'Figure 3. Inspector console after routing past the manhole to a clicked destination.')
rows = [['Drive', 'Time (s)', 'Goal (cm)', 'Wall seen', 'Square seen', 'Weld visible']]
for label in drives:
    r = data[label]
    rows.append([label, f"{r['duration']:.1f}", f"{r['goal_cm']:.2f}", f"{r['wall']:.2f}%",
                 f"{r['square']:.1f}%", 'n/a' if r['seen'] is None else f"{r['seen']:.1f}%"])
y = table(412, [96, 68, 80, 78, 88, 86], rows, after=16)
y = block(
    y,
    'Planning and weld tracking',
    f"Global paths run through the installed Nav2 NavFn A* planner on a 25\u00a0mm unrolled wall grid "
    f"that repeats the circumference so routes can wrap cleanly across the ceiling. Around the "
    f"0.30\u00a0m radius manhole at X = 2\u00a0m, a 0.65\u00a0m exclusion zone kept the point drive at least "
    f"{data['Point']['opening_clearance']:.3f}\u00a0m from the opening centre. A short lookahead "
    f"follower tracks planned routes, then switches to depth-based ridge centering along each "
    f"weld seam. Steering changes are tied to wheel motion, and zero stationary steering "
    f"violations occurred in any run."
)
lw_off = data['Length weld'].get('weld_offset_mm')
rw_off = data['Ring weld'].get('weld_offset_mm')
track_clause = ''
if lw_off and rw_off:
    track_clause = (
        f" True lateral offset averaged {lw_off[0]:.2f} mm (max {lw_off[1]:.2f} mm) on the length "
        f"weld and {rw_off[0]:.2f} mm (max {rw_off[1]:.2f} mm, during initial alignment onto the "
        f"seam) on the ring weld."
    )
y = block(
    y,
    'Coverage and failure stops',
    'Goal error is measured on the cylinder surface at the final 10 Hz sample. Weld visibility '
    'counts tracking frames where any raised bead was fitted, which shows detection continuity '
    'rather than centering on its own.' + track_clause +
    ' Viewed area rasterizes an 8 × 10 cm camera footprint onto 1 cm cells along the estimated '
    'path. Because the brief did not specify bounds for the test square, I defined a 0.50 m '
    'square at X = 0.8 to 1.3 m and arc ±0.25 m; a single weld pass covers 20.0% of it. If '
    'sensors go stale (0.7 s), the weld disappears (0.6 s), or the robot stalls for 3 s, the '
    'controller halts and waits for the operator to inspect and restart.'
)
finish(y)

# ---- Page 4: Crack detection and inspector review ----
page(4, 'Crack detection and inspector review')
n = len(det['matches'])
rows = [['Precision', 'Recall', 'Position MAE', 'Length MAE'],
        [f"{n}/{det['found']} ({n / det['found']:.1%})",
         f"{n}/{det['total']} ({n / det['total']:.1%})",
         f"{det['position_mm']:.2f} mm",
         f"{det['length_mm']:.2f} mm"]]
y = table(90, [120, 120, 120, 120], rows, aligns=['center'] * 4, after=22)
y = block(
    y,
    'Detector and 3D measurement',
    'Without labeled training images of real tank cracks, I built a classical OpenCV detector '
    'that isolates narrow dark connected components in the RGB frame. Each candidate is ordered '
    'along its principal axis, smoothed in short bins, and anchored to the extreme tip pixels '
    'so endpoints are not clipped short. Using registered depth and pinhole intrinsics, the pixel '
    'trace projects onto the cylinder wall (0.21 m ahead of the axle centre) where summed 3D '
    'segment lengths give crack size in millimetres.'
)
y = block(
    y,
    'Scoring and missed defect',
    'Detections from both weld drives are pooled before scoring. Duplicate observations within '
    '50 mm are merged, favouring traces that do not touch the image border; as a result, two '
    'distinct real cracks closer than 50 mm would currently collapse into one record. Each '
    'candidate matches at most one ground-truth crack within 30 mm, and all 12 synthetic cracks '
    'count in the recall denominator even if never seen. The lone miss at X ≈ 0.44 m sits '
    'between the front end cap and the first camera footprint of the length weld; adding a '
    'rear-facing pass or dual camera would cover that blind strip.'
)
y = block(
    y,
    'Human-in-the-loop review and revisit',
    'Every automatic detection stays pending until an inspector reviews its saved frame in the '
    'desktop console and chooses to accept, reject, redraw the trace, or manually add a missed '
    'crack on a frozen live view. Rejected artifacts suppress re-detection within 15 mm without '
    'masking nearby cracks. Exporting writes only confirmed records (XYZ, length, image name, '
    'timestamp, and decision) to CSV. Clicking Revisit offsets the robot goal by 0.21 m so the '
    'camera stops directly over the chosen defect, as demonstrated on the crack near X = 0.98 m. '
    'The demo scripts review actions on temporary copies, and reported accuracy precedes review.'
)
y = block(
    y,
    'Real-world limits and improvement path',
    'On bare industrial steel, specular glare can wash out dark cracks while weld shadows, '
    'scratches, and soot can trigger false alarms. Projecting onto one principal axis also '
    'flattens branched cracks. Moving to real vessels requires collecting inspector decisions '
    'from multiple tanks, using rejected regions as hard negatives and redrawn polylines as '
    'segmentation masks, and splitting train and test sets by vessel before evaluating a learned '
    'detector.'
)
y = block(
    y,
    'References and reproducibility',
    'Built for Task 1 of the VISTEC navigation internship brief, referencing N. Chitsiriparat et '
    'al., "Automated Weld Seam Detection and 3D Map Integration for Industrial Vessel Inspection '
    'Using Depth Cameras and 3D LiDAR," IROS 2026 (DOI 10.1109/IROS61738.2026.11776559). All '
    'simulation figures come directly from tools/evaluate.py and results/metrics.json.'
)
finish(y)

# ---- Page 5: Weld detection on recorded camera images ----
real = json.loads((out / 'hero_metrics.json').read_text())
page(5, 'Weld detection on recorded camera images')
y = paragraph(
    90,
    'To test weld detection outside simulation, I replayed the VISTEC HERO_MAP recordings '
    'offline. Each bag supplies 640 × 480 BGR images and 16-bit depth frames paired by exact '
    'camera header timestamps. No motion commands are issued during replay, and all navigation, '
    'localization, and crack accuracy numbers on earlier pages remain simulation-only.'
)
y = block(
    y,
    'Adapting the weld detector to shiny, tilted steel',
    'Real depth images have specular dropouts, hose occlusions near the bottom edge, and tilted '
    'wall planes that broke my first curvature-subtraction detector. The revised ridge detector '
    'samples 21 cross-sections across the frame, measuring local prominence relative to steel on '
    'both flanks while rejecting zero returns, sharp cable jumps, and weak bumps. Fitting a line '
    'requires at least 9 consistent centres spanning at least 32% of the frame across either '
    'image axis.'
)
rows = [['Recording', 'Depth frames', 'Previous fit', 'New fit', 'Availability']]
tot_frames = tot_old = tot_new = 0
for name in ('cir1', 'cir2', 'cir3', 'cirdefect1', 'cirdefect2'):
    if name not in real:
        continue
    r = real[name]
    tot_frames += r['total']
    tot_old += r['old_vertical']
    tot_new += r['vertical']
    label = name + ('*' if r.get('missing_bytes') else '')
    rows.append([label, f"{r['total']:,}", f"{r['old_vertical']:,}", f"{r['vertical']:,}",
                 f"{100 * r['vertical'] / r['total']:.1f}%"])
rows.append(['Total (5 runs)', f"{tot_frames:,}", f"{tot_old:,}", f"{tot_new:,}",
             f"{100 * tot_new / tot_frames:.1f}%"])
y = table(y - 4, [118, 96, 94, 88, 92], rows, total_row=True, after=11)
if any(r.get('missing_bytes') for r in real.values()):
    y = paragraph(
        y,
        '* Partial recording: only readable depth frames before the local ZIP cutoff are counted.',
        size=9.5, font='I', justify=False, gap=8
    )
y = paragraph(
    y,
    'These counts measure how often a vertical weld line was returned (availability), not '
    'verified accuracy. Comparing against the old detector also required resizing to 320 × 240 '
    'and assuming a provisional scale of 0.1\u00a0mm/count, whereas the revised detector operates '
    'purely on relative depth ratios and does not depend on that unverified calibration.',
    size=10.8, gap=11
)
check = real['spot_check']
y = block(
    y,
    'Spot check on cir3',
    f"After tuning on cir1 and cir2, an AI assistant visually marked the weld centre on 20 evenly "
    f"spaced depth frames from cir3 before seeing the detector output, excluding one ambiguous "
    f"view. The detector returned a line on {check['detected']} of {check['visible']} visible "
    f"frames and {check['false']} of {check['absent']} frames without a visible weld, with a "
    f"mean centre discrepancy of {check['mean_px']:.1f}\u00a0px (max {check['maximum_px']:.1f}\u00a0px). "
    f"Because these reference points were not labeled by an independent human inspector, they "
    f"serve only as a rough sanity check.",
    size=10.8
)
markers = [f"{name} ({r['marker_frames']} candidate frames, {r['persistent']} consecutive repeats)"
           for name, r in real.items() if name.startswith('cirdefect')]
if markers:
    y = block(
        y,
        'Defect-marker screening and limits',
        'For visual triage, a separate RGB screener looks for broad dark tape markers that overlap '
        'across consecutive frames: ' + ' and '.join(markers) + '. Those are frame counts, not '
        'distinct defects, and dark shadows can still trigger hits. Without ground-truth crack '
        'labels in the bags, real-world crack precision, recall, and sizing remain unmeasured.',
        size=10.8
    )
y = paragraph(
    y - 2,
    'Reproduce with tools/hero_replay.py, tools/score_hero.py, and validation/cir3_reference.csv.',
    size=10.0, font='I', justify=False, gap=6
)
finish(y)

# ---- Page 6: CPU and memory use during a ROS 2 mission ----
bench = json.loads((out / 'benchmark.json').read_text())
samples = bench['samples']
cpu, pss, rss = (bench[k] for k in bench['columns'][1:4])
page(6, 'CPU and memory use during a ROS 2 mission')
y = paragraph(
    90,
    f"To check runtime overhead under live ROS 2 transport, I launched the full stack on an "
    f"{bench['cpu_model']} laptop ({bench['logical_cpus']} logical CPUs) and ran a complete "
    f"length-weld inspection in an isolated ROS domain. The mission ran for {samples[-1][0]:.1f} s "
    f"and finished with status \"{samples[-1][-1]}\", with CPU and memory sampled roughly once "
    f"per second from the initial request through completion."
)
rows = [['Measurement', 'Mean', 'Sampled peak']]
for title, stat, unit in [('CPU load (one logical core = 100%)', cpu, '%'),
                          ('Proportional resident memory (PSS)', pss, ' MiB'),
                          ('Summed resident memory (RSS)', rss, ' MiB')]:
    rows.append([title, f"{stat['mean']:.1f}{unit}", f"{stat['peak']:.1f}{unit}"])
y = table(y + 2, [268, 108, 120], rows, after=16)

fig, axes = plt.subplots(2, 1, sharex=True, figsize=(8, 3.35), layout='constrained')
t = [s[0] for s in samples]
specs = [
    (1, 'CPU (%)', (0, 75), [0, 20, 40, 60], cpu['mean']),
    (2, 'PSS (MiB)', (0, 300), [0, 100, 200, 300], pss['mean']),
]
for ax, (index, ylabel, ylim, yticks, mean_val) in zip(axes, specs):
    ax.plot(t, [s[index] for s in samples], color=ink, lw=1.55)
    ax.axhline(mean_val, color='#666666', lw=0.9, ls='--')
    ax.set_ylabel(ylabel, fontsize=9.5)
    ax.set_ylim(*ylim)
    ax.set_yticks(yticks)
    ax.set_xlim(0, t[-1])
    ax.tick_params(labelsize=8.5)
    ax.grid(alpha=.18)
    ax.spines[['right', 'top']].set_visible(False)
axes[1].set_xlabel('Elapsed time (s)', fontsize=9.5)
chart = BytesIO()
fig.savefig(chart, format='png', dpi=180)
plt.close(fig)
pdf.drawImage(ImageReader(chart), left, 842 - y - 202, width, 202)
caption(y + 217, 'Figure 4. Process-tree CPU and proportional memory during the live length-weld run (dashed = mean).')
y = block(
    y + 246,
    'What was measured',
    'Totals sum five processes: ros2 launch, both robot_state_publisher nodes, the simulator, '
    'and the Qt inspector rendered offscreen with RViz disabled. No other simulation or video '
    'encoder ran concurrently. PSS divides shared library pages across processes to avoid '
    'double-counting, while summed RSS counts shared pages once per process and acts as an '
    'upper bound on per-process resident footprint.'
)
y = block(
    y,
    'What still needs testing on Jetson Orin NX',
    'One simulated mission on an x86 laptop is only a baseline. It omits startup spikes, brief '
    'bursts between 1\u00a0s samples, GPU usage, and the real Livox and RealSense drivers. Before '
    'deploying on a 16\u00a0GB Jetson Orin NX, the same benchmark needs to run on target hardware '
    'with live drivers to verify camera frame rate, control loop timing, and memory growth over '
    'full-tank inspections.'
)
y = paragraph(
    y - 2,
    'Reproduce locally with tools/benchmark.py; raw samples are stored in results/benchmark.json.',
    size=10.0, font='I', justify=False, gap=6
)
finish(y)
pdf.save()
