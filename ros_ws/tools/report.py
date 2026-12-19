"""Make the Task 1 report from the scored runs, with no dependency on ROS."""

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
out = root/'results'
data = json.loads((out/'metrics.json').read_text())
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
fig, axes = plt.subplots(2, 2, figsize=(8, 5), layout='constrained')
for ax, name in zip(axes.flat, drives):
    log = np.loadtxt(out/(name.split()[0].lower()+'.csv'), delimiter=',', skiprows=1)
    ax.plot(log[:, 1], log[:, 2]*1.2, color=ink, lw=3.3, label='True')
    ax.plot(log[:, 6], log[:, 7], color='#d65a27', lw=1.8, ls='--', label='Wheels')
    ax.plot(log[:, 3], log[:, 4], color='#007c80', lw=1.35, label='Fused')
    if name == 'Point':
        ax.add_patch(plt.Circle((2, 1.2*np.pi/2), .3, color='#d8adb4'))
    ax.set_title(name, loc='left', fontsize=11, color=ink, fontweight='bold')
    ax.grid(alpha=.18)
    ax.set_xlabel('Depth (m)', fontsize=9)
    ax.set_ylabel('Arc (m)', fontsize=9)
    ax.tick_params(labelsize=8)
    ax.spines[['right','top']].set_visible(False)
axes[0, 0].legend(frameon=False, fontsize=8)
fig.savefig(out/'paths.png', dpi=190)
plt.close(fig)
pdf = Canvas(str(out/'task1.pdf'), pagesize=(595, 842), initialFontName='D')
pdf.setTitle('Task 1: Pressure Vessel Inspection Robot')
left, width = 55, 485


def text(x, y, value, size=11.5, font='D', align='left'):
    pdf.setFont(font, size)
    draw = {'left': pdf.drawString, 'center': pdf.drawCentredString, 'right': pdf.drawRightString}
    draw[align](x, 842-y, value)


def page(i, title):
    text(297.5, 809, str(i), 11, align='center')
    if i == 1:
        text(297.5, 65, title, 18, 'B', 'center')
    else:
        text(left, 64, f'{i}. {title}', 15, 'B')


def paragraph(y, body, size=11.5):
    for line in simpleSplit(body, 'D', size, width):
        text(left, y, line, size)
        y += size*1.32
    return y+9


def block(y, title, body):
    text(left, y, title, 12, 'B')
    return paragraph(y+18, body)+6


def caption(y, value):
    assert pdfmetrics.stringWidth(value, 'I', 10.5) < width
    text(297.5, y, value, 10.5, 'I', 'center')


def table(y, widths, rows):
    def rule(thickness):
        pdf.setLineWidth(thickness)
        pdf.line(left, 842-y, left+width, 842-y)

    rule(.75)
    for i, row in enumerate(rows):
        x = left
        for j, (col, value) in enumerate(zip(widths, row)):
            span = col*width/sum(widths)
            font = 'B' if not i else 'D'
            assert pdfmetrics.stringWidth(str(value), font, 10.5) < span-7, value
            text(x+4 if not j else x+span-4, y+14, str(value), 10.5, font,
                 'right' if j else 'left')
            x += span
        y += 20
        if not i:
            rule(.4)
    rule(.75)
    return y+21


def finish(y):
    print('End of section', pdf.getPageNumber(), round(y))
    assert y < 799
    pdf.showPage()


page(1, 'Task 1: Pressure Vessel Inspection Robot')
text(left, 104, '1. Robot and simulation', 15, 'B')
y = paragraph(128, 'This report covers Task 1 of the VISTEC navigation internship test. The ROS 2 Jazzy simulation uses a horizontal steel tank 6 m long with an inner radius of 1.2 m. The robot travels at up to 5 cm/s. It maps the tank, avoids a manhole, follows two welds and returns to a saved crack.')
pdf.drawImage(str(root.parent/'robot_preview.png'), 117.5, 842-402, 360, 225)
caption(419, 'Figure 1. Simulated robot with four steerable wheels and a camera facing the steel surface.')
y = block(452, 'Tank geometry and motion', 'The X axis runs from the front cap towards the rear. Positive Y points left and positive Z points up. The distance u measures travel around the wall, starting at the floor and increasing to the left. The roll angle in radians is a = u / 1.2. The axle centre is at (X, 1.1479 sin a, −1.1479 cos a) in metres. The simulator keeps the wheels on the wall. All four wheels steer together while rolling, and the chassis faces along the tank. The robot maps both flat end caps but stays on the curved wall.')
y = block(y, 'Sensor models', 'A MID-360 approximation samples 4,096 rays per scan at 10 Hz against the shell, caps and side opening. It excludes welds. The D405 approximation renders registered 320 × 240 RGB and depth at 10 Hz, with light falloff and a nominal 70 mm gap to a weld. Joint and IMU readings run at 50 Hz. Travel loses 3% to slip. Gaussian noise includes 10 mm range, 0.25 mm depth, 0.03 m/s² acceleration and 0.002 rad/s gyro standard deviations.')
y = block(y, 'Experimental design', 'Four independent starts use seeds 42–45. The replay runs the same sensor and control code as the ROS nodes with a 20 ms simulation step. It omits transport delays. Only evaluation reads true trajectories and crack labels. The demonstration shows accelerated replay. The resource measurements on page 6 were taken on a laptop.')
finish(y)
page(2, 'Localization and map quality')
y = paragraph(91, 'Both estimates start from a shared end-plane and gravity fix. Wheel-only motion then integrates measured speeds and steering. The fused estimator blends wheel and gyro increments, corrects roll toward gravity and estimates depth and heading from end-cap points. A 5 cm voxel grid accumulates the transformed LiDAR samples.')
pdf.drawImage(str(out/'paths.png'), left, 842-464, width, 303)
caption(481, 'Figure 2. Actual and estimated paths on the unrolled tank wall. The axes have different scales.')
rows = [['Drive', 'Wheel cm', 'Fused cm', 'Wheel °', 'Fused °']]
for label in drives:
    r = data[label]
    rows.append([label]+[f"{r[method][index]:.3f}" for index in [0, 1] for method in ['wheel','fused']])
y = table(500, [126, 103, 99, 94, 89], rows)
p2_note = 'Each value is a time mean over 10 Hz samples. Position uses 3D axle-centre distance. Heading is absolute yaw error relative to +X on the wall. All runs meet 10 cm and 5° in this model. Fixed yaw makes the heading test unusually easy. The full ring still changes roll through 360°.'
ring_data = data['Ring weld']
if 'wheel_roll_deg' in ring_data and 'fused_roll_deg' in ring_data:
    p2_note += (f" On the full ring, wheel-only roll error averaged "
                f"{ring_data['wheel_roll_deg'][0]:.2f}° (max {ring_data['wheel_roll_deg'][1]:.1f}°) "
                f"versus {ring_data['fused_roll_deg'][0]:.2f}° fused.")
y = paragraph(y, p2_note)
y = paragraph(y, 'The known radius, length and clean planar ends strongly constrain the solution. Averaging many independent rays suppresses noise. The very small simulated errors will not transfer directly to a vessel with curved heads, correlated errors or missing end returns. Mapping is model-assisted, with no general loop-closure system.')
finish(y)
page(3, 'Navigation and inspection coverage')
pdf.drawImage(str(out/'point.png'), left, 842-406, width, 326)
caption(424, 'Figure 3. The robot passes the manhole on the way to a point selected on the wall map.')
rows = [['Drive', 'Time (s)', 'Goal (cm)', 'Wall seen', 'Square seen', 'Weld visible']]
for label in drives:
    r=data[label]
    rows.append([label, f"{r['duration']:.1f}", f"{r['goal_cm']:.2f}", f"{r['wall']:.2f}%",
                 f"{r['square']:.1f}%", '—' if r['seen'] is None else f"{r['seen']:.1f}%"])
y=table(444,[96,68,82,79,93,93],rows)
y=paragraph(y, 'Nav2 NavFn searches a 25 mm grid with repeated wall coordinates. The 0.30 m radius opening at X = 2 m has a 0.65 m planning exclusion radius. Minimum centre distance on the point run was %.3f m. A lookahead controller tracks the plan. Depth residuals steer the camera over the selected seam. No stationary steering changes were recorded.' % data['Point']['opening_clearance'],11)
weld_note = 'Weld visibility counts frames with any detected bead during tracking and does not alone prove centering'
if data['Length weld'].get('weld_offset_mm') and data['Ring weld'].get('weld_offset_mm'):
    lw_off = data['Length weld']['weld_offset_mm']
    rw_off = data['Ring weld']['weld_offset_mm']
    weld_note += (f"; true lateral error averaged {lw_off[0]:.2f} mm (max {lw_off[1]:.2f} mm) "
                  f"on the length weld and {rw_off[0]:.2f} mm (max {rw_off[1]:.2f} mm) on the ring weld.")
else:
    weld_note += '.'
y=paragraph(y, 'Goal error uses surface distance at the last 10 Hz sample. ' + weld_note + ' Coverage counts 1 cm cells under an 8 × 10 cm camera footprint on the estimated path. The brief gives no square bounds, so the test uses X = 0.8–1.3 m and arc = ±0.25 m. A single strip covers only part of this square.',11)
y=paragraph(y, 'The controller stops on stale measurements (0.7 s), a missing seam (0.6 s) or insufficient progress (3 s). The operator must resolve the cause and restart the mission.',11)
finish(y)
page(4, 'Crack detection and inspector review')
n = len(det['matches'])
rows = [['Precision', 'Recall', 'Position MAE', 'Length MAE'],
        [f"{n}/{det['found']}   {n/det['found']:.1%}", f"{n}/{det['total']}   {n/det['total']:.1%}",
         f"{det['position_mm']:.2f} mm", f"{det['length_mm']:.2f} mm"]]
y = table(90,[118,118,139,136],rows)
y = block(y, 'Detector and measurement', 'An OpenCV connected-component detector selects narrow dark regions in the RGB image. It needs no training data. Ordering pixels along the dominant axis and averaging short sections gives a centreline. Registered depth and camera intrinsics convert that trace to wall points. Summed 3D segment lengths give size. The camera centre is 0.21 m forward of the axle centre.')
y = block(y, 'Evaluation method', 'The two weld drives share one scoring pool. Views within 50 mm are merged, preferring fully visible traces. Distinct cracks closer than 50 mm would merge into one record. Each candidate can match one unused reference within 30 mm. All 12 synthetic cracks count toward recall, including unobserved defects. Errors use matched pairs before review. The missed crack at X ≈ 0.44 m lies between the front cap and the first useful length-weld camera footprint. A reverse-facing camera or another pass could improve coverage.')
y = block(y, 'Inspector review and return to a crack', 'The inspector selects a saved image, accepts or rejects the detection, redraws the trace, or adds a missed crack. Confirmed records export to CSV with XYZ, length, image, time and status. Revisit offsets the robot goal so the camera returns to the defect. A separate run returned to the detection near X = 0.98 m. The demo uses scripted decisions on temporary copies. Detection scores precede review.')
y = block(y, 'Expected failure modes', 'Glare may hide dark defects. Shadows, scratches and soot can mimic cracks. A single principal axis also loses branching detail. Test on held-out vessels under varied lighting, record rejected regions as hard negatives and use corrected traces as segmentation labels. Split by vessel before training. Thin cracks, marker localization and real defect detection require separate validation.')
y = block(y, 'References and reproducibility', 'Task 1 of the VISTEC navigation internship brief. N. Chitsiriparat et al., “Automated Weld Seam Detection and 3D Map Integration for Industrial Vessel Inspection Using Depth Cameras and 3D LiDAR,” IROS 2026, DOI 10.1109/IROS61738.2026.11776559. The reported scores here come from tools/evaluate.py and results/metrics.json. The weld detector uses normalized local depth contrast and a consensus line fit.')
finish(y)

real = json.loads((out/'hero_metrics.json').read_text())
page(5, 'Weld detection on recorded camera images')
y = paragraph(91, 'VISTEC HERO_MAP recordings provide 640 × 480 BGR images and unsigned 16-bit depth. Camera header timestamps pair the streams. This evaluation replays images offline. No commands are sent to a robot. The navigation and crack results on earlier pages remain simulation-only.')
y = block(y, 'Adapting to shiny, tilted steel', 'In the real images, highlights obscure parts of the weld and the wall depth varies across the frame. The revised detector samples 21 cross-sections, comparing the centre against steel on either side. It rejects zero returns, large jumps and weak ridges. At least nine consistent centres spanning 32% of the image are needed for a line fit. The system checks both image axes.')
rows = [['Recording', 'Frames', 'Previous fit', 'New fit', 'New rate']]
for name in ('cir1', 'cir2', 'cir3', 'cirdefect1', 'cirdefect2'):
    if name not in real:
        continue
    r = real[name]
    label = name + ('*' if r.get('missing_bytes') else '')
    rows.append([label, r['total'], r['old_vertical'], r['vertical'],
                 f"{100*r['vertical']/r['total']:.1f}%"])
y = table(y-4, [123, 94, 103, 93, 98], rows)
if any(r.get('missing_bytes') for r in real.values()):
    y = paragraph(y, '* Partial recording. Only readable depth frames before the ZIP cutoff are counted.', 10.5)
y = paragraph(y, 'Counts show frames with a vertical line estimate. They measure output availability. The previous detector required a 320 × 240 input and a provisional depth scale of 0.1 mm/count. The revised fit works in relative depth units. The comparison depends on that unverified baseline scale.', 11)
check = real['spot_check']
y = block(y, 'Visual check on cir3', f"After development on cir1 and cir2, an AI assistant visually marked 20 evenly spaced depth views of cir3 before comparing predictions. One ambiguous view was excluded. The algorithm returned a line in {check['detected']} of {check['visible']} visible cases and in {check['false']} of {check['absent']} apparent absences. Mean absolute centre discrepancy was {check['mean_px']:.1f} px, with a maximum of {check['maximum_px']:.1f} px. These rough estimates lack independent expert verification.")
markers = [f"{name} had {r['marker_frames']} candidates and {r['persistent']} repeat hits"
           for name, r in real.items() if name.startswith('cirdefect')]
if markers:
    y = block(y, 'Marker review and limits', '. '.join(markers) + '. Counts are frames. Repeat hits require overlapping dark rectangles in consecutive RGB images. Shadows can trigger hits. No verified crack labels were available. Real crack accuracy, size and location remain unmeasured.')
y = paragraph(y, 'The replay and scoring scripts are tools/hero_replay.py and tools/score_hero.py. The reference points and results are in validation/cir3_reference.csv and results/hero_metrics.json.', 10.5)
finish(y)

bench = json.loads((out/'benchmark.json').read_text())
samples = bench['samples']
cpu, pss, rss = (bench[k] for k in bench['columns'][1:4])
page(6, 'CPU and memory use during a ROS 2 mission')
y = paragraph(91, f"One length-weld mission ran for {samples[-1][0]:.1f} s on an {bench['cpu_model']} laptop with {bench['logical_cpus']} logical CPUs. The inspector reported “{samples[-1][-1]}”. The benchmark sampled the running system about once per second from the request through completion.")
rows = [['Measurement', 'Mean', 'Sampled peak']]
for title, stat, unit in [('CPU, one logical core = 100%', cpu, '%'),
                          ('Proportional RAM (PSS)', pss, ' MiB'),
                          ('Summed resident RAM (RSS)', rss, ' MiB')]:
    rows.append([title, f"{stat['mean']:.1f}{unit}", f"{stat['peak']:.1f}{unit}"])
y = table(y, [258, 114, 139], rows)
fig, axes = plt.subplots(2, 1, sharex=True, figsize=(8, 3.4), layout='constrained')
t = [s[0] for s in samples]
for ax, index, ylabel, colour in zip(axes, (1, 2), ('CPU (%)', 'PSS (MiB)'), (ink, ink)):
    ax.plot(t, [s[index] for s in samples], color=colour, lw=1.6)
    ax.set_ylabel(ylabel)
    ax.set_ylim(bottom=0)
    ax.set_xlim(0, t[-1])
    ax.grid(alpha=.18)
    ax.spines[['right', 'top']].set_visible(False)
axes[1].set_xlabel('Elapsed time (s)')
chart = BytesIO()
fig.savefig(chart, format='png', dpi=160)
plt.close(fig)
pdf.drawImage(ImageReader(chart), left, 842-y-206, width, 206)
caption(y+222, 'Figure 4. Processor and memory use during the length weld inspection.')
y = block(y+254, 'Measurement scope', 'The sample includes ros2 launch, both state publishers, the simulator and the Qt inspector rendered offscreen. RViz was disabled. No other simulation or encoder ran concurrently during this measurement. PSS divides shared pages among processes. Summing RSS counts some pages more than once.')
y = block(y, 'Limitations', 'These figures describe one simulated mission. Startup, short spikes between samples, real sensor drivers and GPU use are outside this measurement. Before deploying on the 16 GB Jetson Orin NX, repeat the test with onboard drivers and check camera frame rate, control deadlines and memory over longer runs.')
y = paragraph(y, 'Reproduce with tools/benchmark.py in a dedicated ROS domain. The individual samples and process list are in results/benchmark.json.', 10.5)
finish(y)
pdf.save()
