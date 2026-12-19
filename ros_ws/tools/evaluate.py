"""Evaluate three independent drives and one revisit. Run from ros_ws after sourcing."""

import json
import os
from pathlib import Path
import subprocess
from types import SimpleNamespace

import numpy as np

from inspection_simulation.experiment import drive
from inspection_simulation.motion import AXLE_RADIUS, RADIUS
from inspection_simulation.navigation import distance, LONG, PERIOD, RING
from inspection_simulation.survey import Survey

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from inspection_simulation.window import application, Console, G
from review_demo import review

root = Path(__file__).resolve().parents[1]
out = root/'results'
out.mkdir(exist_ok=True)
app = application()
video = subprocess.Popen([
    'ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
    '-s', '1160x780', '-r', '12', '-i', '-', '-vcodec', 'libx264', '-threads', '3',
    '-pix_fmt', 'yuv420p', '-crf', '19', '-movflags', '+faststart', str(out/'demo.mp4')],
    stdin=subprocess.PIPE)


def grab(repeat=1, save=None, panel=None):
    panel = ui if panel is None else panel
    panel.refresh()
    app.processEvents()
    pix = panel.grab()
    if save:
        pix.save(str(out/save))
    frame = pix.toImage().scaled(1160, 780).convertToFormat(G.QImage.Format_RGB888)
    video.stdin.write(frame.bits().asstring(frame.byteCount())*repeat)


def record(e, survey, driver, t):
    global ui
    if ui is None:
        node = SimpleNamespace(e=e, survey=survey, driver=driver, stop=lambda: None)
        ui = Console(node)
        ui.show()
    ui.note.setText(f'{label}   /   Simulation  {t:.1f} s   /   6× speed')
    grab(18 if t < .1 else 1)


def track_error(log, index):
    error = np.hypot(log[:, index]-log[:, 1],
                     2*AXLE_RADIUS*np.sin((log[:, index+1]/RADIUS-log[:, 2])/2))
    return [100*error.mean(), np.degrees(abs(log[:, index+2])).mean()]


def roll_error(log, index):
    diff = log[:, index+1]/RADIUS - log[:, 2]
    err = np.degrees(np.abs(np.arctan2(np.sin(diff), np.cos(diff))))
    return [float(err.mean()), float(err.max())]


summary = {}
all_records = []
for i, label in enumerate(['Point', LONG, RING, 'Revisit']):
    ui = None
    key = label.split()[0].lower()
    goal = (2.65, 3.12)
    if label == 'Revisit':
        goal = review(*length_run, lambda panel, count: grab(count, panel=panel))
    log, e, survey, driver, violations = drive(label, goal, seed=42+i, callback=record)
    assert driver.status in ['Weld complete', 'Arrived'], driver.status
    ui.note.setText(f'{label}   /   Simulation  {log[-1, 0]:.1f} s   /   6× speed')
    grab(24, key+'.png')
    if label in (LONG, RING):
        ui.pick(ui.list.item(ui.list.count()-1))
        ui.note.setText('Review example   /   Automatic trace • pending inspector decision')
        grab(36)
    if label == LONG:
        length_run = (e, survey, driver)
    ui.hide()
    np.savetxt(out/(key+'.csv'), log, fmt='%.7f', delimiter=',',
               header='seconds,true_depth,true_roll,fused_depth,fused_arc,fused_heading,'
                      'wheel_depth,wheel_arc,wheel_heading,seam_seen,tracking', comments='')
    if label == RING:
        np.save(out/'map.npy', e.points())
    for item in survey.records:
        if label in (LONG, RING):
            all_records.append(item)
    # End error from final sampled true pose and planned axle goal.
    hit = log[:, 10] > 0
    if hit.any() and label == LONG:
        lat = np.abs(np.arctan2(np.sin(log[hit, 2]), np.cos(log[hit, 2]))*RADIUS)*1000
        weld_offset_mm = [float(lat.mean()), float(lat.max())]
    elif hit.any() and label == RING:
        lat = np.abs(log[hit, 1]-3.39)*1000
        weld_offset_mm = [float(lat.mean()), float(lat.max())]
    else:
        weld_offset_mm = None
    sq = survey.covered[np.arange(-25, 25) % 754, 80:130]
    summary[label] = dict(wheel=track_error(log, 6), fused=track_error(log, 3),
                          wheel_roll_deg=roll_error(log, 6),
                          fused_roll_deg=roll_error(log, 3),
                          weld_offset_mm=weld_offset_mm,
                          goal_cm=100*distance((log[-1, 1], RADIUS*log[-1, 2]), driver.goal),
                          seen=100*log[hit, 9].mean() if hit.any() else None,
                          duration=log[-1, 0], steering_violations=violations,
                          opening_clearance=min(distance((x, a*RADIUS), (2, PERIOD/4))
                                                for x, a in log[:, 1:3]),
                          square=100*sq.mean(), wall=100*survey.covered.mean())
    print(summary[label], flush=True)
video.stdin.close()
assert video.wait() == 0

# Only the scorer opens the ground-truth file. One-to-one matches within 30 mm.
truth = json.loads((root.parent/'crack_ground_truth.json').read_text())['cracks']
unique = []
for item in sorted(all_records, key=lambda r: -r['quality']):
    if all(np.linalg.norm(np.subtract(item['xyz'], p['xyz'])) > .05 for p in unique):
        unique.append(item)
pairs = []
remaining = list(truth)
for r in unique:
    if remaining:
        errors = [1000*np.linalg.norm(np.subtract(r['xyz'], t['position_xyz_m']))
                  for t in remaining]
        if min(errors) <= 30:
            t = remaining.pop(int(np.argmin(errors)))
            pairs.append([t['id'], min(errors), abs(t['length_mm']-r['length_mm'])])
summary['detection'] = dict(total=len(truth), found=len(unique), matches=pairs,
                            missed=[t['id'] for t in remaining],
                            position_mm=np.mean([p[1] for p in pairs]),
                            length_mm=np.mean([p[2] for p in pairs]))
(out/'metrics.json').write_text(json.dumps(summary, indent=2))
(out/'detections.json').write_text(json.dumps(unique, indent=2))
print(summary['detection'])
