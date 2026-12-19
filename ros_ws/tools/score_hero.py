"""Summarize full-stride replays and compare against the small visual spot check."""

import csv
import json
from pathlib import Path
from statistics import mean

root = Path(__file__).resolve().parents[1]
stats = {}
for key in ['cir1', 'cir2', 'cir3', 'cirdefect1', 'cirdefect2']:
    folder = next((root/'hero-output').glob(f'livox_record_{key}1970*'), None)
    if folder is None or not (folder/'summary.json').exists():
        continue
    meta = json.loads((folder/'summary.json').read_text())
    if meta['sampled'] != meta['total']:
        raise ValueError('Replay with --stride 1 before scoring')
    stats[key] = {k: meta.get(k) for k in ['total', 'fitted', 'vertical', 'old_vertical',
                                             'marker_frames', 'persistent', 'paired']}
    if meta.get('missing_bytes'):
        stats[key]['missing_bytes'] = meta['missing_bytes']
    if key != 'cir3':
        continue
    with (folder/'welds.csv').open() as f:
        rows = {r['frame']: r for r in csv.DictReader(f)}
    errors = []
    visible, absent, false, skipped = 0, 0, 0, 0
    with (root/'validation/cir3_reference.csv').open() as f:
        for reference in csv.DictReader(f):
            label = reference['centre_px']
            row = rows[reference['frame']]
            if label == 'uncertain':
                skipped += 1
            elif label == 'absent':
                absent += 1
                false += bool(row['axis'])
            else:
                visible += 1
                if row['axis'] == 'vertical':
                    errors.append(abs(float(label)-float(row['centre_px'])))
    stats['spot_check'] = dict(visible=visible, detected=len(errors), absent=absent,
                               false=false, excluded=skipped, mean_px=mean(errors),
                               maximum_px=max(errors))
print(json.dumps(stats, indent=2))
(root/'results/hero_metrics.json').write_text(json.dumps(stats, indent=2)+'\n')
