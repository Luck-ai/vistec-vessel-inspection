"""Camera footprint, review records and export. No ground-truth input."""

import csv
from datetime import datetime, timezone
import json
from pathlib import Path

import cv2
import numpy as np

from .navigation import distance, PERIOD
from .vision import measure, traces, welds


class Survey:

    def __init__(self, directory=None):
        self.folder = Path(directory) if directory else None
        self.records = []
        self.images = {}
        self.covered = np.zeros((754, 600), dtype=bool)
        self.frame = None
        self.offsets = {}
        if self.folder:
            self.folder.mkdir(parents=True, exist_ok=True)
            if (self.folder/'review.json').exists():
                self.records = json.loads((self.folder/'review.json').read_text())

    def observe(self, rgb, depth, pos, stamp, detect=True):
        self.frame = (rgb, depth, pos, stamp)
        self.offsets = welds(depth)
        # Rasterize a conservative 8 x 10 cm footprint at 1 cm resolution.
        x = round((pos[0]+.21)*100)
        y = round(pos[1]*754/PERIOD)
        self.covered[np.arange(y-5, y+5) % 754, max(x-4, 0):min(x+4, 600)] = True
        if detect:
            for line, whole in traces(rgb):
                try:
                    item = measure(line, depth, pos)
                except ValueError:
                    continue
                if any(r['status'] == 'rejected' and distance(
                        (r['x'], r['u']), (item['x'], item['u'])) < .015 for r in self.records):
                    continue
                old = next((r for r in self.records if r['status'] != 'rejected' and distance(
                    (r['x'], r['u']), (item['x'], item['u'])) < .05), None)
                quality = item['length_mm'] + (100 if whole else 0)
                if old and (old['status'] != 'pending' or old['quality'] >= quality):
                    continue
                self.store(item, self.frame, 'pending', old, quality)

    def store(self, item, frame, status, old=None, quality=0):
        rgb, depth, pos, stamp = frame
        if old is None:
            old = {'id': len(self.records)+1}
            self.records.append(old)
        key = old['id']
        name = f'crack_{key:03d}'
        old.update(item, image=name+'.png', time=float(stamp), status=status,
                   quality=float(quality), view=list(pos))
        self.images[key] = frame
        if self.folder:
            cv2.imwrite(str(self.folder/old['image']), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            np.save(self.folder/(name+'.npy'), depth)
        self.save()
        return key

    def get_frame(self, item):
        if item['id'] not in self.images:
            image = self.folder/item['image']
            rgb = cv2.cvtColor(cv2.imread(str(image)), cv2.COLOR_BGR2RGB)
            self.images[item['id']] = (rgb, np.load(image.with_suffix('.npy')),
                                       item['view'], item['time'])
        return self.images[item['id']]

    def review(self, item, status):
        item['status'] = status
        item['reviewed_utc'] = datetime.now(timezone.utc).isoformat()
        self.save()

    def save(self):
        if self.folder:
            tmp = self.folder/'review.tmp'
            tmp.write_text(json.dumps(self.records, indent=2))
            tmp.replace(self.folder/'review.json')

    def export(self):
        dest = self.folder/'confirmed.csv'
        with dest.open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['id', 'x_m', 'y_m', 'z_m', 'length_mm', 'image',
                             'capture_seconds', 'status', 'reviewed_utc'])
            for r in self.records:
                if r['status'] in ('accepted', 'corrected', 'added'):
                    writer.writerow([r['id'], *r['xyz'], r['length_mm'], r['image'],
                                     r['time'], r['status'], r.get('reviewed_utc', '')])
        return dest
