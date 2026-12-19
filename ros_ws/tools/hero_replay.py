"""Replay a local HERO bag offline. Optional ROS output is visualization-only."""

import argparse
import csv
import json
from pathlib import Path
import subprocess
import time

import cv2
import numpy as np

from hero_bag import database, decode, index, members, payload, prefix_index
from inspection_simulation.ridge import detect, marker, repeated
from inspection_simulation.vision import old_welds, LONG


def overlay(rgb, depth, ridge, label, box=None):
    # Display the line on depth only. RGB registration is deliberately not assumed.
    good = (depth > 0) & np.isfinite(depth)
    mid = np.median(depth[good]) if good.any() else 1.
    shade = np.clip((depth.astype(float)/mid-.84)*800, 0, 255)
    panel = cv2.applyColorMap(np.nan_to_num(shade).astype('uint8'), cv2.COLORMAP_VIRIDIS)
    panel[~good] = 0
    h, w = depth.shape
    if ridge:
        vertical = ridge.axis == 'vertical'
        length = h if vertical else w
        def point(f):
            t = (length-1)*f
            p = (round(ridge.centre+ridge.slope*(t-(length-1)/2)), round(t))
            return p if vertical else p[::-1]
        cv2.line(panel, point(.12), point(.78), (80, 60, 255), 3, cv2.LINE_AA)
        cv2.circle(panel, point(.5), 6, (255, 255, 255), -1)
    pair = np.hstack([rgb[:, :, ::-1], panel])
    if box:
        x, y, width, height = box
        cv2.rectangle(pair, (x, y), (x+width, y+height), (70, 225, 255), 3)
        cv2.putText(pair, 'Marker candidate', (x, max(y-6, 24)), 0, .65,
                    (70, 225, 255), 2, cv2.LINE_AA)
    pair = cv2.copyMakeBorder(pair, 42, 0, 0, 0, cv2.BORDER_CONSTANT, value=(42, 31, 21))
    cv2.putText(pair, label, (12, 29), 0, .65, (255, 255, 255), 1, cv2.LINE_AA)
    status = f'{ridge.axis}  |  support {ridge.support:.0%}' if ridge else 'no reliable line'
    cv2.putText(pair, 'Depth  /  '+status, (w+12, 29), 0, .65, (255, 255, 255), 1, cv2.LINE_AA)
    return pair


def baseline(raw):
    # Approximate old pipeline at its expected resolution. 0.1 mm/count is a hypothesis.
    depth = cv2.resize(raw, (320, 240), interpolation=cv2.INTER_NEAREST).astype('f')*.0001
    depth[depth == 0] = np.nan
    offset = old_welds(depth).get(LONG)
    return None if offset is None else 2*(159.5-offset*200/.071)+.5


def replay(member, args, node=None):
    name = Path(member[1]).stem
    result = args.output/name
    result.mkdir(exist_ok=True, parents=True)
    with database(*member) as db:
        path, _, offset, size = member
        missing = max(0, offset+size-path.stat().st_size)
        if missing:
            print(f'Partial recording, missing {missing} database bytes', flush=True)
        colors, depths, k = prefix_index(db) if missing else index(db)
        previous = None
        last_target = -100
        last_box = None
        last_index = -10
        video = None
        target_count = 0
        rows = []
        samples = set(np.linspace(0, len(depths)-1, 9, dtype=int))
        ids = sorted(samples | set(range(0, len(depths), args.stride)))
        print(name, len(depths), 'depth frames, sampling', len(ids), flush=True)
        for i in ids:
            stamp, z, fmt = decode(payload(db, depths[i][0]))
            if fmt != '16UC1':
                raise ValueError('Expected HERO 16UC1 depth')
            if node is not None and previous is not None:
                time.sleep(min(.5, max(0, (stamp-previous)/1e9/args.speed)))
            previous = stamp
            r = detect(z)
            old = baseline(z)
            row = dict(frame=int(i), stamp_ns=int(stamp), axis=r.axis if r else '',
                       centre_px=r.centre if r else None, slope=r.slope if r else None,
                       support=r.support if r else 0, scatter_px=r.scatter if r else None,
                       old_vertical_px=old, valid_fraction=float((z > 0).mean()))
            row.update(marker_box='', persistent=False, rgb_matched=False)
            rows.append(row)
            if i in samples or node or args.markers or args.video:
                # Match using native camera header stamps, not database arrival order.
                rgb = None
                for j in (i, i-1, i+1, i-2, i+2):
                    if 0 <= j < len(colors):
                        ts, candidate, _ = decode(payload(db, colors[j][0]))
                        if ts == stamp:
                            rgb = candidate
                            break
                if rgb is None:
                    continue
                box = marker(rgb) if args.markers else None
                row.update(marker_box=str(box) if box else '', rgb_matched=True)
                if box:
                    target_count += 1
                row['persistent'] = bool(i == last_index+1 and repeated(last_box, box))
                last_box, last_index = box, i
                save_target = row['persistent'] and i-last_target > 30
                if not (save_target or i in samples or node or args.video):
                    continue
                label = name.removeprefix('livox_record_').split('1970')[0]
                show = box if row['persistent'] else None
                view = overlay(rgb, z, r, f'{label}   /   frame {i}   /   RGB', show)
                if args.video:
                    if video is None:
                        video = subprocess.Popen([
                            'ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo',
                            '-pix_fmt', 'bgr24', '-s', f'{view.shape[1]}x{view.shape[0]}',
                            '-r', '24', '-i', '-', '-pix_fmt', 'yuv420p', '-vcodec', 'libx264',
                            '-threads', '3', '-preset', 'veryfast', '-crf', '20',
                            str(result/'preview.mp4')], stdin=subprocess.PIPE)
                    video.stdin.write(view.tobytes())
                if save_target:
                    last_target = i
                    cv2.imwrite(str(result/f'target_{i:04d}.jpg'), view)
                if i in samples:
                    cv2.imwrite(str(result/f'frame_{i:04d}.jpg'), view)
                if node:
                    node(view, row)
        if video:
            video.stdin.close()
            if video.wait():
                raise RuntimeError('FFmpeg failed')
        with (result/'welds.csv').open('w', newline='') as file:
            table = csv.DictWriter(file, fieldnames=list(rows[0]))
            table.writeheader()
            table.writerows(rows)
        summary = dict(recording=name, missing_bytes=missing,
                       marker_frames=target_count if args.markers else None,
                       persistent=sum(r["persistent"] for r in rows),
                       paired=sum(r["rgb_matched"] for r in rows), total=len(depths), sampled=len(rows),
                       fitted=sum(bool(r['axis']) for r in rows),
                       vertical=sum(r['axis'] == 'vertical' for r in rows),
                       old_vertical=sum(r['old_vertical_px'] is not None for r in rows),
                       depth_intrinsics=k.k.tolist(), resolution=[k.width, k.height])
        (result/'summary.json').write_text(json.dumps(summary, indent=2))
        print(summary, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', type=Path, help='SQLite file, bag directory or HERO ZIP/.part')
    parser.add_argument('--output', type=Path, default=Path('hero-output'))
    parser.add_argument('--stride', type=int, default=10)
    parser.add_argument('--recover-prefix', action='store_true',
                        help='Include readable camera data from the final truncated ZIP member')
    parser.add_argument('--video', action='store_true', help='Save 24 fps review video')
    parser.add_argument('--markers', action='store_true', help='Screen RGB for dark tape targets')
    parser.add_argument('--only', default='', help='Filter by a substring such as cir2')
    parser.add_argument('--ros', action='store_true', help='Publish review images and line data')
    parser.add_argument('--speed', type=float, default=1)
    args = parser.parse_args()
    if args.stride < 1 or args.speed <= 0:
        parser.error('stride and speed must be positive')
    if args.markers and args.stride != 1:
        parser.error('Use --stride 1 with --markers to check consecutive frames')
    cv2.setNumThreads(1)
    sources = [m for m in members(args.path, args.recover_prefix) if args.only in m[1]]
    if not sources:
        parser.error('No complete matching recording yet')
    publish = None
    if args.ros:
        import rclpy
        from sensor_msgs.msg import Image
        from std_msgs.msg import String
        rclpy.init()
        node = rclpy.create_node('hero_review')
        images = node.create_publisher(Image, '/hero/preview', 2)
        lines = node.create_publisher(String, '/hero/weld', 2)

        def publish(view, row):
            msg = Image(height=view.shape[0], width=view.shape[1], encoding='bgr8',
                        step=view.strides[0])
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.data = view.tobytes()
            images.publish(msg)
            lines.publish(String(data=json.dumps(row)))
    try:
        for member in sources:
            replay(member, args, publish)
    finally:
        if args.ros:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
