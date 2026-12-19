"""Read-only ROS 2 SQLite access for individual bags and stored ZIP64 members."""

from contextlib import contextmanager
import os
from pathlib import Path
import sqlite3
import struct
import zipfile

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image


def members(path, recover_prefix=False):
    """Skip incomplete members unless explicitly recovering a truncated stored DB."""
    if path.is_dir():
        for file in sorted(path.rglob('*.db3')):
            yield from members(file)
        return
    if path.suffix == '.db3':
        yield path, path.name, 0, path.stat().st_size
        return
    with path.open('rb') as f:
        end = os.fstat(f.fileno()).st_size
        while f.tell()+30 <= end:
            header = f.read(30)
            if header[:4] != b'PK\x03\x04':
                return
            _, _, flags, method, _, _, crc, size, raw, n, e = struct.unpack('<4s5H3I2H', header)
            name, extra = f.read(n).decode(), f.read(e)
            wide = size == 0xffffffff
            if wide:
                if len(extra) < 20 or extra[:2] != b'\x01\x00':
                    return
                raw, size = struct.unpack_from('<QQ', extra, 4)
            pos = f.tell()
            if flags & 1 or (flags & 8 and not size):
                raise ValueError('Unknown member size or encryption. Supply an extracted bag.')
            if pos+size > end:
                if (recover_prefix and name.endswith('.db3') and method == zipfile.ZIP_STORED
                        and raw == size and end-pos >= 4096):
                    yield path, Path(name).name, pos, size
                return
            f.seek(pos+size)
            if flags & 8:
                if f.read(4) != b'PK\x07\x08':
                    return
                desc = f.read(20 if wide else 12)
                if len(desc) < (20 if wide else 12):
                    return
                _, stored, original = struct.unpack('<IQQ' if wide else '<III', desc)
                if (stored, original) != (size, raw):
                    return
            if name.endswith('.db3'):
                if method != zipfile.ZIP_STORED or raw != size:
                    raise ValueError('Compressed member. Supply an extracted bag.')
                yield path, Path(name).name, pos, size


@contextmanager
def database(path, name, offset, size):
    if not offset:
        db = sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1', uri=True)
    else:
        import apsw

        available = path.stat().st_size-offset

        class Slice(apsw.VFSFile):
            def xRead(self, amount, at):
                if at+amount > available and available < size:
                    raise EOFError('Read beyond downloaded database prefix')
                return super().xRead(max(0, min(size-at, amount)), offset+at)

            def xFileSize(self):
                return size

        class Archive(apsw.VFS):
            def xOpen(self, filename, flags):
                return Slice('', filename, flags)

        vfs = Archive('hero_read_only', '')
        db = apsw.Connection(path.resolve().as_uri()+'?immutable=1',
                             flags=apsw.SQLITE_OPEN_READONLY | apsw.SQLITE_OPEN_URI,
                             vfs='hero_read_only')
    try:
        db.execute('pragma query_only=ON')
        db.execute('pragma trusted_schema=OFF')
        yield db
    finally:
        db.close()
        if offset:
            vfs.unregister()


def decode(blob):
    msg = deserialize_message(blob, Image)
    dtype, channels = {'16UC1': ('u2', 1), '32FC1': ('f4', 1),
                       'bgr8': ('u1', 3), 'rgb8': ('u1', 3)}[msg.encoding]
    dt = np.dtype(('>' if msg.is_bigendian else '<')+dtype)
    data = np.frombuffer(msg.data, dt).reshape(msg.height, msg.step//dt.itemsize)
    data = data[:, :msg.width*channels]
    if channels == 3:
        data = data.reshape(msg.height, msg.width, 3)
        if msg.encoding == 'bgr8':
            data = data[:, :, ::-1]
    stamp = msg.header.stamp
    return stamp.sec*10**9+stamp.nanosec, np.ascontiguousarray(data), msg.encoding


def index(db):
    topics = {n: i for i, n in db.execute('select id,name from topics')}
    def rows(key):
        return list(db.execute('select id,timestamp from messages where topic_id=? '
                               'order by timestamp', (topics['/camera/'+key],)))
    info = deserialize_message(payload(db, rows('depth/camera_info')[0][0]), CameraInfo)
    return rows('color/image_raw'), rows('depth/image_raw'), info


def payload(db, i):
    return db.execute('select data from messages where id=?', (i,)).fetchone()[0]


def prefix_index(db):
    """Scan in insertion order. Force SQLite to read every camera blob before accepting it."""
    topics = {n: i for i, n in db.execute('select id,name from topics')}
    color = topics['/camera/color/image_raw']
    depth = topics['/camera/depth/image_raw']
    calibration = topics['/camera/depth/camera_info']
    frames = {color: [], depth: []}
    info = None
    try:
        for i, topic, stamp, data in db.execute(
                'select id,topic_id,timestamp,data from messages where topic_id in (?,?,?) '
                'order by id', (color, depth, calibration)):
            if topic == calibration:
                if info is None:
                    info = deserialize_message(data, CameraInfo)
            else:
                frames[topic].append((i, stamp))
    except EOFError:
        pass
    if info is None or not all(frames.values()):
        raise ValueError('No usable camera streams in available prefix')
    for stream in frames.values():
        stream.sort(key=lambda row: row[1])
    return frames[color], frames[depth], info
