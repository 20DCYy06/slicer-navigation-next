#!/usr/bin/env python3
"""Offline check of the sealed Zigong ROS1 bags. Never starts nodes or reindexes."""
import argparse
import bz2
import hashlib
import json
import os
from pathlib import Path
import sys


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as source:
        for block in iter(lambda: source.read(2**22), b''):
            h.update(block)
    return h.hexdigest()


def payload(path):
    import rosbag
    import lz4.frame
    from collections import Counter
    counts = Counter()
    decode = {'none': lambda x: x, 'bz2': bz2.decompress, 'lz4': lz4.frame.decompress}
    raw_bytes = 0
    with rosbag.Bag(str(path), 'r', skip_index=True) as bag, path.open('rb') as src:
        if not bag._chunks or len(bag._chunks) != len(bag._chunk_headers):
            raise ValueError('missing chunk index')
        for chunk in bag._chunks:
            h = bag._chunk_headers[chunk.pos]
            src.seek(h.data_pos)
            block = src.read(h.compressed_size)
            if len(block) != h.compressed_size or len(decode[h.compression](block)) != h.uncompressed_size:
                raise ValueError('chunk length mismatch at %d' % chunk.pos)
            raw_bytes += h.uncompressed_size
            for cid, n in chunk.connection_counts.items():
                counts[bag._connections[cid].topic] += n
        return dict(chunks=len(bag._chunks), unpacked=raw_bytes, messages_by_index=counts)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('field', type=Path, help='data/field-1219')
    ap.add_argument('out', type=Path, help='private report directory outside the field tree')
    ap.add_argument('--chunks', action='store_true', help='also use ROS Noetic rosbag and python3-lz4')
    ap.add_argument('--resume', action='store_true', help='same source only, skips already checked unchanged segments')
    args = ap.parse_args()
    q = args.field.resolve(strict=True)
    rows = (q/'records/after-battery-2.tsv').read_text().splitlines()
    metadata = {}
    for line in rows:
        name, size, mtime = line.split('\t')
        metadata[name] = int(size), int(mtime)
    if len(metadata) != len(rows) or len(rows) != 228 or set(metadata) != {
            p.relative_to(q).as_posix() for p in q.rglob('*.bag')} or any(q.rglob('*.bag.active')):
        raise ValueError('unexpected bag set or unfinished bag')
    args.out.mkdir(parents=True, mode=0o700, exist_ok=True)
    dest = args.out / ('chunks.jsonl' if args.chunks else 'hashes.jsonl')
    progress = {}
    if args.resume and dest.exists():
        for line in dest.read_bytes().splitlines():
            try:
                rec = json.loads(line)
                progress[rec['name']] = rec
            except (ValueError, KeyError):
                continue  # an interrupted append will be recomputed
    with dest.open('a' if args.resume else 'w') as log:
        if args.resume:
            log.write('\n')
        for i, (name, (size, mtime)) in enumerate(metadata.items(), 1):
            p = q/name
            st = p.stat()
            if p.is_symlink() or q not in p.resolve().parents or size != st.st_size:
                raise ValueError('bad file or size: ' + name)
            key = [st.st_dev, st.st_ino, size, st.st_mtime_ns, st.st_ctime_ns]
            if progress.get(name, {}).get('key') == key:
                continue
            try:
                record = dict(name=name, key=key, sha256=digest(p), original_mtime=(mtime == st.st_mtime_ns))
                if args.chunks:
                    record.update(payload(p))
            except Exception:
                print('failed at', name, file=sys.stderr)
                raise
            new = p.stat()
            if key != [new.st_dev, new.st_ino, new.st_size, new.st_mtime_ns, new.st_ctime_ns]:
                raise ValueError('changed during check: '+name)
            progress[name] = record
            log.write(json.dumps(record, sort_keys=True)+'\n')
            log.flush()
            os.fsync(log.fileno())
            if i % 20 == 0 or i == len(rows):
                print(i, len(rows), name, flush=True)
    data = ''.join(progress[n]['sha256']+'  '+n+'\n' for n in sorted(metadata))
    path = args.out/'bags.sha256'
    if path.exists() and data != path.read_text():
        raise ValueError('SHA256 mismatch with prior check. Previous list retained.')
    new = path.with_suffix('.partial')
    new.write_text(data)
    new.replace(path)
    print(len(metadata), 'bags', sum(s for s, _ in metadata.values()), 'bytes',
          sum(progress[n].get('chunks', 0) for n in metadata), 'chunks decompressed',
          sum(not progress[n]['original_mtime'] for n in metadata), 'changed timestamps')


if __name__ == '__main__':
    main()
