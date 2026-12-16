#!/usr/bin/env python3
"""Download only the KITTI odometry frames you need, straight from KITTI's server.

The grayscale archive is 22 GB; the labs read 1 200 frames of sequence 00 (about 600 MB). The
server accepts HTTP range requests, so this reads the archive's table of contents and fetches
just the requested files, laid out as if you had unzipped the whole archive:

    <out>/data_odometry_gray/dataset/sequences/00/image_0/000000.png ...
    <out>/data_odometry_poses/dataset/poses/00.txt

    python3 course/tools/fetch_kitti.py                       # what the labs need
    python3 course/tools/fetch_kitti.py --seq 08 --frames 0-4070 --out /data/KITTI

The KITTI data is licensed CC BY-NC-SA 3.0 (https://www.cvlibs.net/datasets/kitti/): by
downloading it you accept its terms. Standard library only. Files already present are skipped.
"""
import argparse
import io
import struct
import sys
import time
import urllib.request
import zipfile
import zlib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

SERVER = "https://s3.eu-central-1.amazonaws.com/avg-kitti/"
REPO = Path(__file__).resolve().parents[2]


def get(url, start, end):
    """Bytes start..end-1 of url, with retries."""
    request = urllib.request.Request(url, headers={"Range": f"bytes={start}-{end - 1}"})
    for attempt in range(5):
        try:
            with urllib.request.urlopen(request, timeout=60) as response:
                if response.status != 206:
                    raise IOError(f"{url}: no range support (HTTP {response.status})")
                return response.read()
        except (OSError, IOError):
            if attempt == 4:
                raise
            time.sleep(2 ** attempt)


class RemoteFile(io.RawIOBase):
    """Just enough of a seekable file over HTTP ranges for zipfile to read the directory."""

    def __init__(self, url):
        self.url, self.pos = url, 0
        with urllib.request.urlopen(urllib.request.Request(url, method="HEAD"), timeout=60) as r:
            self.size = int(r.headers["Content-Length"])

    def seekable(self):
        return True

    def readable(self):
        return True

    def seek(self, offset, whence=0):
        self.pos = {0: 0, 1: self.pos, 2: self.size}[whence] + offset
        return self.pos

    def tell(self):
        return self.pos

    def readinto(self, buffer):
        end = min(self.pos + len(buffer), self.size)
        if end <= self.pos:
            return 0
        data = get(self.url, self.pos, end)
        buffer[: len(data)] = data
        self.pos += len(data)
        return len(data)


def extract(url, info, target):
    """Fetch one member: its local header, then its data, in one request."""
    if target.exists() and target.stat().st_size == info.file_size:
        return 0
    slack = 30 + len(info.filename.encode()) + 1024  # local header; its extra field may differ
    blob = get(url, info.header_offset, info.header_offset + slack + info.compress_size)
    name_len, extra_len = struct.unpack("<HH", blob[26:30])
    data = blob[30 + name_len + extra_len:][: info.compress_size]
    if info.compress_type == zipfile.ZIP_DEFLATED:
        data = zlib.decompress(data, -15)
    elif info.compress_type != zipfile.ZIP_STORED:
        raise IOError(f"{info.filename}: unsupported compression {info.compress_type}")
    if zlib.crc32(data) != info.CRC:
        raise IOError(f"{info.filename}: CRC mismatch")
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(data)
    return len(data)


def fetch(archive, wanted, out, workers):
    url = SERVER + archive + ".zip"
    print(f"reading the table of contents of {archive}.zip ...", flush=True)
    members = {i.filename: i for i in zipfile.ZipFile(io.BufferedReader(RemoteFile(url), 1 << 20)).infolist()}
    missing = [name for name in wanted if name not in members]
    if missing:
        sys.exit(f"not in {archive}.zip: {missing[:3]}{' ...' if len(missing) > 3 else ''}")
    root = out / archive
    done = 0
    with ThreadPoolExecutor(workers) as pool:
        for n, size in enumerate(pool.map(lambda name: extract(url, members[name], root / name), wanted), 1):
            done += size
            if n % 200 == 0 or n == len(wanted):
                print(f"  {n}/{len(wanted)} files, {done / 1e6:.0f} MB downloaded", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--seq", default="00", help="sequence (default 00)")
    parser.add_argument("--frames", default="0-1199", help="first-last frame (default 0-1199, the labs)")
    parser.add_argument("--out", type=Path, default=REPO / "doc" / "data" / "KITTI",
                        help="KITTI folder (default doc/data/KITTI, where the labs look)")
    parser.add_argument("--workers", type=int, default=16, help="parallel downloads")
    args = parser.parse_args()
    first, last = map(int, args.frames.split("-"))

    sequence = f"dataset/sequences/{args.seq}/"
    images = [f"{sequence}image_{cam}/{i:06d}.png" for i in range(first, last + 1) for cam in (0, 1)]
    fetch("data_odometry_gray", [sequence + "calib.txt", sequence + "times.txt"] + images, args.out, args.workers)
    if int(args.seq) <= 10:  # ground truth exists for 00-10 only
        fetch("data_odometry_poses", [f"dataset/poses/{args.seq}.txt"], args.out, 1)
    print(f"done: {args.out}")


if __name__ == "__main__":
    main()
