"""Private observation stream, also used for a single frozen frame on disk.

RUA1 + uint32 BE JSON length + JSON + three packed RGB8/depth float32 LE pairs.
'?' requests a frame. '!' precedes a bounded JSON robot request on the private socket.
"""

import json
import struct

import numpy as np

from .model import CAMS

HEADER = struct.Struct("!4sI")
MAX_JSON = 128 * 1024


def write_frame(stream, meta, arrays=None):
    raw = json.dumps(meta, allow_nan=False, separators=(",", ":")).encode()
    if len(raw) > MAX_JSON:
        raise ValueError("metadata too large")
    stream.write(HEADER.pack(b"RUA1", len(raw)))
    stream.write(raw)
    if arrays is not None:
        for cam in CAMS:
            rgb, depth = arrays[cam]
            stream.write(np.ascontiguousarray(rgb, dtype=np.uint8))
            stream.write(np.ascontiguousarray(depth, dtype="<f4"))
    stream.flush()


def _read(stream, n):
    raw = stream.read(n)
    if len(raw) != n:
        raise ValueError("truncated observation")
    return raw


def read_meta(stream):
    magic, size = HEADER.unpack(_read(stream, HEADER.size))
    if magic != b"RUA1" or not 0 < size <= MAX_JSON:
        raise ValueError("invalid observation header")
    return json.loads(_read(stream, size))


def read_frame(stream):
    meta = read_meta(stream)
    if "error" in meta:
        raise RuntimeError(meta["error"])
    if meta["mode"] not in ("ros", "demo", "simulation") or not meta["frame_id"]:
        raise ValueError("invalid observation metadata")
    arrays = {}
    for cam in CAMS:
        v = meta["cameras"][cam]
        w, h = v["width"], v["height"]
        if not all(type(n) is int and 0 < n <= 4096 for n in (w, h)):
            raise ValueError("invalid image dimensions")
        rgb = np.frombuffer(_read(stream, 3 * w * h), np.uint8).reshape(h, w, 3)
        depth = np.frombuffer(_read(stream, 4 * w * h), "<f4").reshape(h, w)
        arrays[cam] = rgb, depth
    return meta, arrays
