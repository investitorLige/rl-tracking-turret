#!/usr/bin/env python3
"""Prototype video+boxes receiver; reuses existing TLS/JVA1 authentication."""
import collections
import io
import json
import math
from pathlib import Path
import sys
import struct

# In-repo dependency; on the VPS put legacy/tools/stream_receiver.py beside us.
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "legacy/tools"))
import stream_receiver as base
from PIL import Image, ImageDraw

DETECTIONS = 4


def read_record(sock):
    raw = base.recv_exact(sock, base.HEADER.size, allow_eof=True)
    if raw is None:
        return None
    magic, kind, flags, size, seq, timestamp, length, digest, offset = base.HEADER.unpack(raw)
    if magic != b"JVS1" or size != 32 or kind not in (base.HELLO, base.VIDEO, DETECTIONS):
        raise ValueError("invalid preview record")
    if not 0 < length <= base.MAX_FRAGMENT:
        raise ValueError("invalid preview payload length")
    if kind != base.VIDEO and (flags or offset):
        raise ValueError("unexpected flags/offset")
    if kind == base.VIDEO and flags & ~(base.START | base.END):
        raise ValueError("unexpected JPEG flags")
    payload = base.recv_exact(sock, length)
    if base.checksum(payload) != digest:
        raise ValueError("preview checksum mismatch")
    return kind, flags, seq, timestamp, offset, payload


def validate_boxes(payload):
    data = json.loads(payload)
    if not isinstance(data, dict) or set(data) != {"boxes"}:
        raise ValueError("invalid detections object")
    boxes = data["boxes"]
    if not isinstance(boxes, list) or len(boxes) > 10:
        raise ValueError("too many boxes")
    for item in boxes:
        if not isinstance(item, dict) or set(item) != {"score", "box"}:
            raise ValueError("invalid box object")
        score, box = item["score"], item["box"]
        if type(score) not in (float, int) or not math.isfinite(score) or not 0 <= score <= 1:
            raise ValueError("invalid confidence")
        if not isinstance(box, list) or len(box) != 4 or any(type(n) is not int or not 0 <= n < 240 for n in box):
            raise ValueError("invalid box coordinates")
        if box[0] > box[2] or box[1] > box[3]:
            raise ValueError("inverted box")
    return boxes


class Session:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.events = (self.directory / "events.jsonl").open("w")
        self.hello = False
        self.pending = None
        self.video = None
        self.last_sequence = -1
        self.last_timestamp = -1
        self.frames = 0
        self.retained = collections.deque()

    def accept(self, record):
        kind, flags, seq, timestamp, offset, payload = record
        if kind == base.HELLO:
            hello = json.loads(payload)
            expected = dict(video="jpeg", width=240, height=240, audio=None,
                            detections="boxes-v2-ack", max_jpeg_bytes=49152, clock="boot_microseconds")
            if self.hello or hello != expected:
                raise ValueError("unsupported preview configuration")
            self.hello = True
            return
        if not self.hello:
            raise ValueError("hello must be first")
        if kind == DETECTIONS:
            if self.pending is not None or self.video is not None or seq <= self.last_sequence or timestamp < self.last_timestamp:
                raise ValueError("out-of-order detections")
            self.pending = (seq, timestamp, validate_boxes(payload))
            return
        if kind != base.VIDEO or self.pending is None or (seq, timestamp) != self.pending[:2]:
            raise ValueError("JPEG/detections frame identity mismatch")
        if flags & base.START:
            if self.video is not None or offset != 0:
                raise ValueError("invalid JPEG start")
            self.video = bytearray()
        if self.video is None or offset != len(self.video):
            raise ValueError("invalid JPEG fragment order")
        if len(self.video) + len(payload) > base.MAX_JPEG:
            raise ValueError("JPEG exceeds limit")
        self.video.extend(payload)
        if not flags & base.END:
            return
        jpeg = bytes(self.video)
        base.jpeg_dimensions(jpeg)
        with Image.open(io.BytesIO(jpeg)) as image:
            image.load()
            if image.size != (240, 240) or image.format != "JPEG":
                raise ValueError("unexpected decoded frame")
            annotated = image.convert("RGB")
        draw = ImageDraw.Draw(annotated)
        for item in self.pending[2]:
            x1, y1, x2, y2 = item["box"]
            draw.rectangle((x1, y1, x2, y2), outline="lime", width=2)
            draw.text((x1, max(0, y1 - 12)), f'person {item["score"]:.2f}', fill="lime", stroke_width=1, stroke_fill="black")
        name = f"frame-{seq:010d}-{timestamp}"
        (self.directory / f"{name}.jpg").write_bytes(jpeg)
        annotated.save(self.directory / f"{name}-annotated.jpg", quality=90)
        metadata = dict(frame_id=seq, timestamp_us=timestamp, boxes=self.pending[2],
                        raw=f"{name}.jpg", annotated=f"{name}-annotated.jpg")
        (self.directory / f"{name}.json").write_text(json.dumps(metadata) + "\n")
        self.events.write(json.dumps(metadata) + "\n")
        self.events.flush()
        self.retained.append(name)
        # Bound image storage per session to the latest five minutes at 1 Hz.
        if len(self.retained) > 300:
            old = self.retained.popleft()
            for suffix in (".jpg", "-annotated.jpg", ".json"):
                (self.directory / (old + suffix)).unlink()
        self.last_sequence, self.last_timestamp = seq, timestamp
        self.frames += 1
        self.pending = self.video = None
        print(f"Preview frame={seq} boxes={len(metadata['boxes'])} -> {name}-annotated.jpg", flush=True)
        return seq, timestamp

    def close(self):
        self.events.close()


def receive_connection(sock, directory, api_key):
    base.authenticate(sock, api_key)
    session = Session(directory)
    try:
        while (record := read_record(sock)) is not None:
            saved = session.accept(record)
            if saved is not None:
                # Confirm only after raw JPEG, annotation and metadata are saved.
                sock.sendall(struct.pack("!4sIQ", b"JPA1", *saved))
    finally:
        session.close()
    return session.frames


if __name__ == "__main__":
    base.receive_connection = receive_connection
    base.main()
