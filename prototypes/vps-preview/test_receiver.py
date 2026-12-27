import io
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from PIL import Image
import receiver as preview

base = preview.base
KEY, CLIENT, SERVER = bytes([1])*32, bytes([2])*32, bytes([3])*32
HELLO = json.dumps(dict(video="jpeg", width=240, height=240, audio=None,
                       detections="boxes-v2-ack", max_jpeg_bytes=49152, clock="boot_microseconds")).encode()


class FragmentedSocket:
    def __init__(self, data):
        self.data = io.BytesIO(data)
        self.sent = bytearray()

    def recv(self, size):
        return self.data.read(min(size, 3))

    def sendall(self, data):
        self.sent.extend(data)

    def settimeout(self, value):
        pass


def jpeg():
    data = io.BytesIO()
    Image.new("RGB", (240, 240), "black").save(data, format="JPEG")
    return data.getvalue()


def frame(seq=42, timestamp=1000, boxes=None):
    if boxes is None:
        boxes = [dict(score=0.85, box=[30, 40, 140, 210])]
    raw = jpeg()
    return (base.encode(preview.DETECTIONS, 0, seq, timestamp, 0, json.dumps(dict(boxes=boxes)).encode()) +
            base.encode(base.VIDEO, base.START, seq, timestamp, 0, raw[:700]) +
            base.encode(base.VIDEO, base.END, seq, timestamp, 700, raw[700:]))


class ReceiverTest(unittest.TestCase):
    def test_authenticated_fragmented_roundtrip_and_annotation(self):
        request = b"JVA1" + CLIENT + base.auth_proof(KEY, b"JVS1/client", CLIENT, SERVER)
        sock = FragmentedSocket(request + base.encode(base.HELLO, 0, 0, 0, 0, HELLO) + frame() +
                                frame(43, 2000, []))
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(base.secrets, "token_bytes", return_value=SERVER):
                self.assertEqual(preview.receive_connection(sock, directory, KEY), 2)
            path = Path(directory)
            metadata = json.loads((path / "frame-0000000042-1000.json").read_text())
            self.assertEqual(metadata["boxes"][0]["box"], [30, 40, 140, 210])
            self.assertEqual((path / metadata["raw"]).read_bytes(), jpeg())
            with Image.open(path / metadata["annotated"]) as image:
                red, green, blue = image.getpixel((30, 100))
                self.assertGreater(green, max(red, blue) + 40)
            self.assertEqual(len(list(path.glob("*-annotated.jpg"))), 2)
        self.assertEqual(sock.sent, SERVER + base.auth_proof(KEY, b"JVS1/server", CLIENT, SERVER) +
                         base.auth_proof(KEY, b"JVS1/accept", CLIENT, SERVER) +
                         preview.struct.pack("!4sIQ", b"JPA1", 42, 1000) +
                         preview.struct.pack("!4sIQ", b"JPA1", 43, 2000))

    def test_firmware_header_matches_python_wire_format(self):
        source = r'''#include "wire.hpp"
#include <cstdio>
int main() {
    const auto *payload = reinterpret_cast<const uint8_t *>("hello");
    for (uint8_t kind : {uint8_t(3), uint8_t(4)}) {
        auto h = preview::wire::header(kind, kind == 3 ? 3 : 0,
            0x01020304, 0x0102030405060708ULL, kind == 3 ? 9 : 0, payload, 5);
        fwrite(h.data(), 1, h.size(), stdout);
    }
}'''
        with tempfile.TemporaryDirectory() as directory:
            src = Path(directory) / "wire.cpp"
            exe = Path(directory) / "wire"
            src.write_text(source)
            subprocess.run(["g++", "-std=c++17", "-Wall", "-Werror", "-I", str(Path(__file__).parent),
                            str(src), "-o", str(exe)], check=True, capture_output=True)
            actual = subprocess.check_output([str(exe)])
        expected = b"".join(base.encode(kind, 3 if kind == 3 else 0, 0x01020304,
                                      0x0102030405060708, 9 if kind == 3 else 0, b"hello")[:32]
                            for kind in (3, 4))
        self.assertEqual(actual, expected)

    def test_tls_retry_partial_io_and_deadline(self):
        source = r'''#include "tls_io.hpp"
#include <cassert>
int main() {
    uint8_t bytes[5] = {};
    int calls = 0;
    int64_t now = 0;
    int replies[] = {-2, 2, -3, 3};
    auto operation = [&](uint8_t *p, size_t remaining) {
        const int n = replies[calls++];
        if (n == 3) { assert(p == bytes + 2); assert(remaining == 3); }
        return n;
    };
    auto clock = [&] { return now; };
    auto wait = [&] { now += 10; };
    auto result = preview::io::transfer(bytes, 5, 100, -2, -3, operation, clock, wait);
    assert(result.complete && result.transferred == 5 && calls == 4 && now == 20);
    now = 0;
    result = preview::io::transfer(bytes, 5, 20, -2, -3,
        [](uint8_t *, size_t) { return -2; }, clock, wait);
    assert(!result.complete && result.timed_out && result.code == -2 && now == 20);
    result = preview::io::transfer(bytes, 5, 100, -2, -3,
        [](uint8_t *, size_t) { return 0; }, clock, wait);
    assert(!result.complete && !result.timed_out && result.code == 0);
    result = preview::io::transfer(bytes, 5, 100, -2, -3,
        [](uint8_t *, size_t) { return -42; }, clock, wait);
    assert(!result.complete && !result.timed_out && result.code == -42);
}'''
        with tempfile.TemporaryDirectory() as directory:
            src = Path(directory) / "retry.cpp"
            exe = Path(directory) / "retry"
            src.write_text(source)
            subprocess.run(["g++", "-std=c++17", "-Wall", "-Werror", "-I", str(Path(__file__).parent),
                            str(src), "-o", str(exe)], check=True, capture_output=True)
            subprocess.run([str(exe)], check=True)

    def test_auth_failure_creates_no_output(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "unauthenticated"
            with self.assertRaises(ValueError):
                preview.receive_connection(FragmentedSocket(b"NOPE" + bytes(32)), path, KEY)
            self.assertFalse(path.exists())

    def test_annotation_failure_is_not_acknowledged(self):
        request = b"JVA1" + CLIENT + base.auth_proof(KEY, b"JVS1/client", CLIENT, SERVER)
        sock = FragmentedSocket(request + base.encode(base.HELLO, 0, 0, 0, 0, HELLO) + frame())
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(base.secrets, "token_bytes", return_value=SERVER), \
                 patch.object(preview.Image.Image, "save", side_effect=OSError("disk full")):
                with self.assertRaises(OSError):
                    preview.receive_connection(sock, directory, KEY)
        expected_auth = SERVER + base.auth_proof(KEY, b"JVS1/server", CLIENT, SERVER) + \
                        base.auth_proof(KEY, b"JVS1/accept", CLIENT, SERVER)
        self.assertEqual(sock.sent, expected_auth)

    def test_old_protocol_rejected_before_streaming(self):
        with tempfile.TemporaryDirectory() as directory:
            session = preview.Session(directory)
            try:
                old = HELLO.replace(b"boxes-v2-ack", b"boxes-v1")
                with self.assertRaisesRegex(ValueError, "unsupported preview configuration"):
                    session.accept((base.HELLO, 0, 0, 0, 0, old))
            finally:
                session.close()

    def test_wrong_frame_pairing_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            session = preview.Session(directory)
            try:
                session.accept((base.HELLO, 0, 0, 0, 0, HELLO))
                session.accept((preview.DETECTIONS, 0, 42, 1000, 0, b'{"boxes":[]}'))
                for seq, timestamp in [(43, 1000), (42, 1001)]:
                    with self.assertRaises(ValueError):
                        session.accept((base.VIDEO, 3, seq, timestamp, 0, jpeg()))
            finally:
                session.close()

    def test_nonfinite_out_of_bounds_and_inverted_boxes_rejected(self):
        for item in [dict(score=float("nan"), box=[0, 0, 20, 20]),
                     dict(score=.8, box=[0, 0, 240, 20]),
                     dict(score=.8, box=[50, 0, 20, 20]),
                     dict(score=True, box=[0, 0, 20, 20]),
                     dict(score=.8, box=[0, False, 20, 20])]:
            with self.subTest(item=item), self.assertRaises(ValueError):
                preview.validate_boxes(json.dumps(dict(boxes=[item])))
        self.assertEqual(preview.validate_boxes(b'{"boxes":[]}'), [])

    def test_oversize_and_checksum_rejected(self):
        bad = base.HEADER.pack(b"JVS1", 4, 0, 32, 1, 1, 4097, 0, 0)
        with self.assertRaises(ValueError):
            preview.read_record(FragmentedSocket(bad))
        bad = bytearray(base.encode(4, 0, 1, 1, 0, b'{"boxes":[]}'))
        bad[-1] ^= 1
        with self.assertRaises(ValueError):
            preview.read_record(FragmentedSocket(bad))

    def test_partial_or_repeated_metadata_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            session = preview.Session(directory)
            try:
                session.accept((base.HELLO, 0, 0, 0, 0, HELLO))
                meta = (preview.DETECTIONS, 0, 1, 1000, 0, b'{"boxes":[]}')
                session.accept(meta)
                with self.assertRaises(ValueError):
                    session.accept(meta)
                with self.assertRaises(ValueError):
                    session.accept((base.VIDEO, base.END, 1, 1000, 10, jpeg()))
            finally:
                session.close()


if __name__ == "__main__":
    unittest.main()
