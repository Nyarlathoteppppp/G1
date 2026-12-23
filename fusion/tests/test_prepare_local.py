"""Only synthetic tensors and a loopback HTTP server. No external requests."""

import json
import os
import shutil
import struct
import unittest
from http.server import BaseHTTPRequestHandler, HTTPServer
from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
from unittest.mock import patch

import prepare_local as pl


def pack(header, data):
    raw = json.dumps(header).encode()
    raw += b" " * (-len(raw) % 8)
    return struct.pack("<Q", len(raw)) + raw + data


def entry(start, end):
    return {"dtype": "U8", "shape": [end - start], "data_offsets": [start, end]}


class PrepareTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.source = Path(tmp.name) / "input"
        self.out = Path(tmp.name) / "output"
        self.header = {
            "__metadata__": {"irrelevant": "example"},
            "model.visual.c": entry(9, 11),
            "model.language.a": entry(0, 2),
            "model.visual.a": entry(2, 4),
            "model.visual.b": entry(4, 7),
            "model.language.b": entry(7, 9),
        }
        self.model = pack(self.header, b"xxABCDEyyFG")
        self.files = {
            pl.MODEL: self.model,
            pl.AUX[0]: b"{}",
            pl.AUX[1]: b'{"type":"test"}',
            pl.AUX[2]: b"dummy checkpoint",
        }
        for name, payload in self.files.items():
            path = self.source / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(payload)

    def assert_prepared(self, result):
        self.assertEqual(result["tensors"], 3)
        self.assertEqual(result["spans"], 2)
        self.assertEqual(
            {str(p.relative_to(self.out)) for p in self.out.rglob("*") if p.is_file()}, set(self.files)
        )
        for name in pl.AUX:
            self.assertEqual((self.out / name).read_bytes(), self.files[name])
        data = (self.out / pl.MODEL).read_bytes()
        self.assertEqual(len(data), result["visual_bytes"])
        (header_size,) = struct.unpack("<Q", data[:8])
        self.assertEqual(header_size % 8, 0)
        self.assertEqual(
            json.loads(data[8 : 8 + header_size]),
            {
                "model.visual.a": entry(0, 2),
                "model.visual.b": entry(2, 5),
                "model.visual.c": entry(5, 7),
            },
        )
        self.assertEqual(data[8 + header_size :], b"ABCDEFG")

    def test_offline_preserves_source_and_rejects_overwrite(self):
        with patch("prepare_local.subprocess.Popen", side_effect=AssertionError("unexpected curl")):
            self.assert_prepared(pl.prepare(self.source, self.out))
            with self.assertRaises(FileExistsError):
                pl.prepare(self.source, self.out)
        self.assertEqual((self.source / pl.MODEL).read_bytes(), self.model)

    def test_no_visual_or_truncated_or_missing_assets(self):
        with self.assertRaisesRegex(ValueError, "model.visual"):
            pl.visual_plan(b'{"model.language.a":{}}')
        (self.source / pl.MODEL).write_bytes(self.model[:-1])
        with self.assertRaisesRegex(ValueError, "超出"):
            pl.prepare(self.source, self.out)
        (self.source / pl.MODEL).write_bytes(self.model)
        (self.source / pl.AUX[-1]).unlink()
        with self.assertRaises(FileNotFoundError):
            pl.prepare(self.source, self.out)
        self.assertEqual(list(self.out.parent.iterdir()), [self.source])

    def test_refuse_ignored_or_wrong_range_before_body(self):
        for header in [b"HTTP/2 200 OK\r\n", b"HTTP/2 206\r\nContent-Range: bytes 1-8/123\r\n"]:
            stream = BytesIO(header + b"\r\n" + b"unread")
            with self.assertRaises(ValueError):
                pl.range_headers(stream, 0, 8)
            self.assertEqual(stream.read(), b"unread")
        with self.assertRaises(EOFError):
            pl.copy_exact(BytesIO(b"short"), BytesIO(), 8)

    @unittest.skipUnless(shutil.which("curl"), "curl unavailable")
    def test_real_curl_with_local_redirects_and_ignored_range(self):
        requests, files = [], self.files

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                if self.path.startswith("/resolve/"):
                    self.send_response(302)
                    self.send_header("Location", self.path.removeprefix("/resolve"))
                    self.send_header("Content-Length", "15")
                    self.end_headers()
                    self.wfile.write(b"small redir msg")
                    return
                name = self.path[1:]
                data = files[name]
                if name == pl.MODEL and not self.server.ignore_range:
                    value = self.headers["Range"]
                    requests.append(value)
                    first, last = map(int, value.removeprefix("bytes=").split("-"))
                    self.send_response(206)
                    self.send_header("Content-Range", f"bytes {first}-{last}/{len(data)}")
                    data = data[first : last + 1]
                else:
                    self.send_response(200)
                if not self.server.ignore_range:
                    self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

        with HTTPServer(("127.0.0.1", 0), Handler) as server:
            server.ignore_range = False
            thread = Thread(target=server.serve_forever, args=(0.02,), daemon=True)
            thread.start()
            try:
                url = f"http://127.0.0.1:{server.server_port}/resolve"
                with patch.object(pl, "BASE", url), patch.dict(os.environ, {"no_proxy": "127.0.0.1"}):
                    self.assert_prepared(pl.prepare(None, self.out))
                    start = len(self.model) - 11
                    self.assertEqual(
                        requests,
                        [
                            "bytes=0-7",
                            f"bytes=8-{start - 1}",
                            f"bytes={start + 2}-{start + 6}",
                            f"bytes={start + 9}-{start + 10}",
                        ],
                    )
                    server.ignore_range = True
                    with self.assertRaisesRegex(ValueError, "HTTP 200"):
                        pl.prepare(None, self.out.parent / "rejected")
                    self.assertFalse((self.out.parent / "rejected").exists())
            finally:
                server.shutdown()
                thread.join()


if __name__ == "__main__":
    unittest.main()
