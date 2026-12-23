"""Loopback UI for a single site. Serve only the selected frames and bundled frontend."""

import json
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from .catalog import encode
from .geometry import fit, normalise_views, suggest
from .poi import lookup

UI = Path(__file__).resolve().parents[1] / "ui"


def handler(catalog):
    ds = catalog.ds
    info = encode(ds.describe())
    image = ds.top_png
    files = {
        "/": ("index.html", "text/html; charset=utf-8"),
        "/style.css": ("style.css", "text/css; charset=utf-8"),
        "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    }

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send_payload(
            self, content, typ="application/json; charset=utf-8", status=200, filename=None
        ):
            if not isinstance(content, bytes):
                content = encode(content)
            self.send_response(status)
            self.send_header("Content-Type", typ)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            if filename:
                self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
            self.end_headers()
            self.wfile.write(content)

        def local(self):
            host = f"127.0.0.1:{self.server.server_port}"
            origin = self.headers.get("Origin")
            if self.headers.get("Host") != host or (origin and origin != "http://" + host):
                self.send_payload({"error": "请从启动器的本机地址打开工作台"}, status=403)
                return False
            return True

        def do_GET(self):
            if not self.local():
                return
            url = urlsplit(self.path)
            path = url.path
            try:
                if path in files:
                    name, typ = files[path]
                    return self.send_payload((UI / name).read_bytes(), typ)
                if path == "/api/site":
                    return self.send_payload(info)
                if path == "/api/objects":
                    return self.send_payload({"objects": catalog.read()["objects"]})
                if path == "/api/catalog.json":
                    return self.send_payload(catalog.read(), filename="catalog.json")
                if path == "/api/lookup":
                    q = parse_qs(url.query).get("q", [""])[0]
                    return self.send_payload(lookup(catalog.read()["objects"], q))
                if path == "/map.png":
                    return self.send_payload(image, "image/png")
                if path.startswith("/frame/") and path.endswith(".jpg"):
                    f = int(path[7:-4])
                    return self.send_payload(ds.frame_path(f).read_bytes(), "image/jpeg")
                if path == "/favicon.ico":
                    return self.send_payload(b"", "image/x-icon", 204)
                self.send_payload({"error": "未知资源"}, status=404)
            except (ValueError, FileNotFoundError) as exc:
                self.send_payload({"error": str(exc)}, status=404)
            except (ConnectionResetError, BrokenPipeError):
                pass

        def do_POST(self):
            if not self.local():
                return
            if self.headers.get_content_type() != "application/json":
                return self.send_payload({"error": "需要 JSON 数据"}, status=415)
            try:
                data = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
                if self.path == "/api/save":
                    return self.send_payload({"object": catalog.save(data)})
                if self.path in {"/api/fit", "/api/suggest"}:
                    views = normalise_views(ds, data["views"])
                    if self.path == "/api/fit":
                        return self.send_payload(dict(fit=fit(ds, views)))
                    return self.send_payload(suggest(ds, views, data.get("frames")))
                self.send_payload({"error": "未知请求"}, status=404)
            except (
                KeyError,
                TypeError,
                AttributeError,
                ValueError,
                IndexError,
                FileNotFoundError,
            ) as exc:
                self.send_payload({"error": str(exc)}, status=400)
            except (ConnectionResetError, BrokenPipeError):
                pass

    return Handler


def serve(catalog, port=0, launch=False):
    with ThreadingHTTPServer(("127.0.0.1", port), handler(catalog)) as server:
        url = f"http://127.0.0.1:{server.server_port}/"
        print(url, flush=True)
        if launch:
            webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            print("本地工作台已关闭")
