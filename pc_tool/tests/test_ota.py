"""WiFi firmware update client against a pretend scanner."""

import json
import os
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from vlp_process import ota  # noqa: E402


class _Scanner(BaseHTTPRequestHandler):
    build = "old"
    got = b""

    def log_message(self, *a):
        pass

    def _json(self, obj):
        b = json.dumps(obj).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        self._json({"build": type(self).build, "update_blocked": ""})

    def do_POST(self):
        n = int(self.headers["Content-Length"])
        type(self).got = self.rfile.read(n)
        type(self).build = "new"
        self._json({"ok": True, "message": "Installed new. Restarting..."})


def _serve():
    srv = ThreadingHTTPServer(("127.0.0.1", 0), _Scanner)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv, f"127.0.0.1:{srv.server_address[1]}"


def test_upload_sends_whole_file(tmp_path):
    srv, addr = _serve()
    try:
        data = bytes([0xE9]) + os.urandom(100_000)
        p = tmp_path / "vlp_head.bin"
        p.write_bytes(data)
        seen = []
        ok, msg = ota.upload("http://" + addr + "/", str(p), lambda s, t: seen.append((s, t)))
        assert ok, msg
        assert _Scanner.got == data
        assert seen[-1] == (len(data), len(data))
        assert ota.wait_back(addr, timeout=5, settle=0)["build"] == "new"
    finally:
        srv.shutdown()


def test_refuses_non_image(tmp_path):
    p = tmp_path / "x.bin"
    p.write_bytes(b"hello")
    ok, msg = ota.upload("127.0.0.1:9", str(p))
    assert not ok and "not an ESP32 app image" in msg
    assert ota.check_file(str(tmp_path / "missing.bin"))


def test_unreachable_scanner_is_none():
    assert ota.status("127.0.0.1:9", timeout=0.5) is None
