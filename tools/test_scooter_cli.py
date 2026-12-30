"""Stdlib unit tests for tools/scooter_cli.py (Deadman release guarantee, HTTP 400s, early-stop)."""

from __future__ import annotations

import io
import json
import tempfile
import threading
import unittest
from contextlib import redirect_stdout
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Self

import scooter_cli


class _FakeDeadmanServer:
    def __init__(self, *, crash_on_beat: int | None = None, fail_on_beat: int | None = None) -> None:
        self.calls: list[str] = []
        self.beats = 0
        self.crash_on_beat = crash_on_beat
        self.fail_on_beat = fail_on_beat
        parent = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt: str, *args: object) -> None:
                return

            def _send(self, code: int, body: str, ctype: str = "application/json") -> None:
                raw = body.encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

            def do_GET(self) -> None:
                parent.calls.append(f"GET {self.path}")
                if self.path == "/status":
                    self._send(200, json.dumps({"armed": False, "estop": False, "crashed": False}))
                elif self.path == "/flight.csv":
                    self._send(200, "t_ms,armed\n10,1\n20,1\n", ctype="text/csv")
                else:
                    self._send(404, json.dumps({"error": "not found"}))

            def do_POST(self) -> None:
                parent.calls.append(f"POST {self.path}")
                if self.path.startswith("/tune") and "nan" in self.path.lower():
                    self._send(400, json.dumps({"error": "Invalid /tune parameter"}))
                    return
                if self.path == "/heartbeat":
                    parent.beats += 1
                    if parent.fail_on_beat is not None and parent.beats >= parent.fail_on_beat:
                        self._send(500, json.dumps({"error": "simulated drop"}))
                        return
                    crashed = parent.crash_on_beat is not None and parent.beats >= parent.crash_on_beat
                    self._send(200, json.dumps({"armed": not crashed, "estop": False, "crashed": crashed}))
                    return
                self._send(200, json.dumps({"armed": False, "estop": self.path == "/estop", "crashed": False}))

        self._httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.port = int(self._httpd.server_address[1])
        self._thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)

    def __enter__(self) -> Self:
        self._thread.start()
        return self

    def __exit__(self, *_: object) -> None:
        self._httpd.shutdown()
        self._httpd.server_close()


class ScooterCliTests(unittest.TestCase):
    def test_trial_stops_early_on_crash_and_always_posts_release(self) -> None:
        with _FakeDeadmanServer(crash_on_beat=2) as srv, tempfile.TemporaryDirectory() as td:
            csv_path = Path(td) / "flight.csv"
            with redirect_stdout(io.StringIO()):
                rc = scooter_cli.main(
                    ["--host", "127.0.0.1", "--port", str(srv.port), "trial", "--duration", "5.0", "--out", str(csv_path)]
                )
            self.assertEqual(rc, 0)
            self.assertEqual(srv.beats, 2)
            self.assertIn("POST /release", srv.calls)
            self.assertEqual(len(csv_path.read_text(encoding="utf-8").splitlines()), 3)

    def test_trial_posts_release_even_when_heartbeat_errors(self) -> None:
        with _FakeDeadmanServer(fail_on_beat=1) as srv:
            with self.assertRaises(SystemExit) as ctx, redirect_stdout(io.StringIO()):
                scooter_cli.main(["--host", "127.0.0.1", "--port", str(srv.port), "trial", "--duration", "1.0"])
            self.assertIn("HTTP 500", str(ctx.exception))
            self.assertIn("POST /release", srv.calls)

    def test_bad_tune_surfaces_clean_http_400_message(self) -> None:
        with _FakeDeadmanServer() as srv:
            with self.assertRaises(SystemExit) as ctx, redirect_stdout(io.StringIO()):
                scooter_cli.main(["--host", "127.0.0.1", "--port", str(srv.port), "tune", "--kp", "nan"])
            self.assertIn("HTTP 400", str(ctx.exception))

    def test_rejects_nan_or_non_positive_duration_before_touching_server(self) -> None:
        with _FakeDeadmanServer() as srv:
            for bad_dur in ("nan", "inf", "-1.0", "0"):
                with self.assertRaises(SystemExit) as ctx:
                    scooter_cli.main(["--host", "127.0.0.1", "--port", str(srv.port), "trial", "--duration", bad_dur])
                self.assertIn("Invalid --duration", str(ctx.exception))
            self.assertEqual(srv.calls, [])

    def test_rejects_out_of_range_port_and_handles_empty_csv_and_bad_json(self) -> None:
        with self.assertRaises(SystemExit) as port_ctx:
            scooter_cli.main(["--host", "127.0.0.1", "--port", "70000", "status"])
        self.assertIn("Invalid --port", str(port_ctx.exception))

        self.assertEqual(scooter_cli._csv_row_count(""), 0)
        self.assertEqual(scooter_cli._csv_row_count("t_ms,armed\n"), 0)
        self.assertEqual(scooter_cli._csv_row_count("t_ms,armed\n10,1\n"), 1)

        with self.assertRaises(scooter_cli.CliError):
            scooter_cli._parse_json("{truncated")


if __name__ == "__main__":
    unittest.main()
