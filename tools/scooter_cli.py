#!/usr/bin/env python3
"""
Round-1 MVP Remote AI & Human CLI for the Pixel 4 + Pico W Balance Scooter (`http://<pixel4-ip>:8090`).

Zero third-party dependencies (Python 3 stdlib only).

Round-1 MVP Commands:
  python3 tools/scooter_cli.py --host 192.168.1.42 status
  python3 tools/scooter_cli.py --host 192.168.1.42 tune --kp 14.0 --kd 0.9 --target -1.2
  python3 tools/scooter_cli.py --host 192.168.1.42 trial --duration 3.0 --out flight_last.csv
  python3 tools/scooter_cli.py --host 192.168.1.42 flight-csv --out flight_last.csv
  python3 tools/scooter_cli.py --host 192.168.1.42 estop
"""

from __future__ import annotations

import argparse
import http.client
import json
import math
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path


class CliError(OSError):
    """Raised when CLI inputs are invalid or the Pixel 4 Deadman server fails."""


def _request(base_url: str, method: str, path: str, params: dict[str, object] | None = None) -> str:
    url = f"{base_url.rstrip('/')}{path}"
    if params:
        clean = {k: v for k, v in params.items() if v is not None}
        if clean:
            url = f"{url}?{urllib.parse.urlencode(clean)}"
    req = urllib.request.Request(url, method=method)
    try:
        with urllib.request.urlopen(req, timeout=3.0) as resp:
            return resp.read().decode("utf-8")
    except urllib.error.HTTPError as err:
        body = err.read().decode("utf-8", errors="replace").strip()
        raise CliError(f"HTTP {err.code} {err.reason}: {body}") from err
    except urllib.error.URLError as err:
        raise CliError(f"Connection failed ({url}): {err.reason}") from err
    except (http.client.HTTPException, OSError, UnicodeDecodeError) as err:
        raise CliError(f"Transport error ({url}): {err}") from err


def _parse_json(raw: str) -> dict[str, object]:
    try:
        parsed = json.loads(raw)
    except json.JSONDecodeError as err:
        raise CliError(f"Malformed JSON from server: {err}") from err
    if not isinstance(parsed, dict):
        raise CliError("Expected JSON object from server")
    return parsed


def _print_json(raw: str) -> dict[str, object]:
    parsed = _parse_json(raw)
    print(json.dumps(parsed, indent=2))
    return parsed


def _csv_row_count(csv_text: str) -> int:
    return max(0, len(csv_text.splitlines()) - 1)


def cmd_status(base_url: str) -> int:
    _print_json(_request(base_url, "GET", "/status"))
    return 0


def cmd_tune(base_url: str, args: argparse.Namespace) -> int:
    _print_json(
        _request(
            base_url,
            "POST",
            "/tune",
            {
                "kp": args.kp,
                "ki": args.ki,
                "kd": args.kd,
                "target": args.target,
                "min_pwm": args.min_pwm,
            },
        )
    )
    return 0


def cmd_trial(base_url: str, duration_s: float, out_csv: str | None) -> int:
    """Execute a strict time-bounded trial (max 10.0s) with guaranteed Deadman release on exit."""
    if not math.isfinite(duration_s) or duration_s <= 0.0:
        raise CliError(f"Invalid --duration {duration_s}: must be finite and > 0")
    capped = min(10.0, max(0.2, duration_s))
    _request(base_url, "POST", "/flight/clear")
    start = time.monotonic()
    try:
        while (time.monotonic() - start) < capped:
            status = _parse_json(_request(base_url, "POST", "/heartbeat"))
            if status.get("estop") or status.get("crashed") or not status.get("armed", True):
                break
            time.sleep(0.25)
    finally:
        try:
            _request(base_url, "POST", "/release")
        except OSError:
            pass

    if out_csv:
        csv_text = _request(base_url, "GET", "/flight.csv")
        Path(out_csv).write_text(csv_text, encoding="utf-8")
        print(f"Saved {_csv_row_count(csv_text)} flight rows -> {out_csv}", file=sys.stderr)

    _print_json(_request(base_url, "GET", "/status"))
    return 0


def cmd_flight_csv(base_url: str, out_csv: str | None) -> int:
    csv_text = _request(base_url, "GET", "/flight.csv")
    if out_csv:
        Path(out_csv).write_text(csv_text, encoding="utf-8")
        print(f"Saved {_csv_row_count(csv_text)} flight rows -> {out_csv}")
    else:
        sys.stdout.write(csv_text)
    return 0


# NEXT ROUND (4.c.2): diag, sim, map, and selftest CLI commands preserved verbatim for Round 2:
#
# def cmd_diag(base_url: str) -> int:
#     _print_json(_request(base_url, "GET", "/diag"))
#     return 0
#
# def cmd_sim(base_url: str, enable: int) -> int:
#     _print_json(_request(base_url, "POST", "/sim", {"enable": enable}))
#     return 0
#
# def cmd_map(base_url: str, args: argparse.Namespace) -> int:
#     _print_json(
#         _request(
#             base_url,
#             "POST",
#             "/map",
#             {
#                 "inv_pitch": args.inv_pitch,
#                 "swap_xy": args.swap_xy,
#                 "inv_l": args.inv_l,
#                 "inv_r": args.inv_r,
#                 "swap_lr": args.swap_lr,
#             },
#         )
#     )
#     return 0
#
# def cmd_selftest(base_url: str) -> int:
#     try:
#         _request(base_url, "POST", "/heartbeat")
#         _request(base_url, "POST", "/selftest", {"confirm": 1})
#         for _ in range(4):
#             time.sleep(0.22)
#             _request(base_url, "POST", "/heartbeat")
#     finally:
#         try:
#             _request(base_url, "POST", "/release")
#         except OSError:
#             pass
#     time.sleep(0.15)
#     _print_json(_request(base_url, "GET", "/diag"))
#     return 0


def _build_base_url(args: argparse.Namespace) -> str:
    host = str(args.host).strip()
    if not host:
        raise CliError("Invalid --host: must not be empty")
    if not (1 <= int(args.port) <= 65535):
        raise CliError(f"Invalid --port {args.port}: must be in 1..65535")
    return f"http://{host}:{args.port}"


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Pixel 4 + Pico W Balance Scooter Round-1 MVP CLI")
    p.add_argument("--host", default="127.0.0.1", help="Pixel 4 Wi-Fi IP or hostname")
    p.add_argument("--port", type=int, default=8090, help="Deadman HTTP server port (default: 8090)")
    sub = p.add_subparsers(dest="cmd", required=True)

    status_p = sub.add_parser("status", help="Print real-time status, active PID tune, and blackbox summary")
    status_p.set_defaults(func=lambda args: cmd_status(_build_base_url(args)))

    estop_p = sub.add_parser("estop", help="Trigger latched emergency stop")
    estop_p.set_defaults(func=lambda args: (_print_json(_request(_build_base_url(args), "POST", "/estop")), 0)[1])

    reset_p = sub.add_parser("reset-estop", help="Clear emergency stop latch")
    reset_p.set_defaults(
        func=lambda args: (_print_json(_request(_build_base_url(args), "POST", "/reset_estop")), 0)[1]
    )

    tune_p = sub.add_parser("tune", help="Live-update PID gains without reflashing")
    tune_p.add_argument("--kp", type=float)
    tune_p.add_argument("--ki", type=float)
    tune_p.add_argument("--kd", type=float)
    tune_p.add_argument("--target", type=float, help="Target equilibrium angle (deg)")
    tune_p.add_argument("--min-pwm", type=float, help="Minimum stiction deadband PWM (%)")
    tune_p.set_defaults(func=lambda args: cmd_tune(_build_base_url(args), args))

    trial_p = sub.add_parser("trial", help="Run a bounded Deadman-guarded trial (<=10s) & pull CSV")
    trial_p.add_argument("--duration", type=float, default=2.0, help="Trial seconds (max 10.0)")
    trial_p.add_argument("--out", help="Optional path to save flight.csv")
    trial_p.set_defaults(func=lambda args: cmd_trial(_build_base_url(args), args.duration, args.out))

    csv_p = sub.add_parser("flight-csv", help="Download recent flight blackbox CSV")
    csv_p.add_argument("--out", help="Save CSV to file instead of stdout")
    csv_p.set_defaults(func=lambda args: cmd_flight_csv(_build_base_url(args), args.out))

    # NEXT ROUND (4.c.2): Uncomment subparsers for diag, selftest, sim, and map in Round 2
    # sub.add_parser("diag", help="Print wiring check, dual-IMU comparison & warnings")
    # sub.add_parser("selftest", help="Run 600ms Left/Right wheel twitch test")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return int(args.func(args))
    except CliError as err:
        raise SystemExit(str(err)) from err


if __name__ == "__main__":
    raise SystemExit(main())
