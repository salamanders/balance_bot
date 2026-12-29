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
import json
from pathlib import Path
import sys
import time
import urllib.parse
import urllib.request


def _request(base_url: str, method: str, path: str, params: dict[str, object] | None = None) -> str:
    url = f"{base_url.rstrip('/')}{path}"
    if params:
        clean = {k: v for k, v in params.items() if v is not None}
        if clean:
            url = f"{url}?{urllib.parse.urlencode(clean)}"
    req = urllib.request.Request(url, method=method)
    with urllib.request.urlopen(req, timeout=3.0) as resp:
        return resp.read().decode("utf-8")


def _print_json(raw: str) -> dict[str, object]:
    parsed: dict[str, object] = json.loads(raw)
    print(json.dumps(parsed, indent=2))
    return parsed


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
    capped = max(0.2, min(10.0, duration_s))
    _request(base_url, "POST", "/flight/clear")
    start = time.monotonic()
    try:
        while (time.monotonic() - start) < capped:
            _request(base_url, "POST", "/heartbeat")
            time.sleep(0.25)
    finally:
        try:
            _request(base_url, "POST", "/release")
        except OSError:
            pass

    if out_csv:
        csv_text = _request(base_url, "GET", "/flight.csv")
        Path(out_csv).write_text(csv_text, encoding="utf-8")
        print(f"Saved {len(csv_text.splitlines()) - 1} flight rows -> {out_csv}", file=sys.stderr)

    _print_json(_request(base_url, "GET", "/status"))
    return 0


def cmd_flight_csv(base_url: str, out_csv: str | None) -> int:
    csv_text = _request(base_url, "GET", "/flight.csv")
    if out_csv:
        Path(out_csv).write_text(csv_text, encoding="utf-8")
        print(f"Saved {len(csv_text.splitlines()) - 1} flight rows -> {out_csv}")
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


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Pixel 4 + Pico W Balance Scooter Round-1 MVP CLI")
    p.add_argument("--host", default="127.0.0.1", help="Pixel 4 Wi-Fi IP or hostname")
    p.add_argument("--port", type=int, default=8090, help="Deadman HTTP server port (default: 8090)")
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("status", help="Print real-time status, active PID tune, and blackbox summary")
    sub.add_parser("estop", help="Trigger latched emergency stop")
    sub.add_parser("reset-estop", help="Clear emergency stop latch")

    tune_p = sub.add_parser("tune", help="Live-update PID gains without reflashing")
    tune_p.add_argument("--kp", type=float)
    tune_p.add_argument("--ki", type=float)
    tune_p.add_argument("--kd", type=float)
    tune_p.add_argument("--target", type=float, help="Target equilibrium angle (deg)")
    tune_p.add_argument("--min-pwm", type=float, help="Minimum stiction deadband PWM (%)")

    trial_p = sub.add_parser("trial", help="Run a bounded Deadman-guarded trial (<=10s) & pull CSV")
    trial_p.add_argument("--duration", type=float, default=2.0, help="Trial seconds (max 10.0)")
    trial_p.add_argument("--out", help="Optional path to save flight.csv")

    csv_p = sub.add_parser("flight-csv", help="Download recent flight blackbox CSV")
    csv_p.add_argument("--out", help="Save CSV to file instead of stdout")

    # NEXT ROUND (4.c.2): Uncomment subparsers for diag, selftest, sim, and map in Round 2
    # sub.add_parser("diag", help="Print wiring check, dual-IMU comparison & warnings")
    # sub.add_parser("selftest", help="Run 600ms Left/Right wheel twitch test")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    base_url = f"http://{args.host}:{args.port}"
    if args.cmd == "status":
        return cmd_status(base_url)
    if args.cmd == "estop":
        _print_json(_request(base_url, "POST", "/estop"))
        return 0
    if args.cmd == "reset-estop":
        _print_json(_request(base_url, "POST", "/reset_estop"))
        return 0
    if args.cmd == "tune":
        return cmd_tune(base_url, args)
    if args.cmd == "trial":
        return cmd_trial(base_url, args.duration, args.out)
    if args.cmd == "flight-csv":
        return cmd_flight_csv(base_url, args.out)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
