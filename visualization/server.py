#!/usr/bin/env python3
"""Local HTTP server for the Micro-UAV Autonomy Studio (interactive SIL workbench).

Zero third-party dependencies (Python 3 standard library only).
Serves static assets from `visualization/` and exposes:
  - GET /api/scenarios
  - GET /api/run?scenario=<name>[&pillar=x,y&flow_drop=s,e&baro_spike=s,e,m&sd_stall=s,d&abort_at=t&reset_at=t&seed=n&no_default_pillar=1]
  - GET /api/benchmarks
  - GET /api/run_all
"""

from __future__ import annotations

import argparse
import http.server
import json
import math
import subprocess
import sys
import urllib.parse
from pathlib import Path
from typing import Dict, List, Optional, Tuple

VIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = VIS_DIR.parent
DEFAULT_EXPORTER = REPO_ROOT / "build" / "uav_dashboard_export"
BENCHMARK_JSON = REPO_ROOT / "results" / "benchmark_metrics.json"

ALLOWED_SCENARIOS: Tuple[str, ...] = (
    "nominal_warehouse",
    "unexpected_pillar",
    "flow_dropout",
    "magnetic_and_pallet",
    "sensor_fault_burst",
    "sd_stall_abort",
    "estimator_reset",
)

SCENARIO_META: List[Dict[str, str]] = [
    {
        "id": "nominal_warehouse",
        "label": "Nominal Warehouse",
        "desc": "4-waypoint inspection corridor with 1.0 m pallet pass, magnetic zone, and 3 captures",
    },
    {
        "id": "unexpected_pillar",
        "label": "Unexpected Pillar",
        "desc": "Unmapped centerline pillar at x=[3.7, 4.3] triggering reactive 16-sector detour",
    },
    {
        "id": "flow_dropout",
        "label": "Optical Flow Dropout",
        "desc": "5 s optical-flow loss window [6 s, 11 s] exercising degraded capability handling",
    },
    {
        "id": "magnetic_and_pallet",
        "label": "Magnetic Anomaly & Pallet",
        "desc": "Direct pass over 1.0 m pallet stack and electrical switchgear magnetic disturbance",
    },
    {
        "id": "sensor_fault_burst",
        "label": "Multi-Sensor Fault Burst",
        "desc": "Combined pillar, baro +12 m spike, ToF dropouts, IMU drops, and camera timeout",
    },
    {
        "id": "sd_stall_abort",
        "label": "SD Stall + Urgent Abort",
        "desc": "500 ms microSD stall at t=5.0 s with operator urgent abort at t=5.2 s",
    },
    {
        "id": "estimator_reset",
        "label": "Mid-Flight Estimator Reset",
        "desc": "Coordinate frame reset at t=5.0 s validating reset-epoch gating at actuator gate",
    },
]


def _parse_floats(raw: str, count: int) -> Optional[List[float]]:
    parts = [p.strip() for p in raw.split(",")]
    if len(parts) != count:
        return None
    out: List[float] = []
    for p in parts:
        try:
            v = float(p)
        except ValueError:
            return None
        if not math.isfinite(v):
            return None
        out.append(v)
    return out


class DashboardHandler(http.server.SimpleHTTPRequestHandler):
    exporter_path: Path = DEFAULT_EXPORTER

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(VIS_DIR), **kwargs)

    def _send_json_bytes(self, payload: bytes, status: int = 200) -> None:
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(payload)

    def _send_json_obj(self, obj: object, status: int = 200) -> None:
        raw = json.dumps(obj, separators=(",", ":")).encode("utf-8")
        self._send_json_bytes(raw, status=status)

    def _run_exporter(self, cmd: List[str]) -> Tuple[int, Optional[bytes], Optional[dict]]:
        exe = self.exporter_path
        if not exe.is_file():
            return (
                503,
                None,
                {"error": f"Exporter binary not found at {exe}. Build with CMake first (cmake --build build)."},
            )
        try:
            proc = subprocess.run(cmd, capture_output=True, check=False, timeout=30)
        except subprocess.TimeoutExpired:
            return 504, None, {"error": "Simulation timed out"}
        except OSError as exc:
            return 500, None, {"error": f"Failed to execute {exe}: {exc}"}

        if proc.returncode != 0:
            stderr_txt = proc.stderr.decode("utf-8", errors="replace").strip()
            return 500, None, {"error": f"Exporter exited with code {proc.returncode}", "stderr": stderr_txt}

        try:
            json.loads(proc.stdout)
        except ValueError as exc:
            return 500, None, {"error": f"Exporter produced invalid JSON: {exc}"}

        return 200, proc.stdout, None

    def do_GET(self) -> None:
        parsed = urllib.parse.urlparse(self.path)

        if parsed.path == "/api/scenarios":
            self._send_json_obj(
                {
                    "scenarios": list(ALLOWED_SCENARIOS),
                    "details": SCENARIO_META,
                    "exporter": str(self.exporter_path),
                    "exporter_ready": self.exporter_path.is_file(),
                }
            )
            return

        if parsed.path == "/api/benchmarks":
            if BENCHMARK_JSON.is_file():
                try:
                    self._send_json_bytes(BENCHMARK_JSON.read_bytes(), status=200)
                    return
                except OSError:
                    pass
            self._send_json_obj({"available": False}, status=200)
            return

        if parsed.path == "/api/run_all":
            rows = []
            for meta in SCENARIO_META:
                sc = meta["id"]
                status, raw, err = self._run_exporter([str(self.exporter_path), "--scenario", sc])
                if status != 200 or raw is None:
                    self._send_json_obj(err or {"error": f"Failed running {sc}"}, status=status)
                    return
                data = json.loads(raw)
                rows.append(
                    {
                        "id": sc,
                        "label": meta["label"],
                        "duration_s": data.get("meta", {}).get("duration_s", 0.0),
                        "summary": data.get("summary", {}),
                    }
                )
            self._send_json_obj({"results": rows}, status=200)
            return

        if parsed.path == "/api/run":
            qs = urllib.parse.parse_qs(parsed.query)
            scenario = (qs.get("scenario") or ["nominal_warehouse"])[0]
            if scenario not in ALLOWED_SCENARIOS:
                self._send_json_obj(
                    {"error": f"Invalid scenario '{scenario}'", "allowed": list(ALLOWED_SCENARIOS)},
                    status=400,
                )
                return

            cmd = [str(self.exporter_path), "--scenario", scenario]

            if "seed" in qs:
                try:
                    seed_val = int(qs["seed"][0])
                    if 0 <= seed_val <= 2_147_483_647:
                        cmd += ["--seed", str(seed_val)]
                except ValueError:
                    self._send_json_obj({"error": "Invalid seed"}, status=400)
                    return

            if qs.get("no_default_pillar", ["0"])[0] in ("1", "true"):
                cmd.append("--no-default-pillar")

            if "duration" in qs:
                vals = _parse_floats(qs["duration"][0], 1)
                if vals is None:
                    self._send_json_obj({"error": "Invalid duration"}, status=400)
                    return
                cmd += ["--duration", f"{vals[0]:.2f}"]

            for raw_wp in qs.get("wp", [])[:16]:
                parts = [p.strip() for p in raw_wp.split(",")]
                vals = _parse_floats(raw_wp, len(parts)) if 2 <= len(parts) <= 5 else None
                if vals is None:
                    self._send_json_obj({"error": f"Invalid wp '{raw_wp}'"}, status=400)
                    return
                cmd += ["--wp", ",".join(f"{v:.3f}" for v in vals)]

            for raw_p in qs.get("pillar", [])[:6]:
                vals = _parse_floats(raw_p, 2)
                if vals is None:
                    self._send_json_obj({"error": "Invalid pillar=x,y"}, status=400)
                    return
                cmd += ["--pillar", f"{vals[0]:.3f},{vals[1]:.3f}"]

            if "flow_drop" in qs:
                vals = _parse_floats(qs["flow_drop"][0], 2)
                if vals is None:
                    self._send_json_obj({"error": "Invalid flow_drop=start,end"}, status=400)
                    return
                cmd += ["--flow-drop", f"{vals[0]:.3f},{vals[1]:.3f}"]

            if "baro_spike" in qs:
                vals = _parse_floats(qs["baro_spike"][0], 3)
                if vals is None:
                    self._send_json_obj({"error": "Invalid baro_spike=start,end,meters"}, status=400)
                    return
                cmd += ["--baro-spike", f"{vals[0]:.3f},{vals[1]:.3f},{vals[2]:.2f}"]

            if "sd_stall" in qs:
                vals = _parse_floats(qs["sd_stall"][0], 2)
                if vals is None:
                    self._send_json_obj({"error": "Invalid sd_stall=start,dur"}, status=400)
                    return
                cmd += ["--sd-stall", f"{vals[0]:.3f},{vals[1]:.3f}"]

            if "abort_at" in qs:
                vals = _parse_floats(qs["abort_at"][0], 1)
                if vals is None:
                    self._send_json_obj({"error": "Invalid abort_at=t_s"}, status=400)
                    return
                cmd += ["--abort-at", f"{vals[0]:.3f}"]

            if "reset_at" in qs:
                vals = _parse_floats(qs["reset_at"][0], 1)
                if vals is None:
                    self._send_json_obj({"error": "Invalid reset_at=t_s"}, status=400)
                    return
                cmd += ["--reset-at", f"{vals[0]:.3f}"]

            status, raw, err = self._run_exporter(cmd)
            if status != 200 or raw is None:
                self._send_json_obj(err or {"error": "Run failed"}, status=status)
                return
            self._send_json_bytes(raw, status=200)
            return

        super().do_GET()

    def log_message(self, format: str, *args) -> None:  # noqa: A002
        sys.stderr.write(f"[studio] {self.address_string()} - {format % args}\n")


class ReusableThreadingHTTPServer(http.server.ThreadingHTTPServer):
    allow_reuse_address = True


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Serve the Micro-UAV Autonomy Studio interactive workbench."
    )
    parser.add_argument("--host", default="127.0.0.1", help="Bind address (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8080, help="HTTP port (default: 8080)")
    parser.add_argument(
        "--exporter",
        type=Path,
        default=DEFAULT_EXPORTER,
        help=f"Path to uav_dashboard_export binary (default: {DEFAULT_EXPORTER})",
    )
    args = parser.parse_args()

    DashboardHandler.exporter_path = args.exporter.resolve()
    server = ReusableThreadingHTTPServer((args.host, args.port), DashboardHandler)
    print(
        f"Micro-UAV Autonomy Studio serving {VIS_DIR} on http://{args.host}:{args.port}/ "
        f"(exporter: {DashboardHandler.exporter_path})"
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down studio server.")
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
