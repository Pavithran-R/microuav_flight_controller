#!/usr/bin/env python3
"""Phase 12: Pure Python 3 Binary Flight Log Decoder, Integrity Verifier & Plotter.

Decodes structured little-endian UAVLOG02 binary logs produced by uav_replay_cli:
  - results/m4_flight_log.bin     (onboard flight log: inputs + outputs + diagnostics)
  - results/m4_ground_truth.bin   (separate simulation ground-truth file)

Verifies:
  - Magic "UAVLOG02", schema version == 2, header IEEE 802.3 CRC-32
  - Per-record IEEE 802.3 CRC-32 (zlib.crc32) over 16 B frame header + payload
  - Strict sequence continuity (0 gaps)

Outputs:
  - Console summary: per-stream counts, kB/s bandwidth breakdown, RMS & max
    estimation error vs ground truth
  - results/m4_replay_analysis.png (3-panel engineering summary figure)
"""

from __future__ import annotations

import argparse
import struct
import sys
import zlib
from pathlib import Path
from typing import Any, Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


MAGIC = b"UAVLOG02"
SCHEMA_VERSION = 2

FILE_HEADER_FMT = "<8sHHIIIQI"
FILE_HEADER_BYTES = struct.calcsize(FILE_HEADER_FMT)       # 36 B (32 B body + 4 B CRC32)
FILE_HEADER_BODY_BYTES = 32

FRAME_HEADER_FMT = "<HHIQ"
FRAME_HEADER_BYTES = struct.calcsize(FRAME_HEADER_FMT)     # 16 B
FRAME_TRAILER_FMT = "<I"
FRAME_TRAILER_BYTES = struct.calcsize(FRAME_TRAILER_FMT)   # 4 B
FRAME_OVERHEAD_BYTES = FRAME_HEADER_BYTES + FRAME_TRAILER_BYTES

RECORD_NAMES: Dict[int, str] = {
    1: "ImuInput",
    2: "AidingInput",
    3: "RangeInput",
    4: "StateEstimate",
    5: "ModeTransition",
    6: "ControlOutput",
    7: "TaskExecRecord",
    8: "FaultEvent",
    9: "CommDiag",
    10: "GroundTruth",
}

PAYLOAD_FORMATS: Dict[int, str] = {
    1: "<Q3h3hhHII",        # 32 B
    2: "<QQBBHI3f",         # 36 B
    3: "<QQBBHfff16H16B",   # 80 B
    4: "<Q3f3f4fffII",      # 64 B
    5: "<QIBBBB",           # 16 B
    6: "<Q4fBBBB",          # 28 B
    7: "<BBHIQQQ",          # 32 B
    8: "<QBBHI",            # 16 B
    9: "<QIIIQ",            # 28 B
    10: "<Q3f3fffffB",      # 49 B
}

FLIGHT_MODE_NAMES: Dict[int, str] = {
    0: "INITIALIZING",
    1: "DISARMED",
    2: "ARMED",
    3: "TAKEOFF",
    4: "INSPECTION",
    5: "HOLD",
    6: "DEGRADED",
    7: "LANDING",
    8: "FAULT_LATCHED",
}


def decode_binary_log(path: Path) -> Dict[str, Any]:
    raw = path.read_bytes()
    if len(raw) < FILE_HEADER_BYTES:
        raise ValueError(f"{path}: truncated file header ({len(raw)} < {FILE_HEADER_BYTES} B)")

    magic, schema_ver, flags, cfg_hash, prng_seed, build_id, start_us, hdr_crc = (
        struct.unpack_from(FILE_HEADER_FMT, raw, 0)
    )
    if magic != MAGIC:
        raise ValueError(f"{path}: invalid magic {magic!r} (expected {MAGIC!r})")
    if schema_ver != SCHEMA_VERSION:
        raise ValueError(f"{path}: unsupported schema version {schema_ver} (expected {SCHEMA_VERSION})")

    calc_hdr_crc = zlib.crc32(raw[:FILE_HEADER_BODY_BYTES]) & 0xFFFFFFFF
    if calc_hdr_crc != hdr_crc:
        raise ValueError(
            f"{path}: file header CRC32 mismatch (got 0x{hdr_crc:08X}, expected 0x{calc_hdr_crc:08X})"
        )

    header = {
        "magic": magic.decode("ascii"),
        "schema_version": schema_ver,
        "flags": flags,
        "config_hash": cfg_hash,
        "prng_seed": prng_seed,
        "build_id": build_id,
        "start_time_us": start_us,
        "header_crc32": hdr_crc,
    }

    counts: Dict[int, int] = {k: 0 for k in RECORD_NAMES}
    bytes_by_type: Dict[int, int] = {k: 0 for k in RECORD_NAMES}

    states: List[Tuple[int, float, float, float, float, float, float, float, float]] = []
    modes: List[Tuple[int, int, int, int, int, int]] = []
    controls: List[Tuple[int, float, float, float, float, int, int, int, int]] = []
    truths: List[Tuple[int, float, float, float, float, float, float, float, float, float, float, int]] = []

    offset = FILE_HEADER_BYTES
    total_records = 0
    crc_errors = 0
    sequence_gaps = 0
    prev_seq = None
    first_ts_us = None
    last_ts_us = None

    while offset < len(raw):
        if offset + FRAME_OVERHEAD_BYTES > len(raw):
            raise ValueError(f"{path}: truncated record frame at byte offset {offset}")

        rec_type, payload_len, seq, ts_us = struct.unpack_from(FRAME_HEADER_FMT, raw, offset)
        frame_len = FRAME_OVERHEAD_BYTES + payload_len
        if offset + frame_len > len(raw):
            raise ValueError(f"{path}: truncated record payload at byte offset {offset}")

        frame_body = raw[offset : offset + FRAME_HEADER_BYTES + payload_len]
        (stored_crc,) = struct.unpack_from(FRAME_TRAILER_FMT, raw, offset + FRAME_HEADER_BYTES + payload_len)
        calc_crc = zlib.crc32(frame_body) & 0xFFFFFFFF
        if calc_crc != stored_crc:
            crc_errors += 1
            offset += frame_len
            continue

        if prev_seq is not None and seq != (prev_seq + 1):
            sequence_gaps += (seq - prev_seq - 1) if seq > prev_seq else 1
        prev_seq = seq

        if first_ts_us is None:
            first_ts_us = ts_us
        last_ts_us = ts_us if last_ts_us is None else max(last_ts_us, ts_us)

        total_records += 1
        counts[rec_type] = counts.get(rec_type, 0) + 1
        bytes_by_type[rec_type] = bytes_by_type.get(rec_type, 0) + frame_len

        payload_off = offset + FRAME_HEADER_BYTES
        fmt = PAYLOAD_FORMATS.get(rec_type)
        if fmt is not None:
            expected_len = struct.calcsize(fmt)
            if payload_len != expected_len:
                raise ValueError(
                    f"{path}: record type {rec_type} payload length {payload_len} != {expected_len}"
                )
            if rec_type == 4:
                vals = struct.unpack_from(fmt, raw, payload_off)
                # t_us, px, py, pz, vx, vy, vz, qw, qx, qy, qz, h_agl, h_terr, caps, reset_ep
                states.append((ts_us, vals[1], vals[2], vals[3], vals[4], vals[5], vals[6], vals[11], vals[12]))
            elif rec_type == 5:
                vals = struct.unpack_from(fmt, raw, payload_off)
                # t_us, mode_epoch, mode, armed, mission, fault_code
                modes.append((ts_us, vals[1], vals[2], vals[3], vals[4], vals[5]))
            elif rec_type == 6:
                vals = struct.unpack_from(fmt, raw, payload_off)
                # t_us, m0, m1, m2, m3, sat, reject, fallback, armed
                controls.append((ts_us, vals[1], vals[2], vals[3], vals[4], vals[5], vals[6], vals[7], vals[8]))
            elif rec_type == 10:
                vals = struct.unpack_from(fmt, raw, payload_off)
                # t_us, px, py, pz, vx, vy, vz, roll, pitch, yaw, agl, collided
                truths.append(
                    (ts_us, vals[1], vals[2], vals[3], vals[4], vals[5], vals[6],
                     vals[7], vals[8], vals[9], vals[10], vals[11])
                )

        offset += frame_len

    span_s = ((last_ts_us - first_ts_us) * 1e-6) if (first_ts_us is not None and last_ts_us is not None and last_ts_us > first_ts_us) else 0.0

    return {
        "header": header,
        "file_bytes": len(raw),
        "total_records": total_records,
        "crc_errors": crc_errors,
        "sequence_gaps": sequence_gaps,
        "counts": counts,
        "bytes_by_type": bytes_by_type,
        "span_s": span_s,
        "states": states,
        "modes": modes,
        "controls": controls,
        "truths": truths,
    }


def compute_estimation_errors(
    flight: Dict[str, Any], gt: Dict[str, Any]
) -> Dict[str, float]:
    if not flight["states"] or not gt["truths"]:
        return {}

    st_arr = np.asarray(flight["states"], dtype=np.float64)
    gt_arr = np.asarray(gt["truths"], dtype=np.float64)

    t_st = st_arr[:, 0]
    t_gt = gt_arr[:, 0]

    # Align ground truth to state estimate timestamps via linear interpolation
    gt_px = np.interp(t_st, t_gt, gt_arr[:, 1])
    gt_py = np.interp(t_st, t_gt, gt_arr[:, 2])
    gt_pz = np.interp(t_st, t_gt, gt_arr[:, 3])
    gt_vx = np.interp(t_st, t_gt, gt_arr[:, 4])
    gt_vy = np.interp(t_st, t_gt, gt_arr[:, 5])
    gt_vz = np.interp(t_st, t_gt, gt_arr[:, 6])

    ep_x = st_arr[:, 1] - gt_px
    ep_y = st_arr[:, 2] - gt_py
    ep_z = st_arr[:, 3] - gt_pz
    pos_3d = np.sqrt(ep_x**2 + ep_y**2 + ep_z**2)

    ev_x = st_arr[:, 4] - gt_vx
    ev_y = st_arr[:, 5] - gt_vy
    ev_z = st_arr[:, 6] - gt_vz
    vel_3d = np.sqrt(ev_x**2 + ev_y**2 + ev_z**2)

    return {
        "pos_3d_rms_m": float(np.sqrt(np.mean(pos_3d**2))),
        "pos_3d_max_m": float(np.max(pos_3d)),
        "pos_x_rms_m": float(np.sqrt(np.mean(ep_x**2))),
        "pos_y_rms_m": float(np.sqrt(np.mean(ep_y**2))),
        "alt_rms_m": float(np.sqrt(np.mean(ep_z**2))),
        "alt_max_m": float(np.max(np.abs(ep_z))),
        "vel_3d_rms_mps": float(np.sqrt(np.mean(vel_3d**2))),
        "vel_3d_max_mps": float(np.max(vel_3d)),
    }


def save_analysis_plot(
    flight: Dict[str, Any],
    gt: Dict[str, Any],
    errors: Dict[str, float],
    out_path: Path,
) -> None:
    plt.rcParams.update(
        {
            "font.size": 9.5,
            "axes.titlesize": 10.5,
            "axes.titleweight": "bold",
            "axes.labelsize": 9.5,
            "legend.fontsize": 8.2,
            "axes.grid": True,
            "grid.alpha": 0.3,
            "grid.linestyle": "--",
        }
    )

    t0_us = float(flight["header"]["start_time_us"])
    st_arr = np.asarray(flight["states"], dtype=np.float64)
    gt_arr = np.asarray(gt["truths"], dtype=np.float64)
    ctrl_arr = np.asarray(flight["controls"], dtype=np.float64)
    mode_list = flight["modes"]

    t_st = (st_arr[:, 0] - t0_us) * 1e-6
    t_gt = (gt_arr[:, 0] - t0_us) * 1e-6
    t_ctrl = (ctrl_arr[:, 0] - t0_us) * 1e-6

    fig, axes = plt.subplots(3, 1, figsize=(13.5, 11.4), dpi=150)
    fig.subplots_adjust(top=0.925, hspace=0.40)

    # ------------------------------------------------------------------
    # Panel 1: Ground Truth vs Logged Estimated Trajectory & Altitude
    # ------------------------------------------------------------------
    ax1 = axes[0]
    ax1.plot(t_gt, gt_arr[:, 1], color="#0f172a", lw=2.0, label="Truth X [m]")
    ax1.plot(t_st, st_arr[:, 1], color="#2563eb", lw=1.4, ls="--", label="Logged Est X [m]")
    ax1.plot(t_gt, gt_arr[:, 2], color="#475569", lw=1.8, label="Truth Y [m]")
    ax1.plot(t_st, st_arr[:, 2], color="#0891b2", lw=1.4, ls="--", label="Logged Est Y [m]")
    ax1.plot(t_gt, -gt_arr[:, 3], color="#15803d", lw=2.0, label="Truth Altitude (-Z) [m]")
    ax1.plot(t_st, -st_arr[:, 3], color="#ea580c", lw=1.4, ls=":", label="Logged Est Altitude (-Z) [m]")

    if errors:
        box_txt = (
            f"3D Pos RMS: {errors['pos_3d_rms_m']:.3f} m  |  Max: {errors['pos_3d_max_m']:.3f} m\n"
            f"Alt RMS:    {errors['alt_rms_m']:.3f} m  |  Vel RMS: {errors['vel_3d_rms_mps']:.3f} m/s"
        )
        ax1.text(
            0.015,
            0.94,
            box_txt,
            transform=ax1.transAxes,
            va="top",
            ha="left",
            fontsize=8.4,
            family="monospace",
            bbox=dict(boxstyle="round,pad=0.32", fc="#f8fafc", ec="#94a3b8", alpha=0.92),
        )

    ax1.set_title("1. Ground Truth vs Logged Estimated Trajectory & Altitude (Local NED)")
    ax1.set_xlabel("Mission Time [s]")
    ax1.set_ylabel("Position / Altitude [m]")
    ymax = max(float(np.max(gt_arr[:, 1])), float(np.max(st_arr[:, 1])), 2.0)
    ax1.set_ylim(-0.8, ymax * 1.26)
    ax1.legend(loc="upper right", ncol=3, framealpha=0.92)

    # ------------------------------------------------------------------
    # Panel 2: Discrete Mode Timeline & 4-Motor Control Outputs
    # ------------------------------------------------------------------
    ax2 = axes[1]
    motor_colors = ["#1d4ed8", "#dc2626", "#16a34a", "#9333ea"]
    for idx in range(4):
        ax2.plot(
            t_ctrl,
            ctrl_arr[:, 1 + idx],
            color=motor_colors[idx],
            lw=1.15,
            alpha=0.88,
            label=f"Motor {idx} cmd",
        )
    ax2.set_ylim(-0.05, 1.05)
    ax2.set_xlabel("Mission Time [s]")
    ax2.set_ylabel("Normalized Motor Cmd [0..1]")

    ax2_mode = ax2.twinx()
    if mode_list:
        m_t = [(m[0] - t0_us) * 1e-6 for m in mode_list]
        m_v = [m[2] for m in mode_list]
        # Extend final mode state to end of mission timeline for clean step plot
        m_t.append(float(t_ctrl[-1]) if len(t_ctrl) > 0 else m_t[-1])
        m_v.append(m_v[-1])
        ax2_mode.step(
            m_t,
            m_v,
            where="post",
            color="#0f172a",
            lw=2.0,
            ls="-.",
            label="Flight Mode",
        )
        for mt, mv in zip(m_t[:-1], m_v[:-1]):
            ax2_mode.axvline(mt, color="#64748b", lw=0.8, ls=":", alpha=0.6)
            ax2_mode.text(
                mt + 0.08,
                mv + 0.18,
                FLIGHT_MODE_NAMES.get(mv, str(mv)),
                fontsize=7.4,
                fontweight="bold",
                color="#0f172a",
                bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="none", alpha=0.78),
            )
    ax2_mode.set_ylim(-0.5, 8.8)
    ax2_mode.set_yticks(list(FLIGHT_MODE_NAMES.keys()))
    ax2_mode.set_yticklabels([FLIGHT_MODE_NAMES[k] for k in FLIGHT_MODE_NAMES], fontsize=7.5)
    ax2_mode.set_ylabel("Supervisor Flight Mode")
    ax2_mode.grid(False)

    h1, l1 = ax2.get_legend_handles_labels()
    h2, l2 = ax2_mode.get_legend_handles_labels()
    ax2.legend(h1 + h2, l1 + l2, loc="lower right", ncol=5, framealpha=0.92)
    ax2.set_title("2. Logged Flight Mode Transitions & Quad-X Motor Control Outputs")

    # ------------------------------------------------------------------
    # Panel 3: Per-Stream Logging Bandwidth Breakdown (kB/s)
    # ------------------------------------------------------------------
    ax3 = axes[2]
    span_s = max(flight["span_s"], 1e-6)
    active_types = [k for k in sorted(RECORD_NAMES) if flight["bytes_by_type"].get(k, 0) > 0]
    labels = [RECORD_NAMES[k] for k in active_types]
    bw_kbps = [(flight["bytes_by_type"][k] / 1000.0) / span_s for k in active_types]
    total_bw = (flight["file_bytes"] / 1000.0) / span_s

    order = np.argsort(bw_kbps)
    labels_sorted = [labels[i] for i in order]
    bw_sorted = [bw_kbps[i] for i in order]

    palette = plt.cm.viridis(np.linspace(0.22, 0.85, max(len(labels_sorted), 1)))
    bars = ax3.barh(labels_sorted, bw_sorted, color=palette, edgecolor="#1e293b", linewidth=0.8)
    for bar, bw in zip(bars, bw_sorted):
        pct = (100.0 * bw / total_bw) if total_bw > 0 else 0.0
        ax3.text(
            bw + max(bw_sorted) * 0.015,
            bar.get_y() + bar.get_height() * 0.5,
            f"{bw:.2f} kB/s ({pct:.1f}%)",
            va="center",
            ha="left",
            fontsize=8.3,
            fontweight="bold",
            color="#0f172a",
        )
    ax3.set_xlim(0.0, max(bw_sorted) * 1.28 if bw_sorted else 1.0)
    ax3.set_xlabel("Average Logging Bandwidth [kB/s]")
    ax3.set_title(
        f"3. Per-Stream Binary Logging Bandwidth Breakdown  "
        f"(Total: {total_bw:.2f} kB/s, {flight['total_records']} records, "
        f"CRC errors={flight['crc_errors']}, Seq gaps={flight['sequence_gaps']})"
    )

    fig.suptitle(
        f"Phase 12: UAVLOG02 Structured Binary Flight Log & Ground-Truth Analysis  "
        f"(seed={flight['header']['prng_seed']}, cfg_hash=0x{flight['header']['config_hash']:08X})",
        fontsize=12.2,
        fontweight="bold",
        y=0.985,
    )

    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def main() -> int:
    impl_root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(
        description="Decode, verify, and plot UAVLOG02 binary flight & ground-truth logs."
    )
    parser.add_argument(
        "--flight-log",
        type=Path,
        default=impl_root / "results/m4_flight_log.bin",
        help="Path to binary flight log (default: implementation/results/m4_flight_log.bin)",
    )
    parser.add_argument(
        "--ground-truth",
        type=Path,
        default=impl_root / "results/m4_ground_truth.bin",
        help="Path to separate binary ground-truth log (default: implementation/results/m4_ground_truth.bin)",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=impl_root / "results/m4_replay_analysis.png",
        help="Output 3-panel PNG figure (default: implementation/results/m4_replay_analysis.png)",
    )
    args = parser.parse_args()

    if not args.flight_log.exists():
        print(f"ERROR: Flight log not found: {args.flight_log}", file=sys.stderr)
        return 1
    if not args.ground_truth.exists():
        print(f"ERROR: Ground-truth log not found: {args.ground_truth}", file=sys.stderr)
        return 1

    flight = decode_binary_log(args.flight_log)
    gt = decode_binary_log(args.ground_truth)
    errors = compute_estimation_errors(flight, gt)

    hdr = flight["header"]
    span_s = max(flight["span_s"], 1e-6)
    total_bw = (flight["file_bytes"] / 1000.0) / span_s

    print("====================================================================")
    print("  UAVLOG02 Binary Flight Log Integrity & Bandwidth Report (Python)")
    print("====================================================================")
    print(f"Flight log     : {args.flight_log} ({flight['file_bytes']} bytes)")
    print(f"Ground truth   : {args.ground_truth} ({gt['file_bytes']} bytes)")
    print(
        f"Header         : magic={hdr['magic']} schema=v{hdr['schema_version']} "
        f"flags=0x{hdr['flags']:04X} seed={hdr['prng_seed']} "
        f"cfg_hash=0x{hdr['config_hash']:08X} build=0x{hdr['build_id']:08X}"
    )
    print(
        f"Flight check   : records={flight['total_records']}, "
        f"crc_errors={flight['crc_errors']}, seq_gaps={flight['sequence_gaps']}, "
        f"span={flight['span_s']:.3f} s"
    )
    print(
        f"GT check       : records={gt['total_records']}, "
        f"crc_errors={gt['crc_errors']}, seq_gaps={gt['sequence_gaps']}"
    )
    print("")
    print(f"{'Record Stream':<18}{'Count':>10}{'Bytes':>12}{'Rate [Hz]':>11}{'BW [kB/s]':>12}")
    print("-" * 63)
    for k in sorted(RECORD_NAMES):
        cnt = flight["counts"].get(k, 0)
        nbytes = flight["bytes_by_type"].get(k, 0)
        if cnt == 0:
            continue
        hz = cnt / span_s
        kbps = (nbytes / 1000.0) / span_s
        print(f"{RECORD_NAMES[k]:<18}{cnt:>10}{nbytes:>12}{hz:>11.1f}{kbps:>12.2f}")
    print("-" * 63)
    print(f"{'TOTAL (incl hdr)':<18}{flight['total_records']:>10}{flight['file_bytes']:>12}{'':>11}{total_bw:>12.2f}")
    print("")

    if errors:
        print("Estimation Error vs Separate Ground Truth:")
        print(f"  3D Position RMS / Max : {errors['pos_3d_rms_m']:.4f} m / {errors['pos_3d_max_m']:.4f} m")
        print(f"  X / Y / Alt RMS       : {errors['pos_x_rms_m']:.4f} m / {errors['pos_y_rms_m']:.4f} m / {errors['alt_rms_m']:.4f} m")
        print(f"  Altitude Max Error    : {errors['alt_max_m']:.4f} m")
        print(f"  3D Velocity RMS / Max : {errors['vel_3d_rms_mps']:.4f} m/s / {errors['vel_3d_max_mps']:.4f} m/s")
        print("")

    save_analysis_plot(flight, gt, errors, args.out)
    print(f"Saved 3-panel analysis figure to {args.out}")

    if flight["crc_errors"] != 0 or flight["sequence_gaps"] != 0:
        return 1
    if gt["crc_errors"] != 0 or gt["sequence_gaps"] != 0:
        return 1
    if flight["counts"].get(10, 0) != 0:
        print("ERROR: GroundTruth records found inside flight log!", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
