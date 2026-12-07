#!/usr/bin/env python3
"""Plot Milestone 2 Ground Truth vs Synthetic Sensor Observations.

Reads:
  - results/m2_ground_truth.csv
  - results/m2_synthetic_sensors.csv

Writes:
  - results/m2_truth_vs_sensors.png (5-panel engineering summary figure)
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import sys
from pathlib import Path
from typing import Any, Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.gridspec as gridspec
import matplotlib.patches as patches
import matplotlib.pyplot as plt
import numpy as np


def parse_ground_truth(path: Path) -> Tuple[Dict[str, Any], Dict[str, np.ndarray]]:
    meta: Dict[str, Any] = {
        "scenario": "unknown",
        "seed": "unknown",
        "pillar": False,
        "room_bounds": None,
        "obstacles": [],
        "mag_zones": [],
        "flow_dropouts": [],
    }
    data_lines: List[str] = []

    with path.open("r", encoding="utf-8") as f:
        for raw in f:
            line = raw.strip()
            if not line:
                continue
            if line.startswith("#"):
                body = line[1:].strip()
                parts = [p.strip() for p in body.split(",")]
                if not parts:
                    continue
                tag = parts[0]
                if tag == "meta":
                    for kv in parts[1:]:
                        if "=" in kv:
                            k, v = kv.split("=", 1)
                            k = k.strip()
                            v = v.strip()
                            if k == "pillar":
                                meta["pillar"] = v in ("1", "true", "True")
                            else:
                                meta[k] = v
                elif tag == "room_bounds" and len(parts) >= 7:
                    meta["room_bounds"] = (
                        float(parts[1]),
                        float(parts[2]),
                        float(parts[3]),
                        float(parts[4]),
                        float(parts[5]),
                        float(parts[6]),
                    )
                elif tag == "obstacle" and len(parts) >= 9:
                    meta["obstacles"].append(
                        {
                            "name": parts[1],
                            "min_x": float(parts[2]),
                            "min_y": float(parts[3]),
                            "min_z": float(parts[4]),
                            "max_x": float(parts[5]),
                            "max_y": float(parts[6]),
                            "max_z": float(parts[7]),
                            "is_pallet": parts[8] in ("1", "true", "True"),
                        }
                    )
                elif tag == "mag_zone" and len(parts) >= 8:
                    meta["mag_zones"].append(
                        {
                            "name": parts[1],
                            "cx": float(parts[2]),
                            "cy": float(parts[3]),
                            "cz": float(parts[4]),
                            "radius_m": float(parts[5]),
                            "yaw_bias_rad": float(parts[6]),
                            "field_norm_err": float(parts[7]),
                        }
                    )
                elif tag == "flow_dropout" and len(parts) >= 3:
                    meta["flow_dropouts"].append((float(parts[1]), float(parts[2])))
            else:
                data_lines.append(line)

    if len(data_lines) < 2:
        raise ValueError(f"Ground truth CSV has insufficient rows: {path}")

    reader = csv.DictReader(data_lines)
    cols: Dict[str, List[float]] = {name: [] for name in (reader.fieldnames or [])}
    for row in reader:
        for k, v in row.items():
            if k is not None:
                cols[k].append(float(v))

    arrays = {k: np.asarray(v, dtype=np.float64) for k, v in cols.items()}
    return meta, arrays


def parse_sensors(path: Path) -> Dict[str, Dict[str, np.ndarray]]:
    by_sensor: Dict[str, Dict[str, List[float]]] = {}
    numeric_cols = [
        "sample_time_s",
        "publish_time_s",
        "valid",
        "quality",
        "v0",
        "v1",
        "v2",
        "min_range_m",
        "occupied_zones",
    ]

    data_lines: List[str] = []
    with path.open("r", encoding="utf-8") as f:
        for raw in f:
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            data_lines.append(line)

    if len(data_lines) < 2:
        raise ValueError(f"Synthetic sensors CSV has insufficient rows: {path}")

    reader = csv.DictReader(data_lines)
    for row in reader:
        stype = row["sensor_type"].strip()
        if stype not in by_sensor:
            by_sensor[stype] = {c: [] for c in numeric_cols}
        bucket = by_sensor[stype]
        for c in numeric_cols:
            bucket[c].append(float(row[c]))

    result: Dict[str, Dict[str, np.ndarray]] = {}
    for stype, cols in by_sensor.items():
        result[stype] = {c: np.asarray(vals, dtype=np.float64) for c, vals in cols.items()}
    return result


def contiguous_spans(t: np.ndarray, mask: np.ndarray) -> List[Tuple[float, float]]:
    spans: List[Tuple[float, float]] = []
    in_span = False
    start = 0.0
    for i, flag in enumerate(mask):
        if flag and not in_span:
            start = float(t[i])
            in_span = True
        elif not flag and in_span:
            spans.append((start, float(t[i - 1])))
            in_span = False
    if in_span and len(t) > 0:
        spans.append((start, float(t[-1])))
    return spans


def plot_figure(
    meta: Dict[str, Any],
    gt: Dict[str, np.ndarray],
    sensors: Dict[str, Dict[str, np.ndarray]],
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

    fig = plt.figure(figsize=(15.5, 11.2), dpi=150)
    gs = gridspec.GridSpec(3, 2, height_ratios=[1.15, 1.0, 0.92], hspace=0.34, wspace=0.22)

    t_gt = gt["time_s"]
    pos_x = gt["pos_x_m"]
    pos_y = gt["pos_y_m"]
    alt_true = -gt["pos_z_m"]
    agl_true = gt["true_agl_m"]
    floor_elev = gt["floor_elev_ned_m"]
    vx_true = gt["vel_x_mps"]
    yaw_deg_true = np.rad2deg(gt["yaw_rad"])
    min_clr = gt["min_clearance_m"]
    mag_bias_rad = gt["mag_yaw_bias_rad"]
    mag_norm_err = gt["mag_field_norm_err"]

    pallet_spans = contiguous_spans(t_gt, floor_elev < -0.1)
    mag_spans = contiguous_spans(t_gt, (np.abs(mag_bias_rad) > 0.02) | (mag_norm_err > 0.05))

    # ------------------------------------------------------------------
    # Panel 1: Top-Down Warehouse Map + Trajectory (Local NED X vs Y)
    # ------------------------------------------------------------------
    ax_map = fig.add_subplot(gs[0, 0])
    seen_labels = set()

    if meta["room_bounds"] is not None:
        rx0, ry0, _rz0, rx1, ry1, _rz1 = meta["room_bounds"]
        room_rect = patches.Rectangle(
            (rx0, ry0),
            rx1 - rx0,
            ry1 - ry0,
            facecolor="#f8fafc",
            edgecolor="#1e293b",
            linewidth=2.0,
            linestyle="-",
            label="Warehouse Walls",
            zorder=0,
        )
        ax_map.add_patch(room_rect)
        seen_labels.add("Warehouse Walls")

    for obs in meta["obstacles"]:
        w = obs["max_x"] - obs["min_x"]
        h = obs["max_y"] - obs["min_y"]
        # Skip ceiling/floor slabs if they span the entire room in XY
        if w > 12.0 and h > 6.0:
            continue
        name_l = obs["name"].lower()
        if obs["is_pallet"]:
            fc, ec, hatch, lbl = "#e8c27a", "#9e6b16", "///", "Pallet (1.0 m step)"
        elif "pillar" in name_l:
            fc, ec, hatch, lbl = "#e05a47", "#7d1d12", "xxx", "Unexpected Pillar"
        elif "wall" in name_l:
            fc, ec, hatch, lbl = "#4a5568", "#1a202c", None, "Warehouse Wall"
        else:
            fc, ec, hatch, lbl = "#94a3b8", "#334155", None, "Rack / Duct / Structure"

        legend_lbl = lbl if lbl not in seen_labels else None
        seen_labels.add(lbl)
        rect = patches.Rectangle(
            (obs["min_x"], obs["min_y"]),
            w,
            h,
            facecolor=fc,
            edgecolor=ec,
            linewidth=1.1,
            alpha=0.72,
            hatch=hatch,
            label=legend_lbl,
        )
        ax_map.add_patch(rect)
        if obs["is_pallet"] or "pillar" in name_l:
            cx = 0.5 * (obs["min_x"] + obs["max_x"])
            cy = 0.5 * (obs["min_y"] + obs["max_y"])
            label_y = (obs["min_y"] - 0.55) if obs["is_pallet"] else (obs["max_y"] + 0.55)
            ax_map.text(
                cx,
                label_y,
                obs["name"],
                ha="center",
                va="center",
                fontsize=7.5,
                fontweight="bold",
                color="#1f2937",
                bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.8),
            )

    for mz in meta["mag_zones"]:
        lbl = "Magnetic Anomaly Zone"
        legend_lbl = lbl if lbl not in seen_labels else None
        seen_labels.add(lbl)
        circ = patches.Circle(
            (mz["cx"], mz["cy"]),
            mz["radius_m"],
            facecolor="#c084fc",
            edgecolor="#6b21a8",
            linestyle="--",
            linewidth=1.3,
            alpha=0.25,
            label=legend_lbl,
        )
        ax_map.add_patch(circ)
        ax_map.text(
            mz["cx"],
            mz["cy"] + mz["radius_m"] + 0.35,
            mz["name"],
            ha="center",
            va="center",
            fontsize=7.5,
            color="#581c87",
            fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="none", alpha=0.75),
        )

    ax_map.plot(pos_x, pos_y, color="#1d4ed8", linewidth=2.2, label="True Trajectory", zorder=5)
    ax_map.scatter([pos_x[0]], [pos_y[0]], color="#16a34a", s=55, marker="o", zorder=6, label="Start")
    ax_map.scatter([pos_x[-1]], [pos_y[-1]], color="#dc2626", s=65, marker="X", zorder=6, label="End")

    ax_map.set_title("1. Top-Down Warehouse Map & Ground-Truth Trajectory (Local NED)")
    ax_map.set_xlabel("North / Forward X [m]")
    ax_map.set_ylabel("East / Right Y [m]")
    ax_map.set_aspect("equal", adjustable="datalim")
    if meta["room_bounds"] is not None:
        rx0, ry0, _rz0, rx1, ry1, _rz1 = meta["room_bounds"]
        ax_map.set_xlim(rx0 - 0.8, rx1 + 0.8)
        ax_map.set_ylim(ry0 - 0.8, ry1 + 2.3)
    else:
        ax_map.margins(x=0.06, y=0.18)
    ax_map.legend(loc="upper center", ncol=3, framealpha=0.92, fontsize=7.6)

    # ------------------------------------------------------------------
    # Panel 2: Altitude vs Downward ToF AGL (1.0 m Pallet Step) & Baro Bias
    # ------------------------------------------------------------------
    ax_alt = fig.add_subplot(gs[0, 1])
    for idx, (s, e) in enumerate(pallet_spans):
        ax_alt.axvspan(s, e, color="#f59e0b", alpha=0.18, label="Over Pallet (1.0 m)" if idx == 0 else None)

    ax_alt.plot(t_gt, alt_true, color="#0f172a", linewidth=2.0, label="True Altitude (-Z_ned)")
    ax_alt.plot(t_gt, agl_true, color="#0d9488", linewidth=1.8, linestyle="--", label="True AGL")

    if "down_tof" in sensors:
        dt = sensors["down_tof"]
        vmask = dt["valid"] > 0.5
        ax_alt.scatter(
            dt["publish_time_s"][vmask],
            dt["v0"][vmask],
            color="#ea580c",
            s=12,
            alpha=0.85,
            label="Downward ToF AGL (pub time)",
            zorder=4,
        )
        imask = ~vmask
        if np.any(imask):
            ax_alt.scatter(
                dt["publish_time_s"][imask],
                np.zeros(np.sum(imask)),
                color="#b91c1c",
                marker="x",
                s=22,
                label="Downward ToF Invalid",
            )

    if "baro" in sensors:
        br = sensors["baro"]
        vmask = br["valid"] > 0.5
        ax_alt.plot(
            br["publish_time_s"][vmask],
            br["v0"][vmask],
            color="#be123c",
            linewidth=1.3,
            alpha=0.85,
            label="Barometer Altitude (biased+noisy)",
        )

    ax_alt.set_title("2. Altitude vs Downward ToF AGL (Pallet Step) & Barometer Bias")
    ax_alt.set_xlabel("Time [s]")
    ax_alt.set_ylabel("Height / Altitude [m]")
    ax_alt.legend(loc="lower right", framealpha=0.9)

    # ------------------------------------------------------------------
    # Panel 3: Truth Vx vs Optical Flow Vx (Dropout Window)
    # ------------------------------------------------------------------
    ax_vx = fig.add_subplot(gs[1, 0])
    for idx, (s, e) in enumerate(meta["flow_dropouts"]):
        ax_vx.axvspan(s, e, color="#ef4444", alpha=0.16, label="Optical Flow Dropout Window" if idx == 0 else None)

    ax_vx.plot(t_gt, vx_true, color="#0f172a", linewidth=2.0, label="Truth Vx (NED)")

    if "flow" in sensors:
        fl = sensors["flow"]
        vmask = fl["valid"] > 0.5
        imask = ~vmask
        vx_masked = np.where(vmask, fl["v0"], np.nan)
        ax_vx.plot(
            fl["publish_time_s"],
            vx_masked,
            color="#15803d",
            linewidth=1.1,
            marker=".",
            markersize=3.2,
            alpha=0.85,
            label="Optical Flow Vx (valid, pub time)",
        )
        if np.any(imask):
            ax_vx.scatter(
                fl["publish_time_s"][imask],
                fl["v0"][imask],
                color="#dc2626",
                marker="x",
                s=20,
                alpha=0.85,
                label=f"Optical Flow Dropped (n={int(np.sum(imask))})",
                zorder=5,
            )

    ax_vx.set_title("3. Ground-Truth Vx vs Optical Flow Vx (with Dropout Injection)")
    ax_vx.set_xlabel("Time [s]")
    ax_vx.set_ylabel("Forward Velocity Vx [m/s]")
    ax_vx.legend(loc="upper left", framealpha=0.9)

    # ------------------------------------------------------------------
    # Panel 4: Truth Yaw vs Magnetometer Yaw & Magnetic Anomaly Zone
    # ------------------------------------------------------------------
    ax_yaw = fig.add_subplot(gs[1, 1])
    for idx, (s, e) in enumerate(mag_spans):
        ax_yaw.axvspan(s, e, color="#a855f7", alpha=0.18, label="Magnetic Anomaly Zone" if idx == 0 else None)

    ax_yaw.plot(t_gt, yaw_deg_true, color="#0f172a", linewidth=2.0, label="Truth Yaw [deg]")

    if "mag" in sensors:
        mg = sensors["mag"]
        vmask = mg["valid"] > 0.5
        mag_yaw_deg = np.rad2deg(mg["v0"])
        ax_yaw.plot(
            mg["publish_time_s"][vmask],
            mag_yaw_deg[vmask],
            color="#7e22ce",
            linewidth=1.2,
            marker=".",
            markersize=3.5,
            alpha=0.85,
            label="Magnetometer Yaw (pub time)",
        )
        # Overlay field norm error on secondary axis for anomaly visibility
        ax_err = ax_yaw.twinx()
        ax_err.plot(
            mg["publish_time_s"][vmask],
            mg["v1"][vmask],
            color="#d97706",
            linewidth=1.1,
            linestyle=":",
            alpha=0.9,
            label="Mag Field Norm Err",
        )
        ax_err.set_ylabel("Field Norm Error [rel]", color="#b45309")
        ax_err.tick_params(axis="y", labelcolor="#b45309")
        ax_err.grid(False)

        h1, l1 = ax_yaw.get_legend_handles_labels()
        h2, l2 = ax_err.get_legend_handles_labels()
        ax_yaw.legend(h1 + h2, l1 + l2, loc="upper left", framealpha=0.9)
    else:
        ax_yaw.legend(loc="upper left", framealpha=0.9)

    ax_yaw.set_title("4. Truth Yaw vs Magnetometer Yaw & Switchgear Magnetic Anomaly")
    ax_yaw.set_xlabel("Time [s]")
    ax_yaw.set_ylabel("Yaw [deg]")

    # ------------------------------------------------------------------
    # Panel 5: Forward Multizone ToF Range vs True Min Clearance
    # ------------------------------------------------------------------
    ax_tof = fig.add_subplot(gs[2, :])
    ax_tof.plot(t_gt, min_clr, color="#0f172a", linewidth=1.8, linestyle="--", label="True Min 3D Obstacle Clearance [m]")
    ax_tof.axhline(0.60, color="#dc2626", linewidth=1.1, linestyle=":", label="Vehicle Safety Margin (0.60 m)")

    if "multizone_tof" in sensors:
        mz = sensors["multizone_tof"]
        vmask = mz["valid"] > 0.5
        ax_tof.plot(
            mz["publish_time_s"][vmask],
            mz["min_range_m"][vmask],
            color="#0284c7",
            linewidth=1.6,
            marker="o",
            markersize=3.0,
            label="Forward 4x4 Multizone ToF Min Range [m]",
        )
        ax_occ = ax_tof.twinx()
        ax_occ.fill_between(
            mz["publish_time_s"][vmask],
            0.0,
            mz["occupied_zones"][vmask],
            color="#0284c7",
            alpha=0.14,
            step="post",
            label="Occupied Zones (out of 16)",
        )
        ax_occ.set_ylim(0, 17.5)
        ax_occ.set_ylabel("Occupied Zones [0..16]", color="#0369a1")
        ax_occ.tick_params(axis="y", labelcolor="#0369a1")
        ax_occ.grid(False)

        h1, l1 = ax_tof.get_legend_handles_labels()
        h2, l2 = ax_occ.get_legend_handles_labels()
        ax_tof.legend(h1 + h2, l1 + l2, loc="upper right", ncol=2, framealpha=0.9)
    else:
        ax_tof.legend(loc="upper right", framealpha=0.9)

    ax_tof.set_title("5. Forward 4x4 Multizone ToF Minimum Range & Occupied Zone Count vs True Clearance")
    ax_tof.set_xlabel("Time [s]")
    ax_tof.set_ylabel("Range / Clearance [m]")
    ax_tof.set_ylim(bottom=0.0)

    pillar_tag = "enabled" if meta["pillar"] else "disabled"
    fig.suptitle(
        f"Milestone 2: Ground Truth vs Synthetic Sensor Observations  "
        f"(scenario={meta['scenario']}, seed={meta['seed']}, pillar={pillar_tag})",
        fontsize=12.5,
        fontweight="bold",
        y=0.985,
    )

    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    plt.close(fig)


def main() -> int:
    impl_root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description="Plot M2 ground truth vs synthetic sensors.")
    parser.add_argument(
        "--truth",
        type=Path,
        default=impl_root / "results/m2_ground_truth.csv",
        help="Path to ground truth CSV",
    )
    parser.add_argument(
        "--sensors",
        type=Path,
        default=impl_root / "results/m2_synthetic_sensors.csv",
        help="Path to synthetic sensors CSV",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=impl_root / "results/m2_truth_vs_sensors.png",
        help="Output PNG path",
    )
    args = parser.parse_args()

    if not args.truth.exists():
        print(f"ERROR: ground truth file not found: {args.truth}", file=sys.stderr)
        return 1
    if not args.sensors.exists():
        print(f"ERROR: synthetic sensors file not found: {args.sensors}", file=sys.stderr)
        return 1

    meta, gt = parse_ground_truth(args.truth)
    sensors = parse_sensors(args.sensors)
    plot_figure(meta, gt, sensors, args.out)
    print(f"Saved truth-vs-sensor figure to {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
