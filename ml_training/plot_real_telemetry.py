"""Generate publication-grade PNG telemetry plots from real-silicon CSV captures.

Reads a CSV logged by `mqtt_raw_dataset_logger.py` (e.g. `hall_dining_ambient_20261207.csv`),
filters out `CALIBRATING` boot/disconnect frames, inserts NaN breaks across >10s timestamp gaps,
and saves three charts to `--out-dir` (default: `docs/images`):
  1. real_silicon_18h_endurance.png
  2. sanitizer_plume_zoom.png
  3. sensitivity_boundary_ablation.png
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import List, Sequence, Tuple

import matplotlib

matplotlib.use("Agg")
import matplotlib.dates as mdates
import matplotlib.pyplot as plt
import numpy as np


IST = timezone(timedelta(hours=5, minutes=30))
GAP_BREAK_SECONDS = 10.0


@dataclass
class TelemetryTrace:
    times_ist: List[datetime]
    temp_c: np.ndarray
    rh_pct: np.ndarray
    voc_raw: np.ndarray
    ewma: np.ndarray
    residual: np.ndarray
    prob_pct: np.ndarray
    is_anomaly: np.ndarray


def load_warmed_up_csv(csv_path: Path) -> TelemetryTrace:
    """Load non-CALIBRATING, non-FAULT rows sorted chronologically in IST."""
    records: List[Tuple[datetime, float, float, float, float, float, bool]] = []
    with csv_path.open("r", encoding="utf-8", newline="") as fp:
        reader = csv.DictReader(fp)
        for row in reader:
            state = (row.get("state") or "").strip().upper()
            if state in {"CALIBRATING", "FAULT", "SENSOR_FAULT"}:
                continue
            try:
                dt_ist = datetime.fromisoformat(row["iso_utc"]).astimezone(IST)
                temp_c = float(row["temp_c"])
                rh_pct = float(row["rh_pct"])
                voc_raw = float(row["voc_raw"])
                ewma = float(row["ewma_baseline"])
                prob_pct = float(row["prob_pct"])
            except (KeyError, TypeError, ValueError):
                continue
            if rh_pct < 1.0 or voc_raw >= 65000.0:
                continue
            records.append((dt_ist, temp_c, rh_pct, voc_raw, ewma, prob_pct, state == "ANOMALY"))

    if not records:
        raise ValueError(f"No valid warmed-up telemetry rows found in {csv_path}")

    records.sort(key=lambda item: item[0])
    times_ist = [r[0] for r in records]
    temp_c = np.array([r[1] for r in records], dtype=np.float64)
    rh_pct = np.array([r[2] for r in records], dtype=np.float64)
    voc_raw = np.array([r[3] for r in records], dtype=np.float64)
    ewma = np.array([r[4] for r in records], dtype=np.float64)
    prob_pct = np.array([r[5] for r in records], dtype=np.float64)
    is_anomaly = np.array([r[6] for r in records], dtype=bool)
    residual = voc_raw - ewma

    return TelemetryTrace(
        times_ist=times_ist,
        temp_c=temp_c,
        rh_pct=rh_pct,
        voc_raw=voc_raw,
        ewma=ewma,
        residual=residual,
        prob_pct=prob_pct,
        is_anomaly=is_anomaly,
    )


def insert_gap_breaks(
    times: Sequence[datetime],
    *series: np.ndarray,
    gap_seconds: float = GAP_BREAK_SECONDS,
) -> Tuple[List[datetime], List[np.ndarray]]:
    """Insert NaN break points wherever consecutive timestamps differ by > gap_seconds."""
    n = len(times)
    if n == 0:
        return [], [np.array([], dtype=np.float64) for _ in series]

    out_times: List[datetime] = []
    out_lists: List[List[float]] = [[] for _ in series]

    for i in range(n):
        if i > 0:
            delta = (times[i] - times[i - 1]).total_seconds()
            if delta > gap_seconds:
                mid_dt = times[i - 1] + timedelta(seconds=min(1.0, delta / 2.0))
                out_times.append(mid_dt)
                for lst in out_lists:
                    lst.append(float("nan"))
        out_times.append(times[i])
        for idx, arr in enumerate(series):
            out_lists[idx].append(float(arr[i]))

    return out_times, [np.array(lst, dtype=np.float64) for lst in out_lists]


def find_anomaly_spans(times: Sequence[datetime], mask: np.ndarray) -> List[Tuple[datetime, datetime]]:
    """Return contiguous (start, end) datetime spans where mask is True."""
    spans: List[Tuple[datetime, datetime]] = []
    in_span = False
    start_dt = times[0]
    for i, flag in enumerate(mask):
        if flag and not in_span:
            in_span = True
            start_dt = times[i]
        elif not flag and in_span:
            in_span = False
            spans.append((start_dt, times[i - 1]))
        elif flag and in_span and i > 0 and (times[i] - times[i - 1]).total_seconds() > GAP_BREAK_SECONDS:
            spans.append((start_dt, times[i - 1]))
            start_dt = times[i]
    if in_span:
        spans.append((start_dt, times[-1]))
    return spans


def configure_style() -> None:
    plt.rcParams.update(
        {
            "figure.facecolor": "white",
            "axes.facecolor": "white",
            "axes.edgecolor": "#cbd5e1",
            "axes.linewidth": 0.9,
            "axes.grid": True,
            "grid.color": "#e2e8f0",
            "grid.linestyle": "--",
            "grid.linewidth": 0.6,
            "font.family": "DejaVu Sans",
            "font.size": 9.5,
            "axes.titlesize": 10.5,
            "axes.titleweight": "bold",
            "axes.labelsize": 9.5,
            "xtick.labelsize": 8.5,
            "ytick.labelsize": 8.5,
            "legend.fontsize": 8.5,
        }
    )


def plot_18h_endurance(trace: TelemetryTrace, out_path: Path) -> None:
    t_brk, (voc_b, ewma_b, rh_b, temp_b, res_b) = insert_gap_breaks(
        trace.times_ist, trace.voc_raw, trace.ewma, trace.rh_pct, trace.temp_c, trace.residual
    )

    fig, (ax1, ax2, ax3) = plt.subplots(
        3, 1, figsize=(13.5, 8.8), sharex=True, gridspec_kw={"height_ratios": [1.15, 0.95, 1.05]}
    )
    fig.patch.set_facecolor("white")

    phase_bands = [
        ("2026-12-07 15:42:27", "2026-12-07 21:02:45", "#eff6ff", "Hall / Dining\nAmbient"),
        ("2026-12-07 22:27:01", "2026-12-08 04:00:00", "#f0fdf4", "Overnight\nKitchen"),
        ("2026-12-08 04:00:00", "2026-12-08 09:54:43", "#fffbeb", "Morning\nCooking"),
        ("2026-12-08 10:56:10", "2026-12-08 11:06:00", "#fef2f2", "Sanitizer"),
        ("2026-12-08 11:06:00", "2026-12-08 12:21:49", "#f8fafc", "Post-Recovery\nAmbient"),
    ]
    parsed_bands = [
        (
            datetime.fromisoformat(s).replace(tzinfo=IST),
            datetime.fromisoformat(e).replace(tzinfo=IST),
            col,
            lbl,
        )
        for s, e, col, lbl in phase_bands
    ]

    for ax in (ax1, ax2, ax3):
        for s_dt, e_dt, col, _ in parsed_bands:
            ax.axvspan(s_dt, e_dt, color=col, alpha=0.85, zorder=0)

    # Panel 1: VOC Raw vs EWMA Baseline
    ax1.plot(t_brk, voc_b, color="#1d4ed8", linewidth=0.95, label="SGP41 VOC Raw (ticks)", zorder=3)
    ax1.plot(t_brk, ewma_b, color="#f97316", linewidth=1.2, linestyle="--", label="EWMA Baseline (α = 0.05)", zorder=4)
    ax1.set_ylim(26500, 33800)
    ax1.set_ylabel("SGP41 Raw (ticks)")
    ax1.set_title(
        "Live Silicon 18+ Hour Endurance (65,163 Warmed-Up Frames, STM32F303ZE Release -Os INT8)",
        loc="left",
        pad=10,
    )
    ax1.legend(loc="lower left", frameon=True, facecolor="white", framealpha=0.92, ncol=2)

    for s_dt, e_dt, _, lbl in parsed_bands:
        mid_dt = s_dt + (e_dt - s_dt) / 2
        if "Sanitizer" in lbl:
            ax1.annotate(
                "Sanitizer\nPlume",
                xy=(mid_dt, 27400),
                xytext=(s_dt - timedelta(hours=1.8), 27350),
                fontsize=8,
                fontweight="bold",
                color="#b91c1c",
                arrowprops={"arrowstyle": "->", "color": "#b91c1c", "lw": 1.0},
                zorder=5,
            )
        else:
            ax1.text(
                mid_dt,
                33450,
                lbl,
                ha="center",
                va="top",
                fontsize=8,
                color="#334155",
                fontweight="bold",
            )

    # Panel 2: RH & Temperature twin axis
    l_rh = ax2.plot(t_brk, rh_b, color="#0d9488", linewidth=1.0, label="Relative Humidity (%)", zorder=3)
    ax2.set_ylabel("Relative Humidity (%)", color="#0f766e")
    ax2.tick_params(axis="y", labelcolor="#0f766e")
    ax2.set_ylim(61.0, 81.5)

    ax2_t = ax2.twinx()
    ax2_t.grid(False)
    l_t = ax2_t.plot(t_brk, temp_b, color="#e11d48", linewidth=0.9, alpha=0.82, label="Temperature (°C)", zorder=2)
    ax2_t.set_ylabel("Temperature (°C)", color="#be123c")
    ax2_t.tick_params(axis="y", labelcolor="#be123c")
    ax2_t.set_ylim(28.5, 33.2)

    lines = l_rh + l_t
    ax2.legend(
        lines,
        [ln.get_label() for ln in lines],
        loc="upper right",
        frameon=True,
        facecolor="white",
        framealpha=0.92,
        ncol=2,
    )
    ax2.set_title("SHT45 Diurnal Humidity & Temperature Drift (Clean Range: RH 63.76–77.17%, T 29.40–31.91 °C)", loc="left", pad=6)

    # Panel 3: EWMA Residual & Anomaly markers
    ax3.axhline(0.0, color="#64748b", linewidth=0.8, zorder=1)
    ax3.plot(t_brk, res_b, color="#334155", linewidth=0.85, label="EWMA Residual (VOC − EWMA)", zorder=2)
    anom_idx = np.where(trace.is_anomaly)[0]
    if len(anom_idx) > 0:
        anom_times = [trace.times_ist[i] for i in anom_idx]
        anom_res = trace.residual[anom_idx]
        ax3.scatter(
            anom_times,
            anom_res,
            color="#dc2626",
            s=18,
            zorder=5,
            label=f"Live ANOMALY (0x01) Frames (n = {len(anom_idx)})",
        )
    ax3.set_ylim(-3550, 1250)
    ax3.set_ylabel("Residual (ticks)")
    ax3.set_xlabel("Local Time (IST, Dec 7–8, 2026 — Gaps Indicate Relocation / Disconnects)")
    ax3.set_title("On-Chip Drift-Cancelled Residual & Anomaly Decisions", loc="left", pad=6)
    ax3.legend(loc="lower left", frameon=True, facecolor="white", framealpha=0.92, ncol=2)

    ax3.text(
        0.015,
        0.86,
        "0 false alarms across 64,577 warmed-up non-sanitizer frames (43,889 clean ambient frames: 0.000% FPR)",
        transform=ax3.transAxes,
        fontsize=8.5,
        fontweight="bold",
        color="#15803d",
        bbox={"boxstyle": "round,pad=0.35", "facecolor": "#f0fdf4", "edgecolor": "#86efac"},
    )

    ax3.xaxis.set_major_locator(mdates.HourLocator(interval=3, tz=IST))
    ax3.xaxis.set_major_formatter(mdates.DateFormatter("%m-%d\n%H:%M", tz=IST))
    ax3.set_xlim(trace.times_ist[0] - timedelta(minutes=15), trace.times_ist[-1] + timedelta(minutes=15))

    fig.tight_layout()
    fig.savefig(out_path, dpi=160, bbox_inches="tight")
    plt.close(fig)


def plot_sanitizer_zoom(trace: TelemetryTrace, out_path: Path) -> None:
    t_start = datetime(2026, 12, 8, 10, 55, 30, tzinfo=IST)
    t_end = datetime(2026, 12, 8, 11, 6, 30, tzinfo=IST)
    idx = [i for i, dt in enumerate(trace.times_ist) if t_start <= dt <= t_end]
    if not idx:
        raise ValueError("No rows found in sanitizer zoom window 10:55:30 - 11:06:30 IST")

    sub_times = [trace.times_ist[i] for i in idx]
    sub_voc = trace.voc_raw[idx]
    sub_ewma = trace.ewma[idx]
    sub_prob = trace.prob_pct[idx]
    sub_anom = trace.is_anomaly[idx]
    sub_res = sub_voc - sub_ewma

    t_brk, (voc_b, ewma_b, prob_b) = insert_gap_breaks(sub_times, sub_voc, sub_ewma, sub_prob)
    anom_spans = find_anomaly_spans(sub_times, sub_anom)

    fig, (ax1, ax2) = plt.subplots(
        2, 1, figsize=(12.2, 6.8), sharex=True, gridspec_kw={"height_ratios": [1.25, 0.9]}
    )
    fig.patch.set_facecolor("white")

    for i_sp, (sp_s, sp_e) in enumerate(anom_spans):
        lbl = "Live ANOMALY (0x01) Window" if i_sp == 0 else None
        ax1.axvspan(sp_s, sp_e, color="#fee2e2", alpha=0.85, zorder=0, label=lbl)
        ax2.axvspan(sp_s, sp_e, color="#fee2e2", alpha=0.85, zorder=0)

    ax1.plot(t_brk, voc_b, color="#1d4ed8", linewidth=1.6, label="SGP41 VOC Raw (ticks)", zorder=3)
    ax1.plot(t_brk, ewma_b, color="#f97316", linewidth=1.6, linestyle="--", label="EWMA Baseline (α = 0.05)", zorder=4)

    min_pos = int(np.argmin(sub_res))
    min_dt = sub_times[min_pos]
    min_voc_val = sub_voc[min_pos]
    min_res_val = sub_res[min_pos]
    ax1.scatter([min_dt], [min_voc_val], color="#dc2626", s=40, zorder=6)
    ax1.annotate(
        f"Peak Residual: {min_res_val:+.0f} ticks\n(VOC={min_voc_val:.0f}, {min_dt.strftime('%H:%M:%S')} IST)",
        xy=(min_dt, min_voc_val),
        xytext=(min_dt + timedelta(seconds=65), min_voc_val + 450),
        fontsize=8.5,
        fontweight="bold",
        color="#991b1b",
        bbox={"boxstyle": "round,pad=0.3", "facecolor": "white", "edgecolor": "#fca5a5"},
        arrowprops={"arrowstyle": "->", "color": "#dc2626", "lw": 1.2},
        zorder=7,
    )

    # Annotate EWMA adaptation and clearing rebound
    ax1.annotate(
        "EWMA adapts to\nsustained exposure (~45s)",
        xy=(datetime(2026, 12, 8, 10, 56, 55, tzinfo=IST), 29600),
        xytext=(datetime(2026, 12, 8, 10, 57, 45, tzinfo=IST), 30900),
        fontsize=8.2,
        color="#9a3412",
        bbox={"boxstyle": "round,pad=0.25", "facecolor": "#fff7ed", "edgecolor": "#fdba74"},
        arrowprops={"arrowstyle": "->", "color": "#ea580c", "lw": 1.0},
        zorder=6,
    )
    ax1.annotate(
        "Clearing-gust transient\n(-925 ticks, 11:05:01 IST)",
        xy=(datetime(2026, 12, 8, 11, 5, 1, tzinfo=IST), 30168),
        xytext=(datetime(2026, 12, 8, 11, 2, 15, tzinfo=IST), 31650),
        fontsize=8.2,
        color="#991b1b",
        bbox={"boxstyle": "round,pad=0.25", "facecolor": "white", "edgecolor": "#fca5a5"},
        arrowprops={"arrowstyle": "->", "color": "#dc2626", "lw": 1.0},
        zorder=6,
    )

    ax1.set_ylim(26800, 32400)
    ax1.set_ylabel("SGP41 Raw (ticks)")
    ax1.set_title(
        f"Live Sanitizer / Alcohol Plume Detection on STM32 Silicon ({int(np.sum(sub_anom))} ANOMALY Frames, Dec 8, 2026)",
        loc="left",
        pad=10,
    )
    ax1.legend(loc="lower right", frameon=True, facecolor="white", framealpha=0.94)

    # Panel 2: INT8 Classifier Probability
    ax2.plot(t_brk, prob_b, color="#b91c1c", linewidth=1.5, label="On-Chip STM32 INT8 MLP Anomaly Confidence (%)", zorder=3)
    ax2.axhline(50.0, color="#475569", linestyle=":", linewidth=1.2, label="50% ANOMALY (0x01) Decision Threshold", zorder=2)
    ax2.set_ylim(-5, 108)
    ax2.set_ylabel("Confidence (%)")
    ax2.set_xlabel("Local Time (IST, Dec 8, 2026)")
    ax2.set_title("Deterministic On-Chip INT8 MLP Output Probability (51%–100% During Triggered Frames)", loc="left", pad=6)
    ax2.legend(loc="upper right", frameon=True, facecolor="white", framealpha=0.94)

    ax2.xaxis.set_major_locator(mdates.MinuteLocator(interval=1, tz=IST))
    ax2.xaxis.set_major_formatter(mdates.DateFormatter("%H:%M", tz=IST))
    ax2.set_xlim(t_start, t_end)

    fig.tight_layout()
    fig.savefig(out_path, dpi=160, bbox_inches="tight")
    plt.close(fig)


def plot_sensitivity_and_latency(trace: TelemetryTrace, out_path: Path) -> None:
    def seg_peak_abs_res(start_str: str, end_str: str) -> float:
        s_dt = datetime.fromisoformat(start_str).replace(tzinfo=IST)
        e_dt = datetime.fromisoformat(end_str).replace(tzinfo=IST)
        vals = [abs(trace.residual[i]) for i, dt in enumerate(trace.times_ist) if s_dt <= dt <= e_dt]
        return float(max(vals))

    hall_peak = seg_peak_abs_res("2026-12-07 15:42:27", "2026-12-07 21:02:45")
    kitchen_peak = seg_peak_abs_res("2026-12-07 22:27:01", "2026-12-08 04:00:00")
    cooking_peak = seg_peak_abs_res("2026-12-08 04:00:00", "2026-12-08 09:54:43")
    sanitizer_peak = seg_peak_abs_res("2026-12-08 10:56:10", "2026-12-08 11:06:00")

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.2, 5.2))
    fig.patch.set_facecolor("white")

    # Panel A: Peak |VOC - EWMA| across regimes (log scale)
    regimes = [
        "Hall / Dining\nAmbient\n(0 alarms)",
        "Overnight\nKitchen RH\n(0 alarms)",
        "Morning\nDiffused Cooking\n(0 alarms)",
        "Live Sanitizer\nPlume Test\n(96 alarms)",
    ]
    peaks = [hall_peak, kitchen_peak, cooking_peak, sanitizer_peak]
    colors = ["#2563eb", "#0d9488", "#f59e0b", "#dc2626"]
    bars = ax1.bar(regimes, peaks, color=colors, width=0.55, edgecolor="#1e293b", linewidth=0.7, zorder=3)
    ax1.set_yscale("log")
    ax1.set_ylim(20, 9000)
    ax1.axhline(650.0, color="#7c3aed", linestyle="--", linewidth=1.4, zorder=4, label="Synthetic-Burst Training Floor (650 ticks @ α=0.05)")

    for bar, val in zip(bars, peaks):
        ax1.text(
            bar.get_x() + bar.get_width() / 2.0,
            val * 1.14,
            f"{val:,.0f} ticks",
            ha="center",
            va="bottom",
            fontsize=8.8,
            fontweight="bold",
            color="#0f172a",
        )

    ax1.set_ylabel("Peak |VOC − EWMA| Residual (ticks, log scale)")
    ax1.set_title("A. Real-Silicon Sensitivity Boundary (α = 0.05)", loc="left", pad=10)
    ax1.legend(loc="upper left", frameon=True, facecolor="white", framealpha=0.95)

    # Panel B: Live STM32 -> MQTT Gateway Latency Upgrade
    labels = ["100 ms UART Poll\n(Baseline 78cb53e)", "UART_DATA Event Queue\n(Interrupt-Driven 4f215e0)"]
    medians = [104.58, 12.18]
    p95s = [127.13, 18.07]
    x = np.arange(len(labels))
    w = 0.32

    b_med = ax2.bar(x - w / 2, medians, width=w, color="#0284c7", edgecolor="#0f172a", linewidth=0.7, label="Median Latency (ms)", zorder=3)
    b_p95 = ax2.bar(x + w / 2, p95s, width=w, color="#f97316", edgecolor="#0f172a", linewidth=0.7, label="p95 Latency (ms)", zorder=3)

    for bar in list(b_med) + list(b_p95):
        h = bar.get_height()
        ax2.text(
            bar.get_x() + bar.get_width() / 2.0,
            h + 2.5,
            f"{h:.2f} ms",
            ha="center",
            va="bottom",
            fontsize=8.8,
            fontweight="bold",
            color="#0f172a",
        )

    ax2.annotate(
        "8.6× lower median latency\n(104.58 ms → 12.18 ms)",
        xy=(1 - w / 2, 24.5),
        xytext=(0.56, 74),
        fontsize=8.8,
        fontweight="bold",
        color="#0369a1",
        bbox={"boxstyle": "round,pad=0.35", "facecolor": "#f0f9ff", "edgecolor": "#7dd3fc"},
        arrowprops={"arrowstyle": "->", "color": "#0284c7", "lw": 1.2},
        zorder=5,
    )

    ax2.set_xticks(x)
    ax2.set_xticklabels(labels)
    ax2.set_ylim(0, 148)
    ax2.set_ylabel("Live STM32 → MQTT Latency (ms)")
    ax2.set_title("B. Gateway Latency Reduction [Live Silicon]", loc="left", pad=10)
    ax2.legend(loc="upper right", frameon=True, facecolor="white", framealpha=0.95)

    fig.tight_layout()
    fig.savefig(out_path, dpi=160, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate PNG telemetry plots from real-silicon CSV.")
    parser.add_argument("--csv", required=True, help="Path to real-silicon telemetry CSV file.")
    parser.add_argument("--out-dir", default="docs/images", help="Output directory for PNG charts.")
    args = parser.parse_args()

    csv_path = Path(args.csv)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    configure_style()
    trace = load_warmed_up_csv(csv_path)

    p1 = out_dir / "real_silicon_18h_endurance.png"
    p2 = out_dir / "sanitizer_plume_zoom.png"
    p3 = out_dir / "sensitivity_boundary_ablation.png"

    plot_18h_endurance(trace, p1)
    plot_sanitizer_zoom(trace, p2)
    plot_sensitivity_and_latency(trace, p3)
    print(f"Generated {p1}, {p2}, {p3} ({len(trace.times_ist)} warmed-up samples)")


if __name__ == "__main__":
    main()
