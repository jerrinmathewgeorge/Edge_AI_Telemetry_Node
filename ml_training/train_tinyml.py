"""Train, quantize (Float32 -> INT8), ablate, and export TinyML weights for STM32.

Generates:
  - stm32_firmware/include/tinyml_model_weights.h
  - ml_training/benchmark_results.json
"""

from __future__ import annotations

import argparse
import csv
import json
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Tuple

import numpy as np
from sklearn.metrics import accuracy_score, f1_score
from sklearn.neural_network import MLPClassifier


ALPHA = 0.05
WARMUP_SAMPLES = 20
WINDOW_SIZE = 5
FALLBACK_VOC_THRESHOLD = 450.0


@dataclass
class SequenceData:
    temp_c: np.ndarray
    rh_pct: np.ndarray
    voc_raw: np.ndarray
    nox_raw: np.ndarray
    labels: np.ndarray  # 0 = NORMAL, 1 = ANOMALY
    scenario: str


def generate_sequence(rng: np.random.Generator, length: int, mode: str) -> SequenceData:
    """Synthesize realistic 1 Hz SHT45 + SGP41 sequences anchored to physical ranges."""
    t = np.arange(length, dtype=np.float64)

    # Smooth diurnal temperature & RH cycles + gentle sensor noise
    base_temp = rng.uniform(24.0, 34.0)
    base_rh = rng.uniform(48.0, 74.0)
    temp = base_temp + 3.0 * np.sin(2.0 * np.pi * t / max(length, 600)) + rng.normal(0.0, 0.03, length)
    rh = np.clip(
        base_rh - 8.0 * np.sin(2.0 * np.pi * t / max(length, 600)) + rng.normal(0.0, 0.08, length),
        35.0,
        85.0,
    )

    # Slow MOX baseline drift (+/- 4000 ticks) plus steady COM7-like 1 Hz noise (sigma ~15)
    base_voc = rng.uniform(28500.0, 33000.0)
    drift_phase = rng.uniform(0.0, 2.0 * np.pi)
    drift_amp = rng.uniform(2000.0, 4000.0)
    voc_drift = drift_amp * np.sin(2.0 * np.pi * t / rng.uniform(720.0, 1440.0) + drift_phase)
    voc_walk = np.cumsum(rng.normal(0.0, 2.5, length))
    voc_baseline = base_voc + voc_drift + voc_walk
    voc = voc_baseline + rng.normal(0.0, 14.0, length)

    base_nox = rng.uniform(17400.0, 18100.0)
    nox = base_nox + 80.0 * np.cos(2.0 * np.pi * t / 900.0) + rng.normal(0.0, 8.0, length)

    labels = np.zeros(length, dtype=np.int32)

    if mode == "drift_only":
        # Add mild slow RH transitions (non-anomaly negatives)
        for center in rng.choice(np.arange(60, length - 40), size=max(1, length // 240), replace=False):
            span = rng.integers(15, 35)
            bump = rng.uniform(2.0, 5.0) * np.hanning(span * 2)
            rh[center - span : center + span] = np.clip(rh[center - span : center + span] + bump, 35.0, 85.0)
            # Slow harmless VOC nudge synced with humidity shift (< 180 ticks over ~20s)
            voc[center - span : center + span] += 110.0 * np.hanning(span * 2)

    elif mode == "mixed_events":
        # Inject mild RH shifts as hard negatives (must remain NORMAL)
        if length > 200:
            neg_idx = int(rng.integers(35, min(90, length - 40)))
            span = 20
            rh[neg_idx : neg_idx + span] = np.clip(rh[neg_idx : neg_idx + span] + 3.5 * np.hanning(span), 35.0, 85.0)
            voc[neg_idx : neg_idx + span] += 95.0 * np.hanning(span)

        # Inject VOC anomaly bursts (log-uniform magnitude 650..15000)
        cursor = int(rng.integers(55, 95))
        while cursor < length - 35:
            dur = int(rng.integers(6, 16))
            mag_abs = float(np.exp(rng.uniform(np.log(650.0), np.log(15000.0))))
            mag = -mag_abs if (rng.random() < 0.75) else mag_abs

            # Fast physical attack + smooth raised-cosine release (no discontinuous step at dur)
            attack = np.minimum(1.0, (np.arange(dur, dtype=np.float64) + 1.0) / rng.uniform(1.0, 2.5))
            rel_t = np.maximum(0.0, np.arange(dur, dtype=np.float64) - dur * 0.45) / max(1.0, dur * 0.55)
            decay = 0.5 * (1.0 + np.cos(np.pi * np.minimum(1.0, rel_t)))
            envelope = attack * decay
            voc[cursor : cursor + dur] += mag * envelope

            # Oxidizing gas/NOx component on ~50% of events
            if rng.random() < 0.5:
                nox_mag = rng.uniform(500.0, 4000.0)
                nox[cursor : cursor + dur] += nox_mag * envelope

            # Label active anomaly phase only
            for k in range(dur):
                if envelope[k] >= 0.45 and abs(mag * envelope[k]) >= 400.0:
                    labels[cursor + k] = 1
            cursor += dur + int(rng.integers(60, 120))

    voc = np.clip(voc, 1000.0, 65000.0)
    nox = np.clip(nox, 1000.0, 65000.0)
    return SequenceData(temp_c=temp, rh_pct=rh, voc_raw=voc, nox_raw=nox, labels=labels, scenario=mode)


def extract_sequence_features(seq: SequenceData) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Run exact EwmaBaselineFilter (alpha=0.05) + 5-sample window feature extraction."""
    n = len(seq.voc_raw)
    feats = np.zeros((n, 5), dtype=np.float32)
    baselines = np.zeros(n, dtype=np.float32)

    initialized = False
    baseline = 0.0
    voc_hist: List[float] = []
    nox_hist: List[float] = []
    rh_hist: List[float] = []

    for i in range(n):
        v = float(seq.voc_raw[i])
        nx = float(seq.nox_raw[i])
        rh = float(seq.rh_pct[i])

        if not initialized:
            baseline = v
            initialized = True
            voc_residual = 0.0
        else:
            baseline = ALPHA * v + (1.0 - ALPHA) * baseline
            voc_residual = v - baseline

        baselines[i] = float(baseline)

        voc_hist.append(v)
        nox_hist.append(nx)
        rh_hist.append(rh)
        if len(voc_hist) > 32:
            voc_hist.pop(0)
            nox_hist.pop(0)
            rh_hist.pop(0)

        sz = len(voc_hist)
        delta_1s = (voc_hist[-1] - voc_hist[-2]) if sz >= 2 else 0.0

        win = min(sz, WINDOW_SIZE)
        sq_sum = 0.0
        for w in range(win):
            diff = voc_hist[sz - 1 - w] - baseline
            sq_sum += diff * diff
        rms = float(np.sqrt(sq_sum / float(win)))

        back_k = min(sz - 1, WINDOW_SIZE)
        nox_delta_5s = nox_hist[-1] - nox_hist[sz - 1 - back_k]
        rh_delta_5s = rh_hist[-1] - rh_hist[sz - 1 - back_k]

        feats[i, 0] = voc_residual
        feats[i, 1] = delta_1s
        feats[i, 2] = rms
        feats[i, 3] = nox_delta_5s
        feats[i, 4] = rh_delta_5s

    return feats, baselines, np.arange(n) >= (WARMUP_SAMPLES - 1)


def build_split(seed: int, n_drift: int, n_mixed: int, seq_len: int) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, List[Dict]]:
    rng = np.random.default_rng(seed)
    all_x, all_y, all_raw_voc, all_scenarios = [], [], [], []
    seq_records = []

    for _ in range(n_drift):
        seq = generate_sequence(rng, seq_len, "drift_only")
        feats, _, valid = extract_sequence_features(seq)
        all_x.append(feats[valid])
        all_y.append(seq.labels[valid])
        all_raw_voc.append(seq.voc_raw[valid])
        all_scenarios.append(np.full(int(np.sum(valid)), 0, dtype=np.int32))
        seq_records.append({"scenario": "drift", "raw_voc": seq.voc_raw[valid], "feats": feats[valid], "labels": seq.labels[valid]})

    for _ in range(n_mixed):
        seq = generate_sequence(rng, seq_len, "mixed_events")
        feats, _, valid = extract_sequence_features(seq)
        all_x.append(feats[valid])
        all_y.append(seq.labels[valid])
        all_raw_voc.append(seq.voc_raw[valid])
        all_scenarios.append(np.full(int(np.sum(valid)), 1, dtype=np.int32))
        seq_records.append({"scenario": "mixed", "raw_voc": seq.voc_raw[valid], "feats": feats[valid], "labels": seq.labels[valid]})

    return (
        np.vstack(all_x).astype(np.float32),
        np.concatenate(all_y).astype(np.int32),
        np.concatenate(all_raw_voc).astype(np.float32),
        np.concatenate(all_scenarios).astype(np.int32),
        seq_records,
    )


def round_i8(val: np.ndarray) -> np.ndarray:
    """Match C++ branchless nearest rounding + [-127, 127] symmetric clamp."""
    rounded = np.where(val >= 0.0, np.floor(val + 0.5), np.ceil(val - 0.5))
    return np.clip(rounded, -127, 127).astype(np.int8)


def quantize_weight(w_f32: np.ndarray) -> Tuple[np.ndarray, np.float32]:
    max_abs = float(np.max(np.abs(w_f32)))
    scale = np.float32(max_abs / 127.0 if max_abs > 1e-8 else 1.0 / 127.0)
    w_i8 = round_i8(w_f32 / float(scale))
    return w_i8, scale


def mlp_forward_float32(
    x: np.ndarray,
    mean: np.ndarray,
    inv_std: np.ndarray,
    w1: np.ndarray,
    b1: np.ndarray,
    w2: np.ndarray,
    b2: np.ndarray,
    w3: np.ndarray,
    b3: np.ndarray,
) -> np.ndarray:
    xn = np.clip((x - mean) * inv_std, -8.0, 8.0).astype(np.float32)
    h1 = np.maximum(np.float32(0.0), xn @ w1.T + b1)
    h2 = np.maximum(np.float32(0.0), h1 @ w2.T + b2)
    logits = h2 @ w3.T + b3
    return logits.astype(np.float32)


def int8_linear_layer(
    x_f32: np.ndarray,
    w_i8: np.ndarray,
    w_scale: np.float32,
    b_f32: np.ndarray,
    relu: bool,
) -> np.ndarray:
    out = np.zeros((x_f32.shape[0], w_i8.shape[0]), dtype=np.float32)
    for row_idx in range(x_f32.shape[0]):
        vec = x_f32[row_idx]
        max_abs = float(np.max(np.abs(vec)))
        x_scale = np.float32(max_abs / 127.0 if max_abs > 1e-8 else 1.0 / 127.0)
        x_i8 = round_i8(vec / float(x_scale)).astype(np.int32)
        combined_scale = np.float32(float(w_scale) * float(x_scale))
        acc = w_i8.astype(np.int32) @ x_i8
        y = acc.astype(np.float32) * combined_scale + b_f32
        if relu:
            y = np.maximum(np.float32(0.0), y)
        out[row_idx] = y
    return out


def mlp_forward_int8(
    x: np.ndarray,
    mean: np.ndarray,
    inv_std: np.ndarray,
    w1_i8: np.ndarray,
    w1_s: np.float32,
    b1: np.ndarray,
    w2_i8: np.ndarray,
    w2_s: np.float32,
    b2: np.ndarray,
    w3_i8: np.ndarray,
    w3_s: np.float32,
    b3: np.ndarray,
) -> np.ndarray:
    xn = np.clip((x - mean) * inv_std, -8.0, 8.0).astype(np.float32)
    h1 = int8_linear_layer(xn, w1_i8, w1_s, b1, relu=True)
    h2 = int8_linear_layer(h1, w2_i8, w2_s, b2, relu=True)
    return int8_linear_layer(h2, w3_i8, w3_s, b3, relu=False)


def format_f32_array(arr: np.ndarray, indent: int = 4) -> str:
    flat = [f"{float(v):.8e}f" for v in arr.ravel()]
    lines = []
    step = 6
    pad = " " * indent
    for i in range(0, len(flat), step):
        lines.append(pad + ", ".join(flat[i : i + step]))
    return ",\n".join(lines)


def format_i8_array(arr: np.ndarray, indent: int = 4) -> str:
    flat = [f"{int(v):4d}" for v in arr.ravel()]
    lines = []
    step = 10
    pad = " " * indent
    for i in range(0, len(flat), step):
        lines.append(pad + ", ".join(flat[i : i + step]))
    return ",\n".join(lines)


def export_header(
    out_path: Path,
    mean: np.ndarray,
    inv_std: np.ndarray,
    w1: np.ndarray,
    b1: np.ndarray,
    w2: np.ndarray,
    b2: np.ndarray,
    w3: np.ndarray,
    b3: np.ndarray,
    w1_i8: np.ndarray,
    w1_s: np.float32,
    w2_i8: np.ndarray,
    w2_s: np.float32,
    w3_i8: np.ndarray,
    w3_s: np.float32,
) -> None:
    content = f"""#ifndef TINYML_MODEL_WEIGHTS_H
#define TINYML_MODEL_WEIGHTS_H

#include <cstdint>

/* Auto-generated by ml_training/train_tinyml.py (5 -> 16 -> 8 -> 2 ReLU MLP). */
#ifndef TINYML_USE_INT8
#define TINYML_USE_INT8 1
#endif

namespace edge_ai::tinyml::weights {{

inline constexpr std::uint32_t kNumFeatures = 5U;
inline constexpr std::uint32_t kHidden1 = 16U;
inline constexpr std::uint32_t kHidden2 = 8U;
inline constexpr std::uint32_t kNumClasses = 2U;

inline constexpr float kFeatureMean[kNumFeatures] = {{
{format_f32_array(mean)}
}};

inline constexpr float kFeatureInvStd[kNumFeatures] = {{
{format_f32_array(inv_std)}
}};

inline constexpr float kBias1[kHidden1] = {{
{format_f32_array(b1)}
}};

inline constexpr float kBias2[kHidden2] = {{
{format_f32_array(b2)}
}};

inline constexpr float kBias3[kNumClasses] = {{
{format_f32_array(b3)}
}};

#if !TINYML_USE_INT8 || defined(TINYML_EXPORT_BOTH)
inline constexpr float kW1Float32[kHidden1 * kNumFeatures] = {{
{format_f32_array(w1)}
}};

inline constexpr float kW2Float32[kHidden2 * kHidden1] = {{
{format_f32_array(w2)}
}};

inline constexpr float kW3Float32[kNumClasses * kHidden2] = {{
{format_f32_array(w3)}
}};
#endif

#if TINYML_USE_INT8 || defined(TINYML_EXPORT_BOTH)
inline constexpr float kW1Scale = {float(w1_s):.8e}f;
inline constexpr std::int8_t kW1Int8[kHidden1 * kNumFeatures] = {{
{format_i8_array(w1_i8)}
}};

inline constexpr float kW2Scale = {float(w2_s):.8e}f;
inline constexpr std::int8_t kW2Int8[kHidden2 * kHidden1] = {{
{format_i8_array(w2_i8)}
}};

inline constexpr float kW3Scale = {float(w3_s):.8e}f;
inline constexpr std::int8_t kW3Int8[kNumClasses * kHidden2] = {{
{format_i8_array(w3_i8)}
}};
#endif

}}  // namespace edge_ai::tinyml::weights

#endif /* TINYML_MODEL_WEIGHTS_H */
"""
    out_path.write_text(content, encoding="utf-8")


def compute_metrics(preds: np.ndarray, labels: np.ndarray, scenarios: np.ndarray) -> Dict[str, float]:
    drift_mask = scenarios == 0
    drift_fpr = (float(np.mean(preds[drift_mask] == 1)) * 100.0) if np.any(drift_mask) else 0.0
    pos_mask = labels == 1
    anomaly_recall = (float(np.mean(preds[pos_mask] == 1)) * 100.0) if np.any(pos_mask) else 0.0
    return {
        "accuracy_pct": float(accuracy_score(labels, preds)) * 100.0,
        "f1_pct": float(f1_score(labels, preds, zero_division=0)) * 100.0,
        "drift_fpr_pct": drift_fpr,
        "anomaly_recall_pct": anomaly_recall,
    }


def compute_event_recall(
    seq_records: List[Dict],
    predict_seq_fn,
) -> float:
    total_events = 0
    detected_events = 0
    for rec in seq_records:
        if rec["scenario"] != "mixed":
            continue
        preds = predict_seq_fn(rec)
        labels = rec["labels"]
        in_ev = False
        start_idx = 0
        for idx, val in enumerate(labels):
            if val == 1 and not in_ev:
                in_ev = True
                start_idx = idx
            elif val == 0 and in_ev:
                in_ev = False
                total_events += 1
                if np.any(preds[start_idx:idx] == 1):
                    detected_events += 1
        if in_ev:
            total_events += 1
            if np.any(preds[start_idx:] == 1):
                detected_events += 1
    return (100.0 * detected_events / total_events) if total_events > 0 else 0.0


_AMBIENT_LABELS = {"", "ambient", "normal", "0", "none", "baseline", "drift"}


def load_real_csv(csv_path: Path) -> SequenceData:
    """Load real SHT45+SGP41 samples from mqtt_raw_dataset_logger.py or serial_bench_logger.py CSV."""
    temps: List[float] = []
    rhs: List[float] = []
    vocs: List[float] = []
    noxs: List[float] = []
    labels: List[int] = []

    with csv_path.open("r", encoding="utf-8", newline="") as fp:
        reader = csv.DictReader(fp)
        for row in reader:
            state = (row.get("state") or "").strip().upper()
            if state in {"FAULT", "SENSOR_FAULT"}:
                continue
            try:
                t_val = float(row["temp_c"])
                rh_val = float(row["rh_pct"])
                voc_val = float(row["voc_raw"])
                nox_val = float(row["nox_raw"])
            except (KeyError, TypeError, ValueError):
                continue

            if "event_label" in row and row["event_label"] is not None:
                raw_lbl = row["event_label"].strip().lower()
                is_anom = 0 if raw_lbl in _AMBIENT_LABELS else 1
            else:
                is_anom = 1 if state == "ANOMALY" else 0

            temps.append(t_val)
            rhs.append(rh_val)
            vocs.append(voc_val)
            noxs.append(nox_val)
            labels.append(is_anom)

    if len(vocs) < WARMUP_SAMPLES + 2:
        raise ValueError(
            f"{csv_path} only yielded {len(vocs)} valid samples; need at least {WARMUP_SAMPLES + 2}."
        )

    return SequenceData(
        temp_c=np.array(temps, dtype=np.float64),
        rh_pct=np.array(rhs, dtype=np.float64),
        voc_raw=np.array(vocs, dtype=np.float64),
        nox_raw=np.array(noxs, dtype=np.float64),
        labels=np.array(labels, dtype=np.int32),
        scenario="mixed_events",
    )


def _parse_c_array(text: str, name: str, dtype: Any, shape: Tuple[int, ...]) -> np.ndarray:
    m = re.search(rf"\b{re.escape(name)}\b[^=]*=\s*\{{([^}}]*)\}}", text, flags=re.DOTALL)
    if not m:
        raise ValueError(f"Could not find array '{name}' in weights header")
    tokens = re.findall(r"[-+]?(?:\d*\.\d+|\d+)(?:[eE][-+]?\d+)?", m.group(1))
    arr = np.array([float(tok) for tok in tokens], dtype=dtype)
    return arr.reshape(shape)


def _parse_c_scalar(text: str, name: str) -> np.float32:
    m = re.search(rf"\b{re.escape(name)}\b\s*=\s*([-+]?(?:\d*\.\d+|\d+)(?:[eE][-+]?\d+)?)f?", text)
    if not m:
        raise ValueError(f"Could not find scalar '{name}' in weights header")
    return np.float32(float(m.group(1)))


def load_weights_from_header(header_path: Path) -> Dict[str, Any]:
    """Parse currently exported Float32 & INT8 MLP weights from tinyml_model_weights.h."""
    text = header_path.read_text(encoding="utf-8")
    return {
        "mean": _parse_c_array(text, "kFeatureMean", np.float32, (5,)),
        "inv_std": _parse_c_array(text, "kFeatureInvStd", np.float32, (5,)),
        "b1": _parse_c_array(text, "kBias1", np.float32, (16,)),
        "b2": _parse_c_array(text, "kBias2", np.float32, (8,)),
        "b3": _parse_c_array(text, "kBias3", np.float32, (2,)),
        "w1": _parse_c_array(text, "kW1Float32", np.float32, (16, 5)),
        "w2": _parse_c_array(text, "kW2Float32", np.float32, (8, 16)),
        "w3": _parse_c_array(text, "kW3Float32", np.float32, (2, 8)),
        "w1_i8": _parse_c_array(text, "kW1Int8", np.int8, (16, 5)),
        "w2_i8": _parse_c_array(text, "kW2Int8", np.int8, (8, 16)),
        "w3_i8": _parse_c_array(text, "kW3Int8", np.int8, (2, 8)),
        "w1_s": _parse_c_scalar(text, "kW1Scale"),
        "w2_s": _parse_c_scalar(text, "kW2Scale"),
        "w3_s": _parse_c_scalar(text, "kW3Scale"),
    }


def _evaluate_pipelines(
    x_eval: np.ndarray,
    y_eval: np.ndarray,
    voc_raw_eval: np.ndarray,
    scen_eval: np.ndarray,
    eval_records: List[Dict],
    raw_ref: float,
    weights: Dict[str, Any],
    title: str,
) -> Dict[str, Any]:
    static_raw_pred = (np.abs(voc_raw_eval - raw_ref) > 1500.0).astype(np.int32)
    ewma_thresh_pred = (np.abs(x_eval[:, 0]) > FALLBACK_VOC_THRESHOLD).astype(np.int32)

    logits_f32 = mlp_forward_float32(
        x_eval,
        weights["mean"],
        weights["inv_std"],
        weights["w1"],
        weights["b1"],
        weights["w2"],
        weights["b2"],
        weights["w3"],
        weights["b3"],
    )
    f32_pred = (logits_f32[:, 1] > logits_f32[:, 0]).astype(np.int32)

    logits_i8 = mlp_forward_int8(
        x_eval,
        weights["mean"],
        weights["inv_std"],
        weights["w1_i8"],
        weights["w1_s"],
        weights["b1"],
        weights["w2_i8"],
        weights["w2_s"],
        weights["b2"],
        weights["w3_i8"],
        weights["w3_s"],
        weights["b3"],
    )
    i8_pred = (logits_i8[:, 1] > logits_i8[:, 0]).astype(np.int32)
    agreement_pct = float(np.mean(f32_pred == i8_pred)) * 100.0

    m_static = compute_metrics(static_raw_pred, y_eval, scen_eval)
    m_ewma = compute_metrics(ewma_thresh_pred, y_eval, scen_eval)
    m_f32 = compute_metrics(f32_pred, y_eval, scen_eval)
    m_i8 = compute_metrics(i8_pred, y_eval, scen_eval)

    m_static["event_recall_pct"] = compute_event_recall(
        eval_records, lambda r: (np.abs(r["raw_voc"] - raw_ref) > 1500.0).astype(np.int32)
    )
    m_ewma["event_recall_pct"] = compute_event_recall(
        eval_records, lambda r: (np.abs(r["feats"][:, 0]) > FALLBACK_VOC_THRESHOLD).astype(np.int32)
    )
    m_f32["event_recall_pct"] = compute_event_recall(
        eval_records,
        lambda r: (
            mlp_forward_float32(
                r["feats"],
                weights["mean"],
                weights["inv_std"],
                weights["w1"],
                weights["b1"],
                weights["w2"],
                weights["b2"],
                weights["w3"],
                weights["b3"],
            )[:, 1]
            > mlp_forward_float32(
                r["feats"],
                weights["mean"],
                weights["inv_std"],
                weights["w1"],
                weights["b1"],
                weights["w2"],
                weights["b2"],
                weights["w3"],
                weights["b3"],
            )[:, 0]
        ).astype(np.int32),
    )
    m_i8["event_recall_pct"] = compute_event_recall(
        eval_records,
        lambda r: (
            mlp_forward_int8(
                r["feats"],
                weights["mean"],
                weights["inv_std"],
                weights["w1_i8"],
                weights["w1_s"],
                weights["b1"],
                weights["w2_i8"],
                weights["w2_s"],
                weights["b2"],
                weights["w3_i8"],
                weights["w3_s"],
                weights["b3"],
            )[:, 1]
            > mlp_forward_int8(
                r["feats"],
                weights["mean"],
                weights["inv_std"],
                weights["w1_i8"],
                weights["w1_s"],
                weights["b1"],
                weights["w2_i8"],
                weights["w2_s"],
                weights["b2"],
                weights["w3_i8"],
                weights["w3_s"],
                weights["b3"],
            )[:, 0]
        ).astype(np.int32),
    )
    m_i8["f32_agreement_pct"] = agreement_pct

    print(f"=== {title} ===")
    print(f"Samples: {len(y_eval)} | Negatives: {int(np.sum(y_eval == 0))} | Positives: {int(np.sum(y_eval == 1))}")
    print(f"{'Pipeline':34s} | {'Acc%':>6s} | {'F1%':>6s} | {'NegFPR%':>9s} | {'Recall%':>7s} | {'EvRec%':>6s}")
    print("-" * 85)
    for name, m in [
        ("Static Raw VOC Threshold", m_static),
        ("EWMA + Static Thresh (|res|>450)", m_ewma),
        ("EWMA + TinyML Float32 (5-16-8-2)", m_f32),
        ("EWMA + TinyML INT8   (5-16-8-2)", m_i8),
    ]:
        print(
            f"{name:34s} | {m['accuracy_pct']:6.2f} | {m['f1_pct']:6.2f} | "
            f"{m['drift_fpr_pct']:9.3f} | {m['anomaly_recall_pct']:7.2f} | {m['event_recall_pct']:6.2f}"
        )
    print(f"Float32 vs INT8 Prediction Agreement: {agreement_pct:.3f}%")
    return {
        "static_raw_threshold": m_static,
        "ewma_static_threshold": m_ewma,
        "ewma_tinyml_float32": m_f32,
        "ewma_tinyml_int8": m_i8,
    }


def _fit_and_quantize(x_train: np.ndarray, y_train: np.ndarray) -> Dict[str, Any]:
    neg_rows = x_train[y_train == 0]
    if len(neg_rows) == 0:
        neg_rows = x_train
    mean = np.median(neg_rows, axis=0).astype(np.float32)
    scale = np.maximum(np.percentile(np.abs(x_train - mean), 90, axis=0), 1.0).astype(np.float32)
    inv_std = (1.0 / scale).astype(np.float32)
    x_train_norm = np.clip((x_train - mean) * inv_std, -8.0, 8.0).astype(np.float32)

    pos_idx = np.where(y_train == 1)[0]
    if len(pos_idx) > 0:
        rep_pos_x = np.repeat(x_train_norm[pos_idx], 10, axis=0)
        rep_pos_y = np.repeat(y_train[pos_idx], 10, axis=0)
        x_fit = np.vstack([x_train_norm, rep_pos_x])
        y_fit = np.concatenate([y_train, rep_pos_y])
    else:
        x_fit, y_fit = x_train_norm, y_train

    clf = MLPClassifier(
        hidden_layer_sizes=(16, 8),
        activation="relu",
        solver="adam",
        alpha=1e-4,
        max_iter=800,
        random_state=42,
    )
    clf.fit(x_fit, y_fit)

    w1 = clf.coefs_[0].T.astype(np.float32)
    b1 = clf.intercepts_[0].astype(np.float32)
    w2 = clf.coefs_[1].T.astype(np.float32)
    b2 = clf.intercepts_[1].astype(np.float32)
    w3_pos = clf.coefs_[2].T.astype(np.float32)
    b3_pos = clf.intercepts_[2].astype(np.float32)
    w3 = np.vstack([-0.5 * w3_pos, 0.5 * w3_pos]).astype(np.float32)
    b3 = np.array([-0.5 * float(b3_pos[0]), 0.5 * float(b3_pos[0])], dtype=np.float32)

    w1_i8, w1_s = quantize_weight(w1)
    w2_i8, w2_s = quantize_weight(w2)
    w3_i8, w3_s = quantize_weight(w3)
    return {
        "mean": mean,
        "inv_std": inv_std,
        "w1": w1,
        "b1": b1,
        "w2": w2,
        "b2": b2,
        "w3": w3,
        "b3": b3,
        "w1_i8": w1_i8,
        "w1_s": w1_s,
        "w2_i8": w2_i8,
        "w2_s": w2_s,
        "w3_i8": w3_i8,
        "w3_s": w3_s,
    }


def run_eval_real_csv(csv_path: Path, weights_header: Path, out_json: Path | None) -> None:
    seq = load_real_csv(csv_path)
    feats, _, valid = extract_sequence_features(seq)
    x_eval = feats[valid]
    y_eval = seq.labels[valid]
    voc_eval = seq.voc_raw[valid].astype(np.float32)
    scen_eval = np.where(y_eval == 0, 0, 1).astype(np.int32)
    rec = [{"scenario": "mixed", "raw_voc": voc_eval, "feats": x_eval, "labels": y_eval}]

    neg_voc = voc_eval[y_eval == 0]
    raw_ref = float(np.median(neg_voc[: min(len(neg_voc), 60)])) if len(neg_voc) > 0 else float(voc_eval[0])
    weights = load_weights_from_header(weights_header)
    metrics = _evaluate_pipelines(
        x_eval, y_eval, voc_eval, scen_eval, rec, raw_ref, weights,
        f"Real Silicon CSV Evaluation ({csv_path.name})",
    )
    if out_json is not None:
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps({"csv": str(csv_path), "samples": int(len(y_eval)), "metrics": metrics}, indent=2) + "\n", encoding="utf-8")
        print(f"Wrote {out_json}")


def run_train_real_csv(
    csv_path: Path,
    weights_header: Path,
    mix_synthetic: bool,
    export_hdr: bool,
    out_json: Path | None,
) -> None:
    seq = load_real_csv(csv_path)
    feats, _, valid = extract_sequence_features(seq)
    x_real = feats[valid]
    y_real = seq.labels[valid]
    voc_real = seq.voc_raw[valid].astype(np.float32)

    split = int(len(y_real) * 0.70)
    if split < 10 or (len(y_real) - split) < 5:
        raise ValueError(f"Need more real samples for 70/30 chronological split (got {len(y_real)} valid samples).")

    x_train, y_train = x_real[:split], y_real[:split]
    x_test, y_test, voc_test = x_real[split:], y_real[split:], voc_real[split:]

    if mix_synthetic:
        x_syn, y_syn, _, _, _ = build_split(seed=303, n_drift=4, n_mixed=0, seq_len=600)
        x_train = np.vstack([x_train, x_syn])
        y_train = np.concatenate([y_train, y_syn])

    weights = _fit_and_quantize(x_train, y_train)
    scen_test = np.where(y_test == 0, 0, 1).astype(np.int32)
    rec = [{"scenario": "mixed", "raw_voc": voc_test, "feats": x_test, "labels": y_test}]
    train_neg_voc = voc_real[:split][y_train[:split] == 0]
    raw_ref = float(np.median(train_neg_voc)) if len(train_neg_voc) > 0 else float(voc_real[0])

    metrics = _evaluate_pipelines(
        x_test, y_test, voc_test, scen_test, rec, raw_ref, weights,
        f"Held-Out 30% Real Silicon Split ({csv_path.name})",
    )
    if export_hdr:
        export_header(
            weights_header,
            weights["mean"], weights["inv_std"],
            weights["w1"], weights["b1"], weights["w2"], weights["b2"], weights["w3"], weights["b3"],
            weights["w1_i8"], weights["w1_s"], weights["w2_i8"], weights["w2_s"], weights["w3_i8"], weights["w3_s"],
        )
        print(f"Wrote {weights_header}")
    if out_json is not None:
        out_json.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "mode": "train_real_csv",
            "csv": str(csv_path),
            "mix_synthetic": mix_synthetic,
            "train_samples": int(len(y_train)),
            "test_samples": int(len(y_test)),
            "test_positives": int(np.sum(y_test == 1)),
            "metrics": metrics,
        }
        out_json.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        print(f"Wrote {out_json}")


def run_synthetic_default(weights_header: Path, results_json: Path) -> None:
    x_train, y_train, _, _, _ = build_split(seed=101, n_drift=6, n_mixed=10, seq_len=900)
    x_test, y_test, voc_raw_test, scen_test, test_records = build_split(seed=202, n_drift=6, n_mixed=10, seq_len=900)
    weights = _fit_and_quantize(x_train, y_train)
    metrics = _evaluate_pipelines(
        x_test, y_test, voc_raw_test, scen_test, test_records, 30750.0, weights,
        "TinyML Training & Drift Ablation (Held-Out Test Split)",
    )
    m_f32 = metrics["ewma_tinyml_float32"]
    m_i8 = metrics["ewma_tinyml_int8"]
    agreement_pct = float(m_i8["f32_agreement_pct"])

    assert m_f32["drift_fpr_pct"] <= 1.0, f"Float32 Drift FPR too high: {m_f32['drift_fpr_pct']}"
    assert m_i8["drift_fpr_pct"] <= 1.0, f"INT8 Drift FPR too high: {m_i8['drift_fpr_pct']}"
    assert m_f32["anomaly_recall_pct"] >= 90.0, f"Float32 Recall too low: {m_f32['anomaly_recall_pct']}"
    assert m_i8["anomaly_recall_pct"] >= 90.0, f"INT8 Recall too low: {m_i8['anomaly_recall_pct']}"
    assert m_f32["event_recall_pct"] >= 95.0, f"Float32 Event Recall too low: {m_f32['event_recall_pct']}"
    assert m_i8["event_recall_pct"] >= 95.0, f"INT8 Event Recall too low: {m_i8['event_recall_pct']}"
    assert agreement_pct >= 98.0, f"Float32 vs INT8 agreement too low: {agreement_pct}"

    sanity_x = np.array(
        [[85.0, 10.0, 90.0, 5.0, 0.2], [-1200.0, -900.0, 800.0, 0.0, 0.0], [1200.0, 900.0, 800.0, 0.0, 0.0]],
        dtype=np.float32,
    )
    sanity_f32 = mlp_forward_float32(
        sanity_x, weights["mean"], weights["inv_std"],
        weights["w1"], weights["b1"], weights["w2"], weights["b2"], weights["w3"], weights["b3"],
    )
    sanity_i8 = mlp_forward_int8(
        sanity_x, weights["mean"], weights["inv_std"],
        weights["w1_i8"], weights["w1_s"], weights["b1"],
        weights["w2_i8"], weights["w2_s"], weights["b2"],
        weights["w3_i8"], weights["w3_s"], weights["b3"],
    )
    sanity_f32_pred = (sanity_f32[:, 1] > sanity_f32[:, 0]).astype(int).tolist()
    sanity_i8_pred = (sanity_i8[:, 1] > sanity_i8[:, 0]).astype(int).tolist()
    print(f"Sanity [steady, -1200, +1200] F32={sanity_f32_pred} INT8={sanity_i8_pred}")
    assert sanity_f32_pred == [0, 1, 1], f"Unexpected Float32 sanity pred: {sanity_f32_pred}"
    assert sanity_i8_pred == [0, 1, 1], f"Unexpected INT8 sanity pred: {sanity_i8_pred}"

    export_header(
        weights_header,
        weights["mean"], weights["inv_std"],
        weights["w1"], weights["b1"], weights["w2"], weights["b2"], weights["w3"], weights["b3"],
        weights["w1_i8"], weights["w1_s"], weights["w2_i8"], weights["w2_s"], weights["w3_i8"], weights["w3_s"],
    )
    payload = {
        "architecture": "5->16->8->2 ReLU MLP",
        "train_samples": int(len(y_train)),
        "test_samples": int(len(y_test)),
        "test_positives": int(np.sum(y_test)),
        "metrics": metrics,
        "weight_bytes": {
            "float32_weights_plus_biases": int((weights["w1"].size + weights["w2"].size + weights["w3"].size + weights["b1"].size + weights["b2"].size + weights["b3"].size) * 4),
            "int8_weights_plus_scales_biases": int((weights["w1_i8"].size + weights["w2_i8"].size + weights["w3_i8"].size) + (weights["b1"].size + weights["b2"].size + weights["b3"].size + 3) * 4),
        },
    }
    results_json.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {weights_header}")
    print(f"Wrote {results_json}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Train/evaluate TinyML SGP41+SHT45 MLP for STM32.")
    parser.add_argument("--eval-real-csv", default="", help="Evaluate current header weights on real CSV")
    parser.add_argument("--train-real-csv", default="", help="Retrain on real CSV using 70/30 chronological split")
    parser.add_argument("--mix-synthetic", action="store_true", help="Augment real train split with synthetic drift negatives")
    parser.add_argument("--export-header", action="store_true", help="Overwrite tinyml_model_weights.h when retraining on real CSV")
    parser.add_argument("--out-json", default="", help="Optional JSON metrics path for real eval/train")
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parent.parent
    weights_header = repo_root / "stm32_firmware" / "include" / "tinyml_model_weights.h"
    results_json = repo_root / "ml_training" / "benchmark_results.json"
    out_json = Path(args.out_json) if args.out_json else None

    if args.eval_real_csv and args.train_real_csv:
        raise ValueError("Pass only one of --eval-real-csv or --train-real-csv.")
    if args.eval_real_csv:
        run_eval_real_csv(Path(args.eval_real_csv), weights_header, out_json)
    elif args.train_real_csv:
        run_train_real_csv(Path(args.train_real_csv), weights_header, args.mix_synthetic, args.export_header, out_json)
    else:
        run_synthetic_default(weights_header, results_json)


if __name__ == "__main__":
    main()
