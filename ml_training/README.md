# TinyML Training, Quantization & Drift Ablation (`ml_training/`)

Generates the statically allocated `5 -> 16 -> 8 -> 2` ReLU MLP anomaly classifier used on the STM32 Cortex-M4F after `EwmaBaselineFilter` drift cancellation.

## Run
```bash
python ml_training/train_tinyml.py
```

## Outputs
- [tinyml_model_weights.h](../stm32_firmware/include/tinyml_model_weights.h) — Compile-time `constexpr` `Float32` and symmetric per-layer `INT8` weights (`#if TINYML_USE_INT8`).
- [benchmark_results.json](benchmark_results.json) — Held-out test ablation comparing Static Raw VOC Threshold, EWMA + Static Threshold, EWMA + TinyML Float32, and EWMA + TinyML INT8.
