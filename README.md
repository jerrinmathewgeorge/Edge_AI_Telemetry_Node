# Edge AI Telemetry Node

**Project Status:**
- **Phase 1 — Host-Verified Scaffolds, DSP & TinyML Training (Completed):** Dual-MCU architecture, Python MQTT/TimescaleDB ingestion pipeline (4-byte CRC-8 framed state parser), ESP-IDF UART-to-MQTT gateway, zero-heap C++17 STM32 firmware modules (`StaticRingBuffer`, `EwmaBaselineFilter`, `tinyml_classifier.h`, Sensirion SHT45/SGP41 codec), reproducible training & quantization pipeline (`ml_training/train_tinyml.py`), and ASan/UBSan C++17 host tests (`test_pipeline`, `test_sensor_pipeline`, `test_tinyml`).
- **Phase 2 — End-to-End Target Silicon & 18+ Hour Real-Silicon Validation (Completed & Verified):** Full hardware loop (`SHT45+SGP41` → `STM32F303ZE` `I2C1` DMA + `EWMA` + quantized `INT8` TinyML → 4-byte CRC-8 `UART4` → `ESP32` Wi-Fi gateway → `Mosquitto` MQTT → `TimescaleDB` PG16 + `Grafana` Docker stack) verified live: **`ml=140 us` (`tot=511 us`)** under `Release (-Os)`, **`12.18 ms` median / `18.07 ms` p95** `STM32→MQTT` latency (`8.6×` speedup over initial `104.58 ms` polling via `UART_DATA` FreeRTOS event queue, `4f215e0`), physical `PB9` disconnect **`0xFF SENSOR_FAULT` → automatic `I2C1` DMA bus recovery**, and **18+ hour real-silicon capture (`65,322` rows / `65,163` warmed-up)** with **`0.000%` ambient FPR** across `RH 63.76%–77.17%` plus **`96` live sanitizer `ANOMALY (0x01)` frames (`51%–100%` confidence, `-3,194` ticks)**.
- **Phase 3 — Future Roadmap:** STM32 GPIO wake-pin control for ESP32 deep-sleep power gating (`Wake-on-Anomaly`), optional `ewma_alpha` tuning (`0.05 → 0.01/0.005`) with real-plume retraining on the captured cooking/sanitizer dataset, and an ESP32 UART-silence timeout heartbeat (`> 5s`).

## Overview
This project is a heterogeneous, dual-MCU edge telemetry architecture designed for Cyber-Physical Systems (CPS) and Smart City infrastructure. It pairs an ARM Cortex-M4F (STM32 Nucleo-F303ZE) for hard real-time signal processing with an ESP32 network coprocessor.

The system addresses a core challenge in environmental Edge AI: **MOX sensor drift**. Rather than relying on static neural networks that trigger false anomalies during natural diurnal temperature and humidity shifts, the pipeline uses a bare-metal C++ EWMA filter to absorb slow baseline drift and feeds only the clean residuals into a statically allocated TinyML inference engine.

## System Architecture

```mermaid
graph TD
    subgraph "Sensor Payload (Stationary Smart City Node)"
        SGP41[Sensirion SGP41<br>VOC / NOx]
        SHT45[Sensirion SHT45<br>Temp / Humidity]
    end

    subgraph "Secure Edge Compute (STM32 Cortex-M4F)"
        DMA[Hardware Timer & DMA I2C<br>Zero CPU Polling]
        EWMA[Bare-Metal C++ EWMA Filter<br>Macro-Drift Cancellation]
        ML[Static TinyML Inference<br>Target: < 2 KB RAM / < 15 KB Flash]
    end

    subgraph "Air-Gapped Network Coprocessor (ESP32)"
        UART[Deterministic UART Framing<br>115200 Baud, CRC-8]
        MQTT[MQTT Wi-Fi Client]
    end

    subgraph "Cloud / Local Telemetry"
        TSDB[(TimescaleDB / PostgreSQL)]
        Grafana[Grafana Dashboard]
    end

    SHT45 -- "RH/T Compensation" --> SGP41
    SGP41 & SHT45 -- "Raw Data" --> DMA
    DMA -- "Static SRAM Ring Buffer" --> EWMA
    EWMA -- "Clean Residuals" --> ML
    ML -- "4-Byte CRC-8 Frame" --> UART
    UART --> MQTT
    MQTT -- "TCP / MQTT" --> TSDB
    TSDB --> Grafana
```

## Core Engineering Constraints

1. **Zero Dynamic Allocation:** No `malloc`/`free` or heap-backed containers in the firmware pipeline. Ring buffers, codecs, and EWMA state are statically allocated at compile time.
2. **Non-Blocking Acquisition Target:** Hardware-timer and DMA-driven I2C acquisition (avoiding `HAL_Delay` polling loops in the main loop).
3. **Bounded Memory Footprint (ARM `.map` Verified for TinyML + Bridge):** Static TinyML inference budget bounded to **< 2 KB RAM** and **< 15 KB Flash**. On STM32F303ZE (`arm-none-eabi-g++ 14.3.rel1`, `-Os`, including `I2C1` DMA bus-reset recovery), the entire `pipeline_bridge.cpp.o` module (including `SensorPipeline<32U>`, `StaticRingBuffer<32U>`, `EwmaBaselineFilter`, and `5→16→8→2` **INT8** MLP) uses **`5479 B` `.text`/`.rodata`**, **`44 B` `.data`**, and **`527 B` `.bss`** (`571 B` total static RAM; weight parameters reduced **64.6%** from `1040 B` Float32 to `368 B` INT8), with zero `malloc`/`_sbrk` references in `pipeline_bridge.cpp.o`. Full `CUBE_EDGE_AI_.elf` (`-Os`, INT8) = **`26552 B` text / `132 B` data / `3684 B` bss**.
4. **Physical-Layer Compensation:** SHT45 temperature and relative humidity are encoded per Sensirion Table 12 and cross-fed directly into SGP41 measurement commands (`0x26 0x19`) prior to EWMA filtering.
5. **Air-Gapped Deterministic UART Framing:** The STM32 compute core remains physically isolated from Wi-Fi/TCP/IP. Raw sensor readings never leave STM32 SRAM; only a fixed **4-byte CRC-8 state frame** (`[0xAA][SEQ_ID][STATE_FLAG][CRC8]`) crosses `UART4` at `115200` baud for integrity validation and dropped-frame detection.

## Benchmarks (Verified)

### 1. ARM Cortex-M4F Build Footprint (`arm-none-eabi-g++ 14.3.rel1`, post-`I2C1` auto-recovery)
| Build Configuration | Quantization | `pipeline_bridge.o` Flash (`.text`) | `pipeline_bridge.o` RAM (`.data+.bss`) | Full ELF (`.text` / `.data` / `.bss`) | Dynamic Heap in Pipeline |
| :--- | :--- | :---: | :---: | :---: | :---: |
| `Debug (-O0)` | `Float32` | `11462 B` | `571 B` (`44+527`) | `53240 / 132 / 3684 B` | `0` (verified via `nm`) |
| `Debug (-O0)` | `INT8` | `11800 B` | `571 B` (`44+527`) | `53576 / 132 / 3684 B` | `0` (verified via `nm`) |
| `Release (-Os)` | `Float32` | `5652 B` | `571 B` (`44+527`) | `26728 / 132 / 3684 B` | `0` (verified via `nm`) |
| `Release (-Os)` | `INT8` | **`5479 B`** | **`571 B`** (`44+527`) | **`26552 / 132 / 3684 B`** | **`0` (verified via `nm`)** |

### 2. Drift Ablation & Quantization Parity `[Synthetic Benchmark]` (Held-Out Synthetic Test Split, 14,096 Samples)
| Pipeline | Accuracy | F1 | Diurnal Drift FPR | Sample Recall | Plume Event Recall |
| :--- | :---: | :---: | :---: | :---: | :---: |
| Static Raw VOC Threshold | `39.93%` | `10.54%` | `57.851%` | `71.49%` | `85.56%` |
| EWMA + Static Threshold (`|res|>450`) | `84.77%` | `37.46%` | `2.876%` | `92.12%` | `97.78%` |
| EWMA + TinyML `Float32` (`5→16→8→2`) | `96.96%` | `74.90%` | **`0.000%`** | `91.69%` | **`98.89%`** |
| EWMA + TinyML `INT8` (`5→16→8→2`) | **`97.09%`** | **`75.74%`** | **`0.000%`** | `91.69%` | **`98.89%`** *(99.808% parity with Float32)* |

### 3. Live Target Silicon Timing `[Live Silicon]` (`NUCLEO-F303ZE`, `DWT->CYCCNT` @ `72 MHz`)
Captured over ST-LINK VCP (`COM7` @ `115200` baud) running steady 1 Hz environmental acquisition (`SHT45` + `SGP41`):
- **`Release (-Os)` `INT8`:**
  - **TinyML `INT8` Inference (`extract_features` + `5→16→8→2` MLP):** **`140 us`** (`median = 140.0 us`, `p95 = 140.0 us`, `max = 140–141 us`, **`~2.9×` speedup** over `-O0`, **> 7.1 kHz** compute headroom).
  - **Full Pipeline Cycle (SGP41 Decode + `StaticRingBuffer` + `EWMA` + `TinyML` + 4-byte CRC-8 `UART4` TX):** **`511 us`** (`0.51 ms` CPU time per 1 Hz cycle).
- **`Debug (-O0)` `INT8` baseline:** `ml = 408 us` (`max = 409 us`), `tot = 797–798 us` (`0` false alarms over 202 consecutive cycles).

### 4. End-to-End Dual-MCU, Gateway Latency & Fault Recovery `[Live Silicon]`
- **Full Hardware Loop Verified Live:** `SHT45 (0x44) + SGP41 (0x59)` → `STM32F303ZE` (`Release -Os INT8`) → `UART4` (`115200` baud) → `ESP32 DevKit V1` (`192.168.1.2`, Wi-Fi) → `Mosquitto` (`192.168.1.4:1883`, `edge_ai/telemetry`) → `mqtt_to_timescaledb.py` → `TimescaleDB` (`PostgreSQL 16` + `Grafana 13.1.1`).
- **Gateway Latency Reduction (`8.6×` Speedup, `4f215e0`):**
  - *Initial `100 ms` UART Polling Baseline (`deaffb6`, 60s concurrent capture):* **`61/61` matched frames (`100%`)**, `invalid_mqtt = 0`, **`STM32 → MQTT` latency: `median = 104.58 ms`, `p95 = 127.13 ms`** (`79/79` zero-gap rows persisted to `telemetry_events`).
  - *Interrupt-Driven FreeRTOS `UART_DATA` Event Queue (`4f215e0`):* Replaced the `100 ms` poll loop with an interrupt-driven UART event queue, cutting live `STM32 → MQTT` latency to **`median = 12.18 ms`, `p95 = 18.07 ms`** (`8.6×` median reduction; LAN ICMP ping `4–9 ms`).
- **Live Physical `I2C1` Fault Injection & Auto-Recovery (`78cb53e`):** Physically disconnecting sensor `SDA` (`PB9`) for 3 seconds immediately emitted `[FAULT] UART4=[AA .. FF ..] I2C_err=0x02` (`0xFF SENSOR_FAULT`) and triggered `[I2C1] Bus/DMA auto-recovery complete`; replugging `PB9` automatically restored clean `SGP41` acquisition at `[WARMUP 1/20]` (`0x02`) with EWMA baseline reset and **zero manual MCU reset**.

### 5. Real-Silicon 18+ Hour Endurance & Plume Validation `[Live Silicon]`
A continuous multi-room capture (`65,322` total rows spanning `2026-12-07 15:42:27 IST` → `2026-12-08 19:02:22 IST`; `65,067 NORMAL`, `96 ANOMALY`, `159 CALIBRATING`, **`0` empty fields, `0` zero-VOC rows**) was logged on target `STM32F303ZE` (`Release -Os INT8`, `ewma_alpha = 0.05`) using `MODE=1` `0xBB` lab diagnostic frames:

| Segment | Window (IST) | Rows (`Warm`) | Environment / Event | Max `\|VOC - EWMA\|` | Live `ANOMALY (0x01)` |
| :--- | :--- | :---: | :--- | :---: | :---: |
| **1. Hall / Dining Ambient** | `12-07 15:42–21:02` | `19,202` (`19,202`) | `RH 63.94–71.51%`, `T 31.05–31.77°C` | `78` ticks | **`0`** (`0.000%` FPR) |
| **T. Relocation & Re-seat** | `12-07 21:02–22:27` | `728` (`643`) | Room move + Qwiic cable re-seat | `1,156` *(warmup)* | **`0`** |
| **2. Overnight Calm Kitchen** | `12-07 22:27–04:00` | `18,178` (`18,153`) | `RH 69.65–75.40%`, `T 30.31–31.20°C` | `93` ticks | **`0`** (`0.000%` FPR) |
| **3. Morning Kitchen Cooking** | `12-08 04:00–09:54` | `20,045` (`20,045`) | Diffused cooking plumes (`06:51`, `07:10`) | `297` ticks | **`0`** *(see boundary note)* |
| **4. Other Room Calm** | `12-08 10:22–10:56` | `2,029` (`1,985`) | Post-relocation baseline (`RH 66.82–68.61%`, `T 29.75–30.30°C`) | `531` *(post-boot)* | **`0`** (`0.000%` FPR) |
| **5. Live Sanitizer Plume** | `12-08 10:56–11:06` | `590` (`586`) | Direct alcohol/sanitizer vapor + clearing gust | **`3,194` ticks** (`-3,194`) | **`96`** (`51%–100%` conf.) |
| **6. Post-Recovery Ambient** | `12-08 11:06–19:02` | `4,550` (`4,549`) | Passive continued ambient recovery | `561` *(tail/gust)* | **`0`** (`0.000%` FPR) |

- **Endurance & Quantization Parity:** Across all `43,889` warmed-up clean ambient frames (and all `64,577` warmed-up non-sanitizer frames spanning `RH 63.76%–77.17%`, `T 29.40°C–31.91°C`), the STM32 `INT8` pipeline produced **`0` false alarms (`0.000%` FPR)**. Read-only offline evaluation (`ml_training/train_tinyml.py --eval-real-csv`) across `65,303` valid CSV samples confirmed **`99.983%` Float32 vs. INT8 prediction agreement** with the current weights untouched.
- **Honest Sensitivity Boundary & EWMA Behavior:** While the SGP41 clearly tracked diffused morning cooking plumes (`|VOC - EWMA| = 271–297` ticks — `~3×` above the `≤ 93`-tick quiet ambient ceiling), the deployed `INT8` weights remained `NORMAL` because they were trained on stronger synthetic chemical bursts (`650..15,000` ticks) at `ewma_alpha = 0.05`. By contrast, direct sanitizer/alcohol vapor (`minVOC = 27,180`, `-3,194`-tick peak residual) triggered **`96` live `ANOMALY (0x01)` frames** up to **`100%` confidence**, followed by expected EWMA baseline adaptation over ~30–60 s under sustained exposure and a clearing-gust transient (`-925` ticks at `11:05:01 IST`).

![18-Hour Real-Silicon Endurance](docs/images/real_silicon_18h_endurance.png)

![Live Sanitizer Plume Zoom](docs/images/sanitizer_plume_zoom.png)

![Sensitivity Boundary & Gateway Latency](docs/images/sensitivity_boundary_ablation.png)

## Repository Layout

* `stm32_firmware/` — Zero-heap C++17 headers (`telemetry_protocol.h`, `ring_buffer.h`, `ewma_filter.h`, `sensirion_codec.h`, `sensor_pipeline.h`, `tinyml_classifier.h`, `tinyml_model_weights.h`), STM32CubeIDE target project (`CUBE_EDGE_AI_/`), and host `g++` tests (`tests/test_pipeline.cpp`, `tests/test_sensor_pipeline.cpp`, `tests/test_tinyml.cpp`).
* `ml_training/` — Reproducible Python training, symmetric per-layer INT8 quantization, held-out drift ablation (`train_tinyml.py`, `benchmark_results.json`), and real-silicon telemetry plotter (`plot_real_telemetry.py`).
* `docs/images/` — Auto-generated real-silicon telemetry endurance, sanitizer zoom, and latency/sensitivity figures.
* `esp32_gateway/` — ESP-IDF UART-to-MQTT coprocessor firmware (`UART_NUM_2` stream framer → Mosquitto MQTT).
* `telemetry_backend/` — Python `paho-mqtt` subscriber, TimescaleDB ingestion bridge, and SQL schema (`telemetry_events`).

## Technology Stack

* **Hardware:** STM32 Nucleo-F303ZE, ESP32 DevKit V1, Sensirion SGP41, Sensirion SHT45.
* **Firmware:** Bare-Metal C/C++17, STM32 HAL/LL, ESP-IDF.
* **AI & DSP:** Bare-Metal C++17 TinyML (`Float32`/`INT8` MLP trained with `scikit-learn`, decoupled `PlatformOps::classify_fn` hook compatible with Edge Impulse/TFLM), Exponentially Weighted Moving Average (EWMA) C++ filters, Sensirion CRC-8 (`0x31`).
* **Telemetry Pipeline:** Python, Mosquitto (MQTT), TimescaleDB (PostgreSQL), Grafana.
