# Edge AI Telemetry Node

**Project Status:**
- **Host-Verified Scaffolds, DSP & TinyML Training (Completed):** Dual-MCU architecture, Python MQTT/TimescaleDB ingestion pipeline (4-byte CRC-8 framed state parser), ESP-IDF UART-to-MQTT gateway (`idf.py build` verified), zero-heap C++17 STM32 firmware modules (`StaticRingBuffer`, `EwmaBaselineFilter`, `tinyml_classifier.h`, Sensirion SHT45/SGP41 codec), reproducible training & quantization pipeline (`ml_training/train_tinyml.py`), and ASan/UBSan C++17 host tests (`test_pipeline`, `test_sensor_pipeline`, `test_tinyml`).
- **Phase 2 — Target Silicon Integration (In Progress):** Live 1 Hz non-blocking `I2C1` DMA acquisition + `EwmaBaselineFilter` + quantized `INT8` TinyML classifier verified live on `NUCLEO-F303ZE` (`COM7` @ `115200`, `Debug -O0` @ `72 MHz`: **`ml=408 us` / `max=409 us`** TinyML inference, **`tot=797–798 us`** full cycle including SGP41 decode, EWMA, and `UART4` TX); ARM Cortex-M4F `Float32` vs. `INT8` `.map`/`arm-none-eabi-size` footprint & zero-heap link verified (**ready for Step 8 ESP32/TimescaleDB end-to-end benchmarks**).
- **Phase 3 — Future Roadmap:** STM32 GPIO wake-pin control for ESP32 deep-sleep power gating (`Wake-on-Anomaly`) once the always-on end-to-end pipeline is benchmarked.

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
3. **Bounded Memory Footprint (ARM `.map` Verified for TinyML + Bridge):** Static TinyML inference budget bounded to **< 2 KB RAM** and **< 15 KB Flash**. On STM32F303ZE (`arm-none-eabi-g++ 14.3.rel1`, `-Os`), the entire `pipeline_bridge.cpp.o` module (including `SensorPipeline<32U>`, `StaticRingBuffer<32U>`, `EwmaBaselineFilter`, and `5→16→8→2` **INT8** MLP) uses **`5113 B` `.text`/`.rodata`**, **`44 B` `.data`**, and **`527 B` `.bss`** (`571 B` total static RAM; weight parameters reduced **64.6%** from `1040 B` Float32 to `368 B` INT8), with zero `malloc`/`_sbrk` references in `pipeline_bridge.cpp.o`. Full `CUBE_EDGE_AI_.elf` (`-Os`, INT8) = **`25616 B` text / `132 B` data / `3684 B` bss**.
4. **Physical-Layer Compensation:** SHT45 temperature and relative humidity are encoded per Sensirion Table 12 and cross-fed directly into SGP41 measurement commands (`0x26 0x19`) prior to EWMA filtering.
5. **Air-Gapped Deterministic UART Framing:** The STM32 compute core remains physically isolated from Wi-Fi/TCP/IP. Raw sensor readings never leave STM32 SRAM; only a fixed **4-byte CRC-8 state frame** (`[0xAA][SEQ_ID][STATE_FLAG][CRC8]`) crosses `UART4` at `115200` baud for integrity validation and dropped-frame detection.

## Benchmarks (Current Status)

### 1. ARM Cortex-M4F Build Footprint (`arm-none-eabi-g++ 14.3.rel1`)
| Build Configuration | Quantization | `pipeline_bridge.o` Flash (`.text`) | `pipeline_bridge.o` RAM (`.data+.bss`) | Full ELF (`.text` / `.data` / `.bss`) | Dynamic Heap in Pipeline |
| :--- | :--- | :---: | :---: | :---: | :---: |
| `Debug (-O0)` | `Float32` | `10898 B` | `571 B` (`44+527`) | `51612 / 132 / 3684 B` | `0` (verified via `nm`) |
| `Debug (-O0)` | `INT8` | `11236 B` | `571 B` (`44+527`) | `51948 / 132 / 3684 B` | `0` (verified via `nm`) |
| `Release (-Os)` | `Float32` | `5286 B` | `571 B` (`44+527`) | `25788 / 132 / 3684 B` | `0` (verified via `nm`) |
| `Release (-Os)` | `INT8` | **`5113 B`** | **`571 B`** (`44+527`) | **`25616 / 132 / 3684 B`** | **`0` (verified via `nm`)** |

### 2. Drift Ablation & Quantization Parity (Held-Out Synthetic Test Split, 14,096 Samples)
| Pipeline | Accuracy | F1 | Diurnal Drift FPR | Sample Recall | Plume Event Recall |
| :--- | :---: | :---: | :---: | :---: | :---: |
| Static Raw VOC Threshold | `39.93%` | `10.54%` | `57.851%` | `71.49%` | `85.56%` |
| EWMA + Static Threshold (`|res|>450`) | `84.77%` | `37.46%` | `2.876%` | `92.12%` | `97.78%` |
| EWMA + TinyML `Float32` (`5→16→8→2`) | `96.96%` | `74.90%` | **`0.000%`** | `91.69%` | **`98.89%`** |
| EWMA + TinyML `INT8` (`5→16→8→2`) | **`97.09%`** | **`75.74%`** | **`0.000%`** | `91.69%` | **`98.89%`** *(99.808% parity with Float32)* |

### 3. Live Target Silicon Timing (`NUCLEO-F303ZE`, `DWT->CYCCNT` @ `72 MHz`, `Debug -O0`)
Captured over ST-LINK VCP (`COM7` @ `115200` baud) across steady 1 Hz ambient telemetry (`T = 31.00–31.03 °C`, `RH = 64.49–64.59 %`, `VOC = 31443–31454`, `NOx = 17977–17996`):
- **TinyML `INT8` Inference (`extract_features` + `5→16→8→2` MLP):** **`408 us`** (`max = 409 us`, **1 µs jitter**, > 2.4 kHz throughput headroom even without `-Os` optimization).
- **Full Pipeline Cycle (SGP41 Decode + `StaticRingBuffer` + `EWMA` + `TinyML` + 4-byte CRC-8 `UART4` TX):** **`797–798 us`** (`0.80 ms` CPU time per 1 Hz cycle).
- **False Alarms Over 202 Consecutive Ambient Cycles:** `0` (`p=00%`, `NORMAL`).

*(Step 8 end-to-end `UART4` → ESP32 → MQTT → TimescaleDB latency & multi-hour kitchen/drift ablation pending hardware integration.)*

## Repository Layout

* `stm32_firmware/` — Zero-heap C++17 headers (`telemetry_protocol.h`, `ring_buffer.h`, `ewma_filter.h`, `sensirion_codec.h`, `sensor_pipeline.h`, `tinyml_classifier.h`, `tinyml_model_weights.h`), STM32CubeIDE target project (`CUBE_EDGE_AI_/`), and host `g++` tests (`tests/test_pipeline.cpp`, `tests/test_sensor_pipeline.cpp`, `tests/test_tinyml.cpp`).
* `ml_training/` — Reproducible Python training, symmetric per-layer INT8 quantization, and held-out drift ablation (`train_tinyml.py`, `benchmark_results.json`).
* `esp32_gateway/` — ESP-IDF UART-to-MQTT coprocessor firmware (`UART_NUM_2` stream framer → Mosquitto MQTT).
* `telemetry_backend/` — Python `paho-mqtt` subscriber, TimescaleDB ingestion bridge, and SQL schema (`telemetry_events`).

## Technology Stack

* **Hardware:** STM32 Nucleo-F303ZE, ESP32 DevKit V1, Sensirion SGP41, Sensirion SHT45.
* **Firmware:** Bare-Metal C/C++17, STM32 HAL/LL, ESP-IDF.
* **AI & DSP:** Bare-Metal C++17 TinyML (`Float32`/`INT8` MLP trained with `scikit-learn`, decoupled `PlatformOps::classify_fn` hook compatible with Edge Impulse/TFLM), Exponentially Weighted Moving Average (EWMA) C++ filters, Sensirion CRC-8 (`0x31`).
* **Telemetry Pipeline:** Python, Mosquitto (MQTT), TimescaleDB (PostgreSQL), Grafana.
