# STM32 Firmware (Phase 2 — Verified Live on Target Silicon)

Deterministic edge compute modules for the **STM32 Nucleo-F303ZE** (`STM32F303ZETx`, ARM Cortex-M4F). This directory holds the host-verified static-memory C++17 interfaces and mock-DMA unit tests ready to wire into an STM32CubeIDE target project.

## Included Modules (`include/` & `tests/`)

* `telemetry_protocol.h` — Defines the 4-byte air-gap UART frame (`[0xAA][SEQ][STATE][CRC8]`), state flags (`0x00` `NORMAL`, `0x01` `ANOMALY`, `0x02` `CALIBRATING`, `0xFF` `SENSOR_FAULT`), target memory bounds (`2048 B` RAM / `15360 B` Flash), SHT45 (`0x44`) & SGP41 (`0x59`) addresses, and SRAM-only `env_sample_t`.
* `ring_buffer.h` — `edge_ai::StaticRingBuffer<T, Capacity>` backed by compile-time `std::array` storage (zero `malloc`/`free`, zero exceptions).
* `ewma_filter.h` — `edge_ai::EwmaBaselineFilter` tracking slow diurnal temperature/humidity macro-drift in O(1) time and returning clean residuals (`sample - baseline`) with warm-up gating.
* `sensirion_codec.h` — Sensirion CRC-8 (`0x31`, init `0xFF`), SHT45 Temp/RH decoding, and SGP41 RH/T-compensated command builders (`0x26 0x12` conditioning, `0x26 0x19` raw measurement).
* `sensor_pipeline.h` — Hardware-agnostic non-blocking DMA I2C acquisition FSM enforcing 10s SGP41 conditioning, zero `HAL_Delay`, and I2C NACK/timeout/CRC fault recovery (`0xFF`).
* `tinyml_model_weights.h` & `tinyml_classifier.h` — Header-only C++17 `5 → 16 → 8 → 2` ReLU MLP classifier (`Float32` and symmetric per-layer `INT8` selectable via `TINYML_USE_INT8`) with compile-time Flash/RAM budget `static_assert`s and zero double-precision soft-float calls.
* `CUBE_EDGE_AI_/` — STM32CubeMX 6.18.0 + STM32CubeIDE 2.2.0 (`NUCLEO-F303ZE`) target firmware (`I2C1` DMA on `PA15`/`PB9`, `UART4` `PC10`/`PC11`, `USART3` VCP, `DWT->CYCCNT` cycle profiling).
* `tests/test_pipeline.cpp`, `tests/test_sensor_pipeline.cpp`, & `tests/test_tinyml.cpp` — Host `g++ -std=c++17` tests covering Datasheet CRCs, ring buffer wraparound, diurnal drift vs. VOC spike, 4-byte framing, mock-DMA NACK/timeout recovery, and Float32/INT8 TinyML parity.

## Host Test Quick Start

```bash
g++ -std=c++17 -Wall -Wextra -Werror -I include tests/test_pipeline.cpp -o test_pipeline && ./test_pipeline
g++ -std=c++17 -Wall -Wextra -Werror -I include tests/test_sensor_pipeline.cpp -o test_fsm && ./test_fsm
g++ -std=c++17 -Wall -Wextra -Werror -DTINYML_EXPORT_BOTH -I include tests/test_tinyml.cpp -o test_tinyml && ./test_tinyml
```

## Hardware & Interface Baseline

| Peripheral / Interface | Assignment | Purpose |
| :--- | :--- | :--- |
| **I2C (DMA + Timer Trigger)** | SHT45 (`0x44`), SGP41 (`0x59`) | Non-blocking environmental acquisition (RH/T cross-fed to SGP41) |
| **UART4 (`115200` baud, 8N1)** | ↔ ESP32 `UART_NUM_2` (`GPIO 16/17`) | Air-gapped 4-byte CRC-8 state frame uplink (shared `GND` required) |
| **USART3 (ST-LINK VCP)** | Host PC Serial Monitor | Local bring-up diagnostics without touching the ESP32 link |

## Phase 2 Target Silicon Checklist

1. [x] Generated clean STM32CubeIDE (`STM32F303ZETx`) project (`CUBE_EDGE_AI_/`), wired `I2C1` DMA (`PA15`/`PB9`), `UART4` (`115200`), and `USART3`, and verified live `SHT45(0x44)` / `SGP41(0x59)` ACKs + 1 Hz `SensorPipeline` + EWMA (`387 us` CPU cycle on `COM7`).
2. [x] Integrated static TinyML engine (`Float32` vs. `INT8`, `5479 B` `.text` + `571 B` static RAM for `pipeline_bridge.cpp.o` under `-Os` with `I2C1` auto-recovery, zero `_sbrk`/`malloc`/`new`/`__aeabi_d*`) and verified live on-chip `DWT->CYCCNT` execution on `NUCLEO-F303ZE`: `Debug -O0` **`ml=408 us`**, **`tot=797–798 us`**; `Release -Os` **`ml=140 us` (`max=140–141 us`)**, **`tot=511 us`**.
3. [x] Completed Step 8 end-to-end hardware benchmarks (`UART4` → ESP32 `192.168.1.2` → Mosquitto → TimescaleDB PG16 + Grafana): `61/61` matched frames (`0` invalid CRC-8), initial `104.58 ms` median / `127.13 ms` p95 polling latency cut **`8.6×` to `12.18 ms` median / `18.07 ms` p95** via interrupt-driven FreeRTOS `UART_DATA` event queue (`4f215e0`), `79` persisted TimescaleDB rows, and verified physical `PB9` pull `0xFF SENSOR_FAULT` → automatic `I2C1` bus recovery without manual reset.
4. [x] Completed 18+ hour real-silicon endurance & plume validation (`65,322` total rows / `65,163` warmed-up active 1 Hz frames, `0` empty/zero-VOC rows): **`0` false alarms (`0.000%` FPR)** across `43,889` clean ambient frames (and `64,577` non-sanitizer warmed-up frames spanning `RH 63.76%–77.17%`), **`96` live sanitizer `ANOMALY (0x01)` frames (`51%–100%` confidence, `-3,194` ticks)**, and **`99.983%` Float32-vs-INT8 parity** on real silicon (`--eval-real-csv`), documenting the diffused cooking boundary (`271–297` ticks under `α=0.05` vs. `650+` synthetic-burst training floor). *(Optional `ewma_alpha` tuning `0.05 → 0.01/0.005` + real-plume retraining and Phase 3 Wake-on-Anomaly queued next.)*
