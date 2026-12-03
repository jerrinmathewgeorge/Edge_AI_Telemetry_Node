# ESP32 Gateway (Air-Gapped UART-to-MQTT Bridge)

Network coprocessor firmware built with **ESP-IDF**. In keeping with the node's security and timing isolation boundary, the ESP32 defaults (`CONFIG_EDGE_AI_DATA_COLLECTION_MODE=n`) to strict 4-byte CRC-8 state frames (`[0xAA][SEQ_ID][STATE_FLAG][CRC8]`) on an interrupt-driven `UART_DATA` FreeRTOS event queue over `UART_NUM_2`, forwarding only validated state frames to Mosquitto MQTT with no raw sensor visibility.

For offline lab/kitchen dataset capture, enabling `CONFIG_EDGE_AI_DATA_COLLECTION_MODE=y` (paired with STM32 `-DEDGE_AI_DATA_COLLECTION_MODE=1`) adds forwarding of 16-byte `0xBB` CRC-8 calibration frames to `CONFIG_EDGE_AI_RAW_MQTT_TOPIC` (`edge_ai/raw_train`).

## Hardware Wiring (Default Kconfig Mapping)

| ESP32 DevKit V1 | STM32 Nucleo-F303ZE | Notes |
| :--- | :--- | :--- |
| `GPIO 16` (`UART_NUM_2` RX) | `UART4_TX` | `115200` baud, 8N1 (`[0xAA][SEQ][STATE][CRC8]`) |
| `GPIO 17` (`UART_NUM_2` TX) | `UART4_RX` | Optional return path |
| `GND` | `GND` | Shared ground reference required |

## Configuration & Build

1. Configure Wi-Fi (`Example Connection Configuration`) and broker/UART settings (`Edge AI Gateway Configuration`):
   ```bash
   idf.py menuconfig
   ```
   * `CONFIG_EDGE_AI_MQTT_BROKER_URI` (default `mqtt://broker.local:1883`)
   * `CONFIG_EDGE_AI_MQTT_TOPIC` (default `edge_ai/telemetry` — matches `telemetry_backend/`)
   * `CONFIG_EDGE_AI_UART_BAUD_RATE` (default `115200`)
   * `CONFIG_EDGE_AI_DATA_COLLECTION_MODE` (default `n` — keep `n` for production air-gap isolation; set `y` temporarily only when capturing raw training CSVs to `CONFIG_EDGE_AI_RAW_MQTT_TOPIC`)

2. Build, flash, and monitor:
   ```bash
   idf.py build flash monitor
   ```

*(Note: `sdkconfig`, `build/`, and `managed_components/` are excluded via `.gitignore` so local Wi-Fi credentials are never committed.)*
