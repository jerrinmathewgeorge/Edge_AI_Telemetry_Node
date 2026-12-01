"""STM32 USART3 serial CSV logger, disconnect alert, and optional MQTT latency correlator."""

from __future__ import annotations

import argparse
import csv
import math
import re
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

_THIS_DIR = str(Path(__file__).resolve().parent)
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

import mqtt_to_timescaledb  # noqa: E402


NORMAL_LINE_RE = re.compile(
    r"^\[SEQ=(?P<seq>\d+)\]\[(?P<state>[A-Z]+)\s+(?P<step>\d+/\d+)\]\s+"
    r"T=(?P<temp>-?\d+\.\d+)C\s+"
    r"RH=(?P<rh>-?\d+\.\d+)%\s+"
    r"VOC=(?P<voc>\d+)\s+"
    r"NOx=(?P<nox>\d+)\s*\|\s*"
    r"EWMA=(?P<ewma>-?\d+\.\d+)\s+"
    r"res=(?P<res>-?\d+\.\d+)\s*\|\s*"
    r"(?:ML=(?P<ml_mode>[A-Za-z0-9]+)\s+p=(?P<prob_pct>\d+)%\s+"
    r"ml=(?P<ml_us>\d+)us\(max=(?P<max_ml_us>\d+)us\)\s*\|\s*)?"
    r"UART4=\[(?P<uart4>[0-9A-Fa-f\s]+)\]\s*\|\s*"
    r"(?:tot=)?(?P<tot_us>\d+)us$"
)

FAULT_LINE_RE = re.compile(
    r"^\[SEQ=(?P<seq>\d+)\]\[(?P<state>FAULT)\]\s+"
    r"UART4=\[(?P<uart4>[0-9A-Fa-f\s]+)\]\s+"
    r"faults=(?P<faults>\d+)\s+"
    r"I2C_err=(?P<i2c_err>0x[0-9A-Fa-f]+)$"
)


def parse_stm32_line(line: str) -> dict[str, Any] | None:
    """Parse one Step 6/7 STM32 USART3 line into structured telemetry fields."""
    text = line.strip()
    if not text:
        return None

    match = NORMAL_LINE_RE.match(text)
    if match:
        uart4_hex = " ".join(match.group("uart4").strip().upper().split())
        ml_us_str = match.group("ml_us")
        max_ml_str = match.group("max_ml_us")
        prob_str = match.group("prob_pct")
        return {
            "seq": int(match.group("seq")),
            "state": match.group("state"),
            "step": match.group("step"),
            "temp_c": float(match.group("temp")),
            "rh_pct": float(match.group("rh")),
            "voc_raw": int(match.group("voc")),
            "nox_raw": int(match.group("nox")),
            "ewma_baseline": float(match.group("ewma")),
            "residual": float(match.group("res")),
            "ml_mode": match.group("ml_mode") or "",
            "prob_pct": int(prob_str) if prob_str is not None else None,
            "ml_us": int(ml_us_str) if ml_us_str is not None else None,
            "max_ml_us": int(max_ml_str) if max_ml_str is not None else None,
            "uart4_hex": uart4_hex,
            "tot_us": int(match.group("tot_us")),
            "faults": None,
            "i2c_err": "",
        }

    fault_match = FAULT_LINE_RE.match(text)
    if fault_match:
        uart4_hex = " ".join(fault_match.group("uart4").strip().upper().split())
        return {
            "seq": int(fault_match.group("seq")),
            "state": "FAULT",
            "step": "",
            "temp_c": None,
            "rh_pct": None,
            "voc_raw": None,
            "nox_raw": None,
            "ewma_baseline": None,
            "residual": None,
            "ml_mode": "",
            "prob_pct": None,
            "ml_us": None,
            "max_ml_us": None,
            "uart4_hex": uart4_hex,
            "tot_us": None,
            "faults": int(fault_match.group("faults")),
            "i2c_err": fault_match.group("i2c_err"),
        }

    return None


def percentile(values: list[float], pct: float) -> float | None:
    """Compute linear-interpolated percentile (0..100) for non-empty values."""
    if not values:
        return None
    ordered = sorted(values)
    if len(ordered) == 1:
        return float(ordered[0])
    rank = (pct / 100.0) * (len(ordered) - 1)
    lo = int(math.floor(rank))
    hi = int(math.ceil(rank))
    frac = rank - lo
    return float(ordered[lo] + frac * (ordered[hi] - ordered[lo]))


def alert_disconnect(muted: bool = False) -> None:
    """Play an audible disconnect/stall tone on Windows (or terminal bell elsewhere)."""
    if muted:
        return
    try:
        import winsound  # pylint: disable=import-outside-toplevel

        winsound.Beep(1200, 250)
        winsound.Beep(800, 350)
    except Exception:
        sys.stdout.write("\a")
        sys.stdout.flush()


class MqttLatencyCorrelator:
    """Matches STM32 seq_id timestamps against received MQTT frames on the same host."""

    def __init__(self, broker: str, port: int, topic: str, baud: int = 115200) -> None:
        self.broker = broker
        self.port = port
        self.topic = topic
        self.baud = baud
        self._lock = threading.Lock()
        self._pending_seq_ts: dict[int, float] = {}
        self._pending_mqtt_ts: dict[int, float] = {}
        self.latencies_ms: list[float] = []
        self.matched_count = 0
        self.invalid_mqtt_frames = 0
        self._client: Any = None

    def _record_pair(self, tx_ts: float, rx_ts: float) -> None:
        rtt_ms = (rx_ts - tx_ts) * 1000.0
        if -5.0 <= rtt_ms <= 5000.0:
            self.latencies_ms.append(max(0.0, rtt_ms))
            self.matched_count += 1

    def start(self) -> None:
        import paho.mqtt.client as mqtt  # pylint: disable=import-outside-toplevel

        def on_connect(client: Any, userdata: Any, flags: Any, reason_code: Any, properties: Any = None) -> None:
            del userdata, flags, properties
            print(f"[*] MQTT correlator connected ({self.broker}:{self.port}, rc={reason_code}), topic={self.topic}")
            client.subscribe(self.topic)

        def on_message(client: Any, userdata: Any, msg: Any) -> None:
            del client, userdata
            rx_ts = time.perf_counter()
            parsed = mqtt_to_timescaledb.parse_state_payload(msg.payload)
            if parsed is None or parsed[0] is None:
                with self._lock:
                    self.invalid_mqtt_frames += 1
                return
            seq_id = parsed[0]
            with self._lock:
                tx_ts = self._pending_seq_ts.pop(seq_id, None)
                if tx_ts is not None:
                    self._record_pair(tx_ts, rx_ts)
                else:
                    self._pending_mqtt_ts[seq_id] = rx_ts

        self._client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        self._client.on_connect = on_connect
        self._client.on_message = on_message
        self._client.connect(self.broker, self.port, keepalive=60)
        self._client.loop_start()

    def record_stm32_seq(self, seq_id: int, perf_ts: float, line_bytes: int = 0) -> None:
        offset_s = (line_bytes * 10.0) / self.baud if (line_bytes > 0 and self.baud > 0) else 0.0
        uart_tx_est = perf_ts - offset_s
        with self._lock:
            rx_ts = self._pending_mqtt_ts.pop(seq_id, None)
            if rx_ts is not None:
                self._record_pair(uart_tx_est, rx_ts)
            else:
                self._pending_seq_ts[seq_id] = uart_tx_est

    def stop(self) -> None:
        if self._client is not None:
            self._client.loop_stop()
            self._client.disconnect()


CSV_FIELDS = [
    "iso_utc",
    "seq",
    "state",
    "step",
    "temp_c",
    "rh_pct",
    "voc_raw",
    "nox_raw",
    "ewma_baseline",
    "residual",
    "ml_mode",
    "prob_pct",
    "ml_us",
    "max_ml_us",
    "uart4_hex",
    "tot_us",
    "faults",
    "i2c_err",
]


def run_logger(args: argparse.Namespace) -> int:
    import serial  # pylint: disable=import-outside-toplevel

    out_path = Path(args.out) if args.out else Path(
        f"stm32_bench_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)

    correlator: MqttLatencyCorrelator | None = None
    if args.mqtt_broker:
        correlator = MqttLatencyCorrelator(args.mqtt_broker, args.mqtt_port, args.mqtt_topic, baud=args.baud)
        correlator.start()

    state_counts: dict[str, int] = {}
    ml_us_samples: list[float] = []
    tot_us_samples: list[float] = []
    total_frames = 0
    stall_alerted = False
    start_ts = time.monotonic()
    last_rx_ts = start_ts

    print(f"[*] Logging {args.port} @ {args.baud} -> {out_path}")
    print(f"[*] Stall alert: {args.stall_sec:.1f}s | Sound muted: {args.no_beep}")

    try:
        with serial.Serial(args.port, args.baud, timeout=0.5) as ser, out_path.open(
            "w", newline="", encoding="utf-8"
        ) as fp:
            writer = csv.DictWriter(fp, fieldnames=CSV_FIELDS)
            writer.writeheader()

            while True:
                now = time.monotonic()
                if args.duration_min > 0.0 and (now - start_ts) >= (args.duration_min * 60.0):
                    print("[*] Target duration reached.")
                    break

                raw = ser.readline()
                now = time.monotonic()
                if not raw:
                    if not stall_alerted and (now - last_rx_ts) >= args.stall_sec:
                        print(f"[!] Serial stall detected (>{args.stall_sec:.1f}s without data)!")
                        alert_disconnect(muted=args.no_beep)
                        stall_alerted = True
                    continue

                line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
                parsed = parse_stm32_line(line)
                if parsed is None:
                    if line:
                        print(f"[RAW] {line}")
                    continue

                last_rx_ts = now
                stall_alerted = False
                if correlator is not None:
                    correlator.record_stm32_seq(parsed["seq"], time.perf_counter(), line_bytes=len(raw))

                row = {"iso_utc": datetime.now(timezone.utc).isoformat(), **parsed}
                writer.writerow(row)
                fp.flush()

                total_frames += 1
                st = parsed["state"]
                state_counts[st] = state_counts.get(st, 0) + 1
                if parsed["ml_us"] is not None:
                    ml_us_samples.append(float(parsed["ml_us"]))
                if parsed["tot_us"] is not None:
                    tot_us_samples.append(float(parsed["tot_us"]))

                print(line)
    except KeyboardInterrupt:
        print("\n[*] Stopped by user.")
    except serial.SerialException as exc:
        print(f"[!] Serial port disconnected/error: {exc}")
        alert_disconnect(muted=args.no_beep)
        if correlator is not None:
            correlator.stop()
        return 1
    finally:
        if correlator is not None:
            correlator.stop()

    print("\n=== Serial Benchmark Summary ===")
    print(f"Total parsed frames: {total_frames} | State counts: {state_counts}")
    if ml_us_samples:
        print(
            f"TinyML ml_us : median={percentile(ml_us_samples, 50):.1f}us "
            f"p95={percentile(ml_us_samples, 95):.1f}us max={max(ml_us_samples):.0f}us"
        )
    if tot_us_samples:
        print(
            f"Full tot_us  : median={percentile(tot_us_samples, 50):.1f}us "
            f"p95={percentile(tot_us_samples, 95):.1f}us max={max(tot_us_samples):.0f}us"
        )
    if correlator is not None:
        if correlator.latencies_ms:
            print(
                f"STM32->MQTT  : matched={correlator.matched_count} "
                f"median={percentile(correlator.latencies_ms, 50):.2f}ms "
                f"p95={percentile(correlator.latencies_ms, 95):.2f}ms "
                f"invalid_mqtt={correlator.invalid_mqtt_frames}"
            )
        else:
            print(f"STM32->MQTT  : matched=0 (invalid_mqtt={correlator.invalid_mqtt_frames})")
    print(f"CSV saved to : {out_path}")
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="STM32 telemetry CSV logger + MQTT latency monitor.")
    parser.add_argument("--port", default="COM7", help="STM32 ST-LINK VCP COM port (default: COM7)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default: 115200)")
    parser.add_argument("--duration-min", type=float, default=0.0, help="Stop after N minutes (0=until Ctrl+C)")
    parser.add_argument("--out", default="", help="Output CSV path (default: timestamped CSV in cwd)")
    parser.add_argument("--stall-sec", type=float, default=5.0, help="Beep alert if silent for > N sec")
    parser.add_argument("--no-beep", action="store_true", help="Disable Windows disconnect/stall alert beep")
    parser.add_argument("--mqtt-broker", default="", help="Optional MQTT broker host for end-to-end latency")
    parser.add_argument("--mqtt-port", type=int, default=1883, help="MQTT broker port (default: 1883)")
    parser.add_argument("--mqtt-topic", default="edge_ai/telemetry", help="MQTT topic (default: edge_ai/telemetry)")
    return parser


def main() -> int:
    args = build_arg_parser().parse_args()
    return run_logger(args)


if __name__ == "__main__":
    raise SystemExit(main())
