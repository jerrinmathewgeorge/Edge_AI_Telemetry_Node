"""Subscribe to 16-byte 0xBB lab calibration MQTT frames and save labeled CSV logs."""

from __future__ import annotations

import argparse
import csv
import os
import struct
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


RAW_SYNC_BYTE = 0xBB
RAW_FRAME_SIZE = 16
FLAG_WARMED_UP = 0x01
FLAG_INT8_MODE = 0x02

RAW_CSV_FIELDS = [
    "iso_utc",
    "seq",
    "state",
    "state_code",
    "temp_c",
    "rh_pct",
    "voc_raw",
    "nox_raw",
    "ewma_baseline",
    "prob_pct",
    "warmed_up",
    "int8_mode",
    "event_label",
]


def parse_raw_calibration_frame(payload: bytes) -> dict[str, Any] | None:
    """Validate and unpack a 16-byte big-endian 0xBB calibration frame with Sensirion CRC-8."""
    if len(payload) != RAW_FRAME_SIZE or payload[0] != RAW_SYNC_BYTE:
        return None
    if mqtt_to_timescaledb.compute_crc8(payload[:15]) != payload[15]:
        return None

    seq_id = payload[1]
    state_code = payload[2]
    state_label = mqtt_to_timescaledb.STATE_LABELS.get(state_code)
    if state_label is None:
        return None

    temp_x100, rh_x100, voc_raw, nox_raw, ewma_base, prob_pct, flags = struct.unpack(
        ">hHHHHBB", payload[3:15]
    )
    return {
        "seq": seq_id,
        "state": state_label,
        "state_code": state_code,
        "temp_c": round(temp_x100 / 100.0, 2),
        "rh_pct": round(rh_x100 / 100.0, 2),
        "voc_raw": voc_raw,
        "nox_raw": nox_raw,
        "ewma_baseline": ewma_base,
        "prob_pct": prob_pct,
        "warmed_up": bool(flags & FLAG_WARMED_UP),
        "int8_mode": bool(flags & FLAG_INT8_MODE),
    }


def _label_input_loop(state_holder: dict[str, Any], lock: threading.Lock, stop_evt: threading.Event) -> None:
    print(
        "[*] Interactive label mode active. Type a label + Enter anytime "
        "(e.g. ambient, cooking, sanitizer, alcohol) or 'quit' to stop."
    )
    while not stop_evt.is_set():
        try:
            line = sys.stdin.readline()
        except Exception:
            break
        if not line:
            break
        cmd = line.strip()
        if not cmd:
            continue
        if cmd.lower() in {"q", "quit", "exit"}:
            stop_evt.set()
            break
        with lock:
            state_holder["label"] = cmd
        print(f"[*] Active event_label changed -> '{cmd}'")


def _init_lab_db(args: argparse.Namespace) -> tuple[Any, Any]:
    import psycopg2  # pylint: disable=import-outside-toplevel

    pg_pass = args.pg_password or os.getenv("PGPASSWORD")
    if not pg_pass:
        raise RuntimeError("Set --pg-password or PGPASSWORD environment variable when using --write-db.")
    conn = psycopg2.connect(
        host=args.pg_host,
        port=args.pg_port,
        database=args.pg_db,
        user=args.pg_user,
        password=pg_pass,
    )
    cursor = conn.cursor()
    cursor.execute(
        """
        CREATE TABLE IF NOT EXISTS lab_raw_samples (
            time          TIMESTAMPTZ NOT NULL,
            seq_id        SMALLINT,
            state_code    SMALLINT    NOT NULL,
            state_label   VARCHAR(32) NOT NULL,
            temp_c        REAL,
            rh_pct        REAL,
            voc_raw       INTEGER,
            nox_raw       INTEGER,
            ewma_baseline INTEGER,
            prob_pct      SMALLINT,
            event_label   VARCHAR(32)
        );
        """
    )
    conn.commit()
    try:
        cursor.execute("SELECT create_hypertable('lab_raw_samples', 'time', if_not_exists => TRUE);")
        conn.commit()
    except Exception:
        conn.rollback()
    return conn, cursor


def run_raw_logger(args: argparse.Namespace) -> int:
    import paho.mqtt.client as mqtt  # pylint: disable=import-outside-toplevel

    out_path = (
        Path(args.out)
        if args.out
        else Path(f"raw_calibration_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)

    db_conn: Any = None
    db_cursor: Any = None
    if args.write_db:
        db_conn, db_cursor = _init_lab_db(args)
        print(f"[*] Mirroring 0xBB lab samples into TimescaleDB table lab_raw_samples ({args.pg_host}:{args.pg_port})")

    lock = threading.Lock()
    stop_evt = threading.Event()
    label_state: dict[str, Any] = {"label": args.default_label, "last_seq": None, "rows": 0, "bad": 0}

    write_header = (not args.append) or (not out_path.exists()) or (out_path.stat().st_size == 0)
    file_mode = "a" if args.append else "w"
    with out_path.open(file_mode, newline="", encoding="utf-8") as fp:
        writer = csv.DictWriter(fp, fieldnames=RAW_CSV_FIELDS)
        if write_header:
            writer.writeheader()
            fp.flush()

        def on_connect(client: Any, userdata: Any, flags: Any, reason_code: Any, properties: Any = None) -> None:
            del userdata, flags, properties
            print(f"[*] Connected to MQTT ({args.broker}:{args.port}, rc={reason_code}) -> {args.topic}")
            client.subscribe(args.topic)

        def on_message(client: Any, userdata: Any, msg: Any) -> None:
            del client, userdata
            parsed = parse_raw_calibration_frame(msg.payload)
            if parsed is None:
                with lock:
                    label_state["bad"] += 1
                return
            now_dt = datetime.now(timezone.utc)
            with lock:
                prev_seq = label_state["last_seq"]
                if prev_seq is not None and parsed["seq"] != ((prev_seq + 1) & 0xFF):
                    print(f"[!] Seq gap: expected {(prev_seq + 1) & 0xFF}, got {parsed['seq']}")
                label_state["last_seq"] = parsed["seq"]
                active_label = label_state["label"]
                label_state["rows"] += 1
                row_count = label_state["rows"]

            row = {"iso_utc": now_dt.isoformat(), **parsed, "event_label": active_label}
            with lock:
                writer.writerow(row)
                fp.flush()
                if db_cursor is not None and db_conn is not None:
                    try:
                        db_cursor.execute(
                            """
                            INSERT INTO lab_raw_samples
                            (time, seq_id, state_code, state_label, temp_c, rh_pct, voc_raw, nox_raw, ewma_baseline, prob_pct, event_label)
                            VALUES (%s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s);
                            """,
                            (
                                now_dt,
                                parsed["seq"],
                                parsed["state_code"],
                                parsed["state"],
                                parsed["temp_c"],
                                parsed["rh_pct"],
                                parsed["voc_raw"],
                                parsed["nox_raw"],
                                parsed["ewma_baseline"],
                                parsed["prob_pct"],
                                active_label[:32],
                            ),
                        )
                        db_conn.commit()
                    except Exception as exc:
                        print(f"[!] TimescaleDB lab_raw_samples insert warning: {exc}")
                        db_conn.rollback()

            print(
                f"[{row_count:04d}][{active_label}][seq={parsed['seq']:03d} {parsed['state']}] "
                f"T={parsed['temp_c']:.2f}C RH={parsed['rh_pct']:.2f}% VOC={parsed['voc_raw']} "
                f"NOx={parsed['nox_raw']} EWMA={parsed['ewma_baseline']} p={parsed['prob_pct']}%"
            )

        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        client.on_connect = on_connect
        client.on_message = on_message
        client.connect(args.broker, args.port, keepalive=60)
        client.loop_start()

        if not args.no_interactive:
            t = threading.Thread(target=_label_input_loop, args=(label_state, lock, stop_evt), daemon=True)
            t.start()

        start_ts = time.monotonic()
        try:
            while not stop_evt.is_set():
                if args.duration_min > 0.0 and (time.monotonic() - start_ts) >= (args.duration_min * 60.0):
                    print("[*] Target duration reached.")
                    break
                time.sleep(0.25)
        except KeyboardInterrupt:
            print("\n[*] Stopped by user.")
        finally:
            stop_evt.set()
            client.loop_stop()
            client.disconnect()
            if db_cursor is not None:
                db_cursor.close()
            if db_conn is not None:
                db_conn.close()

    print(f"=== Raw Logger Summary: rows={label_state['rows']}, invalid={label_state['bad']}, csv={out_path} ===")
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="MQTT logger for 16-byte 0xBB lab calibration frames.")
    parser.add_argument("--broker", default="localhost", help="MQTT broker host (default: localhost)")
    parser.add_argument("--port", type=int, default=1883, help="MQTT broker port (default: 1883)")
    parser.add_argument("--topic", default="edge_ai/raw_train", help="Raw MQTT topic (default: edge_ai/raw_train)")
    parser.add_argument("--out", default="", help="Output CSV path")
    parser.add_argument("--append", action="store_true", help="Append to existing --out CSV instead of overwriting")
    parser.add_argument("--duration-min", type=float, default=0.0, help="Stop after N minutes (0=until quit)")
    parser.add_argument("--default-label", default="ambient", help="Initial event_label (default: ambient)")
    parser.add_argument("--no-interactive", action="store_true", help="Disable stdin interactive label switching")
    parser.add_argument("--write-db", action="store_true", help="Also mirror frames into TimescaleDB lab_raw_samples")
    parser.add_argument("--pg-host", default=os.getenv("PGHOST", "localhost"), help="TimescaleDB host")
    parser.add_argument("--pg-port", type=int, default=int(os.getenv("PGPORT", "5432")), help="TimescaleDB port")
    parser.add_argument("--pg-db", default=os.getenv("PGDATABASE", "postgres"), help="TimescaleDB database")
    parser.add_argument("--pg-user", default=os.getenv("PGUSER", "postgres"), help="TimescaleDB user")
    parser.add_argument("--pg-password", default="", help="TimescaleDB password (or PGPASSWORD env var)")
    return parser


def main() -> int:
    args = build_arg_parser().parse_args()
    return run_raw_logger(args)


if __name__ == "__main__":
    raise SystemExit(main())
