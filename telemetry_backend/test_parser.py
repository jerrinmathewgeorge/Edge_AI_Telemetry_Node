"""Unit tests for Edge AI Telemetry Node MQTT parser and SQL bridge logic."""

import json
import os
import struct
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(__file__))

import mqtt_raw_dataset_logger  # noqa: E402
import mqtt_receiver  # noqa: E402
import mqtt_to_timescaledb  # noqa: E402
import serial_bench_logger  # noqa: E402


def make_frame(seq_id: int, state_code: int) -> bytes:
    """Build a valid 4-byte [0xAA][SEQ][STATE][CRC8] frame."""
    header = bytes([0xAA, seq_id & 0xFF, state_code & 0xFF])
    return header + bytes([mqtt_to_timescaledb.compute_crc8(header)])


def make_raw_frame(
    seq_id: int,
    state_code: int,
    temp_c_x100: int,
    rh_pct_x100: int,
    voc_raw: int,
    nox_raw: int,
    ewma_baseline: int,
    prob_pct: int,
    flags: int,
) -> bytes:
    """Build a valid 16-byte 0xBB lab calibration frame."""
    body = struct.pack(
        ">BBBhHHHHBB",
        0xBB,
        seq_id & 0xFF,
        state_code & 0xFF,
        temp_c_x100,
        rh_pct_x100,
        voc_raw,
        nox_raw,
        ewma_baseline,
        prob_pct,
        flags,
    )
    return body + bytes([mqtt_to_timescaledb.compute_crc8(body)])


class FakeCursor:
    def __init__(self):
        self.rows = []

    def execute(self, query, params):
        self.rows.append((query, params))


class FakeConn:
    def __init__(self):
        self.commits = 0
        self.rollbacks = 0

    def commit(self):
        self.commits += 1

    def rollback(self):
        self.rollbacks += 1


class TestTelemetryParser(unittest.TestCase):
    def test_crc8_datasheet_vectors(self):
        self.assertEqual(mqtt_to_timescaledb.compute_crc8(bytes([0x80, 0x00])), 0xA2)
        self.assertEqual(mqtt_to_timescaledb.compute_crc8(bytes([0x66, 0x66])), 0x93)
        self.assertEqual(mqtt_to_timescaledb.compute_crc8(bytes([0x00, 0x00])), 0x81)
        self.assertEqual(mqtt_to_timescaledb.compute_crc8(bytes([0xFF, 0xFF])), 0xAC)
        self.assertEqual(
            mqtt_receiver.compute_crc8(bytes([0x80, 0x00])),
            mqtt_to_timescaledb.compute_crc8(bytes([0x80, 0x00])),
        )

    def test_valid_4_byte_frames(self):
        expected = [
            (0, 0x00, "NORMAL"),
            (42, 0x01, "ANOMALY"),
            (255, 0x02, "CALIBRATING"),
            (7, 0xFF, "SENSOR_FAULT"),
        ]
        for seq_id, code, label in expected:
            frame = make_frame(seq_id, code)
            self.assertEqual(mqtt_to_timescaledb.parse_state_payload(frame), (seq_id, code, label))

    def test_rejects_corrupt_or_invalid_frames(self):
        valid = make_frame(10, 0x01)
        bad_crc = valid[:3] + bytes([valid[3] ^ 0x01])
        bad_sync = bytes([0x55, 10, 0x01]) + bytes([mqtt_to_timescaledb.compute_crc8(bytes([0x55, 10, 0x01]))])
        unknown_state = make_frame(10, 0x55)

        self.assertIsNone(mqtt_to_timescaledb.parse_state_payload(bad_crc))
        self.assertIsNone(mqtt_to_timescaledb.parse_state_payload(bad_sync))
        self.assertIsNone(mqtt_to_timescaledb.parse_state_payload(unknown_state))
        self.assertIsNone(mqtt_to_timescaledb.parse_state_payload(valid[:3]))
        self.assertIsNone(mqtt_to_timescaledb.parse_state_payload(b""))
        self.assertIsNone(mqtt_to_timescaledb.parse_state_payload(b"invalid_text"))

    def test_bench_fallback_formats(self):
        self.assertEqual(mqtt_to_timescaledb.parse_state_payload(b"\x00"), (None, 0, "NORMAL"))
        self.assertEqual(mqtt_to_timescaledb.parse_state_payload(b"1"), (None, 1, "ANOMALY"))
        self.assertEqual(mqtt_to_timescaledb.parse_state_payload(b"ANOMALY:1"), (None, 1, "ANOMALY"))

    def test_on_message_commits_valid_frame_and_skips_bad(self):
        conn = FakeConn()
        cursor = FakeCursor()
        on_message = mqtt_to_timescaledb.make_on_message(conn, cursor)

        on_message(None, None, SimpleNamespace(topic="edge_ai/telemetry", payload=make_frame(255, 0x00)))
        on_message(None, None, SimpleNamespace(topic="edge_ai/telemetry", payload=make_frame(0, 0x01)))
        on_message(None, None, SimpleNamespace(topic="edge_ai/telemetry", payload=b"\xAA\x01\x01\x00"))

        self.assertEqual(conn.commits, 2)
        self.assertEqual(len(cursor.rows), 2)
        self.assertEqual(cursor.rows[0][1][1:], (255, 0x00, "NORMAL"))
        self.assertEqual(cursor.rows[1][1][1:], (0, 0x01, "ANOMALY"))

    def test_serial_bench_logger_parses_normal_and_fault_lines(self):
        normal_line = (
            "[SEQ=193][NORMAL 194/20] T=31.00C RH=64.50% VOC=31445 NOx=17993 | "
            "EWMA=31409.00 res=36.00 | ML=I8 p=00% ml=408us(max=409us) | "
            "UART4=[AA C1 00 67] | tot=797us"
        )
        parsed = serial_bench_logger.parse_stm32_line(normal_line)
        self.assertIsNotNone(parsed)
        self.assertEqual(parsed["seq"], 193)
        self.assertEqual(parsed["state"], "NORMAL")
        self.assertEqual(parsed["step"], "194/20")
        self.assertAlmostEqual(parsed["temp_c"], 31.00)
        self.assertAlmostEqual(parsed["rh_pct"], 64.50)
        self.assertEqual(parsed["voc_raw"], 31445)
        self.assertEqual(parsed["nox_raw"], 17993)
        self.assertAlmostEqual(parsed["ewma_baseline"], 31409.00)
        self.assertAlmostEqual(parsed["residual"], 36.00)
        self.assertEqual(parsed["ml_mode"], "I8")
        self.assertEqual(parsed["prob_pct"], 0)
        self.assertEqual(parsed["ml_us"], 408)
        self.assertEqual(parsed["max_ml_us"], 409)
        self.assertEqual(parsed["uart4_hex"], "AA C1 00 67")
        self.assertEqual(parsed["tot_us"], 797)

        fault_line = "[SEQ=012][FAULT] UART4=[AA 0C FF E2] faults=1 I2C_err=0x04"
        parsed_fault = serial_bench_logger.parse_stm32_line(fault_line)
        self.assertIsNotNone(parsed_fault)
        self.assertEqual(parsed_fault["seq"], 12)
        self.assertEqual(parsed_fault["state"], "FAULT")
        self.assertEqual(parsed_fault["faults"], 1)
        self.assertEqual(parsed_fault["i2c_err"], "0x04")
        self.assertEqual(parsed_fault["uart4_hex"], "AA 0C FF E2")

        self.assertIsNone(serial_bench_logger.parse_stm32_line(""))
        self.assertIsNone(serial_bench_logger.parse_stm32_line("=== Edge AI Telemetry Node ==="))
        self.assertAlmostEqual(serial_bench_logger.percentile([10.0, 20.0, 30.0, 40.0], 50.0), 25.0)

    def test_correlator_bidirectional_and_baud_compensation(self):
        corr = serial_bench_logger.MqttLatencyCorrelator("localhost", 1883, "edge_ai/telemetry", baud=115200)

        # Case 1: STM32 serial line finishes before MQTT packet arrives.
        # 115 bytes @ 115200 baud (8N1 = 10 bits/byte) -> 9.9826 ms USART3 serialization delay.
        corr.record_stm32_seq(10, 100.010, line_bytes=115)
        with corr._lock:
            tx_ts = corr._pending_seq_ts.pop(10)
            corr._record_pair(tx_ts, 100.015)

        # Case 2: MQTT packet arrives BEFORE USART3 newline completes on host.
        with corr._lock:
            corr._pending_mqtt_ts[11] = 200.008
        corr.record_stm32_seq(11, 200.012, line_bytes=115)  # est UART4 tx ~ 200.002017

        self.assertEqual(corr.matched_count, 2)
        self.assertEqual(len(corr.latencies_ms), 2)
        self.assertAlmostEqual(corr.latencies_ms[0], 14.9826, places=2)
        self.assertAlmostEqual(corr.latencies_ms[1], 5.9826, places=2)

    def test_raw_calibration_frame_parser_and_dashboard_json(self):
        frame = make_raw_frame(
            seq_id=29,
            state_code=0x01,
            temp_c_x100=-250,
            rh_pct_x100=6842,
            voc_raw=30880,
            nox_raw=18110,
            ewma_baseline=31520,
            prob_pct=92,
            flags=0x03,
        )
        parsed = mqtt_raw_dataset_logger.parse_raw_calibration_frame(frame)
        self.assertIsNotNone(parsed)
        self.assertEqual(parsed["seq"], 29)
        self.assertEqual(parsed["state"], "ANOMALY")
        self.assertAlmostEqual(parsed["temp_c"], -2.50)
        self.assertAlmostEqual(parsed["rh_pct"], 68.42)
        self.assertEqual(parsed["voc_raw"], 30880)
        self.assertEqual(parsed["nox_raw"], 18110)
        self.assertEqual(parsed["ewma_baseline"], 31520)
        self.assertEqual(parsed["prob_pct"], 92)
        self.assertTrue(parsed["warmed_up"])
        self.assertTrue(parsed["int8_mode"])

        bad_crc = frame[:15] + bytes([frame[15] ^ 0x01])
        bad_sync = b"\xAA" + frame[1:]
        self.assertIsNone(mqtt_raw_dataset_logger.parse_raw_calibration_frame(bad_crc))
        self.assertIsNone(mqtt_raw_dataset_logger.parse_raw_calibration_frame(bad_sync))
        self.assertIsNone(mqtt_raw_dataset_logger.parse_raw_calibration_frame(frame[:15]))

        dash_path = Path(__file__).resolve().parent / "grafana" / "dashboards" / "edge_ai_telemetry.json"
        dash = json.loads(dash_path.read_text(encoding="utf-8"))
        self.assertEqual(dash["uid"], "edge-ai-telemetry-node")
        self.assertGreaterEqual(len(dash["panels"]), 5)

        lab_dash_path = Path(__file__).resolve().parent / "grafana" / "dashboards" / "edge_ai_lab_sensors.json"
        lab_dash = json.loads(lab_dash_path.read_text(encoding="utf-8"))
        self.assertEqual(lab_dash["uid"], "edge-ai-lab-sensors")
        self.assertGreaterEqual(len(lab_dash["panels"]), 8)


if __name__ == "__main__":
    unittest.main()
