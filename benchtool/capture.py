"""Serial port discovery, identity tracking, and the reader thread."""

from __future__ import annotations

import glob
import threading
from contextlib import suppress
from datetime import datetime, timezone

import serial
from serial.tools import list_ports

from benchtool.delivery import Trace
from benchtool.parsers import (
    _PIPE_CPU_GAUGE_KEYS,
    _PIPE_CPU_SPAN_GAUGE_KEYS,
    _IDENTITY_KEYS,
    parse_pipeline_logfmt,
)
from benchtool.stats import PortStats, _pipe_key


def _now_iso() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%fZ")


def _sanitize_port(port: str) -> str:
    return port.replace("/", "_")


def _discover_ports() -> list[str]:
    return sorted(set(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")))


def _serial_identity(port: str) -> tuple[str | None, int | None, int | None]:
    """Return stable USB identity fields for a serial device when available."""
    for info in list_ports.comports():
        if info.device == port:
            return info.serial_number, info.vid, info.pid
    return None, None, None


def _reconnect_candidates(
    original_port: str, identity: tuple[str | None, int | None, int | None]
) -> list[str]:
    """Find the original path or a re-enumerated path for the same USB device."""
    serial_number, vid, pid = identity
    if not serial_number:
        return [original_port]
    infos = list(list_ports.comports())
    original_info = next((info for info in infos if info.device == original_port), None)
    candidates = []
    if original_info is None or (
        original_info.serial_number == serial_number
        and original_info.vid == vid
        and original_info.pid == pid
    ):
        candidates.append(original_port)
    for info in infos:
        if (
            info.device != original_port
            and info.serial_number == serial_number
            and info.vid == vid
            and info.pid == pid
        ):
            candidates.append(info.device)
    return candidates


class PortReader(threading.Thread):
    """Read serial data in background, parse metrics into PortStats."""

    def __init__(
        self,
        port: str,
        baud: int,
        stop_event: threading.Event,
        out_path: str,
        stats: PortStats,
    ) -> None:
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.stop_event = stop_event
        self.out_path = out_path
        self.stats = stats
        self._sample_id = None
        self._audio = {}

    def run(self) -> None:
        identity = _serial_identity(self.port)
        ser = None
        connected_once = False
        with open(self.out_path, "w", encoding="utf-8", errors="replace") as fh:
            while not self.stop_event.is_set():
                if ser is None:
                    ser, connected_once = self._open_serial(identity, connected_once)
                    if ser is None:
                        self.stop_event.wait(0.25)
                        continue
                try:
                    raw = ser.readline()
                except Exception as exc:
                    self.stats.open_error = f"Read error: {exc}"
                    with suppress(OSError):
                        ser.close()
                    ser = None
                    self.stop_event.wait(0.1)
                    continue
                if not raw:
                    continue

                self.stats.bytes_rx += len(raw)
                line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
                self.stats.lines += 1
                timestamp = _now_iso()
                fh.write(f"{timestamp} {line}\n")
                self._parse_line(line, datetime.fromisoformat(timestamp).timestamp())
        if ser is not None:
            ser.close()

    def _open_serial(
        self,
        identity: tuple[str | None, int | None, int | None],
        connected_once: bool,
    ) -> tuple[serial.Serial | None, bool]:
        """Open the first available candidate and update connection state."""
        last_error = None
        for candidate in _reconnect_candidates(self.port, identity):
            try:
                ser = serial.Serial(candidate, self.baud, timeout=0.2)
                self.stats.open_ok = True
                self.stats.open_error = None
                if connected_once:
                    self.stats.reconnects += 1
                    # A reconnect can reboot the board. Never join samples
                    # or multipart audio snapshots across the outage.
                    self.stats.trace = Trace()
                    self._sample_id = None
                    self._audio.clear()
                return ser, True
            except Exception as exc:
                last_error = exc
        self.stats.open_error = f"Open error: {last_error}"
        return None, connected_once

    def _parse_line(self, line: str, timestamp: float | None = None) -> None:
        s = self.stats

        pipe = parse_pipeline_logfmt(line)
        if timestamp is not None:
            s.trace.record(timestamp, line, pipe)
        if pipe is not None:
            name = _pipe_key(pipe)
            if pipe["stage"] == "cpu" and pipe.get("part") == "task":
                name += f":task_id={pipe['task_id']}:task_handle={pipe['task_handle']}"
            values = {k: v for k, v in pipe.items() if isinstance(v, int)}
            if name not in s.first_pipe:
                s.first_pipe[name] = values.copy()
            s.last_pipe[name] = values
            s.pipe_samples[name] = s.pipe_samples.get(name, 0) + 1
            # Retain CPU gauges in first/last, not in cumulative counter history.
            if pipe["stage"] == "cpu":
                history_values = {
                    key: value for key, value in values.items()
                    if key not in _PIPE_CPU_GAUGE_KEYS
                }
            elif pipe["stage"] == "cpu_span":
                history_values = {
                    key: value for key, value in values.items()
                    if key not in _PIPE_CPU_SPAN_GAUGE_KEYS
                }
            else:
                history_values = values.copy()
            s.pipe_history.setdefault(name, []).append(history_values)
            s.pipe_identity[name] = {
                key: value
                for key, value in pipe.items()
                if key in _IDENTITY_KEYS or key in {"dev", "stage", "node_id", "role"}
                or (pipe["stage"] == "cpu" and key in {"task_id", "task_handle", "name_hint"})
            }
            if pipe["dev"] == "esp":
                self._snapshots(pipe, values)

    def _snapshots(self, pipe, values):
        """Project PIPE fields into the compact per-port summaries."""
        s = self.stats

        def record(name, fields, **aliases):
            keys = {k: k for k in fields.split()} | aliases
            if all(key in values for key in keys.values()):
                s._record(name, {k: values[v] for k, v in keys.items()})

        stage = pipe["stage"]
        if stage in ("audio_stats", "audio"):
            sample = pipe.get("epoch_id"), pipe.get("uptime_ms")
            if sample != self._sample_id:
                self._audio.clear()
                self._sample_id = sample
            self._audio.update(values)
        if stage == "audio_stats":
            record("vox", "vox_activations vox_active")
            record("rx_depth", "rx_q_min rx_q_avg rx_q_max rx_q_total")
            record("latency", "lat_avg_ms lat_max_ms")
            record("encode", "enc_avg_us enc_max_us")
            record("decode", "dec_avg_us dec_max_us")
            record("tx_pipeline", "tx_pipe_avg_us tx_pipe_max_us")
            record("rx_pipeline", "rx_pipe_avg_us rx_pipe_max_us")
            s.latency_max_peak_ms = max(s.latency_max_peak_ms, values.get("lat_max_ms", 0))
        elif stage == "audio" and pipe.get("part") == "playout":
            values = self._audio
            record("adaptive", "hold catchup sources")
            if "plc" in values and "grace_empty" in values:
                counters = {k: values[k] for k in ("plc", "grace_empty", "conceal", "seq_reset", "seq_stale") if k in values}
                if "seq_gap" in values:
                    counters["seq_gap_frames"] = values["seq_gap"]
                s._record("conceal", counters)
            record("frame_counts", "", encoded_frames="encode_ok", decoded_frames="decode_ok")
            record("glitch", "rx_und i2s_inc adc_overruns", glitches="glitch")
            self._audio.clear()
        elif stage == "spi":
            record("audio_pipe", "tx_overwr", tx_queued="tx_q_ok", rx_from_nrf="rx_ok")
        elif stage == "e2e" and {"tx", "rx", "gap_evt", "gap_fr", "reset_evt"} <= values.keys():
            s._record("e2e_esp", {k: v for k, v in values.items() if k != "v"})
