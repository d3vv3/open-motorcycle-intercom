"""Two-node delivery estimates from bursts bounded by idle radio counters."""

from dataclasses import dataclass, field
from itertools import groupby, permutations
import re

_TX_DETAILS = ("local_prefit_no_time", "local_prefit_consumed", "local_deferred_recovery",
               "rf_audio_fail", "tx_ring_drop", "tx_purge_drop", "relay_ring_drop",
               "bundle_late_drop")


@dataclass
class Trace:
    nodes: set[int] = field(default_factory=set)
    epochs: set[str] = field(default_factory=set)
    samples: dict[str, list[tuple[float, int]]] = field(default_factory=dict)
    invalid: bool = False

    def record(self, at, line, pipe):
        if pipe and pipe["dev"] == "esp":
            if pipe["stage"] == "transport":
                node = pipe.get("node")
                if isinstance(node, int) and node > 0:
                    self.nodes.add(node)
            elif pipe["stage"] == "audio" and "epoch_id" in pipe:
                self.epochs.add(str(pipe["epoch_id"]))
            else:
                return
            values = pipe
        elif "actor=initialized" in line:
            match = re.search(r"\bstate=3 role=\d+ node=(\d+) ", line)
            if match:
                self.nodes.add(int(match[1]))
            return
        elif line.startswith("PIPE_") and " v=1 " in line:
            if "actor_stale=true" in line:
                return
            values = {k: int(v) for k, v in re.findall(r"\b(\w+)=(\d+)\b", line)}
        else:
            return
        for key in ("capture_ok", "vox_skip", "encode_ok", "tx_handoff", "spi_ok",
                    "spi_audio_in", "rf_audio_ok", "rf_rx_audio_ok", "spi_out_ok",
                    "tx_audio", "spi_rx", "play_q_ok", "play_q_drop", "prev1_accept",
                    "rx_store_pop", "decode_ok", "i2s_err", "starved", "queue_rejects",
                     "bad_crc", "boots", "spi_clock_us", "local_tx_depth", *_TX_DETAILS):
            value = values.get(key)
            if not isinstance(value, int):
                continue
            history = self.samples.setdefault(key, [])
            if history and ((key != "local_tx_depth" and value < history[-1][1]) or at < history[-1][0]
                            or (key == "boots" and value != history[-1][1])):
                self.invalid = True
            history.append((at, value))


def _quiet(samples):
    # Allow one missing 1 Hz sample. A long USB outage is not silence.
    for _, group in groupby(samples, key=lambda pair: pair[1]):
        times = [t for t, _ in group]
        if times[-1] - times[0] >= 4 and all(b - a < 2.5 for a, b in zip(times, times[1:])):
            yield times[0], times[-1]


def _boundaries(source, tx, rx, sink):
    tx_keys = ["spi_audio_in", "rf_audio_ok", *(key for key in _TX_DETAILS if key in tx)]
    for a, b in _quiet(tx["rf_audio_ok"]):
        for c, d in _quiet(rx["rf_rx_audio_ok"]):
            start, end = max(a, c), min(b, d)
            if end - start < 4:
                continue
            boundary = {}
            for samples, keys in (
                (source, "capture_ok vox_skip encode_ok tx_handoff spi_ok"),
                (tx, " ".join(tx_keys)),
                (rx, "rf_rx_audio_ok spi_out_ok tx_audio bad_crc starved queue_rejects"),
                (sink, "spi_rx play_q_ok play_q_drop prev1_accept rx_store_pop decode_ok i2s_err"),
            ):
                for key in keys.split():
                    points = [(t, v) for t, v in samples.get(key, []) if start <= t <= end]
                    if not points:
                        break
                    if key not in {"capture_ok", "vox_skip", "bad_crc", "starved",
                                   "queue_rejects", "i2s_err"} and points[0][1] != points[-1][1]:
                        break
                    boundary[key] = points[-1][1]
                else:
                    continue
                break
            else:
                yield end, boundary


def compute_correlated_delivery(all_stats):
    esp, radio = {}, {}
    unknown = {"status": "insufficient correlated data", "links": []}
    for port in all_stats:
        trace = port.trace
        if not trace.nodes:
            continue
        if trace.invalid or len(trace.nodes) != 1:
            return unknown
        node = next(iter(trace.nodes))
        target = radio if {"rf_audio_ok", "rf_rx_audio_ok"} & trace.samples.keys() else esp
        if node in target or (target is esp and len(trace.epochs) != 1):
            return unknown
        target[node] = trace.samples
    if len(esp) != 2 or esp.keys() != radio.keys():
        return unknown

    links = []
    for a, b in permutations(sorted(esp)):
        if "rf_rx_audio_ok" not in radio[b] or "rf_audio_ok" not in radio[a]:
            continue
        boundaries = list(_boundaries(esp[a], radio[a], radio[b], esp[b]))
        for (start, before), (end, after) in zip(boundaries, boundaries[1:]):
            counts = {k: v - before[k] for k, v in after.items()}
            sent, decoded = counts["encode_ok"], counts["decode_ok"]
            if not sent:
                continue
            # A proven predecessor delivers two local entries in one RF packet.
            if "local_deferred_recovery" in counts:
                counts["tx_frame_shortfall"] = (counts["spi_audio_in"] - counts["rf_audio_ok"]
                                                - counts["local_deferred_recovery"])
            depths = [v for t, v in radio[a].get("local_tx_depth", []) if start <= t <= end]
            if depths:
                counts["sampled_tx_depth_max"] = max(depths)
            ordered = [counts[k] for k in (
                "encode_ok", "tx_handoff", "spi_ok", "spi_audio_in", "rf_audio_ok",
                "rf_rx_audio_ok", "spi_out_ok", "tx_audio", "spi_rx", "play_q_ok")]
            if (ordered != sorted(ordered, reverse=True) or decoded > sent
                    or decoded > counts["rx_store_pop"]
                    or counts["rx_store_pop"] > counts["play_q_ok"] + counts["prev1_accept"]):
                continue
            counts["spi_rx_shortfall"] = counts["tx_audio"] - counts["spi_rx"]
            links.append(dict(sender_node=a, receiver_node=b, start=start, end=end,
                              counters=counts, delivery_pct=round(100 * decoded / sent, 2)))
    return {"status": "estimated", "links": links} if links else unknown


def delivery_lines(stats):
    result = compute_correlated_delivery(stats)
    yield f"Two-node delivery: {result['status']}"
    for link in result["links"]:
        yield (f"  {link['sender_node']} -> {link['receiver_node']}: "
               f"{link['delivery_pct']}% encoded to decoded")
        for key, count in link["counters"].items():
            yield f"    {key:22} {count}"
