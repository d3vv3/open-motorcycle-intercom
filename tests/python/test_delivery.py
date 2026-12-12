from benchmark import PortReader, PortStats, compute_correlated_delivery


def captured_burst(ports=None, *, reconnect_mid_burst=False):
    """Selected counters from the Dec 12 two-node run, relative to pre-speech."""
    if ports is None:
        ports = [PortStats(port=name) for name in ("esp1", "radio1", "esp2", "radio2")]
    a, tx, b, rx = [PortReader(s.port, 115200, None, "", s) for s in ports]
    for t, sent, received, kept, decoded in [(0, 0, 0, 0, 0), (40, 947, 937, 935, 941)]:
        if sent and reconnect_mid_burst:
            a._open_serial((None, None, None), connected_once=True)
        for i in range(6):
            tx._parse_line("actor=initialized state=3 role=1 node=1 slot=0", t+i)
            rx._parse_line("actor=initialized state=3 role=2 node=2 slot=1", t+i)
            tx._parse_line(f"PIPE_AUDIO_IN v=1 spi_audio_in={sent}", t+i)
            tx._parse_line(f"PIPE_AUDIO_TX v=1 rf_audio_ok={sent}", t+i)
            rx._parse_line(f"PIPE_AUDIO_RX v=1 rf_rx_audio_ok={received} spi_out_ok={received}", t+i)
            rx._parse_line(f"PIPE_BRIDGE v=1 tx_audio={received}", t+i)
            rx._parse_line("PIPE_RADIO v=1 bad_crc=11 starved=0 queue_rejects=0", t+i)
        a._parse_line(f"PIPE v=1 dev=esp stage=transport node=1 spi_ok={sent}", t+2)
        a._parse_line(f"PIPE v=1 dev=esp stage=audio part=tx epoch_id=0xae2b6412 capture_ok={2002 if sent else 0} vox_skip={1055 if sent else 0} encode_ok={sent} tx_handoff={sent}", t+3)
        b._parse_line(f"PIPE v=1 dev=esp stage=transport node=2 spi_rx={received} play_q_ok={kept} play_q_drop={received-kept} prev1_accept={decoded-kept}", t+1)
        b._parse_line(f"PIPE v=1 dev=esp stage=audio part=rx epoch_id=0x98fdec7e rx_store_pop={decoded}", t+2)
        b._parse_line(f"PIPE v=1 dev=esp stage=audio part=playout epoch_id=0x98fdec7e decode_ok={decoded} i2s_err=0", t+2)
    return ports


def test_recovery_and_quiet_frames():
    link, = compute_correlated_delivery(captured_burst())["links"]
    assert link["delivery_pct"] == 99.37
    counts = link["counters"]
    assert [counts[k] for k in ("encode_ok", "rf_rx_audio_ok", "play_q_ok", "decode_ok")] == [947, 937, 935, 941]


def test_combined_send_accounts_for_two_frames():
    ports = captured_burst()
    tx = ports[1].trace.samples
    tx["local_deferred_recovery"] = [(t, int(count > 0)) for t, count in tx["rf_audio_ok"]]
    tx["rf_audio_ok"] = [(t, max(0, count - 1)) for t, count in tx["rf_audio_ok"]]
    link, = compute_correlated_delivery(ports)["links"]
    assert link["counters"]["tx_frame_shortfall"] == 0
    assert link["counters"]["local_deferred_recovery"] == 1


def test_spi_shortfall_is_visible_even_when_recovered():
    ports = captured_burst()
    sink = ports[2].trace.samples
    sink["spi_rx"][-1] = (41, 936)
    sink["play_q_ok"][-1] = (41, 934)
    sink["prev1_accept"][-1] = (41, 7)
    link, = compute_correlated_delivery(ports)["links"]
    assert link["delivery_pct"] == 99.37
    assert link["counters"]["spi_rx_shortfall"] == 1


def test_no_estimate_across_missing_boundary_or_restart():
    ports = captured_burst()
    ports[2].trace.samples["decode_ok"].pop()
    assert not compute_correlated_delivery(ports)["links"]
    ports = captured_burst()
    ports[1].trace.record(50, "PIPE_AUDIO_TX v=1 rf_audio_ok=0", None)
    assert not compute_correlated_delivery(ports)["links"]


def test_reconnect_requires_two_new_boundaries(monkeypatch):
    monkeypatch.setattr("benchtool.capture._reconnect_candidates", lambda *_: ["esp1"])
    monkeypatch.setattr("benchtool.capture.serial.Serial", lambda *args, **kwargs: object())
    ports = captured_burst(reconnect_mid_burst=True)
    assert ports[0].reconnects == 1
    assert not compute_correlated_delivery(ports)["links"]
    ports = [PortStats(port=name) for name in ("esp1", "radio1", "esp2", "radio2")]
    reader = PortReader("esp1", 115200, None, "", ports[0])
    reader._open_serial((None, None, None), connected_once=True)
    captured_burst(ports)
    assert compute_correlated_delivery(ports)["links"][0]["delivery_pct"] == 99.37
