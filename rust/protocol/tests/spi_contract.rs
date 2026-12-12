use openhelmet_protocol::runtime::{Command, CommandKind, Membership, Role, State};
use openhelmet_wire::{audio_bundle as audio, bridge};
use std::io::Write;
use std::process::{Command as Process, Stdio};

#[test]
fn esp_and_nrf_exchange_spi_records() {
    let exe = std::env::temp_dir().join(format!("omi-spi-{}", std::process::id()));
    assert!(
        Process::new(std::env::var_os("CC").unwrap_or_else(|| "cc".into()))
            .current_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/../.."))
            .args([
                "-std=c11",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-I.",
                "rust/protocol/tests/spi_peer.c",
                "shared/bridge_frame.c",
                "shared/audio_bundle.c",
                "-o"
            ])
            .arg(&exe)
            .status()
            .unwrap()
            .success()
    );
    let mut peer = Process::new(&exe)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    std::fs::remove_file(exe).unwrap();
    let status = Membership {
        role: Role::Participant,
        peer_count: 3,
        node_id: 4,
        state: State::Active,
        slot_index: -1,
        coordinator_id: 1,
        membership_known: true,
    }
    .status_v6();
    let ack = Command {
        kind: CommandKind::Pause,
        generation: 254,
        talk_channel: 0,
    }
    .ack_payload(-1);
    let event = [7, ack[0], ack[1], ack[2]];
    for (kind, data) in [(2, &status[..]), (3, &event[..])] {
        let mut bytes = [0; 256];
        assert_ne!(
            bridge::encode(&mut bytes, bridge::NRF_SPI_MAX_PAYLOAD, 1, kind, data),
            0
        );
        peer.stdin.as_mut().unwrap().write_all(&bytes).unwrap();
    }
    let output = peer.wait_with_output().unwrap();
    assert!(output.status.success());
    let frame = bridge::decode(&output.stdout, bridge::NRF_SPI_MAX_PAYLOAD).unwrap();
    assert_eq!((frame.seq, frame.frame_type), (255, 6));
    let bundle = audio::audio_bundle_parse(frame.payload).unwrap();
    assert_eq!(
        (bundle.current_seq, bundle.stream_id, bundle.codec),
        (0x1234, 4, 2)
    );
    assert_eq!(
        bundle.flags,
        audio::CURRENT_ACTIVE | audio::PREVIOUS1_PRESENT
    );
    assert_eq!(
        (bundle.current_data[0], bundle.previous1_data[0]),
        (0x13, 0x42)
    );
    let mut encoded = [0; audio::MAX_SIZE];
    let len = audio::audio_bundle_encode(&bundle, &mut encoded);
    assert_eq!(&encoded[..len], frame.payload);
}
