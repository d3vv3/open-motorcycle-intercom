use core::sync::atomic::{AtomicU32, Ordering};

use embassy_executor::Spawner;
use embassy_nrf::usb::{Driver, vbus_detect::HardwareVbusDetect};
use embassy_nrf::{Peri, peripherals};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Timer, with_timeout};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver, Sender, State};
use embassy_usb::{Builder, Config, UsbDevice};
use nrf_embassy_firmware::actor_policy::diagnostic_format_allowed;
use nrf_embassy_firmware::diagnostics::{
    DiagnosticLine, DiagnosticSnapshot, IDENTITY, packets, serial_number,
};

use static_cell::StaticCell;

use crate::Irqs;

use crate::timing_backend;

type UsbDriver = Driver<'static, HardwareVbusDetect>;
static SNAPSHOTS: Channel<CriticalSectionRawMutex, DiagnosticSnapshot, 8> = Channel::new();
static DROPS: AtomicU32 = AtomicU32::new(0);

static CONFIG_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
static BOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
static MSOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
static CONTROL_BUFFER: StaticCell<[u8; 64]> = StaticCell::new();
static CDC_STATE: StaticCell<State<'static>> = StaticCell::new();
static SERIAL: StaticCell<[u8; 16]> = StaticCell::new();

pub fn start(spawner: Spawner, usbd: Peri<'static, peripherals::USBD>) {
    let ficr = embassy_nrf::pac::FICR;
    let serial = SERIAL.init(serial_number(
        ficr.deviceid(0).read(),
        ficr.deviceid(1).read(),
    ));
    // The helper produces exactly sixteen ASCII hex bytes, with no terminator.
    let serial = core::str::from_utf8(serial).expect("hex serial");
    let driver = Driver::new(usbd, Irqs, HardwareVbusDetect::new(Irqs));
    // Reuse the legacy development ID, not a new production USB allocation.
    let mut config = Config::new(0x2FE3, 0x0001);
    config.manufacturer = Some("OpenHelmet");
    config.product = Some("OpenHelmet bridge integration");
    config.serial_number = Some(serial);
    let mut builder = Builder::new(
        driver,
        config,
        CONFIG_DESCRIPTOR.init([0; 256]),
        BOS_DESCRIPTOR.init([0; 256]),
        MSOS_DESCRIPTOR.init([0; 256]),
        CONTROL_BUFFER.init([0; 64]),
    );
    let cdc = CdcAcmClass::new(&mut builder, CDC_STATE.init(State::new()), 64);
    let device = builder.build();
    let (sender, receiver) = cdc.split();
    spawner.spawn(device_task(device).expect("USB device task"));
    spawner.spawn(writer_task(sender).expect("USB writer task"));
    spawner.spawn(reader_task(receiver).expect("USB reader task"));
}

/// The SPI owner never awaits USB, connection state or channel capacity.
pub fn publish(mut snapshot: DiagnosticSnapshot) {
    snapshot.actor = crate::protocol_actor::latest();
    snapshot.software_capability = crate::protocol_actor::capable();
    snapshot.rpc = crate::bridge_rpc_mailbox::snapshot().ok();
    snapshot.drops = DROPS.load(Ordering::Relaxed);
    if SNAPSHOTS.try_send(snapshot).is_err() {
        DROPS.fetch_add(1, Ordering::Relaxed);
    }
}

#[embassy_executor::task]
async fn device_task(mut device: UsbDevice<'static, UsbDriver>) {
    // Keep the device/bus/control future alive across all endpoint errors.
    device.run().await;
}

async fn send(sender: &mut Sender<'static, UsbDriver>, bytes: &[u8]) -> Result<(), ()> {
    for packet in packets(bytes) {
        if !matches!(
            with_timeout(Duration::from_secs(1), sender.write_packet(packet)).await,
            Ok(Ok(()))
        ) {
            return Err(());
        }
    }
    // Every formatted line follows a send; hold the next formatting unit until
    // the timing actor has a quiet window. Bounded so a stuck alarm cannot
    // silence diagnostics (worst case one frame).
    for _ in 0..80 {
        if diagnostic_format_allowed(
            timing_backend::alarm_pending(),
            timing_backend::next_alarm_in_us(),
        ) {
            break;
        }
        Timer::after_micros(250).await;
    }
    Ok(())
}

fn drain_latest(mut latest: Option<DiagnosticSnapshot>) -> Option<DiagnosticSnapshot> {
    while let Ok(snapshot) = SNAPSHOTS.try_receive() {
        latest = Some(snapshot);
    }
    latest
}

async fn send_pipeline(
    sender: &mut Sender<'static, UsbDriver>,
    snapshot: DiagnosticSnapshot,
) -> Result<(), ()> {
    for row in nrf_embassy_firmware::diagnostics::PipelineRow::ALL {
        let line = DiagnosticLine::pipeline(snapshot, row).map_err(|_| {
            DROPS.fetch_add(1, Ordering::Relaxed);
        })?;
        send(sender, line.as_bytes()).await.map_err(|_| {
            DROPS.fetch_add(1, Ordering::Relaxed);
        })?;
    }
    Ok(())
}

#[embassy_executor::task]
async fn writer_task(mut sender: Sender<'static, UsbDriver>) {
    loop {
        // POWER removal does not necessarily wake the endpoint's waker.
        if with_timeout(Duration::from_secs(1), sender.wait_connection())
            .await
            .is_err()
        {
            continue;
        }
        let mut latest = drain_latest(None);
        if send(&mut sender, IDENTITY).await.is_ok() {
            loop {
                if latest.is_none() {
                    latest = Some(SNAPSHOTS.receive().await);
                }
                // Discard historical backlog on reconnect and after slow writes.
                latest = drain_latest(latest);
                let mut snapshot = latest.take().expect("snapshot available");
                snapshot.drops = DROPS.load(Ordering::Relaxed);
                // Repeat executing-image metadata so missing enumeration's first
                // write does not lose identity. SPI publishes at bounded 1 Hz.
                if send(&mut sender, IDENTITY).await.is_err() {
                    break;
                }
                let Ok(line) = DiagnosticLine::from_snapshot(snapshot) else {
                    DROPS.fetch_add(1, Ordering::Relaxed);
                    continue;
                };
                if send(&mut sender, line.as_bytes()).await.is_err() {
                    break;
                }
                let Ok(line) = DiagnosticLine::actor_status(snapshot) else {
                    DROPS.fetch_add(1, Ordering::Relaxed);
                    continue;
                };
                if send(&mut sender, line.as_bytes()).await.is_err() {
                    break;
                }
                let Ok(line) = DiagnosticLine::radio_status(snapshot) else {
                    DROPS.fetch_add(1, Ordering::Relaxed);
                    continue;
                };
                if send(&mut sender, line.as_bytes()).await.is_err() {
                    break;
                }

                if send_pipeline(&mut sender, snapshot).await.is_err() {
                    break;
                }
                // Release the line buffer before the next USB write awaits.
                {
                    let Ok(line) =
                        DiagnosticLine::reset(crate::reset_diagnostics_runtime::snapshot())
                    else {
                        DROPS.fetch_add(1, Ordering::Relaxed);
                        continue;
                    };
                    if send(&mut sender, line.as_bytes()).await.is_err() {
                        DROPS.fetch_add(1, Ordering::Relaxed);
                        break;
                    }
                }
            }
        }
        // Also yield if the disabled endpoint produces an immediate error.
        Timer::after_millis(100).await;
    }
}

#[embassy_executor::task]
async fn reader_task(mut receiver: Receiver<'static, UsbDriver>) {
    let mut buffer = [0; 64];
    loop {
        if with_timeout(Duration::from_secs(1), receiver.wait_connection())
            .await
            .is_err()
        {
            continue;
        }
        match with_timeout(Duration::from_secs(1), receiver.read_packet(&mut buffer)).await {
            Ok(Ok(_)) | Err(_) => {}
            Ok(Err(_)) => Timer::after_millis(100).await,
        }
        // All OUT bytes are discarded: no RF commands or runtime-state injection.
    }
}
