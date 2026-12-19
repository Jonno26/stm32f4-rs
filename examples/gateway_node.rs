#![no_std]
#![no_main]

//! USB-to-radio gateway. Waits for command frames from the host over USB CDC-ACM
//! (see `other/command.py`) and forwards each valid command to the node the host
//! names in the frame, so one host can query any node. The node's response goes back
//! to the host in an ACK frame. If the radio request fails, the host gets a NACK.
//! Pair with `rx_node`.
//!
//! Host frame: `[MAGIC][payload len: u16 BE][command][node id][data]`. The node id is
//! the first payload byte and is counted in the payload length. It must be one of
//! `RX_NODES`.
//!
//! The gateway takes the node id out and uses it as the request's destination. The
//! radio request sent to that node is `[command][data]`.

use defmt::{Debug2Format, info, warn};
use embassy_embedded_hal::shared_bus::asynch::spi::SpiDevice;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_stm32::usb::Driver;
use embassy_stm32::{bind_interrupts, peripherals, usb};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::Timer;
use embassy_usb::Builder;
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embedded_nrf24l01_async::NRF24L01;
pub use stm32f4_rs::prelude::*;
use stm32f4_rs::protocol::{GATEWAY_ID, Gateway, LinkConfig};

use defmt_rtt as _;
#[cfg(debug_assertions)]
use panic_probe as _;
#[cfg(not(debug_assertions))]
use panic_reset as _;

bind_interrupts!(struct Irqs {
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
});

/// Largest response we accept (+2 bytes CRC).
const RESPONSE_BUF: usize = 512;
/// Max packet size of the CDC-ACM endpoints (full speed).
const USB_MAX_PACKET: u16 = 64;

#[embassy_executor::main]
async fn spawner(_spawner: Spawner) {
    main().await;
}

async fn main() {
    let board = STM32F4::init();
    let mut red_led = board.red_led;
    red_led.set_low();

    // --- Radio ---
    // Assumes CSN is wired to PA15 and CE to PB2; change these if your wiring differs.
    let csn = Output::new(board.external_spi_cs, Level::High, Speed::Medium);
    let ce = Output::new(board.pb2, Level::Low, Speed::Medium);

    let spi_bus = Mutex::<NoopRawMutex, _>::new(board.external_spi);
    let spi_device = SpiDevice::new(&spi_bus, csn);

    let standby = NRF24L01::new(ce, spi_device).await.unwrap_or_else(|err| {
        core::panic!("nRF24L01 initialization failed: {:?}", Debug2Format(&err))
    });
    let radio = Nrf24Radio::new(standby, GATEWAY_ID, Nrf24Config::default())
        .await
        .unwrap_or_else(|err| core::panic!("nRF24L01 setup failed: {:?}", Debug2Format(&err)));

    let mut gateway = Gateway::<_, RESPONSE_BUF>::new(radio, LinkConfig::default());

    // --- USB CDC-ACM ---
    let mut ep_out_buffer = [0u8; 256];
    let mut usb_config = usb::Config::default();
    // Bus-powered board: no VBUS sensing. Enable it if the board is self-powered.
    usb_config.vbus_detection = false;
    let driver = Driver::new_fs(
        board.usb_otg_fs,
        board.pa12,
        board.pa11,
        Irqs,
        &mut ep_out_buffer,
        usb_config,
    );

    let mut device_config = embassy_usb::Config::new(0xc0de, 0xcafe);
    device_config.manufacturer = Some("Embassy");
    device_config.product = Some("Radio gateway");
    device_config.serial_number = Some("GATEWAY");

    let mut config_descriptor = [0; 256];
    let mut bos_descriptor = [0; 256];
    let mut control_buf = [0; 64];
    let mut state = State::new();

    let mut builder = Builder::new(
        driver,
        device_config,
        &mut config_descriptor,
        &mut bos_descriptor,
        &mut [], // no msos descriptors
        &mut control_buf,
    );
    let class = CdcAcmClass::new(&mut builder, &mut state, USB_MAX_PACKET);
    let mut channel = Usb::new(class);
    let mut usb = builder.build();

    let command_fut = async {
        loop {
            channel.wait_connection().await;
            info!("Host connected; forwarding commands to nodes");
            if let Err(err) = serve_commands(&mut channel, &mut gateway, &mut red_led).await {
                info!("Host disconnected: {}", err);
            }
        }
    };

    // The USB device and the command loop run on this one task.
    join(usb.run(), command_fut).await;
}

/// Forwards commands from `channel` to the node each frame names, and replies to each
/// one: an ACK with the node's response, or a NACK if the radio request fails.
///
/// The first payload byte is the destination node id, which must be in `RX_NODES`. It
/// is removed before forwarding, so the node receives `[command][data]`. A frame with
/// an empty payload or an unknown node gets a NACK and is not forwarded.
///
/// Works with any [`Channel`], so the same loop can run over RTT instead of USB.
///
/// Returns only on a channel error, such as the host disconnecting.
async fn serve_commands<C: Channel, R: Radio, const N: usize>(
    channel: &mut C,
    gateway: &mut Gateway<R, N>,
    led: &mut Output<'_>,
) -> Result<(), ChannelError> {
    let mut payload = [0u8; MAX_PAYLOAD];
    // The radio request is the command byte followed by the host's payload, without the
    // node id. Its size is MAX_PAYLOAD: one command byte plus at most MAX_PAYLOAD - 1
    // data bytes.
    let mut request = [0u8; MAX_PAYLOAD];

    loop {
        let (command, payload_len) = wait_for_command(channel, &mut payload).await?;
        // The first payload byte is the destination node; the rest is the data to send.
        // An empty payload has no node id, so reject it rather than read a stale byte.
        let Some((&node_id, data)) = payload[..payload_len].split_first() else {
            warn!("Rejected command {}: no node id in payload", command);
            send_nack(channel).await?;
            continue;
        };
        // Reject unknown nodes here so the host gets a reply instead of waiting on a
        // radio request that can't succeed.
        if !RX_NODES.contains(&node_id) {
            warn!("Rejected command {}: unknown node {}", command, node_id);
            send_nack(channel).await?;
            continue;
        }

        info!(
            "Host command {} for node: {}, ({} payload bytes)",
            command, node_id, payload_len
        );

        request[0] = command as u8;
        request[1..=data.len()].copy_from_slice(data);

        match gateway.request(node_id, &request[..=data.len()]).await {
            Ok(response) => {
                log_response(node_id, command, response);
                match send_response(channel, response).await {
                    // The node's response is larger than a host frame can carry.
                    Err(ChannelError::FrameError(err)) => {
                        warn!("Can't forward {}-byte response: {}", response.len(), err);
                        send_nack(channel).await?;
                    }
                    result => result?,
                }
                strobe_led(led, 100).await;
            }
            Err(err) => {
                warn!(
                    "Request {} to node {} failed: {:?}",
                    command,
                    node_id,
                    Debug2Format(&err)
                );
                send_nack(channel).await?;
            }
        }
    }
}

/// Logs `node_id`'s response, decoded where its format is known.
fn log_response(node_id: u8, command: Command, response: &[u8]) {
    let decoded = match command {
        Command::GetTelemetry => Telemetry::from_bytes(response).map(|reading| {
            info!(
                "Node {} telemetry: temp {} C, humidity {} %",
                node_id, reading.temp_c, reading.humidity
            );
        }),
        Command::GetTemp | Command::GetHumidity => response.try_into().ok().map(|bytes| {
            info!(
                "Node {} {}: {}",
                node_id,
                command,
                f32::from_be_bytes(bytes)
            )
        }),
        _ => {
            info!("Node {} response to {}: {}", node_id, command, response);
            Some(())
        }
    };
    if decoded.is_none() {
        warn!(
            "Node {} sent a malformed response to {} ({} bytes): {}",
            node_id,
            command,
            response.len(),
            response
        );
    }
}

async fn strobe_led(led: &mut Output<'_>, delay_millis: u64) {
    led.set_high();
    Timer::after_millis(delay_millis).await;
    led.set_low();
}
