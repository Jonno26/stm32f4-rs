#![no_std]
#![no_main]

//! Node `RX1_NODE_ID`: only transmits when polled by the gateway. Answers
//! `GetTelemetry` / `GetTemp` / `GetHumidity` from a `Telemetry` snapshot refreshed
//! before each poll, and `Ping` with an empty OK. Each response starts with a
//! `NodeStatus` byte, so commands it can't handle are reported back to the host.

use defmt::{Debug2Format, info, warn};
use embassy_embedded_hal::shared_bus::asynch::spi::SpiDevice;
use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::Duration;
use embedded_nrf24l01_async::NRF24L01;
use static_cell::StaticCell;
pub use stm32f4_rs::prelude::*;
use stm32f4_rs::protocol::{Node, NodeEvent};

use defmt_rtt as _;
#[cfg(debug_assertions)]
use panic_probe as _;
#[cfg(not(debug_assertions))]
use panic_reset as _;

static I2C_BUS: StaticCell<Mutex<NoopRawMutex, I2c<'static, Async, Master>>> = StaticCell::new();

/// Largest request / response this node handles (+2 bytes CRC).
const MESSAGE_BUF: usize = 512;
/// How long each `poll` waits for a frame. This is also roughly how often the
/// `Telemetry` snapshot is refreshed, so it bounds how stale readings can be.
const POLL_TIMEOUT: Duration = Duration::from_secs(1);

#[embassy_executor::main]
async fn spawner(_spawner: Spawner) {
    main().await;
}

async fn main() {
    let board = STM32F4::init();

    let internal_i2c = board.internal_i2c;
    let i2c_bus = I2C_BUS.init(Mutex::new(internal_i2c));
    let temp_i2c = I2cDevice::new(i2c_bus);
    let mut temp_sensor = TempSensor::new(temp_i2c);

    // CE is PB2.
    let ce = Output::new(board.pb2, Level::Low, Speed::Medium);
    // Assumes CSN is wired to PA15 (external_spi_cs)
    let csn = Output::new(board.external_spi_cs, Level::High, Speed::Medium);
    let spi_bus = Mutex::<NoopRawMutex, _>::new(board.external_spi);
    let spi_device = SpiDevice::new(&spi_bus, csn);

    let standby = NRF24L01::new(ce, spi_device).await.unwrap_or_else(|err| {
        core::panic!("nRF24L01 initialization failed: {:?}", Debug2Format(&err))
    });
    let radio = Nrf24Radio::new(standby, RX1_NODE_ID, Nrf24Config::default())
        .await
        .unwrap_or_else(|err| core::panic!("nRF24L01 setup failed: {:?}", Debug2Format(&err)));

    let mut node = Node::<_, MESSAGE_BUF>::new(radio, RX1_NODE_ID);
    info!("Node {} waiting for polls", RX1_NODE_ID);

    let mut telem = Telemetry::default();

    loop {
        // Refresh the snapshot before each poll. The poll handler is synchronous, so the
        // async sensor reads have to happen here, outside it. On error, keep the previous
        // values (they just get older).
        match temp_sensor.read_temperature_and_humidity().await {
            Ok((temp_c, humidity)) => {
                telem.temp_c = temp_c;
                telem.humidity = humidity;
            }
            Err(err) => {
                warn!("Temp sensor read failed: {:?}", Debug2Format(&err));
                telem.temp_c = -1f32;
                telem.humidity = -1f32;
            }
        }

        let event = node
            .poll(POLL_TIMEOUT, |request, response| {
                build_response(request, response, &telem)
            })
            .await;

        match event {
            Ok(NodeEvent::Idle) => {}
            Ok(event) => info!("{}", event),
            Err(err) => warn!("Link error: {:?}", Debug2Format(&err)),
        }
    }
}

// Note on the `Telemetry` snapshot (struct defined in `stm32f4_rs::command`):
//
// The main loop refreshes it before each `poll`, and `build_response` answers from it
// instead of reading the sensors itself. The poll handler is synchronous and runs while
// the gateway waits for a reply, so it must not do slow async I/O.
//
// **As a result, readings sent to the gateway are up to one refresh period old**:
// about one `POLL_TIMEOUT`, plus the time a sensor read takes. If a read fails, the
// previous value is kept, so it can be older still.

/// Builds the response to a gateway request from the latest `Telemetry` snapshot.
///
/// Input Arguments:
/// - request: holds the gateway's message after all its fragments have been joined and the CRC checked and removed.
///   The first byte is the `Command`.
/// - response: An empty buffer the node uses for its response. It is limited to the largest response that fits in one message
/// - telem: the latest sensor snapshot. Values are not read live (see `Telemetry`).
///
/// The returned usize tells the node how much of the buffer was filled; it is stored in cache_len.
///
/// Every response is `[status][data]`, where status is a `NodeStatus`. The gateway sends
/// `data` to the host in an ACK when status is `Ok`, and sends a NACK otherwise.
/// - `GetTelemetry`: `Ok` and the whole snapshot (`Telemetry::to_bytes`, 8 bytes).
/// - `GetTemp` / `GetHumidity`: `Ok` and the single value as a big-endian `f32` (4 bytes).
/// - `Ping`: `Ok` and no data.
/// - `GetGpsCord`: `Unsupported`, because this node has no GPS.
/// - Unknown or empty requests: `UnknownCommand`.
fn build_response(request: &[u8], response: &mut [u8], telem: &Telemetry) -> usize {
    let command = match request.first() {
        Some(&cmd) => Command::convert_from(cmd),
        None => Command::UnknownCommand,
    };
    debug!("received command: {}", command);

    let Some((status_byte, data)) = response.split_first_mut() else {
        // No room even for the status byte; the link layer never does this.
        return 0;
    };

    let (status, data_len) = match command {
        Command::GetTelemetry => write_data(data, &telem.to_bytes()),
        Command::GetTemp => write_data(data, &telem.temp_c.to_be_bytes()),
        Command::GetHumidity => write_data(data, &telem.humidity.to_be_bytes()),
        Command::Ping => (NodeStatus::Ok, 0),
        Command::GetGpsCord => (NodeStatus::Unsupported, 0),
        Command::UnknownCommand => {
            warn!("Unknown command byte {:?} from gateway", request.first());
            (NodeStatus::UnknownCommand, 0)
        }
    };

    *status_byte = status as u8;
    debug!("response: {}, {} data bytes", status, data_len);
    1 + data_len
}

/// Copies `bytes` to the start of `data`. Returns `Ok` and the length, or `Unsupported`
/// and 0 if `data` is too small to hold them all.
fn write_data(data: &mut [u8], bytes: &[u8]) -> (NodeStatus, usize) {
    match data.get_mut(..bytes.len()) {
        Some(out) => {
            out.copy_from_slice(bytes);
            (NodeStatus::Ok, bytes.len())
        }
        None => (NodeStatus::Unsupported, 0),
    }
}
