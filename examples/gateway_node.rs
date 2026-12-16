#![no_std]
#![no_main]

//! Polls `RX_NODE_ID` every 2 s with `GetTelemetry`, stores the reply in a `Telemetry`
//! and logs it over defmt. Pair with `rx_node`.

use defmt::{Debug2Format, info, warn};
use embassy_embedded_hal::shared_bus::asynch::spi::SpiDevice;
use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::Timer;
use embedded_nrf24l01_async::NRF24L01;
pub use stm32f4_rs::prelude::*;
use stm32f4_rs::protocol::{GATEWAY_ID, Gateway, LinkConfig};

use defmt_rtt as _;
#[cfg(debug_assertions)]
use panic_probe as _;
#[cfg(not(debug_assertions))]
use panic_reset as _;

const POLL_INTERVAL_MS: u64 = 2_000;
/// Largest response we accept (+2 bytes CRC).
const RESPONSE_BUF: usize = 512;

#[embassy_executor::main]
async fn spawner(_spawner: Spawner) {
    main().await;
}

async fn main() {
    let board = STM32F4::init();
    let mut red_led = board.red_led;
    red_led.set_low();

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
    info!(
        "Gateway polling node {} every {} ms",
        RX_NODE_ID, POLL_INTERVAL_MS
    );

    // Last reading received from the node. Kept across polls so a failed poll leaves the
    // previous value in place.
    let mut telemetry: Option<Telemetry> = None;

    let request = [Command::GetTelemetry as u8];
    loop {
        match gateway.request(RX_NODE_ID, &request).await {
            Ok(response) => {
                match Telemetry::from_bytes(response) {
                    Some(reading) => {
                        telemetry = Some(reading);
                        info!(
                            "Node {} telemetry: temp {} C, humidity {} %",
                            RX_NODE_ID, reading.temp_c, reading.humidity
                        );
                    }
                    None => warn!(
                        "Node {} sent a malformed telemetry response ({} bytes): {}",
                        RX_NODE_ID,
                        response.len(),
                        response
                    ),
                }
                strobe_led(&mut red_led, 100).await;
            }
            Err(err) => warn!(
                "Poll to node: {} failed: {:?}. Last telemetry: {}",
                RX_NODE_ID,
                Debug2Format(&err),
                telemetry
            ),
        }

        Timer::after_millis(POLL_INTERVAL_MS).await;
    }
}

async fn strobe_led<'a>(led: &mut Output<'a>, delay_millis: u64) {
    led.set_high();
    Timer::after_millis(delay_millis).await;
    led.set_low();
}
