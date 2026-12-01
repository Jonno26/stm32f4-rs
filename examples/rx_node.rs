#![no_std]
#![no_main]

//! Node `RX_NODE_ID`: only transmits when polled by the gateway. Each response is
//! 100 bytes (> one nRF24 frame) to exercise fragmentation.

use defmt::{Debug2Format, info, warn};
use embassy_embedded_hal::shared_bus::asynch::spi::SpiDevice;
use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::Duration;
use embedded_nrf24l01_async::NRF24L01;
use stm32f4_rs::protocol::{Node, NodeEvent};
pub use stm32f4_rs::prelude::*;

use defmt_rtt as _;
#[cfg(debug_assertions)]
use panic_probe as _;
#[cfg(not(debug_assertions))]
use panic_reset as _;

/// Largest request / response this node handles (+2 bytes CRC).
const MESSAGE_BUF: usize = 512;
const RESPONSE_LEN: usize = 100;

#[embassy_executor::main]
async fn spawner(_spawner: Spawner) {
    main().await;
}

async fn main() {
    let board = STM32F4::init();

    // Assumes CSN is wired to PA15 (external_spi_cs) and CE to PB2.
    let csn = Output::new(board.external_spi_cs, Level::High, Speed::Medium);
    let ce = Output::new(board.pb2, Level::Low, Speed::Medium);

    let spi_bus = Mutex::<NoopRawMutex, _>::new(board.external_spi);
    let spi_device = SpiDevice::new(&spi_bus, csn);

    let standby = NRF24L01::new(ce, spi_device).await.unwrap_or_else(|err| {
        core::panic!("nRF24L01 initialization failed: {:?}", Debug2Format(&err))
    });
    let radio = Nrf24Radio::new(standby, RX_NODE_ID, Nrf24Config::default())
        .await
        .unwrap_or_else(|err| core::panic!("nRF24L01 setup failed: {:?}", Debug2Format(&err)));

    let mut node = Node::<_, MESSAGE_BUF>::new(radio, RX_NODE_ID);
    info!("Node {} waiting for polls", RX_NODE_ID);

    let mut handled: u32 = 0;
    loop {
        let event = node
            .poll(Duration::from_secs(1), |request, response| {
                handled = handled.wrapping_add(1);
                build_response(request, handled, response)
            })
            .await;

        match event {
            Ok(NodeEvent::Idle) => {}
            Ok(event) => info!("{}", event),
            Err(err) => warn!("Link error: {:?}", Debug2Format(&err)),
        }
    }
}

/// `"node <id> reply <n> req=<request bytes as hex>: "` padded with `a..z` to RESPONSE_LEN.
fn build_response(request: &[u8], count: u32, out: &mut [u8]) -> usize {
    let len = RESPONSE_LEN.min(out.len());
    let mut w = Cursor { buf: &mut out[..len], pos: 0 };
    let _ = core::fmt::write(
        &mut w,
        format_args!("node {} reply {} req=", RX_NODE_ID, count),
    );
    for byte in request {
        let _ = core::fmt::write(&mut w, format_args!("{:02x}", byte));
    }
    let _ = core::fmt::write(&mut w, format_args!(": "));
    let text_len = w.pos;

    for (i, slot) in out[text_len..len].iter_mut().enumerate() {
        *slot = b'a' + (i % 26) as u8;
    }
    len
}

struct Cursor<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl core::fmt::Write for Cursor<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let n = s.len().min(self.buf.len() - self.pos);
        self.buf[self.pos..self.pos + n].copy_from_slice(&s.as_bytes()[..n]);
        self.pos += n;
        Ok(())
    }
}
