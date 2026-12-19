#![no_std]

pub mod board;
pub mod board_peripherals;
pub mod channel;
pub mod command;
pub mod protocol;
pub mod radio;
pub use board::*;
pub use board_peripherals::*;
pub use channel::*;
pub use command::*;
pub use radio::*;
// use embedded_hal::delay::DelayNs;

pub mod prelude {
    pub use super::*;
}

pub use ublox::{
    FixedBuffer, Parser, ParserBuilder, ParserError, UbxPacket, UbxPacketMeta,
    mon_ver::MonVer,
    mon_ver::MonVerOwned,
    nav_pvt::proto33::{NavPvt, NavPvtOwned},
    nav_sat::{NavSat, NavSatOwned},
    proto33::{PacketRef, Proto33},
    rxm_cor::RxmCor,
    sec_sig::{JammingState, SecSig, SecSigOwned, SpoofingState},
};

// use core::error::Error;
pub use defmt::{debug, error, info, trace, warn};
pub use embassy_embedded_hal::shared_bus::{I2cDeviceError, asynch::i2c::I2cDevice};
pub use embassy_stm32::{
    Peri,
    exti::ExtiInput,
    gpio::{AnyPin, Input, Level, Output, Pin, Pull, Speed},
    i2c::{self, Address, I2c, Master},
    mode::Blocking,
    peripherals::*,
    spi::Spi,
};
pub use embassy_time::{Delay, Duration, Timer, block_for};
pub use embedded_hal_async::i2c::{Error as I2cErrorEmbeddedHal, I2c as I2cAsync};
use embedded_hal_async::spi::SpiDevice;

/////////
pub const MAX_M10S_ADDRESS: u8 = 0x42;
pub const MAX_M10S_NUM_BYTES_HIGH_ADDR: u8 = 0xFD;
pub const MAX_M10S_NUM_BYTES_LOW_ADDR: u8 = 0xFE;
pub const MAX_M10S_DATA_ADDR: u8 = 0xFF;
pub const MAX_M10S_SYNC_BYTE1: u8 = 0xB5;
pub const MAX_M10S_SYNC_BYTE2: u8 = 0x62;

pub const RF_CHANNEL: u8 = 76;
/// Node id of the example rx_node (gateway is `protocol::GATEWAY_ID`).
pub const RX1_NODE_ID: u8 = 0x01;
pub const RX2_NODE_ID: u8 = 0x02;
pub const RX_NODES: [u8; 2] = [RX1_NODE_ID, RX2_NODE_ID];

pub type BoardResult<T, BUS> = Result<T, BoardError<BUS>>;

#[derive(Debug)]
pub enum BoardError<BUS> {
    SpiError,
    I2CError(BUS),
    GpsError,
    ChannelError(ChannelError),
    Other,
}

// impl<BUS> Error for BoardError<BUS> where BUS: embedded_hal_async::i2c::Error {}

// impl<BUS> Display for BoardError<BUS>
// where
//     BUS: embedded_hal_async::i2c::Error,
// {
//     fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
//         match self {
//             BoardError::SpiError => core::write!(f, "Spi Error Occured"),
//             BoardError::I2CError(_) => core::write!(f, "I2C Error Occured"),
//             _ => core::write!(f, "Some other error occured"),
//         }
//     }
// }

impl<BUS> defmt::Format for BoardError<BUS> {
    fn format(&self, f: defmt::Formatter) {
        match self {
            BoardError::SpiError => defmt::write!(f, "Spi Error Occured"),
            BoardError::I2CError(_) => defmt::write!(f, "I2C Error Occured"),
            _ => defmt::write!(f, "Some other error occured"),
        }
    }
}

// implement from bus error to board error
impl<BUS> From<BUS> for BoardError<BUS>
where
    BUS: embedded_hal_async::i2c::Error,
{
    fn from(value: BUS) -> Self {
        BoardError::I2CError(value)
    }
}

impl<BUS> From<MaxM10sConfigError<BUS>> for BoardError<BUS> {
    fn from(value: MaxM10sConfigError<BUS>) -> Self {
        match value {
            MaxM10sConfigError::I2c(error) => BoardError::I2CError(error),
            MaxM10sConfigError::PayloadTooLarge => BoardError::GpsError,
            MaxM10sConfigError::Parser(_) => BoardError::GpsError,
        }
    }
}

pub async fn check_nrf24_connected<SPI: SpiDevice>(spi: &mut SPI) -> Result<bool, SPI::Error> {
    // 0xFF is the NOP command; the nRF24L01+ always shifts out the STATUS register on the first byte.
    // Default STATUS after power-on reset is 0x0E (0b0000_1110).
    // Even if flags change, bit 7 is always 0, and uninitialized MISO lines read 0x00 or 0xFF.
    let mut buf = [0xFFu8];
    spi.transfer_in_place(&mut buf).await?;
    let status = buf[0];

    Ok(status != 0x00 && status != 0xFF && (status & 0x80) == 0)
}

pub mod helpers {
    use super::*;
    pub async fn i2c_scanner<'a>(mut i2c: I2c<'a, Async, Master>) -> I2c<'a, Async, Master> {
        info!("Scanning I2C bus...");
        let mut found_devices = 0;

        for address in 0x08..=0x77 {
            // We use an empty array [] to perform a zero-length address probe
            match i2c.write(Address::SevenBit(address), &[]).await {
                Ok(_) => {
                    info!("Found device at address: 0x{:02X}", address);
                    found_devices += 1;
                }
                Err(i2c::Error::Nack) => {
                    // No device responded at this address (expected behavior for empty slots)
                }
                Err(e) => {
                    // Handle actual bus errors (e.g., arbitration loss or bus errors)
                    warn!("Error at address 0x{:02X}: {:?}", address, e);
                }
            }
        }

        info!("found devices: {}", found_devices);

        i2c
    }

    pub fn i2c_scanner_blocking<'a>(
        mut i2c: I2c<'a, Blocking, Master>,
    ) -> I2c<'a, Blocking, Master> {
        info!("Scanning I2C bus...");
        let mut found_devices = 0;

        for address in 0x08..=0x77 {
            // We use an empty array [] to perform a zero-length address probe
            match i2c.blocking_write(Address::SevenBit(address), &[]) {
                Ok(_) => {
                    info!("Found device at address: 0x{:02X}", address);
                    found_devices += 1;
                }
                Err(i2c::Error::Nack) => {
                    // No device responded at this address (expected behavior for empty slots)
                }
                Err(e) => {
                    // Handle actual bus errors (e.g., arbitration loss or bus errors)
                    warn!("Error at address 0x{:02X}: {:?}", address, e);
                }
            }
        }

        info!("found devices: {}", found_devices);

        i2c
    }
}
