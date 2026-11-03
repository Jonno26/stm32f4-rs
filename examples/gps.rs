#![no_std]
#![no_main]

use embassy_stm32::{
    i2c::{self, MultiMaster},
    mode,
};
use embassy_time::{Duration, Timer};
pub use stm32f4_rs::prelude::*;

use defmt::*;
use embassy_executor::Spawner;

use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::mutex::Mutex;
use static_cell::StaticCell;

use defmt_rtt as _;
#[cfg(debug_assertions)]
use panic_probe as _;
#[cfg(not(debug_assertions))]
use panic_reset as _;

static I2C_BUS: StaticCell<Mutex<NoopRawMutex, I2c<'static, Async, Master>>> = StaticCell::new();

pub type AsyncI2cDevice<'a> =
    I2cDevice<'a, NoopRawMutex, embassy_stm32::i2c::I2c<'a, mode::Async, i2c::mode::Master>>;

#[embassy_executor::main]
async fn spawner(_spawner: Spawner) {
    let x = main(_spawner).await;
    match x {
        Ok(_) => {}
        Err(e) => match e {
            BoardError::SpiError => error!("{}", e),
            BoardError::Other => error!("{}", e),
            BoardError::I2CError(bus_error) => {
                error!("{}", e);
                let bus_error_kind = bus_error.kind();
                match bus_error_kind {
                    embedded_hal::i2c::ErrorKind::ArbitrationLoss => error!("i2c arbitration loss"),
                    embedded_hal::i2c::ErrorKind::NoAcknowledge(_) => error!("i2c nack"),
                    embedded_hal::i2c::ErrorKind::Other => error!("other i2c error"),
                    embedded_hal::i2c::ErrorKind::Overrun => error!("i2c overrun error"),
                    embedded_hal::i2c::ErrorKind::Bus => error!("i2c bus error"),
                    _ => {}
                }
            }
            BoardError::GpsError => error!("{}", e),
            BoardError::ChannelError(f) => {
                // error!("{}", e);
                match f {
                    ChannelError::FrameError(_) => error!("channel frame error"),
                    ChannelError::RTT => error!("RTT channel error"),
                    ChannelError::USB => error!("USB channel error"),
                    ChannelError::UART => error!("UART channel error"),
                }
            }
        },
    }
}

// #[embassy_executor::main]
async fn main<'a>(_spawner: Spawner) -> BoardResult<(), I2cDeviceError<i2c::Error>> {
    let board = STM32F4::init();

    let m10_reset = board.m10_reset;
    info!("m10 reset pin is: {}", m10_reset.output_level());

    let i2c = board.internal_i2c;
    let i2c_bus = I2C_BUS.init(Mutex::new(i2c));
    let gps_i2c = I2cDevice::new(i2c_bus);
    let internal_i2c = I2cDevice::new(i2c_bus);

    // i2c = helpers::i2c_scanner(i2c);

    let max_m10s = MaxM10s::new(gps_i2c);
    let mut driver = MaxM10sDriver::new(max_m10s);

    // UBX-CFG-VALSET example: enable I2C extended timeout.
    // Key 0x10510002 is CFG-I2C-EXTENDEDTIMEOUT; value 1 is L (true).
    // let cfg_data = [
    //     0x02, 0x00, 0x51, 0x10, // key ID 0x10510002, little-endian
    //     0x01, // value: enabled
    // ];
    // driver
    //     .send_cfg_valset(CfgValSetLayers::RAM, &cfg_data)
    //     .await?;

    driver.get_version().await?;
    // driver
    //     .send_ubx_message(MonVer::CLASS, MonVer::ID, &[])
    //     .await?;

    // let mut r_buf: [u8; 2] = [0; 2];
    // self.i2c
    //     .blocking_write_read(MAX_M10S_ADDRESS, &write_buf, &mut r_buf)
    //     .unwrap();

    // MaxM10sI2cHal::random_address_read(
    //     &mut max_m10s,
    //     MAX_M10S_NUM_BYTES_HIGH_ADDR,
    //     &mut r_buf,
    // ).await?;

    // let bytes_avail: u16 = u16::from_be_bytes(r_buf);
    // info!("bytes_available: {:?}", bytes_avail);

    loop {
        // driver.get_pvt().await?;
        // Timer::after(Duration::from_millis(1000)).await;
        // driver.get_sec_sig_msg().await?;
        // driver.get_navsat().await?;
        // Timer::after(Duration::from_millis(1000)).await;
    }
}
