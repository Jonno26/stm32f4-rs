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

    // UBX NAV-PVT poll request format
    // let poll_pvt: [u8; 8] = [
    //     0xB5,
    //     0x62, // sync chars
    //     MonVer::CLASS,
    //     MonVer::ID, // class = NAV, id = PVT
    //     0x00,
    //     0x00, // payload length = 0
    //     0x0E,
    //     0x34, // checksum
    // ];

    // Initialize the parser
    // let mut parser: Parser<ublox::FixedBuffer<2048>, Proto33> = Parser::new_fixed();
    // let mut parser = ParserBuilder::new()
    //     .with_protocol::<Proto33>()
    //     .with_fixed_buffer::<2048>();

    // let mut r_buf: [u8; 2] = [0; 2];
    // let write_buf = [MAX_M10S_NUM_BYTES_HIGH_ADDR];
    // let mut buf: [u8; 256] = [0; 256];

    let mut max_m10s = MaxM10s::new(gps_i2c);

    max_m10s.get_version().await?;

    loop {
        max_m10s.get_pvt().await?;
        // Timer::after(Duration::from_millis(1000)).await;
        // max_m10s.get_sec_sig_msg().await?;
        // max_m10s.get_navsat().await?;
        Timer::after(Duration::from_millis(1000)).await;
    }
}
