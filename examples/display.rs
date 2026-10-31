#![no_std]
#![no_main]

use defmt::{debug, error, info, trace, warn};
use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::{Delay, Timer};
use static_cell::StaticCell;
pub use stm32f4_rs::prelude::*;

use core::fmt::Write;
use embedded_graphics::{
    mono_font::{MonoTextStyleBuilder, ascii::FONT_6X10},
    pixelcolor::BinaryColor,
    prelude::*,
    text::{Baseline, Text},
};
use heapless::String;
use ssd1306::{I2CDisplayInterface, Ssd1306, prelude::*};

use defmt_rtt as _;
#[cfg(debug_assertions)]
use panic_probe as _;
#[cfg(not(debug_assertions))]
use panic_reset as _;

static I2C_BUS: StaticCell<Mutex<NoopRawMutex, I2c<'static, Async, Master>>> = StaticCell::new();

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

async fn main(_spawner: Spawner) -> BoardResult<(), I2cDeviceError<i2c::Error>> {
    let mut board = STM32F4::init();
    info!("Hello World!");
    let internal_i2c = board.internal_i2c;
    let external_i2c = board.external_i2c;
    let external_i2c = helpers::i2c_scanner(external_i2c).await;

    // let internal_i2c = helpers::i2c_scanner(internal_i2c).await;
    // info!("after i2c bus scan");
    let i2c_bus = I2C_BUS.init(Mutex::new(internal_i2c));
    // let gps_i2c = I2cDevice::new(i2c_bus);
    let temp_i2c = I2cDevice::new(i2c_bus);
    let mut temp_sensor = TempSensor::new(temp_i2c);

    let interface = I2CDisplayInterface::new(external_i2c);

    let mut display = Ssd1306::new(interface, DisplaySize128x64, DisplayRotation::Rotate0)
        .into_buffered_graphics_mode();
    display.init().unwrap();

    // SSD1306 display resolution is 128x64
    // So Top left corner is (0,0) and Bottom right corner is (127, 63)

    let text_style = MonoTextStyleBuilder::new()
        .font(&FONT_6X10)
        .text_color(BinaryColor::On)
        .build();

    loop {
        display.clear(BinaryColor::Off).unwrap();

        let (temp, rh) = temp_sensor.read_temperature_and_humidity().await?;

        let mut temp_text = String::<32>::new();
        core::write!(&mut temp_text, "Temp: {:.1} C", temp).unwrap();

        let mut rh_text = String::<32>::new();
        core::write!(&mut rh_text, "RH: {:.1}%", rh).unwrap();

        Text::with_baseline(temp_text.as_str(), Point::zero(), text_style, Baseline::Top)
            .draw(&mut display)
            .unwrap();

        Text::with_baseline(
            rh_text.as_str(),
            Point::new(0, 16),
            text_style,
            Baseline::Top,
        )
        .draw(&mut display)
        .unwrap();

        Text::with_baseline("GPS SAT #: ", Point::new(0, 53), text_style, Baseline::Top)
            .draw(&mut display)
            .unwrap();

        display.flush().unwrap();
        Timer::after_millis(1000).await;
    }

    // loop {
    //     let (temp, rh) = temp_sensor.read_temperature_and_humidity().await?;
    //     info!("temp is: {}°C, rh is: {}%", temp, rh);

    //     board.red_led.toggle();
    //     Timer::after_millis(2000).await;
    // }

    Ok(())
}
