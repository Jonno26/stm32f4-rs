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
    mono_font::{
        MonoTextStyleBuilder,
        ascii::{FONT_5X7, FONT_6X10, FONT_6X12},
    },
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
    // let external_i2c = helpers::i2c_scanner(external_i2c).await;

    // let internal_i2c = helpers::i2c_scanner(internal_i2c).await;
    // info!("after i2c bus scan");
    let i2c_bus = I2C_BUS.init(Mutex::new(internal_i2c));
    let gps_i2c = I2cDevice::new(i2c_bus);
    let temp_i2c = I2cDevice::new(i2c_bus);
    let mut temp_sensor = TempSensor::new(temp_i2c);

    let m10s_base = MaxM10s::new(gps_i2c);
    let mut m10s = MaxM10sDriver::new(m10s_base);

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

    let text_style_2 = MonoTextStyleBuilder::new()
        .font(&FONT_5X7)
        .text_color(BinaryColor::On)
        .build();

    loop {
        display.clear(BinaryColor::Off).unwrap();
        let nav_pvt = m10s.get_pvt().await?;
        let (temp, rh) = temp_sensor.read_temperature_and_humidity().await?;

        let (_, _, _, local_hour, local_minute, _, zone) = utc_to_australian_eastern(&nav_pvt);
        let mut utc_date = String::<32>::new();
        core::write!(
            &mut utc_date,
            "{}-{}-{} {} {:02}:{:02}",
            nav_pvt.day(),
            nav_pvt.month(),
            nav_pvt.year(),
            zone,
            local_hour,
            local_minute,
        )
        .unwrap();
        Text::with_baseline(utc_date.as_str(), Point::zero(), text_style, Baseline::Top)
            .draw(&mut display)
            .unwrap();

        let mut gps_metadata = String::<32>::new();
        core::write!(
            &mut gps_metadata,
            "{:?}, #S:{}, H:{:.1}",
            nav_pvt.fix_type(),
            nav_pvt.num_satellites(),
            nav_pvt.height_msl(),
        )
        .unwrap();
        Text::with_baseline(
            gps_metadata.as_str(),
            Point::new(0, 16),
            text_style,
            Baseline::Top,
        )
        .draw(&mut display)
        .unwrap();

        let mut lat_long = String::<32>::new();
        core::write!(
            &mut lat_long,
            "{:.6},{:.6}",
            nav_pvt.latitude(),
            nav_pvt.longitude()
        )
        .unwrap();
        Text::with_baseline(
            lat_long.as_str(),
            Point::new(0, 32),
            text_style,
            Baseline::Top,
        )
        .draw(&mut display)
        .unwrap();

        // let mut gps_acc = String::<32>::new();
        // core::write!(
        //     &mut gps_acc,
        //     "H_ACC: {:.1}m, V_ACC: {:.1}m",
        //     nav_pvt.horizontal_accuracy(),
        //     nav_pvt.vertical_accuracy()
        // )
        // .unwrap();
        // Text::with_baseline(
        //     gps_acc.as_str(),
        //     Point::new(0, 45),
        //     text_style_2,
        //     Baseline::Top,
        // )
        // .draw(&mut display)
        // .unwrap();

        let mut temp_text = String::<32>::new();
        core::write!(&mut temp_text, "T: {:.1}C, RH: {:.1}%", temp, rh).unwrap();
        Text::with_baseline(
            temp_text.as_str(),
            Point::new(0, 50),
            text_style,
            Baseline::Top,
        )
        .draw(&mut display)
        .unwrap();

        display.flush().unwrap();
        Timer::after_millis(1000).await;
    }

    Ok(())
}

/// Converts a NAV-PVT UTC timestamp to Australian Eastern local time (Sydney rules).
///
/// AEDT (UTC+11) starts at 16:00 UTC on the Saturday before the first Sunday in
/// October and ends at 16:00 UTC on the Saturday before the first Sunday in
/// April. AEST (UTC+10) applies outside that interval. Checking the transition
/// instants in UTC avoids ambiguity around the skipped and repeated local hour.
///
/// After selecting the offset, this carries the time into the next calendar
/// day when needed, including month, leap-year, and year-end rollovers.
/// These rules apply to eastern Australian jurisdictions that observe daylight
/// saving, such as NSW; Queensland remains on AEST year-round.
///
/// Returns `(year, month, day, hour, minute, second, zone)`. The NAV-PVT date
/// and time fields are assumed to be valid.
fn utc_to_australian_eastern(nav_pvt: &NavPvtOwned) -> (u16, u8, u8, u8, u8, u8, &'static str) {
    // Keep the UTC fields intact until the correct seasonal offset is selected.
    let mut year = nav_pvt.year();
    let mut month = nav_pvt.month();
    let mut day = nav_pvt.day();
    let utc_hour = nav_pvt.hour();
    let minute = nav_pvt.min();
    let second = nav_pvt.sec();

    let is_aedt = is_aedt(year, month, day, utc_hour);
    let offset = if is_aedt { 11 } else { 10 };
    // Adding the offset may move the local clock into the following day.
    let local_hour = utc_hour + offset;
    let hour = if local_hour >= 24 {
        day += 1;
        // Carry the extra day through month and year boundaries.
        if day > days_in_month(year, month) {
            day = 1;
            month += 1;
            if month > 12 {
                month = 1;
                year += 1;
            }
        }
        local_hour - 24
    } else {
        local_hour
    };

    let zone = if is_aedt { "AEDT" } else { "AEST" };
    (year, month, day, hour, minute, second, zone)
}

// Determines the DST period from UTC fields so transition hours are unambiguous.
fn is_aedt(year: u16, month: u8, day: u8, hour: u8) -> bool {
    match month {
        // These months are wholly inside the daylight-saving period.
        1 | 2 | 11 | 12 => true,
        // If April 1 is Sunday, the end boundary falls on March 31.
        3 => !(first_sunday_of_month(year, 4) == 1 && day == days_in_month(year, 3) && hour >= 16),
        4 => {
            let first_sunday = first_sunday_of_month(year, 4);
            // DST ends at 16:00 UTC on the Saturday before that Sunday.
            day < first_sunday.saturating_sub(1) || (day + 1 == first_sunday && hour < 16)
        }
        // If October 1 is Sunday, the start boundary falls on September 30.
        9 => first_sunday_of_month(year, 10) == 1 && day == days_in_month(year, 9) && hour >= 16,
        10 => {
            let first_sunday = first_sunday_of_month(year, 10);
            // DST starts at 16:00 UTC on the Saturday before that Sunday.
            day >= first_sunday || (day + 1 == first_sunday && hour >= 16)
        }
        _ => false,
    }
}

// Finds the first Sunday by offsetting the first day of the month to Sunday.
fn first_sunday_of_month(year: u16, month: u8) -> u8 {
    1 + (7 - weekday_sunday_zero(year, month, 1)) % 7
}

// Returns the Gregorian weekday index, where Sunday is 0 and Saturday is 6.
fn weekday_sunday_zero(year: u16, month: u8, day: u8) -> u8 {
    // These month offsets let the Gregorian weekday formula handle each month.
    const MONTH_OFFSETS: [u8; 12] = [0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4];

    // January and February are counted as the final months of the previous year.
    let year = i32::from(year) - if month < 3 { 1 } else { 0 };
    ((year + year / 4 - year / 100
        + year / 400
        + i32::from(MONTH_OFFSETS[usize::from(month - 1)])
        + i32::from(day))
        % 7) as u8
}

fn days_in_month(year: u16, month: u8) -> u8 {
    // Gregorian leap years are divisible by 4, except centuries not divisible by 400.
    match month {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 if year % 400 == 0 || (year % 4 == 0 && year % 100 != 0) => 29,
        2 => 28,
        _ => 31,
    }
}
