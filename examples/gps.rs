#![no_std]
#![no_main]
pub use stm32f4_rs::prelude::*;

use defmt::*;
use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_executor::Spawner;
use embassy_stm32::{
    i2c::{self, MultiMaster},
    mode,
};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Timer};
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

    let m10s_base = MaxM10s::new(gps_i2c);
    let mut m10s = MaxM10sDriver::new(m10s_base);

    // UBX-CFG-VALGET example: read CFG-HW-RF_LNA_MODE from the default layer.
    // Key 0x20A30057 is CFG-HW-RF_LNA_MODE and is an E1 type:
    // 0 = NORMAL, 1 = LOWGAIN, 2 = BYPASS.
    const LNA_MODE_KEY: u32 = 0x20a30057;
    let cfg_response = m10s
        .get_cfg_valset(CfgValGetLayers::DEFAULT, &[LNA_MODE_KEY])
        .await?;
    info!(
        "CFG response: version={}, position={}, entries={}",
        cfg_response.version, cfg_response.position, cfg_response.cfg_data_len
    );

    // UBX-CFG-VALSET example: enable I2C extended timeout.
    // Key 0x10510002 is CFG-I2C-EXTENDEDTIMEOUT; value 1 is L (true).
    // let cfg_data = [
    //     0x02, 0x00, 0x51, 0x10, // key ID 0x10510002, little-endian
    //     0x01,                     // value: enabled
    // ];
    // m10s
    //     .send_cfg_valset(CfgValSetLayers::RAM, &cfg_data)
    //     .await?;

    // UBX-CFG-RST example: controlled software reset with hot start.
    // The reset payload is navBbrMask=0 (hot start), resetMode=1 (controlled
    // software reset), reserved=0. UBX-CFG-RST is not normally acknowledged.
    // let reset_payload = [0x00, 0x00, 0x01, 0x00];
    // m10s.send_ubx_message(0x06, 0x04, &reset_payload).await?;

    m10s.get_version().await?;

    loop {
        let nav_pvt = m10s.get_pvt().await?;
        info!("================================");
        info!("NAV PVT MESSAGE");
        match nav_pvt.fix_type() {
            ublox::GnssFixType::NoFix => info!("No Fix"),
            ublox::GnssFixType::DeadReckoningOnly => info!("Dead Reckoning only"),
            ublox::GnssFixType::Fix2D => info!("2D Fix"),
            ublox::GnssFixType::Fix3D => info!("3D Fix"),
            ublox::GnssFixType::GPSPlusDeadReckoning => {
                info!("GNSS + dead reckoning combined")
            }
            ublox::GnssFixType::TimeOnlyFix => info!("Time only fix"),
            _ => info!("Unknown fix type"),
        }

        info!("Ground Speed: {} [m/s]", nav_pvt.ground_speed_2d());
        info!("Latitude: {} [degrees]", nav_pvt.latitude());
        info!("Longitude: {} [degrees]", nav_pvt.longitude());
        info!("Height: {} [m]", nav_pvt.height_msl());
        info!(
            "# of Satellites used in solution: {}",
            nav_pvt.num_satellites()
        );
        info!(
            "UTC Date: {}-{}-{}",
            nav_pvt.year(),
            nav_pvt.month(),
            nav_pvt.day()
        );
        info!(
            "UTC Time: {}:{}:{}",
            nav_pvt.hour(),
            nav_pvt.min(),
            nav_pvt.sec()
        );
        info!(
            "Horizontal Accuracy Estimate: {} [m]",
            nav_pvt.horizontal_accuracy()
        );
        info!(
            "Vertical Accuracy Estimate: {} [m]",
            nav_pvt.vertical_accuracy()
        );
        info!("Time Accuracy Estimate: {} [ns]", nav_pvt.time_accuracy());

        ////////////////////////////////////////

        // info!("NAVSAT Message");
        // let nav_sat = m10s.get_navsat().await?;
        // info!("Number of SVs detected: {}, ", &nav_sat.num_svs());

        // for sv in nav_sat.svs() {
        //     let sv_id = sv.sv_id();
        //     let gnss_id = sv.gnss_id();
        //     let cno = sv.cno(); // Carrier-to-noise ratio (dBHz)

        //     println!(
        //         "GNSS: {:?}, SV ID: {}, Signal Strength (C/N0): {} dBHz",
        //         gnss_id, sv_id, cno
        //     );
        // }
        Timer::after(Duration::from_millis(1000)).await;
        // m10s.get_sec_sig_msg().await?;
    }
}
