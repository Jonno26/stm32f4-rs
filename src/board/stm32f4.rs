pub use defmt::*;
use embassy_stm32::spi;
pub use embassy_stm32::{
    Config, Peri, PeripheralType, Peripherals, bind_interrupts, dma,
    gpio::{AnyPin, Level, Output, Speed},
    i2c::{Config as I2cConfig, I2c, Master, SclPin, SdaPin},
    mode::{Async, Blocking},
    peripherals::*,
    peripherals::{I2C1, I2C2, USB_OTG_FS},
    rcc::{
        AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllMul, PllPDiv, PllPreDiv, PllQDiv,
        PllSource, Sysclk, mux,
    },
    spi::{Config as SpiConfig, Spi},
    time::Hertz,
    usart::{Config as UsartConfig, Uart},
};

pub use embassy_time::Timer;

// use crate::prelude::*;

bind_interrupts!(struct Irqs {
    I2C2_EV => embassy_stm32::i2c::EventInterruptHandler<I2C2>;
    I2C2_ER => embassy_stm32::i2c::ErrorInterruptHandler<I2C2>;
    I2C1_EV => embassy_stm32::i2c::EventInterruptHandler<I2C1>;
    I2C1_ER => embassy_stm32::i2c::ErrorInterruptHandler<I2C1>;
    DMA1_STREAM7 => dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH7>;
    DMA1_STREAM5 => dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH5>;
    DMA1_STREAM2 => dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH2>;
    DMA1_STREAM1 => dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH1>;
    DMA1_STREAM0 => dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH0>;
});

pub struct STM32F4<'a> {
    pub red_led: Output<'a>,
    pub pa0: Peri<'a, AnyPin>,
    // pub pb9: Peri<'a, AnyPin>,
    // pub spi1: SpiPins<SPI1, PA7, PA6, PA5, PA4>,
    // pub cs: Peri<'static, AnyPin>,
    pub pa11: Peri<'a, PA11>,
    pub pa12: Peri<'a, PA12>,
    pub pb2: Peri<'a, PB2>,
    pub external_spi_cs: Peri<'a, PA15>,
    pub imu_int_pin: Peri<'a, PB8>,
    pub m10_reset: Output<'a>,
    /// GPS, IMU, EEPROM, TEMP & HUMIDITY sensor
    pub internal_i2c: I2c<'a, Async, Master>,

    #[cfg(feature = "external_i2c_async")]
    // Routed to headers
    pub external_i2c: I2c<'a, Async, Master>,
    #[cfg(not(feature = "external_i2c_async"))]
    pub external_i2c: I2c<'a, Blocking, Master>,
    #[cfg(not(feature = "external_i2c_async"))]
    pub external_spi: Spi<'a, Async, embassy_stm32::spi::mode::Master>,
    // pub uart1: Uart<'a, Blocking>,
    pub usb_otg_fs: Peri<'a, USB_OTG_FS>,
}

impl<'a> STM32F4<'a> {
    pub fn init() -> Self {
        let stm_config = STM32F4::init_clocks();

        let p = embassy_stm32::init(stm_config);
        let mut i2c_config = I2cConfig::default();
        i2c_config.frequency = Hertz::khz(400);

        let internal_i2c = I2c::new(
            p.I2C1, p.PB6, p.PB7, p.DMA1_CH1, p.DMA1_CH0, Irqs, i2c_config,
        );
        let mut i2c_config = I2cConfig::default();
        i2c_config.frequency = Hertz::khz(400);

        let mut spi_config = SpiConfig::default();
        spi_config.gpio_speed = Speed::High;
        spi_config.frequency = Hertz(2000000);
        spi_config.mode = spi::MODE_0;

        #[cfg(feature = "external_i2c_async")]
        let external_i2c = I2c::new(
            p.I2C2, p.PB10, p.PB9, p.DMA1_CH7, p.DMA1_CH2, Irqs, i2c_config,
        );

        #[cfg(not(feature = "external_i2c_async"))]
        let external_i2c = I2c::new_blocking(p.I2C2, p.PB10, p.PB9, i2c_config);
        #[cfg(not(feature = "external_i2c_async"))]
        let external_spi = Spi::new(
            p.SPI3, p.PB12, p.PB5, p.PB4, p.DMA1_CH5, p.DMA1_CH2, Irqs, spi_config,
        );

        let red_led = Output::new(p.PB13, Level::Low, Speed::Low);
        let m10_reset = Output::new(p.PA8, Level::High, Speed::Low);

        let imu_int_pin = p.PB8;
        // let imu_int_ch = p.EXTI8;

        Self {
            red_led,
            pa0: p.PA0.into(),
            // pb9: p.PB9.into(),
            pa11: p.PA11,
            pa12: p.PA12,
            pb2: p.PB2,
            imu_int_pin,
            m10_reset,
            internal_i2c, // cs: p.PA4.into(),
            external_i2c,
            #[cfg(not(feature = "external_i2c_async"))]
            external_spi,
            external_spi_cs: p.PA15,
            // uart1,
            usb_otg_fs: p.USB_OTG_FS,
        }
    }

    pub fn init_clocks() -> Config {
        let mut stm_config = Config::default();

        // Configure board to use the 24MHz HSE crystal
        // Not using PLL atm
        stm_config.rcc.hse = Some(Hse {
            freq: Hertz::mhz(24),
            mode: HseMode::Oscillator,
        });

        stm_config.rcc.sys = Sysclk::Hse;

        stm_config.rcc.pll_src = PllSource::Hse;
        stm_config.rcc.pll = Some(Pll {
            prediv: PllPreDiv::Div12,
            mul: PllMul::Mul168,
            divp: Some(PllPDiv::Div4), // (24MHz/12) * 168 / 4 = 84MHz
            divq: Some(PllQDiv::Div7), // (24MHz/12) * 168 / 7 = 48MHz. USB clock needs to be 48MHz
            divr: None,
        });

        stm_config.rcc.ahb_pre = AHBPrescaler::Div1;
        stm_config.rcc.apb1_pre = APBPrescaler::Div4;
        stm_config.rcc.apb2_pre = APBPrescaler::Div2;
        stm_config.rcc.sys = Sysclk::Pll1P;
        stm_config.rcc.mux.clk48sel = mux::Clk48sel::Pll1Q;

        stm_config
    }
}
