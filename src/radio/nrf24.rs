//! [`Radio`] implementation for the nRF24L01+ using `embedded_nrf24l01_async`.
//!
//! Addressing: each node id maps to its own 5-byte hardware address
//! ([`nrf24_address`]). A node always listens on pipe 0 with its own address. To
//! transmit, pipe 0 and TX_ADDR are temporarily set to the destination's address so
//! the hardware auto-ACK is received, then pipe 0 is restored before going back to
//! RX. Using per-node addresses (rather than one shared address) means only the
//! addressed node ACKs a frame, so hardware auto-ack/retransmit stays usable.
//!
//! Node id `0xFF` (broadcast) is not supported on this radio: every listener would
//! ACK at once.

use core::fmt::Debug;

use embassy_time::{Duration, Instant, Timer};
use embedded_nrf24l01_async::{Configuration, CrcMode, DataRate, Device, RxMode, StandbyMode};

use super::{Radio, RadioError};

/// Max payload of a single nRF24L01+ packet.
pub const NRF24_MTU: usize = 32;

/// Upper bound on how long a single transmit (including hardware retries) may take.
const TX_TIMEOUT: Duration = Duration::from_millis(50);
/// RX FIFO poll interval while waiting in [`Radio::receive`].
const RX_POLL_INTERVAL: Duration = Duration::from_micros(500);

/// Hardware address used for node `id`. First byte (sent last on air) is the id.
pub const fn nrf24_address(id: u8) -> [u8; 5] {
    [id, b'N', b'R', b'F', b'4']
}

#[repr(u8)]
#[derive(Clone, Copy)]
pub enum Nrf24Power {
    Neg18dbm = 0,
    Neg12dbm = 1,
    Neg6dbm = 2,
    Zerodbm = 3,
}

/// Static radio settings. Both ends must use the same channel and data rate.
#[derive(Clone, Copy)]
pub struct Nrf24Config {
    /// RF channel (0..=125), frequency = 2400 + channel MHz.
    pub channel: u8,
    pub data_rate: DataRate,
    /// power: 0: -18 dBm, 3: 0 dBm
    pub power: Nrf24Power,
    /// Auto-retransmit delay, in units of 250 µs above 250 µs (0..=15).
    pub retransmit_delay: u8,
    /// Auto-retransmit count (0..=15).
    pub retransmit_count: u8,
}

impl Default for Nrf24Config {
    fn default() -> Self {
        Self {
            channel: crate::RF_CHANNEL,
            data_rate: DataRate::R250Kbps,
            power: Nrf24Power::Neg18dbm,
            // 1500 µs: long enough for a 32-byte ACK at 250 kbps.
            retransmit_delay: 5,
            retransmit_count: 15,
        }
    }
}

enum State<D: Device> {
    Standby(StandbyMode<D>),
    Rx(RxMode<D>),
}

pub struct Nrf24Radio<D: Device> {
    /// `None` only if a mode transition failed and the device could not be recovered.
    state: Option<State<D>>,
    /// Each node gets its own hardware address. Can't all share one otherwise they would all send an ACK at the same time.
    ///
    /// Node id 0xFF (broadcast) won't work on this radio, for the same ACK reason.
    ///
    /// Configured in the driver via set_tx_addr() and set_rx_addr() (typically 5 bytes)
    own_addr: [u8; 5],
    /// Address currently configured in RX pipe 0 (and TX_ADDR when transmitting).
    pipe0_addr: [u8; 5],
}

impl<D> Nrf24Radio<D>
where
    D: Device,
    D::Error: Debug,
{
    /// Configure the radio for the protocol and listen as node `own_id`.
    ///
    /// ```ignore
    /// let standby = NRF24L01::new(ce, spi_device).await?;
    /// let radio = Nrf24Radio::new(standby, NODE_ID, Nrf24Config::default()).await?;
    /// ```
    pub async fn new(
        mut standby: StandbyMode<D>,
        own_id: u8,
        config: Nrf24Config,
    ) -> Result<Self, D::Error> {
        let own_addr = nrf24_address(own_id);

        standby.set_frequency(config.channel).await?;
        standby
            .set_rf(&config.data_rate, config.power as u8)
            .await?;
        standby.set_crc(CrcMode::TwoBytes).await?;
        standby.set_address_width(5).await?;
        standby
            .set_auto_retransmit(config.retransmit_delay, config.retransmit_count)
            .await?;
        standby
            .set_auto_ack(&[true, false, false, false, false, false])
            .await?;
        standby
            .set_pipes_rx_enable(&[true, false, false, false, false, false])
            .await?;
        // `None` = dynamic payload length, so the radio reports each frame's length.
        standby.set_pipes_rx_lengths(&[None; 6]).await?;
        standby.set_rx_addr(0, &own_addr).await?;
        standby.set_tx_addr(&own_addr).await?;
        standby.flush_rx().await?;
        standby.flush_tx().await?;

        Ok(Self {
            state: Some(State::Standby(standby)),
            own_addr,
            pipe0_addr: own_addr,
        })
    }

    /// Leave RX mode (if in it) and return the standby handle.
    fn standby(&mut self) -> Result<&mut StandbyMode<D>, RadioError<D::Error>> {
        let standby = match self.state.take().ok_or(RadioError::Lost)? {
            State::Rx(rx) => rx.standby(),
            State::Standby(standby) => standby,
        };
        self.state = Some(State::Standby(standby));
        match self.state.as_mut() {
            Some(State::Standby(standby)) => Ok(standby),
            _ => unreachable!(),
        }
    }

    /// Point pipe 0 (and TX_ADDR) at `addr` if it isn't already. Must be in standby.
    async fn set_pipe0(&mut self, addr: [u8; 5]) -> Result<(), RadioError<D::Error>> {
        if self.pipe0_addr != addr {
            let standby = self.standby()?;
            standby.set_tx_addr(&addr).await?;
            standby.set_rx_addr(0, &addr).await?;
            self.pipe0_addr = addr;
        }
        Ok(())
    }

    /// Try to get back to standby after a failed mode transition handed us the raw device.
    async fn recover(&mut self, device: D, err: D::Error) -> RadioError<D::Error> {
        match StandbyMode::power_up(device).await {
            Ok(standby) => {
                self.state = Some(State::Standby(standby));
                RadioError::Driver(err)
            }
            Err(_) => RadioError::Lost,
        }
    }
}

impl<D> Radio for Nrf24Radio<D>
where
    D: Device,
    D::Error: Debug,
{
    type Error = D::Error;
    const MTU: usize = NRF24_MTU;

    async fn transmit(&mut self, dst: u8, frame: &[u8]) -> Result<(), RadioError<Self::Error>> {
        if frame.len() > NRF24_MTU {
            return Err(RadioError::FrameTooLarge);
        }

        self.standby()?;
        self.set_pipe0(nrf24_address(dst)).await?;

        let Some(State::Standby(standby)) = self.state.take() else {
            return Err(RadioError::Lost);
        };
        let mut tx = match standby.tx().await {
            Ok(tx) => tx,
            Err((device, err)) => return Err(self.recover(device, err).await),
        };

        // Send and wait for ACK / MAX_RT. A single frame is ~1.5 ms on air at
        // 250 kbps, well within the 4 ms TX-mode limit.
        let result = match tx.send(frame).await {
            Ok(_) => {
                let deadline = Instant::now() + TX_TIMEOUT;
                loop {
                    match tx.poll_send().await {
                        Ok(true) => break Ok(()),
                        Ok(false) => break Err(RadioError::NoAck),
                        Err(nb::Error::WouldBlock) if Instant::now() < deadline => {
                            Timer::after_micros(100).await
                        }
                        Err(nb::Error::WouldBlock) => {
                            // Should not happen with auto-retransmit enabled; drop the frame.
                            let _ = tx.flush_tx().await;
                            break Err(RadioError::NoAck);
                        }
                        Err(nb::Error::Other(err)) => break Err(RadioError::Driver(err)),
                    }
                }
            }
            Err(err) => Err(RadioError::Driver(err)),
        };

        match tx.standby().await {
            Ok(standby) => self.state = Some(State::Standby(standby)),
            Err(_) => return Err(RadioError::Lost),
        }
        result
    }

    async fn receive(
        &mut self,
        buf: &mut [u8],
        timeout: Duration,
    ) -> Result<Option<usize>, RadioError<Self::Error>> {
        // Enter RX (listening on our own address) unless already there. Staying in RX
        // between calls means back-to-back fragments are not missed.
        if !matches!(self.state, Some(State::Rx(_))) {
            self.set_pipe0(self.own_addr).await?;
            let Some(State::Standby(standby)) = self.state.take() else {
                return Err(RadioError::Lost);
            };
            match standby.rx().await {
                Ok(rx) => self.state = Some(State::Rx(rx)),
                Err((device, err)) => return Err(self.recover(device, err).await),
            }
        }
        let Some(State::Rx(rx)) = self.state.as_mut() else {
            return Err(RadioError::Lost);
        };

        let deadline = Instant::now() + timeout;
        loop {
            if rx.can_read().await?.is_some() {
                let payload = rx.read().await?;
                let len = payload.len();
                if len > buf.len() {
                    return Err(RadioError::FrameTooLarge);
                }
                buf[..len].copy_from_slice(&payload);
                return Ok(Some(len));
            }
            if Instant::now() >= deadline {
                return Ok(None);
            }
            Timer::after(RX_POLL_INTERVAL).await;
        }
    }
}
