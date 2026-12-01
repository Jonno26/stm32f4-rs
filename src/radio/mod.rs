//! PHY layer: a minimal, radio-agnostic interface used by [`crate::protocol`].
//!
//! Radio-specific configuration (channel/frequency, data rate, power, sync words,
//! hardware CRC) is done on the concrete driver at construction time, because the
//! units and options differ between radios. The trait only exposes what the link
//! layer needs: "send one frame to a node" and "receive one frame".
//!
//! Implementations are expected to:
//! - handle preamble / sync word / hardware addressing themselves,
//! - only deliver frames whose (hardware or software) CRC is valid,
//! - report the length of each received frame (no length byte in the protocol).

pub mod nrf24;
pub use nrf24::*;

use embassy_time::Duration;

#[allow(async_fn_in_trait)]
pub trait Radio {
    /// Driver-specific error type.
    type Error: core::fmt::Debug;

    /// Maximum number of bytes in a single frame passed to [`Radio::transmit`].
    const MTU: usize;

    /// Send one frame (`frame.len() <= MTU`) to the node with id `dst`.
    ///
    /// Radios with hardware acknowledgements return [`RadioError::NoAck`] when the
    /// frame was not acknowledged. Radios without them return `Ok(())` once sent.
    async fn transmit(&mut self, dst: u8, frame: &[u8]) -> Result<(), RadioError<Self::Error>>;

    /// Wait up to `timeout` for one frame addressed to this node.
    ///
    /// Returns `Ok(Some(len))` with the frame in `buf[..len]`, or `Ok(None)` on timeout.
    async fn receive(
        &mut self,
        buf: &mut [u8],
        timeout: Duration,
    ) -> Result<Option<usize>, RadioError<Self::Error>>;
}

#[derive(Debug)]
pub enum RadioError<E> {
    /// Frame was sent but the receiver did not acknowledge it (hardware-ack radios only).
    NoAck,
    /// Frame passed to `transmit` exceeds `MTU`, or a received frame does not fit `buf`.
    FrameTooLarge,
    /// The driver was left in an unusable state after an error.
    Lost,
    /// Underlying driver / bus error.
    Driver(E),
}

impl<E> From<E> for RadioError<E> {
    fn from(value: E) -> Self {
        RadioError::Driver(value)
    }
}
