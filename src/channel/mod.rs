pub mod rtt_channel;
pub mod usb_channel;
pub use rtt_channel::*;
pub use usb_channel::*;

pub use crate::prelude::*;
pub use embassy_usb::driver::EndpointError;

pub const MAGIC: u8 = 0xA5;
pub const MAX_PAYLOAD: usize = 256;
const ACK_COMMAND: u8 = 0x80;
const NACK_COMMAND: u8 = 0x81;

// Command Frame Format
// [MAGIC: u8][PAYLOAD_LEN: u16 big-endian][COMMAND: u8][PAYLOAD]
//
// Replies use the same format. ACK_COMMAND carries the result as its payload;
// NACK_COMMAND carries one byte, a `NackReason`.

pub trait Channel {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, ChannelError>;
    async fn write_all(&mut self, buf: &[u8]) -> Result<(), ChannelError>;

    async fn read_exact(&mut self, mut out: &mut [u8]) -> Result<(), ChannelError> {
        // keep reading till the buffer is full
        while !out.is_empty() {
            let n = self.read(out).await?;

            // Channel implementations should not return 0 for a non-empty
            // buffer, but guard against it to avoid slicing incorrectly.
            if n == 0 {
                continue;
            }

            out = &mut out[n..];
        }

        Ok(())
    }
}

pub async fn read_frame<C: Channel>(
    channel: &mut C,
    command: &mut u8,
    payload: &mut [u8; MAX_PAYLOAD],
) -> Result<usize, ChannelError> {
    // Header: magic, two-byte payload length, command.
    let mut header = [0u8; 4];
    channel.read_exact(&mut header).await?;

    if header[0] != MAGIC {
        return Err(ChannelError::FrameError(FrameError::BadMagic));
    }
    info!("received header: {:X}", header);

    let payload_len = u16::from_be_bytes([header[1], header[2]]) as usize;
    if payload_len > payload.len() {
        return Err(ChannelError::FrameError(FrameError::PayloadTooLarge));
    }

    *command = header[3];
    let c = Command::convert_from(*command);

    channel.read_exact(&mut payload[..payload_len]).await?;

    Ok(payload_len)
}

/// Waits until a frame with a valid [`Command`] arrives on `channel`.
///
/// Returns the command and the payload length. The payload is in `payload[..len]`.
///
/// This function replies with a NACK to frames it rejects, then keeps waiting:
/// - frames with an unknown command byte ([`NackReason::UnknownCommand`]),
/// - malformed frames: bad magic, or a payload longer than [`MAX_PAYLOAD`]
///   ([`NackReason::MalformedFrame`]).
///
/// A valid command gets no reply from this function. The caller must answer it once
/// the command has been handled, with [`send_response`] or [`send_nack`], so that the
/// host gets exactly one reply per frame.
///
/// # Errors
/// Returns transport errors, such as a USB disconnect. Frame errors are handled here
/// and are not returned.
pub async fn wait_for_command<C: Channel>(
    channel: &mut C,
    payload: &mut [u8; MAX_PAYLOAD],
) -> Result<(Command, usize), ChannelError> {
    let mut raw_command = 0u8;
    loop {
        match read_frame(channel, &mut raw_command, payload).await {
            Ok(payload_len) => {
                let command = Command::convert_from(raw_command);
                if command != Command::UnknownCommand {
                    return Ok((command, payload_len));
                }
                warn!("Rejected unknown command 0x{:02X}", raw_command);
            }
            Err(ChannelError::FrameError(err)) => {
                warn!("Rejected malformed frame: {}", err);
                send_nack(channel, NackReason::MalformedFrame).await?;
                continue;
            }
            Err(err) => return Err(err),
        }
        send_nack(channel, NackReason::UnknownCommand).await?;
    }
}

/// Sends an ACK frame that carries `payload`, such as the result of a command.
///
/// # Errors
/// [`FrameError::PayloadTooLarge`] if `payload` is longer than [`MAX_PAYLOAD`]. In that
/// case nothing is sent. Otherwise, transport errors from the channel.
pub async fn send_response<C: Channel>(
    channel: &mut C,
    payload: &[u8],
) -> Result<(), ChannelError> {
    if payload.len() > MAX_PAYLOAD {
        return Err(FrameError::PayloadTooLarge.into());
    }
    let [len_hi, len_lo] = (payload.len() as u16).to_be_bytes();
    channel
        .write_all(&[MAGIC, len_hi, len_lo, ACK_COMMAND])
        .await?;
    channel.write_all(payload).await
}

pub async fn send_ack<C: Channel>(channel: &mut C) -> Result<(), ChannelError> {
    // [magic, length low, length high, command]
    channel.write_all(&[MAGIC, 0, 0, ACK_COMMAND]).await
}

/// Sends a NACK frame whose 1-byte payload says why: `[MAGIC, 0, 1, NACK, reason]`.
pub async fn send_nack<C: Channel>(
    channel: &mut C,
    reason: NackReason,
) -> Result<(), ChannelError> {
    channel
        .write_all(&[MAGIC, 0, 1, NACK_COMMAND, reason as u8])
        .await
}

/// Why a request failed. Sent to the host as the 1-byte payload of every NACK frame.
///
/// The host keeps a copy of these values (`node-orchestrator/src/protocol.rs`). Change
/// both together.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum NackReason {
    /// The command byte isn't one the gateway or the node knows.
    UnknownCommand = 1,
    /// The node knows the command but can't carry it out.
    Unsupported = 2,
    /// The frame's node id is missing or isn't one of the gateway's `RX_NODES`.
    UnknownNode = 3,
    /// The radio request got no complete answer from the node after all retries.
    NodeUnreachable = 4,
    /// The host's frame was malformed: bad magic or an oversized payload.
    MalformedFrame = 5,
    /// The node's response is larger than a host frame can carry.
    ResponseTooLarge = 6,
    /// The node's response had no status byte or an unknown status.
    MalformedResponse = 7,
}

// async fn serve_one<C: Channel>(channel: &mut C) -> Result<(), FrameError> {
//     let mut command = 0;
//     let mut payload = [0u8; MAX_PAYLOAD];

//     let payload_len = read_frame(channel, &mut command, &mut payload).await?;

//     if validate_command(command, &payload[..payload_len]) {
//         // Send ACK only after command and payload validation succeeds.
//         send_ack(channel).await?;
//     }

//     Ok(())
// }

#[derive(Debug, defmt::Format)]
pub enum FrameError {
    // Channel(ChannelError),
    BadMagic,
    PayloadTooLarge,
}

#[derive(Debug, defmt::Format)]
pub enum ChannelError {
    USB,
    UART,
    RTT,
    FrameError(FrameError),
}

impl From<FrameError> for ChannelError {
    fn from(value: FrameError) -> Self {
        ChannelError::FrameError(value)
    }
}

impl<BUS> From<ChannelError> for BoardError<BUS>
where
    BUS: embedded_hal_async::i2c::Error,
{
    fn from(value: ChannelError) -> Self {
        BoardError::ChannelError(value)
    }
}

impl From<EndpointError> for ChannelError {
    fn from(_value: EndpointError) -> Self {
        ChannelError::USB
    }
}

pub enum ChannelResponse {
    Ok,
    Error,
}
