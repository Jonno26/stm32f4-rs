//! Link-layer frame header.
//!
//! ```text
//!  byte 0   dst          destination node id (GATEWAY_ID = 0x00, BROADCAST_ID = 0xFF)
//!  byte 1   src          source node id
//!  byte 2   type:4|flags:4
//!  byte 3   seq          transaction id, shared by a request and its response
//!  byte 4   frag_index   0..MAX_FRAGMENTS
//!  byte 5.. fragment data (<= MTU - HEADER_LEN)
//! ```
//!
//! There is no preamble, length or per-frame CRC: the radio provides sync, frame
//! length and hardware CRC. The reassembled message ends with a CRC-16 (see
//! [`super::fragment`]).

pub const HEADER_LEN: usize = 5;

pub const GATEWAY_ID: u8 = 0x00;
pub const BROADCAST_ID: u8 = 0xFF;

/// Set on every fragment except the last one of a message.
pub const FLAG_MORE_FRAGMENTS: u8 = 0b0001;

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
#[repr(u8)]
pub enum MsgType {
    /// Gateway -> node. Application payload is the poll/command.
    Request = 1,
    /// Node -> gateway, same `seq` as the request it answers.
    Response = 2,
    /// Gateway -> node: payload is a big-endian `u32` bitmap of missing response fragments.
    Nack = 3,
}

impl MsgType {
    /// Convert the 4-bit type nibble from byte 2 of a frame back into a [`MsgType`].
    ///
    /// Returns `None` for values that aren't a defined type (0 and 4..=15), which
    /// [`Header::decode`] reports as [`FrameError::UnknownType`].
    fn from_u8(value: u8) -> Option<Self> {
        match value {
            1 => Some(Self::Request),
            2 => Some(Self::Response),
            3 => Some(Self::Nack),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct Header {
    pub dst: u8,
    pub src: u8,
    pub msg_type: MsgType,
    pub flags: u8,
    pub seq: u8,
    pub frag_index: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum FrameError {
    TooShort,
    UnknownType(u8),
    BufferTooSmall,
}

impl Header {
    /// `true` if more fragments of this message follow this one, i.e.
    /// [`FLAG_MORE_FRAGMENTS`] is set.
    ///
    /// `false` means this is the last (or only) fragment: its data ends with the
    /// message CRC, and its index tells the receiver how many fragments to expect.
    pub fn more_fragments(&self) -> bool {
        self.flags & FLAG_MORE_FRAGMENTS != 0
    }

    /// Write the header into `out[..HEADER_LEN]`, using the layout in the module docs.
    ///
    /// `msg_type` goes in the high nibble of byte 2 and `flags` in the low nibble;
    /// only the low 4 bits of `flags` are kept. Bytes past `HEADER_LEN` are left
    /// untouched, so the caller writes the fragment data after it.
    ///
    /// Returns the number of bytes written (always `HEADER_LEN`), or
    /// [`FrameError::BufferTooSmall`] if `out` is shorter than `HEADER_LEN`.
    pub fn encode(&self, out: &mut [u8]) -> Result<usize, FrameError> {
        let out = out
            .get_mut(..HEADER_LEN)
            .ok_or(FrameError::BufferTooSmall)?;
        out[0] = self.dst;
        out[1] = self.src;
        // Type in the high nibble, flags in the low nibble (masked so stray high
        // flag bits can't corrupt the type).
        out[2] = ((self.msg_type as u8) << 4) | (self.flags & 0x0F);
        out[3] = self.seq;
        out[4] = self.frag_index;
        Ok(HEADER_LEN)
    }

    /// Parse a received frame into its header and fragment data.
    ///
    /// `frame` is one whole frame as delivered by [`crate::radio::Radio::receive`].
    /// The returned slice is everything after the header: this fragment's share of
    /// the message (plus the CRC if it's the last fragment). Address, `seq` and
    /// fragment checks are left to the caller.
    ///
    /// # Errors
    /// - [`FrameError::TooShort`]: `frame` is shorter than `HEADER_LEN`.
    /// - [`FrameError::UnknownType`]: the type nibble isn't a known [`MsgType`].
    pub fn decode(frame: &[u8]) -> Result<(Header, &[u8]), FrameError> {
        if frame.len() < HEADER_LEN {
            return Err(FrameError::TooShort);
        }
        let msg_type =
            MsgType::from_u8(frame[2] >> 4).ok_or(FrameError::UnknownType(frame[2] >> 4))?;
        let header = Header {
            dst: frame[0],
            src: frame[1],
            msg_type,
            flags: frame[2] & 0x0F,
            seq: frame[3],
            frag_index: frame[4],
        };
        Ok((header, &frame[HEADER_LEN..]))
    }
}

#[repr(u16)]
pub enum ShiftRegisterInitialState {
    AllOnes = 0xFFFF,
    AllZeroes = 0x0000,
}

#[repr(u16)]
pub enum GeneratorPolynomial {
    /// CRC-16/CCITT-FALSE
    ///
    /// HD = 4 for payloads up to 32,751bits (4093bytes) -> guarantees 1,2,3 bit error detection
    CCITTFALSE = 0x1021,
    /// CRC-16-IBM
    ///
    /// HD = 4 for payloads up to 32,751bits (4093bytes) -> guarantees 1,2,3 bit error detection
    IBM = 0x8005,
}

/// Compute a 16-bit CRC over `data`, bit by bit, MSB first.
///
/// - `init` is the starting shift-register value.
/// - `gen_p` is the generator polynomial (normal, non-reflected form).
///
/// Input and output are not reflected and there's no final XOR. With
/// `AllOnes` + `CCITTFALSE` this gives CRC-16/CCITT-FALSE (check value for
/// `b"123456789"`: `0x29B1`), which the protocol uses over each whole message.
/// With `AllZeroes` + `IBM` it gives CRC-16/UMTS (aka BUYPASS), **not** the
/// common reflected CRC-16/ARC ("IBM").
///
/// Both ends must use the same `init` and `gen_p`, or every message fails its CRC.
pub fn crc16(data: &[u8], init: ShiftRegisterInitialState, gen_p: GeneratorPolynomial) -> u16 {
    let mut crc: u16 = init as u16;
    let gen_p: u16 = gen_p as u16;

    for &byte in data {
        // Feed the next byte into the top 8 bits of the register (MSB first).
        crc ^= (byte as u16) << 8;
        // Process those 8 bits one at a time: shift left, and if the bit shifted
        // out was 1, XOR in the polynomial (polynomial division mod 2).
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ gen_p
            } else {
                crc << 1
            };
        }
    }
    crc
}
