//! Splitting messages into radio-sized frames and putting them back together.
//!
//! A message is the application payload followed by a big-endian CRC-16 over that
//! payload. This byte stream is cut into fragments of `mtu - HEADER_LEN` bytes;
//! every fragment except the last has exactly that length and the
//! [`FLAG_MORE_FRAGMENTS`] flag set. Fragment `i` therefore starts at byte
//! `i * (mtu - HEADER_LEN)` of the stream, so fragments can arrive out of order or
//! be retransmitted individually. Both ends must use the same MTU.

use super::frame::{
    FLAG_MORE_FRAGMENTS, FrameError, GeneratorPolynomial, HEADER_LEN, Header, MsgType,
    ShiftRegisterInitialState, crc16,
};

/// Fragments per message; fits the `u32` received/missing bitmap.
pub const MAX_FRAGMENTS: usize = 32;
pub const CRC_LEN: usize = 2;

/// Application bytes carried by each fragment for a radio with the given MTU.
pub const fn fragment_data_len(mtu: usize) -> usize {
    mtu - HEADER_LEN
}

/// Largest application payload that fits in one message for the given MTU.
pub const fn max_message_len(mtu: usize) -> usize {
    MAX_FRAGMENTS * fragment_data_len(mtu) - CRC_LEN
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum FragmentError {
    /// Message exceeds `MAX_FRAGMENTS` fragments or the reassembly buffer.
    MessageTooLarge,
    /// Fragment index out of range, wrong length, or conflicting with earlier fragments.
    Malformed,
    /// Not all fragments have arrived.
    Incomplete,
    CrcMismatch,
    Frame(FrameError),
}

impl From<FrameError> for FragmentError {
    fn from(value: FrameError) -> Self {
        FragmentError::Frame(value)
    }
}

/// Produces the frames for one message. Frames are generated on demand (by index) so
/// single fragments can be resent after a NACK without buffering them all.
pub struct Fragmenter<'a> {
    dst: u8,
    src: u8,
    msg_type: MsgType,
    seq: u8,
    payload: &'a [u8],
    crc: [u8; CRC_LEN],
    frag_len: usize,
    count: u8,
}

impl<'a> Fragmenter<'a> {
    pub fn new(
        dst: u8,
        src: u8,
        msg_type: MsgType,
        seq: u8,
        payload: &'a [u8],
        mtu: usize,
    ) -> Result<Self, FragmentError> {
        if payload.len() > max_message_len(mtu) {
            return Err(FragmentError::MessageTooLarge);
        }
        let frag_len = fragment_data_len(mtu);
        let total = payload.len() + CRC_LEN;
        Ok(Self {
            dst,
            src,
            msg_type,
            seq,
            payload,
            crc: crc16(
                payload,
                ShiftRegisterInitialState::AllOnes,
                GeneratorPolynomial::CCITTFALSE,
            )
            .to_be_bytes(),
            frag_len,
            count: total.div_ceil(frag_len) as u8,
        })
    }

    /// Number of fragments in this message (>= 1).
    pub fn count(&self) -> u8 {
        self.count
    }

    /// Write frame `index` (header + data) into `out`, returning its length.
    /// `out` must hold at least `mtu` bytes.
    pub fn frame(&self, index: u8, out: &mut [u8]) -> Result<usize, FragmentError> {
        if index >= self.count {
            return Err(FragmentError::Malformed);
        }
        let total = self.payload.len() + CRC_LEN;
        let start = index as usize * self.frag_len;
        let end = (start + self.frag_len).min(total);
        let len = HEADER_LEN + (end - start);
        if out.len() < len {
            return Err(FrameError::BufferTooSmall.into());
        }

        let header = Header {
            dst: self.dst,
            src: self.src,
            msg_type: self.msg_type,
            flags: if index + 1 < self.count {
                FLAG_MORE_FRAGMENTS
            } else {
                0
            },
            seq: self.seq,
            frag_index: index,
        };
        header.encode(out)?;

        for (slot, pos) in out[HEADER_LEN..len].iter_mut().zip(start..end) {
            *slot = match self.payload.get(pos) {
                Some(&byte) => byte,
                None => self.crc[pos - self.payload.len()],
            };
        }
        Ok(len)
    }
}

/// Collects the fragments of one message (identified by `src` + `seq`) into a
/// fixed `N`-byte buffer. `N` must cover the largest message plus `CRC_LEN`.
pub struct Reassembler<const N: usize> {
    buf: [u8; N],
    frag_len: usize,
    src: u8,
    seq: u8,
    active: bool,
    received: u32,
    last: Option<u8>,
    total_len: usize,
}

impl<const N: usize> Reassembler<N> {
    pub const fn new(mtu: usize) -> Self {
        Self {
            buf: [0; N],
            frag_len: fragment_data_len(mtu),
            src: 0,
            seq: 0,
            active: false,
            received: 0,
            last: None,
            total_len: 0,
        }
    }

    /// Discard any partial message and start collecting `(src, seq)`.
    pub fn start(&mut self, src: u8, seq: u8) {
        self.src = src;
        self.seq = seq;
        self.active = true;
        self.received = 0;
        self.last = None;
        self.total_len = 0;
    }

    pub fn is_collecting(&self, src: u8, seq: u8) -> bool {
        self.active && self.src == src && self.seq == seq
    }

    /// Add one fragment. A fragment for a different `(src, seq)` than the current
    /// message discards the current message and starts a new one.
    pub fn accept(&mut self, header: &Header, data: &[u8]) -> Result<(), FragmentError> {
        if !self.is_collecting(header.src, header.seq) {
            self.start(header.src, header.seq);
        }

        let index = header.frag_index as usize;
        if index >= MAX_FRAGMENTS {
            return Err(FragmentError::Malformed);
        }
        let is_last = !header.more_fragments();
        let valid_len = if is_last {
            !data.is_empty() && data.len() <= self.frag_len
        } else {
            data.len() == self.frag_len
        };
        if !valid_len {
            return Err(FragmentError::Malformed);
        }
        if let Some(last) = self.last {
            // Nothing may exist past the last fragment, and it can't move.
            if index > last as usize || (is_last && index != last as usize) {
                return Err(FragmentError::Malformed);
            }
        }
        if is_last && self.received >> index > 1 {
            // Already have fragments beyond this "last" one.
            return Err(FragmentError::Malformed);
        }

        let offset = index * self.frag_len;
        let end = offset + data.len();
        if end > N {
            return Err(FragmentError::MessageTooLarge);
        }
        self.buf[offset..end].copy_from_slice(data);
        self.received |= 1 << index;
        if is_last {
            self.last = Some(index as u8);
            self.total_len = end;
        }
        Ok(())
    }

    /// Bitmap of fragments received so far (bit `i` = fragment `i`).
    pub fn received(&self) -> u32 {
        self.received
    }

    pub fn is_complete(&self) -> bool {
        self.last
            .is_some_and(|last| self.received == fragment_mask(last))
    }

    /// Bitmap of fragments still needed. If the last fragment hasn't been seen yet,
    /// every index after the highest one received is reported missing too; the
    /// sender ignores indices beyond its fragment count.
    pub fn missing(&self) -> u32 {
        let wanted = self.last.map_or(u32::MAX, fragment_mask);
        wanted & !self.received
    }

    /// The reassembled application payload, after checking its CRC.
    pub fn message(&self) -> Result<&[u8], FragmentError> {
        if !self.is_complete() {
            return Err(FragmentError::Incomplete);
        }
        if self.total_len < CRC_LEN {
            return Err(FragmentError::Malformed);
        }
        let (payload, crc) = self.buf[..self.total_len].split_at(self.total_len - CRC_LEN);
        if crc16(
            payload,
            ShiftRegisterInitialState::AllOnes,
            GeneratorPolynomial::CCITTFALSE,
        )
        .to_be_bytes()
            != crc
        {
            return Err(FragmentError::CrcMismatch);
        }
        Ok(payload)
    }
}

/// Bits `0..=last` set.
fn fragment_mask(last: u8) -> u32 {
    if last as usize >= MAX_FRAGMENTS - 1 {
        u32::MAX
    } else {
        (1u32 << (last + 1)) - 1
    }
}
