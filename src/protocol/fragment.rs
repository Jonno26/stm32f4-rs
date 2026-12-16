//! Splitting messages into radio-sized frames and putting them back together.
//!
//! A message is the application payload followed by a big-endian CRC-16 over that
//! payload. This byte stream is cut into fragments of `mtu - HEADER_LEN` bytes;
//! every fragment except the last has exactly that length and the
//! [`FLAG_MORE_FRAGMENTS`] flag set. Fragment `i`'s data therefore starts at byte
//! `i * (mtu - HEADER_LEN)` of the message (headers excluded: each frame carries
//! its own header on air, which the receiver strips before storing the data), so
//! fragments can arrive out of order or be retransmitted individually. Both ends
//! must use the same MTU.
//!
//! Example (nRF24, MTU 32 -> 27 data bytes per fragment), 100-byte payload:
//!
//! ```text
//! stream = payload[0..100] ++ crc[0..2]                       (102 bytes)
//! frag 0 = stream[  0.. 27]   MORE
//! frag 1 = stream[ 27.. 54]   MORE
//! frag 2 = stream[ 54.. 81]   MORE
//! frag 3 = stream[ 81..102]   (last: 19 payload bytes + 2 CRC bytes)
//! ```

use super::frame::{
    FLAG_MORE_FRAGMENTS, FrameError, GeneratorPolynomial, HEADER_LEN, Header, MsgType,
    ShiftRegisterInitialState, crc16,
};

/// Fragments per message; fits the `u32` received/missing bitmap.
pub const MAX_FRAGMENTS: usize = 32;
/// Bytes of CRC-16 appended to the end of every message.
pub const CRC_LEN: usize = 2;

/// Message bytes carried by each fragment for a radio with the given MTU.
///
/// Every frame carries the full header, so this is what's left of the MTU
/// after it, e.g. `32 - 5 = 27` on the nRF24.
pub const fn fragment_data_len(mtu: usize) -> usize {
    mtu - HEADER_LEN
}

/// Largest application payload that fits in one message for the given MT after accounting for header space (5 bytes for each fragment)
/// and 2 byte crc
///
/// That's `MAX_FRAGMENTS` full fragments minus the 2 CRC bytes at the end of
/// the stream, e.g. `32 * 27 - 2 = 862` on the nRF24.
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
    /// Prepare `payload` to be sent as a `msg_type` message from `src` to `dst`
    /// with transaction id `seq`, split for a radio with the given `mtu`.
    ///
    /// The CRC over `payload` is computed once here. No frames are built yet;
    /// call [`Fragmenter::frame`] for each index you want to send. `payload` is
    /// borrowed, not copied, so it must stay alive while frames are generated.
    ///
    /// # Errors
    /// [`FragmentError::MessageTooLarge`] if `payload` is longer than
    /// [`max_message_len`] for this MTU.
    pub fn new(
        dst: u8,
        src: u8,
        msg_type: MsgType,
        seq: u8,
        payload: &'a [u8],
        mtu: usize,
    ) -> Result<Self, FragmentError> {
        // Reject anything that would need more than MAX_FRAGMENTS fragments.
        if payload.len() > max_message_len(mtu) {
            return Err(FragmentError::MessageTooLarge);
        }
        let frag_len = fragment_data_len(mtu);
        // Bytes actually sent: the payload plus the CRC appended after it.
        let total = payload.len() + CRC_LEN;
        Ok(Self {
            dst,
            src,
            msg_type,
            seq,
            payload,
            // CRC over the payload only (not headers), sent big-endian at the end.
            crc: crc16(
                payload,
                ShiftRegisterInitialState::AllOnes,
                GeneratorPolynomial::CCITTFALSE,
            )
            .to_be_bytes(),
            frag_len,
            // Round up: a partly filled last fragment still counts. `total` is
            // always >= 2 (the CRC), so even an empty payload gives 1 fragment.
            count: total.div_ceil(frag_len) as u8,
        })
    }

    /// Number of fragments in this message (>= 1).
    pub fn count(&self) -> u8 {
        self.count
    }

    /// Write frame `index` (header + data) into `out`, returning its length.
    /// `out` must hold at least `mtu` bytes.
    ///
    /// The frame for a given index is always identical, so a resend after a
    /// NACK is byte-for-byte the same as the original.
    ///
    /// # Errors
    /// - [`FragmentError::Malformed`]: `index >= count()`.
    /// - [`FragmentError::Frame`]: `out` is too small for this frame.
    pub fn frame(&self, index: u8, out: &mut [u8]) -> Result<usize, FragmentError> {
        if index >= self.count {
            return Err(FragmentError::Malformed);
        }
        // This fragment covers stream[start..end], where stream = payload ++ crc.
        // Every fragment is frag_len long except the last, which is cut at `total`.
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
            // MORE on every fragment except the last; the receiver uses the
            // missing flag to find the end of the message.
            flags: if index + 1 < self.count {
                FLAG_MORE_FRAGMENTS
            } else {
                0
            },
            seq: self.seq,
            frag_index: index,
        };
        header.encode(out)?;

        // Copy stream[start..end] in after the header. The payload and CRC are
        // separate buffers, so read each byte from whichever one holds that stream
        // position. Only the last one or two fragments ever reach the CRC.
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
    /// Create an empty reassembler for a radio with the given `mtu`.
    ///
    /// It isn't collecting anything until [`Reassembler::start`] or the first
    /// [`Reassembler::accept`]. The MTU must match the sender's, because it decides
    /// where each fragment index lands in the buffer.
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
    ///
    /// Only the bookkeeping is reset; old bytes stay in `buf` but are ignored,
    /// because `received` no longer marks them.
    pub fn start(&mut self, src: u8, seq: u8) {
        self.src = src;
        self.seq = seq;
        self.active = true;
        self.received = 0;
        self.last = None;
        self.total_len = 0;
    }

    /// `true` if the message being collected (complete or not) is `seq` from `src`.
    ///
    /// `false` before anything has been started.
    pub fn is_collecting(&self, src: u8, seq: u8) -> bool {
        self.active && self.src == src && self.seq == seq
    }

    /// Add one fragment. A fragment for a different `(src, seq)` than the current
    /// message discards the current message and starts a new one.
    ///
    /// A duplicate of a fragment already held just overwrites it with the same
    /// bytes, so retransmissions are harmless.
    ///
    /// # Errors
    /// The fragment is rejected and nothing is stored if:
    /// - [`FragmentError::Malformed`]:
    ///   - its index is `>= MAX_FRAGMENTS`, or
    ///   - its length is wrong (a non-last fragment must be exactly `frag_len`; the
    ///     last must be `1..=frag_len`), or
    ///   - it contradicts where the message ends (an index past the known last
    ///     fragment, a second "last" fragment, or a "last" with fragments already
    ///     received after it).
    /// - [`FragmentError::MessageTooLarge`]: it would land past the end of the
    ///   `N`-byte buffer.
    pub fn accept(&mut self, header: &Header, data: &[u8]) -> Result<(), FragmentError> {
        // New transaction (or first ever fragment): forget the old message.
        if !self.is_collecting(header.src, header.seq) {
            self.start(header.src, header.seq);
        }

        // Bit `index` must fit the u32 bitmaps.
        let index = header.frag_index as usize;
        if index >= MAX_FRAGMENTS {
            return Err(FragmentError::Malformed);
        }
        // Every fragment but the last is exactly frag_len, which is what lets
        // `index * frag_len` give its position. The last may be shorter but not empty.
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
        // `received >> index` keeps the bits from `index` upward. A value > 1 means
        // some bit above `index` is set.
        if is_last && self.received >> index > 1 {
            // Already have fragments beyond this "last" one.
            return Err(FragmentError::Malformed);
        }

        // Place the data at its position in the message and mark it received.
        let offset = index * self.frag_len;
        let end = offset + data.len();
        if end > N {
            return Err(FragmentError::MessageTooLarge);
        }
        self.buf[offset..end].copy_from_slice(data);
        self.received |= 1 << index;
        // The last fragment tells us the total length (payload + CRC), and so how
        // many fragments to expect.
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

    /// `true` once the last fragment and every fragment before it have arrived.
    ///
    /// The CRC is not checked here; [`Reassembler::message`] does that.
    pub fn is_complete(&self) -> bool {
        // Until the last fragment arrives we don't know how many to expect, so
        // we can't be complete. After that, every bit 0..=last must be set.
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
    ///
    /// The returned slice borrows the internal buffer (CRC not included), and is
    /// only valid until the next `start` / `accept` for a different message.
    ///
    /// # Errors
    /// - [`FragmentError::Incomplete`]: fragments are still missing.
    /// - [`FragmentError::Malformed`]: the message is shorter than the CRC.
    /// - [`FragmentError::CrcMismatch`]: the CRC doesn't match the payload.
    pub fn message(&self) -> Result<&[u8], FragmentError> {
        if !self.is_complete() {
            return Err(FragmentError::Incomplete);
        }
        if self.total_len < CRC_LEN {
            return Err(FragmentError::Malformed);
        }
        // The stream is payload ++ crc, so the last CRC_LEN bytes are the CRC.
        let (payload, crc) = self.buf[..self.total_len].split_at(self.total_len - CRC_LEN);
        // Recompute over the payload with the same parameters the sender used
        // in `Fragmenter::new`, and compare with what was received.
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

/// Bitmap with bits `0..=last` set, i.e. "every fragment up to and including
/// `last`". E.g. `fragment_mask(3) == 0b1111`.
fn fragment_mask(last: u8) -> u32 {
    if last as usize >= MAX_FRAGMENTS - 1 {
        // Bits 0..=31 is every bit. Handled separately because `1 << 32`
        // overflows a u32.
        u32::MAX
    } else {
        // 1 << (last + 1) is the first bit past `last`; subtracting 1 sets every
        // bit below it.
        (1u32 << (last + 1)) - 1
    }
}
