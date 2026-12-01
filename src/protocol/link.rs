//! Gateway-driven request/response exchange on top of any [`Radio`].
//!
//! 1. Gateway sends a `Request` (any size, fragmented as needed) with a new `seq`.
//! 2. The node answers with a `Response` carrying the same `seq`, as a burst of fragments.
//! 3. If the gateway is missing response fragments it sends a `Nack` with a bitmap of
//!    what it lacks and the node resends only those. If it got nothing at all it
//!    resends the whole request.
//! 4. The node caches its last response. A repeated request with the same `seq`
//!    (because the response was lost) is answered from the cache without calling the
//!    application handler again, so retried commands are not executed twice.
//!
//! Nodes never transmit unprompted, so there are no collisions between nodes.

use embassy_time::Duration;

use super::fragment::{FragmentError, Fragmenter, Reassembler};
use super::frame::{
    FrameError, GATEWAY_ID, GeneratorPolynomial, Header, MsgType, ShiftRegisterInitialState, crc16,
};
use crate::radio::{Radio, RadioError};

/// Largest frame any supported radio may use (buffers are sized for this).
pub const MAX_FRAME_LEN: usize = 255;

#[derive(Clone, Copy)]
pub struct LinkConfig {
    /// How long the gateway waits for the first response fragment.
    pub response_timeout: Duration,
    /// How long the gateway waits between response fragments before NACKing.
    pub fragment_timeout: Duration,
    /// Extra attempts (request resends or NACKs) before giving up.
    pub max_retries: u8,
}

impl Default for LinkConfig {
    /// Defaults tuned for nRF24 at 250 kbps:
    /// - 100 ms for the first response fragment (time for the node to switch to TX
    ///   and run its handler)
    /// - 30 ms between fragments
    /// - 3 retries
    ///
    /// Slower radios (e.g. LoRa) need much longer timeouts.
    fn default() -> Self {
        Self {
            response_timeout: Duration::from_millis(100),
            fragment_timeout: Duration::from_millis(30),
            max_retries: 3,
        }
    }
}

#[derive(Debug)]
pub enum LinkError<E> {
    Radio(RadioError<E>),
    Fragment(FragmentError),
    /// No complete response after all retries.
    Timeout,
}

impl<E> From<RadioError<E>> for LinkError<E> {
    fn from(value: RadioError<E>) -> Self {
        LinkError::Radio(value)
    }
}

impl<E> From<FragmentError> for LinkError<E> {
    fn from(value: FragmentError) -> Self {
        LinkError::Fragment(value)
    }
}

impl<E> From<FrameError> for LinkError<E> {
    fn from(value: FrameError) -> Self {
        LinkError::Fragment(value.into())
    }
}

/// Transmit the fragments of `msg` to `dst` whose bit is set in `which`.
///
/// Bit `i` of `which` selects fragment `i`. Pass `u32::MAX` to send the whole
/// message, or a NACK's missing-bitmap to resend just those fragments. Bits at or
/// beyond `msg.count()` are ignored, so a bitmap that over-reports missing
/// fragments is safe.
///
/// [`RadioError::NoAck`] is not treated as an error. The fragment is just counted
/// as not delivered, because recovery happens at this layer (the gateway NACKs or
/// resends the request). Any other radio error stops the send and is returned.
///
/// Returns how many fragments were acknowledged (or simply sent, on radios
/// without hardware ACK).
async fn send_fragments<R: Radio>(
    radio: &mut R,
    dst: u8,
    msg: &Fragmenter<'_>,
    which: u32,
) -> Result<u8, LinkError<R::Error>> {
    let mut frame = [0u8; MAX_FRAME_LEN];
    let mut delivered = 0;
    for index in 0..msg.count() {
        if which & (1 << index) == 0 {
            continue;
        }
        let len = msg.frame(index, &mut frame)?;
        match radio.transmit(dst, &frame[..len]).await {
            Ok(()) => delivered += 1,
            Err(RadioError::NoAck) => {}
            Err(err) => return Err(err.into()),
        }
    }
    Ok(delivered)
}

/// The gateway side of the link: starts every exchange and owns all retry logic.
///
/// `N` is the size of the response reassembly buffer, in bytes.
pub struct Gateway<R: Radio, const N: usize> {
    radio: R,
    config: LinkConfig,
    seq: u8,
    rx: Reassembler<N>,
}

impl<R: Radio, const N: usize> Gateway<R, N> {
    /// Create a gateway that sends and receives through `radio`, using
    /// `config` for timeouts and retries.
    ///
    /// `N` (the response buffer size) must be at least the largest expected
    /// response plus 2 bytes of CRC. Fragments that don't fit are rejected, so a
    /// larger response never completes and [`Gateway::request`] ends in
    /// [`LinkError::Timeout`].
    ///
    /// # Panics
    /// If `R::MTU` is larger than [`MAX_FRAME_LEN`].
    pub fn new(radio: R, config: LinkConfig) -> Self {
        assert!(R::MTU <= MAX_FRAME_LEN);
        Self {
            radio,
            config,
            seq: 0,
            rx: Reassembler::new(R::MTU),
        }
    }

    /// Mutable access to the underlying radio, e.g. to change driver-specific
    /// settings between requests.
    pub fn radio(&mut self) -> &mut R {
        &mut self.radio
    }

    /// Send `payload` to node `dst` and wait for its full response.
    ///
    /// Each call uses a new `seq` (wrapping `u8`). The request is fragmented as
    /// needed and sent, then the response fragments are collected. While waiting:
    /// - **Nothing arrives** within `response_timeout`: the whole request is resent.
    ///   If the node already handled it, it replays its cached response instead of
    ///   running the command again.
    /// - **Some fragments arrive**, then `fragment_timeout` passes with no more: a
    ///   `Nack` listing the missing fragments is sent, and the node resends only those.
    /// - **Every fragment arrives but the CRC fails**: the partial response is
    ///   discarded and the whole request is resent.
    ///
    /// Each resend or NACK counts as one retry, up to `config.max_retries`.
    /// Frames that aren't a `Response` from `dst` for this `seq` are ignored.
    ///
    /// On success, returns the response payload (CRC removed). The slice borrows
    /// the gateway's internal buffer, so copy it out before the next `request`.
    ///
    /// # Errors
    /// - [`LinkError::Timeout`]: no complete, valid response after all retries.
    /// - [`LinkError::Fragment`]: `payload` is too large to fragment for this radio.
    /// - [`LinkError::Radio`]: a radio error other than a missing ACK.
    pub async fn request(&mut self, dst: u8, payload: &[u8]) -> Result<&[u8], LinkError<R::Error>> {
        self.seq = self.seq.wrapping_add(1);
        let seq = self.seq;
        let request = Fragmenter::new(dst, GATEWAY_ID, MsgType::Request, seq, payload, R::MTU)?;
        self.rx.start(dst, seq);

        let mut frame = [0u8; MAX_FRAME_LEN];
        let mut attempt = 0;
        // Bitmap of response fragments to NACK; 0 = (re)send the whole request.
        let mut nack: u32 = 0;

        'attempts: loop {
            if nack == 0 {
                send_fragments(&mut self.radio, dst, &request, u32::MAX).await?;
            } else {
                let bitmap = nack.to_be_bytes();
                let nack_msg =
                    Fragmenter::new(dst, GATEWAY_ID, MsgType::Nack, seq, &bitmap, R::MTU)?;
                send_fragments(&mut self.radio, dst, &nack_msg, u32::MAX).await?;
            }

            let mut timeout = self.config.response_timeout;
            while let Some(len) = self.radio.receive(&mut frame, timeout).await? {
                let Ok((header, data)) = Header::decode(&frame[..len]) else {
                    continue;
                };
                if header.dst != GATEWAY_ID
                    || header.src != dst
                    || header.seq != seq
                    || header.msg_type != MsgType::Response
                {
                    continue;
                }
                timeout = self.config.fragment_timeout;
                if self.rx.accept(&header, data).is_err() {
                    continue;
                }
                if self.rx.is_complete() {
                    if self.rx.message().is_ok() {
                        break 'attempts;
                    }
                    // Corrupt reassembly: throw it away and ask for everything again.
                    self.rx.start(dst, seq);
                    break;
                }
            }

            attempt += 1;
            if attempt > self.config.max_retries {
                return Err(LinkError::Timeout);
            }
            nack = if self.rx.received() == 0 {
                0
            } else {
                self.rx.missing()
            };
        }

        Ok(self.rx.message()?)
    }
}

/// What a call to [`Node::poll`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum NodeEvent {
    /// Nothing complete was received (timeout, partial request, or a frame for someone else).
    Idle,
    /// A new request was handled and the response sent.
    Responded { seq: u8, len: usize },
    /// A repeated request was answered from the response cache.
    Replayed { seq: u8 },
    /// Response fragments were resent after a NACK.
    Resent { seq: u8, missing: u32 },
}

/// The node side of the link. A node only transmits in reply to frames from the
/// gateway.
///
/// It keeps its last response (and that response's `seq`) so it can answer a
/// repeated request or a NACK without running the application handler again.
pub struct Node<R: Radio, const N: usize> {
    radio: R,
    id: u8,
    rx: Reassembler<N>,
    cache: [u8; N],
    cache_len: usize,
    cache_seq: Option<u8>,
}

impl<R: Radio, const N: usize> Node<R, N> {
    /// Create a node with id `id` that talks through `radio`.
    ///
    /// `id` must match the id the gateway sends to, and must not be
    /// [`GATEWAY_ID`]. `N` sizes both the request reassembly buffer and the
    /// response cache, so it bounds the largest request and the largest response
    /// (each plus 2 bytes of CRC). Memory use is roughly `2 * N`.
    ///
    /// # Panics
    /// If `R::MTU` is larger than [`MAX_FRAME_LEN`].
    pub fn new(radio: R, id: u8) -> Self {
        assert!(R::MTU <= MAX_FRAME_LEN);
        Self {
            radio,
            id,
            rx: Reassembler::new(R::MTU),
            cache: [0; N],
            cache_len: 0,
            cache_seq: None,
        }
    }

    /// Mutable access to the underlying radio.
    pub fn radio(&mut self) -> &mut R {
        &mut self.radio
    }

    /// Wait up to `timeout` for one frame and act on it. Call in a loop.
    ///
    /// Only frames from the gateway addressed to this node are handled; anything
    /// else is dropped and returns [`NodeEvent::Idle`]. Each call handles at most
    /// one frame, so a multi-fragment request takes several calls. The call that
    /// receives the final fragment is the one that responds.
    ///
    /// `handler(request, response_buf)` is called only for a *new* complete
    /// request (a `seq` different from the cached one). It should write the
    /// response into `response_buf` and return how many bytes it wrote.
    /// `response_buf` is already limited to the largest response that fits in one
    /// message; a larger return value is clamped.
    ///
    /// Returns what happened as a [`NodeEvent`].
    ///
    /// # Errors
    /// Only radio errors other than a missing ACK. Malformed or unexpected frames
    /// are ignored, not reported.
    pub async fn poll<F>(
        &mut self,
        timeout: Duration,
        handler: F,
    ) -> Result<NodeEvent, LinkError<R::Error>>
    where
        F: FnOnce(&[u8], &mut [u8]) -> usize,
    {
        let mut frame = [0u8; MAX_FRAME_LEN];
        let Some(len) = self.radio.receive(&mut frame, timeout).await? else {
            return Ok(NodeEvent::Idle);
        };
        let Ok((header, data)) = Header::decode(&frame[..len]) else {
            return Ok(NodeEvent::Idle);
        };
        if header.dst != self.id || header.src != GATEWAY_ID {
            return Ok(NodeEvent::Idle);
        }

        match header.msg_type {
            MsgType::Request => self.on_request(&header, data, handler).await,
            MsgType::Nack => self.on_nack(&header, data).await,
            MsgType::Response => Ok(NodeEvent::Idle),
        }
    }

    /// Handle one fragment of a `Request`.
    ///
    /// Adds the fragment to the request reassembler. Nothing more happens until
    /// the request is complete and its CRC is valid. Then:
    /// - **New `seq`**: run `handler`, store its output as the cached response,
    ///   send it, and return [`NodeEvent::Responded`].
    /// - **Same `seq` as the cache** (the gateway retried because our response was
    ///   lost): resend the cached response without running `handler`, and return
    ///   [`NodeEvent::Replayed`].
    ///
    /// When a multi-fragment request is retried, the reassembler is already
    /// complete, so every repeated fragment "completes" it again. Only the final
    /// fragment triggers the replay, so the response goes out once per retry.
    async fn on_request<F>(
        &mut self,
        header: &Header,
        data: &[u8],
        handler: F,
    ) -> Result<NodeEvent, LinkError<R::Error>>
    where
        F: FnOnce(&[u8], &mut [u8]) -> usize,
    {
        let was_complete = self.rx.is_collecting(header.src, header.seq) && self.rx.is_complete();
        if self.rx.accept(header, data).is_err() || !self.rx.is_complete() {
            return Ok(NodeEvent::Idle);
        }
        // A retried multi-fragment request re-completes on every fragment; only act on
        // its final fragment so the response is sent once per retry.
        if was_complete && header.more_fragments() {
            return Ok(NodeEvent::Idle);
        }
        let Ok(request) = self.rx.message() else {
            return Ok(NodeEvent::Idle);
        };

        let seq = header.seq;
        let replay = self.cache_seq == Some(seq);
        if !replay {
            let max = super::fragment::max_message_len(R::MTU).min(N);
            self.cache_len = handler(request, &mut self.cache[..max]).min(max);
            self.cache_seq = Some(seq);
        }

        let response = Fragmenter::new(
            GATEWAY_ID,
            self.id,
            MsgType::Response,
            seq,
            &self.cache[..self.cache_len],
            R::MTU,
        )?;
        send_fragments(&mut self.radio, GATEWAY_ID, &response, u32::MAX).await?;

        Ok(if replay {
            NodeEvent::Replayed { seq }
        } else {
            NodeEvent::Responded {
                seq,
                len: self.cache_len,
            }
        })
    }

    /// Handle a `Nack` from the gateway by resending the response fragments it
    /// lists as missing.
    ///
    /// A NACK is a single-fragment message: a 4-byte big-endian bitmap (bit `i` =
    /// fragment `i` missing) followed by its CRC-16. The NACK is ignored (returning
    /// [`NodeEvent::Idle`]) if:
    /// - it has the wrong length or a bad CRC, or
    /// - its `seq` doesn't match the cached response (e.g. a stale NACK, or one
    ///   received after a reboot cleared the cache).
    ///
    /// Otherwise the listed fragments are resent from the cache and
    /// [`NodeEvent::Resent`] is returned.
    async fn on_nack(
        &mut self,
        header: &Header,
        data: &[u8],
    ) -> Result<NodeEvent, LinkError<R::Error>> {
        // A NACK is a single-fragment message: 4-byte bitmap + CRC.
        let &[b0, b1, b2, b3, c0, c1] = data else {
            return Ok(NodeEvent::Idle);
        };
        if crc16(
            &[b0, b1, b2, b3],
            ShiftRegisterInitialState::AllOnes,
            GeneratorPolynomial::CCITTFALSE,
        )
        .to_be_bytes()
            != [c0, c1]
            || self.cache_seq != Some(header.seq)
        {
            return Ok(NodeEvent::Idle);
        }
        let missing = u32::from_be_bytes([b0, b1, b2, b3]);

        let response = Fragmenter::new(
            GATEWAY_ID,
            self.id,
            MsgType::Response,
            header.seq,
            &self.cache[..self.cache_len],
            R::MTU,
        )?;
        send_fragments(&mut self.radio, GATEWAY_ID, &response, missing).await?;
        Ok(NodeEvent::Resent {
            seq: header.seq,
            missing,
        })
    }
}
