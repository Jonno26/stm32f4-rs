//! Radio-agnostic link layer: framing, fragmentation and the gateway-driven
//! request/response exchange. See [`frame`] for the on-air format and [`link`] for
//! the exchange rules.
//!
//! Not glob re-exported from the crate root (its `FrameError` would clash with
//! `channel::FrameError`); use `stm32f4_rs::protocol::...`.

pub mod fragment;
pub mod frame;
pub mod link;

pub use fragment::{FragmentError, Fragmenter, Reassembler, MAX_FRAGMENTS, max_message_len};
pub use frame::{BROADCAST_ID, FrameError, GATEWAY_ID, HEADER_LEN, Header, MsgType, crc16};
pub use link::{Gateway, LinkConfig, LinkError, Node, NodeEvent};
