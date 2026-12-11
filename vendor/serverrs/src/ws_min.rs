//! Minimal decoder event sink for builds without the `webserver` feature.
//!
//! `ka9q-radio` uses `DecoderManager` for raw-IQ workers but has no browser
//! clients, so this keeps the manager API without pulling in axum, UUIDs or
//! the full WebSocket connection bookkeeping.

use serde_json::Value;

/// Leading byte for a JSON-encoded decoder message on the WebSocket wire.
pub const MSG_DECODER: u8 = 0x06;
/// Leading byte for a decoder zoomed-spectrum message.
pub const MSG_DECODER_SCOPE: u8 = 0x0E;
/// Leading byte for a signal-analysis zoomed-spectrum message.
pub const MSG_ANALYSIS_SCOPE: u8 = 0x0F;

/// No-op connection manager.  Broadcasts have nowhere to go in a library
/// build, so they are dropped.
#[derive(Debug, Default)]
pub struct WsManager;

impl WsManager {
    pub fn new() -> Self {
        Self
    }

    pub fn broadcast(&self, _dongle_id: &str, _message: Vec<u8>) {}
}

/// Pack a decoder result as `[MSG_DECODER][UTF-8 JSON]`, matching the full
/// web-server protocol so persisted/forwarded messages keep their shape.
pub fn pack_decoder_message(decoder_type: &str, data: Value) -> Vec<u8> {
    let value = serde_json::json!({
        "decoderType": decoder_type,
        "data": data,
    });
    let json = serde_json::to_vec(&value).unwrap_or_default();
    let mut buf = Vec::with_capacity(1 + json.len());
    buf.push(MSG_DECODER);
    buf.extend_from_slice(&json);
    buf
}

/// Pack a decoder's zoomed spectrum.
pub fn pack_decoder_scope(
    start_hz: f64,
    hz_per_bin: f32,
    min_db: f32,
    max_db: f32,
    bins: &[u8],
) -> Vec<u8> {
    pack_scope(
        MSG_DECODER_SCOPE,
        start_hz,
        hz_per_bin,
        min_db,
        max_db,
        bins,
    )
}

/// Pack a signal-analysis zoomed spectrum (same body as the decoder scope).
pub fn pack_analysis_scope(
    start_hz: f64,
    hz_per_bin: f32,
    min_db: f32,
    max_db: f32,
    bins: &[u8],
) -> Vec<u8> {
    pack_scope(
        MSG_ANALYSIS_SCOPE,
        start_hz,
        hz_per_bin,
        min_db,
        max_db,
        bins,
    )
}

fn pack_scope(
    msg_type: u8,
    start_hz: f64,
    hz_per_bin: f32,
    min_db: f32,
    max_db: f32,
    bins: &[u8],
) -> Vec<u8> {
    let mut buf = Vec::with_capacity(24 + bins.len());
    buf.push(msg_type);
    buf.push(1); // version
    buf.push(0); // flags
    buf.extend_from_slice(&0u16.to_le_bytes()); // reserved
    buf.extend_from_slice(&start_hz.to_le_bytes());
    buf.extend_from_slice(&(bins.len() as u32).to_le_bytes());
    buf.extend_from_slice(&hz_per_bin.to_le_bytes());
    buf.extend_from_slice(&(min_db.round() as i16).to_le_bytes());
    buf.extend_from_slice(&(max_db.round() as i16).to_le_bytes());
    buf.extend_from_slice(bins);
    buf
}
