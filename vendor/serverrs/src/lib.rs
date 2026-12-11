//! Rust port of the no-sdr backend.
//!
//! Wire-compatible with the existing SolidJS client.

#[cfg(feature = "analytics")]
pub mod analytics;
#[cfg(feature = "webserver")]
pub mod api;
#[cfg(feature = "webserver")]
pub mod codec;
pub mod config;
#[cfg(feature = "decoders")]
pub mod decoders;
pub mod demod;
pub mod dongle;
pub mod dsp;
#[cfg(feature = "webserver")]
pub mod edge;
pub mod geo;
#[cfg(feature = "geoip")]
pub mod geoip;
#[cfg(feature = "webserver")]
pub mod history;
#[cfg(feature = "webserver")]
pub mod ws;
#[cfg(not(feature = "webserver"))]
#[path = "ws_min.rs"]
pub mod ws;
