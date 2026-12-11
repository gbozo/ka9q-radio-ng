//! Dongle sources, manager, recording, notifications and Opus pipeline.
//!
//! Ported from the original Go backend.

#[cfg(feature = "airspy")]
pub mod airspy;
#[cfg(feature = "airspyhf")]
pub mod airspyhf;
#[cfg(feature = "webserver")]
pub mod demo;
#[cfg(feature = "elad")]
pub mod elad;
#[cfg(feature = "fobos")]
pub mod fobos;
#[cfg(feature = "hackrf")]
pub mod hackrf;
#[cfg(feature = "hydrasdr")]
pub mod hydrasdr;
#[cfg(feature = "lime")]
pub mod lime;
#[cfg(feature = "webserver")]
pub mod manager;
#[cfg(feature = "webserver")]
pub mod opus_pipeline;
#[cfg(feature = "pluto")]
pub mod pluto;
#[cfg(feature = "webserver")]
pub mod rade;
#[cfg(feature = "webserver")]
pub mod recorder;
pub mod rtlsdr;
#[cfg(feature = "webserver")]
pub mod rtltcp;
#[cfg(feature = "rx888")]
pub mod rx888;
#[cfg(feature = "webserver")]
pub mod scan;
#[cfg(feature = "sdrplay")]
pub mod sdrplay;
pub mod source;

#[cfg(feature = "webserver")]
pub use demo::{DemoConfig, DemoSource, SignalConfig};
#[cfg(feature = "webserver")]
pub use manager::{
    default_bandwidth_for_mode, output_rate_for_mode, ConfigNotification, DongleInfo, DongleState,
    Manager, ServerConfigInfo, STATUS_ERROR, STATUS_RETRYING, STATUS_RUNNING, STATUS_STARTING,
    STATUS_STOPPED,
};
#[cfg(feature = "webserver")]
pub use opus_pipeline::{
    bitrate_for_quality, channels_for_mode, OpusPipeline, OpusPipelineConfig, OpusResult,
};
#[cfg(feature = "webserver")]
pub use recorder::{Recorder, RecordingStatus};
pub use rtlsdr::{enumerate_local_devices, LocalDeviceInfo, RtlSdrSource};
#[cfg(feature = "webserver")]
pub use rtltcp::{spawn_rtl_tcp, RtlDongleInfo, RtlTcpSource};
#[cfg(feature = "webserver")]
pub use scan::{scan_devices, ScannedDevice};
pub use source::{CommandHandle, Source};
