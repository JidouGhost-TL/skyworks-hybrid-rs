//! Error types for the Destination / Skyworks Hybrid PSG+PCM GBA audio engine.

use core::fmt;

/// Convenience result alias for `skyworks-hybrid` operations.
pub type Result<T> = core::result::Result<T, Error>;

/// Errors returned by detection, parsing, or audio export routines.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Error {
    /// Input buffer is too small to contain a valid GBA ROM or table.
    RomTooShort,
    /// The ROM does not match the Destination / Skyworks Hybrid PSG+PCM driver signature.
    NotDetected,
    /// No valid songs or PCM samples could be extracted or exported.
    EmptyBank,
    /// Sample rate was zero or outside the supported `1..=192_000` Hz range.
    InvalidSampleRate(u32),
    /// Requested export payload exceeded RIFF/WAV/SF2 32-bit or 16-bit size limits.
    SizeOverflow,
    /// A safety cap on sample or total bank PCM size was exceeded.
    LimitExceeded(&'static str),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::RomTooShort => write!(f, "ROM slice is too short"),
            Self::NotDetected => {
                write!(f, "Destination / Skyworks Hybrid PSG+PCM driver not detected")
            }
            Self::EmptyBank => write!(f, "no valid songs or PCM samples available"),
            Self::InvalidSampleRate(rate) => write!(f, "invalid sample rate: {rate} Hz"),
            Self::SizeOverflow => write!(f, "RIFF/WAV/SF2 payload size overflow"),
            Self::LimitExceeded(what) => write!(f, "safety limit exceeded: {what}"),
        }
    }
}

impl core::error::Error for Error {}
