//! Clean-room `#![no_std]` parser, sequence decoder, dual software synthesizers,
//! WAV16 exporter, and SoundFont 2.04 builder for the Destination / Skyworks 10.5 kHz
//! Hybrid PSG+PCM GBA audio engine.
//!
//! # Architecture Overview
//! - Dual-FIFO DirectSound + 4-channel GBA PSG hybrid engine:
//!   - **DirectSound A** (`FIFO_A` @ `0x040000A0`, `DMA1CNT = 0xBE400000`, `TM0CNT = 0x0080F9C4`):
//!     `10,512 Hz` (`176` samples/frame double-buffered) software-mixed music PCM channels
//!     using 18.14 fixed-point pitch stepping (`0x4000` = 1.0x).
//!   - **DirectSound B** (`FIFO_B` @ `0x040000A4`, `DMA2CNT = 0xBE400000`, `TM1CNT = 0x0080F99D`):
//!     `10,261 Hz` (`176` samples/frame double-buffered) 2-channel 1:1 SFX PCM mixer.
//!   - **PSG Channels 0..3**: Hardware GBA PSG (`SOUND1CNT`..`SOUND4CNT`, `SOUNDCNT_L`) driven by
//!     36-byte instrument descriptors with optional volume, pitch, and arpeggio envelopes.
//! - Two engine revisions:
//!   - [`Revision::Rev1`]: 6 music channels (4 PSG + 2 PCM), 28-byte song table entries.
//!   - [`Revision::Rev2`]: 8 music channels (4 PSG + 4 PCM), 36-byte song table entries.
//!
//! # Quickstart
//!
//! ```rust
//! use skyworks_hybrid::{AccuracySynth, Revision, StudioSynth, PCM_STEP_UNITY};
//!
//! let music_pcm: [u8; 8] = [0, 32, 64, 96, 64, 32, 0, (-32i8) as u8];
//! let sfx_pcm: [u8; 8] = [48, 24, 0, (-24i8) as u8, (-48i8) as u8, (-24i8) as u8, 0, 24];
//! let music_bank: [&[u8]; 1] = [&music_pcm];
//! let sfx_bank: [&[u8]; 1] = [&sfx_pcm];
//!
//! // Hardware-accurate Dual-FIFO (FIFO_A 10,512 Hz + FIFO_B 10,261 Hz) + 4 DMG PSG mixer
//! let mut acc = AccuracySynth::new(Revision::Rev2);
//! acc.trigger_music_pcm(0, 0, music_pcm.len(), PCM_STEP_UNITY, Some(0));
//! acc.trigger_sfx_pcm(0, 0, sfx_pcm.len(), false);
//! acc.trigger_psg_square(0, 440, 2, 10, 0);
//! let mut out_i16 = [0i16; 64];
//! let frames = acc.render_interleaved_i16(&music_bank, &sfx_bank, &mut out_i16);
//! assert_eq!(frames, 32);
//! assert!(out_i16.iter().any(|&s| s != 0));
//!
//! // 48 kHz f32 studio renderer with linear interpolation, PolyBLEP squares, and equal-power pan
//! let mut studio = StudioSynth::new(Revision::Rev2);
//! studio.set_music_pan(0, -0.5);
//! studio.trigger_music_pcm(0, 0, music_pcm.len(), PCM_STEP_UNITY, Some(0));
//! studio.trigger_psg_square(0, 440, 2, 10, 0.5);
//! let mut out_f32 = [0.0f32; 64];
//! studio.render_interleaved_f32(&music_bank, &sfx_bank, &mut out_f32);
//! assert!(out_f32.iter().all(|s| s.is_finite()));
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(feature = "alloc")]
extern crate alloc;

pub mod detect;
pub mod error;
pub mod parse;
pub mod seq;
pub mod synth;

#[cfg(feature = "alloc")]
pub mod export;

pub use detect::{detect, detect_details, Detection, Revision, SkyworksHybridVersion};
pub use error::{Error, Result};
pub use parse::{
    parse, MusicSample, PsgInstrument, SfxSample, SkyworksHybrid, SongEntry, MAX_CHANNELS,
    MAX_SAMPLE_BYTES, MAX_TOTAL_PCM_BYTES,
};
pub use seq::{PatternEvent, PatternIter, TrackCmd, TrackIter};
pub use synth::{
    AccuracySynth, MusicPcmVoice, SfxPcmVoice, StudioSynth, MUSIC_PCM_CHANNELS, PCM_PHASE_SHIFT,
    PCM_STEP_UNITY, PSG_CHANNELS, SFX_PCM_CHANNELS, STUDIO_SAMPLE_RATE_HZ,
};

#[cfg(feature = "alloc")]
pub use export::{build_sf2, export_music_sample_wav, export_sfx_sample_wav, export_wav};

/// GBA ROM base address in the ARM7TDMI memory map.
pub const GBA_ROM_BASE: u32 = 0x0800_0000;

/// Native music PCM sample rate in Hz (`16,777,216 / (65536 - 0xF9C4) = 10,512.04 Hz`).
pub const MUSIC_SAMPLE_RATE_HZ: u32 = 10_512;

/// Native SFX PCM sample rate in Hz (`16,777,216 / (65536 - 0xF99D) = 10,261.29 Hz`).
pub const SFX_SAMPLE_RATE_HZ: u32 = 10_261;

/// Number of signed 8-bit PCM samples mixed per VBlank frame (`0xB0`).
pub const FRAME_SAMPLES: usize = 176;

/// MIDI root key corresponding to 1.0x pitch step (`0x3F57`..`0x4000` at pitch table index 48).
pub const ROOT_KEY: u8 = 60;
