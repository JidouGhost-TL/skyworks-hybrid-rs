//! Clean-room `#![no_std]` software synthesizers for the Destination / Skyworks Hybrid PSG+PCM engine.
//!
//! Provides two zero-allocation synthesis pipelines grounded in the hardware architecture:
//! - [`AccuracySynth`]: Hardware-accurate Dual-FIFO + 4-channel DMG PSG mixer:
//!   - `FIFO_A` (`10,512 Hz`): up to 4 software-mixed music PCM channels (2 in [`Revision::Rev1`],
//!     4 in [`Revision::Rev2`]) using 18.14 fixed-point pitch stepping (`0x4000` = 1.0x), clamped
//!     to the GBA's signed 8-bit FIFO range (`-128..=127`).
//!   - `FIFO_B` (`10,261 Hz`): 2-channel 1:1 SFX PCM mixer time-aligned to the output clock and
//!     clamped to signed 8-bit FIFO range (`-128..=127`).
//!   - 4 DMG PSG channels (Square 1, Square 2, Wave, Noise) with `SOUNDCNT_L` L/R routing.
//! - [`StudioSynth`]: 48,000 Hz `f32` studio-quality stereo renderer with fractional linear
//!   interpolation for music & SFX PCM, PolyBLEP anti-aliased PSG square oscillators, equal-power
//!   stereo panning, NaN/Inf input sanitization, and guaranteed finite output clamped to `[-1.0, 1.0]`.

use crate::detect::Revision;
use crate::{MUSIC_SAMPLE_RATE_HZ, SFX_SAMPLE_RATE_HZ};

/// Maximum number of software-mixed music PCM channels (`FIFO_A`, 2 for Rev1 / 4 for Rev2).
pub const MUSIC_PCM_CHANNELS: usize = 4;

/// Number of 1:1 SFX PCM channels (`FIFO_B`).
pub const SFX_PCM_CHANNELS: usize = 2;

/// Number of hardware DMG PSG channels (Square 1, Square 2, Wave, Noise).
pub const PSG_CHANNELS: usize = 4;

/// Fractional bit shift for 18.14 fixed-point music PCM phase stepping.
pub const PCM_PHASE_SHIFT: u32 = 14;

/// Unity (1.0x) pitch step in 18.14 fixed-point format (`1 << 14 = 0x4000`).
pub const PCM_STEP_UNITY: u32 = 1 << PCM_PHASE_SHIFT;

/// Default studio output sample rate in Hz.
pub const STUDIO_SAMPLE_RATE_HZ: u32 = 48_000;

/// State of one 18.14 fixed-point music PCM voice (`FIFO_A`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MusicPcmVoice {
    /// Index into the Music PCM sample slice bank.
    pub sample_index: u8,
    /// Current playback phase in 18.14 fixed-point (`sample_idx = phase >> 14`).
    pub phase: u32,
    /// Per-sample phase increment in 18.14 fixed-point (`0x4000` = 1.0x).
    pub step: u32,
    /// Exclusive end phase in 18.14 fixed-point (`end_samples << 14`).
    pub end_phase: u32,
    /// Optional loop restart phase in 18.14 fixed-point (`None` for one-shot).
    pub loop_start_phase: Option<u32>,
    /// Whether this voice is actively playing.
    pub active: bool,
}

impl MusicPcmVoice {
    /// Creates an inactive, silent music PCM voice.
    #[must_use]
    pub const fn inactive() -> Self {
        Self {
            sample_index: 0,
            phase: 0,
            step: PCM_STEP_UNITY,
            end_phase: 0,
            loop_start_phase: None,
            active: false,
        }
    }

    /// Triggers a music PCM sample with 18.14 fixed-point `step` and optional `loop_start` (in samples).
    pub fn trigger(
        &mut self,
        sample_index: u8,
        sample_len: usize,
        step: u32,
        loop_start: Option<usize>,
    ) {
        if sample_len == 0 || step == 0 {
            self.active = false;
            return;
        }
        // Cap sample_len to 18-bit integer range (262,143 samples) so `<< 14` never overflows u32.
        let max_samples = (u32::MAX >> PCM_PHASE_SHIFT) as usize;
        let clamped_len = sample_len.min(max_samples);
        let end_phase = (clamped_len as u32) << PCM_PHASE_SHIFT;
        let loop_start_phase = loop_start
            .filter(|&lp| lp < clamped_len)
            .map(|lp| (lp as u32) << PCM_PHASE_SHIFT);

        self.sample_index = sample_index;
        self.phase = 0;
        self.step = step;
        self.end_phase = end_phase;
        self.loop_start_phase = loop_start_phase;
        self.active = true;
    }

    /// Stops playback on this voice.
    pub fn stop(&mut self) {
        self.active = false;
    }

    /// Accumulates `acc.len()` samples from this voice into `acc` and increments `active_counts`
    /// for each sample produced. Channel-outer fast path eliminates per-sample slice lookups and
    /// loop-boundary branches for interior runs.
    fn mix_block_into(&mut self, pcm: &[u8], acc: &mut [i32], active_counts: &mut [u8]) {
        if !self.active || pcm.is_empty() || self.step == 0 {
            self.active = false;
            return;
        }
        let max_samples = (u32::MAX >> PCM_PHASE_SHIFT) as usize;
        let limit_samples = ((self.end_phase >> PCM_PHASE_SHIFT) as usize)
            .min(pcm.len())
            .min(max_samples);
        if limit_samples == 0 {
            self.active = false;
            return;
        }
        let pcm = &pcm[..limit_samples];
        let limit_phase = (limit_samples as u32) << PCM_PHASE_SHIFT;
        let step = self.step;
        let loop_start = self.loop_start_phase.filter(|&lp| lp < limit_phase);
        let mut phase = self.phase;
        let mut pos = 0usize;
        let total = acc.len();

        while pos < total {
            if phase >= limit_phase {
                if let Some(lp) = loop_start {
                    let loop_span = limit_phase - lp;
                    phase = lp + ((phase - limit_phase) % loop_span);
                } else {
                    self.active = false;
                    break;
                }
            }

            let remaining = total - pos;
            // Number of steps guaranteed to keep `phase < limit_phase`.
            let run = ((((limit_phase - 1) - phase) / step) as usize + 1).min(remaining);
            let dst_acc = &mut acc[pos..pos + run];
            let dst_cnt = &mut active_counts[pos..pos + run];

            if step == PCM_STEP_UNITY {
                let start_idx = (phase >> PCM_PHASE_SHIFT) as usize;
                let src = &pcm[start_idx..start_idx + run];
                for ((a, c), &b) in dst_acc.iter_mut().zip(dst_cnt.iter_mut()).zip(src.iter()) {
                    *a += i32::from(b as i8);
                    *c += 1;
                }
                phase = phase.saturating_add((run as u32) << PCM_PHASE_SHIFT);
            } else {
                for (a, c) in dst_acc.iter_mut().zip(dst_cnt.iter_mut()) {
                    let idx = (phase >> PCM_PHASE_SHIFT) as usize;
                    *a += i32::from(pcm[idx] as i8);
                    *c += 1;
                    phase = phase.saturating_add(step);
                }
            }

            pos += run;
            if phase >= limit_phase {
                if let Some(lp) = loop_start {
                    let loop_span = limit_phase - lp;
                    phase = lp + ((phase - limit_phase) % loop_span);
                } else {
                    phase = limit_phase;
                    self.active = false;
                    break;
                }
            }
        }

        self.phase = phase;
    }
}

/// State of one 1:1 SFX PCM voice (`FIFO_B` @ `10,261 Hz`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SfxPcmVoice {
    /// Index into the SFX PCM sample slice bank.
    pub sample_index: u8,
    /// Current sample offset.
    pub pos: usize,
    /// Exclusive end offset in samples.
    pub end: usize,
    /// Whether this SFX loops continuously.
    pub looped: bool,
    /// Whether this voice is actively playing.
    pub active: bool,
}

impl SfxPcmVoice {
    /// Creates an inactive, silent SFX PCM voice.
    #[must_use]
    pub const fn inactive() -> Self {
        Self {
            sample_index: 0,
            pos: 0,
            end: 0,
            looped: false,
            active: false,
        }
    }

    /// Triggers an SFX sample at 1:1 native SFX rate.
    pub fn trigger(&mut self, sample_index: u8, sample_len: usize, looped: bool) {
        if sample_len == 0 {
            self.active = false;
            return;
        }
        self.sample_index = sample_index;
        self.pos = 0;
        self.end = sample_len;
        self.looped = looped;
        self.active = true;
    }

    /// Stops playback on this SFX voice.
    pub fn stop(&mut self) {
        self.active = false;
    }

    #[inline]
    fn step_sample(&mut self, pcm: &[u8]) -> i32 {
        if !self.active || pcm.is_empty() {
            self.active = false;
            return 0;
        }
        let limit = self.end.min(pcm.len());
        if limit == 0 {
            self.active = false;
            return 0;
        }
        if self.pos >= limit {
            if self.looped {
                self.pos = 0;
            } else {
                self.active = false;
                return 0;
            }
        }
        let s = i32::from(pcm[self.pos] as i8);
        self.pos += 1;
        if self.pos >= limit {
            if self.looped {
                self.pos = 0;
            } else {
                self.active = false;
            }
        }
        s
    }
}

/// GBA DMG Square channel (Channels 0 & 1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct PsgSquare {
    active: bool,
    duty: u8,
    volume: u8,
    pan: i8,
    phase: u32,
    phase_inc: u32,
}

impl PsgSquare {
    const DUTY_TABLES: [[i8; 8]; 4] = [
        [-1, -1, -1, -1, -1, -1, -1, 1], // 12.5%
        [1, -1, -1, -1, -1, -1, -1, 1],  // 25%
        [1, -1, -1, -1, -1, 1, 1, 1],    // 50%
        [-1, 1, 1, 1, 1, 1, 1, -1],      // 75%
    ];

    const fn new() -> Self {
        Self {
            active: false,
            duty: 2,
            volume: 0,
            pan: 0,
            phase: 0,
            phase_inc: 0,
        }
    }

    fn trigger(&mut self, freq_hz: u32, duty: u8, volume: u8, pan: i8, sample_rate_hz: u32) {
        if freq_hz == 0 || volume == 0 || sample_rate_hz == 0 {
            self.active = false;
            return;
        }
        let inc = ((u64::from(freq_hz) * 8) << 16) / u64::from(sample_rate_hz);
        self.duty = duty & 3;
        self.volume = volume.min(15);
        self.pan = pan;
        self.phase = 0;
        self.phase_inc = inc.min(u64::from(u32::MAX)) as u32;
        self.active = self.phase_inc > 0;
    }

    #[inline]
    fn step(&mut self) -> (i32, i32) {
        if !self.active || self.volume == 0 {
            return (0, 0);
        }
        let step_idx = ((self.phase >> 16) & 7) as usize;
        self.phase = self.phase.wrapping_add(self.phase_inc);
        let polarity = i32::from(Self::DUTY_TABLES[(self.duty & 3) as usize][step_idx]);
        let amp = polarity * i32::from(self.volume);
        apply_psg_pan_i32(amp, self.pan)
    }
}

/// GBA DMG Wave channel (Channel 2, 16-byte / 32-nibble Wave RAM).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct PsgWave {
    active: bool,
    wave_ram: [u8; 16],
    volume_shift: u8,
    pan: i8,
    phase: u32,
    phase_inc: u32,
}

impl PsgWave {
    const fn new() -> Self {
        Self {
            active: false,
            wave_ram: [0; 16],
            volume_shift: 0,
            pan: 0,
            phase: 0,
            phase_inc: 0,
        }
    }

    fn trigger(
        &mut self,
        freq_hz: u32,
        wave_ram: [u8; 16],
        volume_shift: u8,
        pan: i8,
        sample_rate_hz: u32,
    ) {
        if freq_hz == 0 || sample_rate_hz == 0 || volume_shift == 0 {
            self.active = false;
            return;
        }
        let inc = ((u64::from(freq_hz) * 32) << 16) / u64::from(sample_rate_hz);
        self.wave_ram = wave_ram;
        self.volume_shift = volume_shift & 3;
        self.pan = pan;
        self.phase = 0;
        self.phase_inc = inc.min(u64::from(u32::MAX)) as u32;
        self.active = self.phase_inc > 0;
    }

    #[inline]
    fn step(&mut self) -> (i32, i32) {
        if !self.active || self.volume_shift == 0 {
            return (0, 0);
        }
        let nibble_idx = ((self.phase >> 16) & 31) as usize;
        self.phase = self.phase.wrapping_add(self.phase_inc);
        let byte = self.wave_ram[nibble_idx >> 1];
        let nibble = if (nibble_idx & 1) == 0 {
            (byte >> 4) & 0x0F
        } else {
            byte & 0x0F
        };
        let shift = match self.volume_shift {
            1 => 0,
            2 => 1,
            3 => 2,
            _ => 4,
        };
        let centered = (i32::from(nibble) - 8) * 2;
        let amp = centered >> shift;
        apply_psg_pan_i32(amp, self.pan)
    }
}

/// GBA DMG Noise channel (Channel 3, 15-bit or 7-bit LFSR).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct PsgNoise {
    active: bool,
    width_7bit: bool,
    volume: u8,
    pan: i8,
    lfsr: u16,
    phase: u32,
    phase_inc: u32,
}

impl PsgNoise {
    const fn new() -> Self {
        Self {
            active: false,
            width_7bit: false,
            volume: 0,
            pan: 0,
            lfsr: 0x7FFF,
            phase: 0,
            phase_inc: 0,
        }
    }

    fn trigger(
        &mut self,
        freq_hz: u32,
        width_7bit: bool,
        volume: u8,
        pan: i8,
        sample_rate_hz: u32,
    ) {
        if freq_hz == 0 || volume == 0 || sample_rate_hz == 0 {
            self.active = false;
            return;
        }
        let inc = (u64::from(freq_hz) << 16) / u64::from(sample_rate_hz);
        self.width_7bit = width_7bit;
        self.volume = volume.min(15);
        self.pan = pan;
        self.lfsr = 0x7FFF;
        self.phase = 0;
        self.phase_inc = inc.clamp(1, u64::from(u32::MAX)) as u32;
        self.active = true;
    }

    #[inline]
    fn step(&mut self) -> (i32, i32) {
        if !self.active || self.volume == 0 {
            return (0, 0);
        }
        let next = self.phase.wrapping_add(self.phase_inc);
        let ticks = (next >> 16).saturating_sub(self.phase >> 16);
        self.phase = next & 0xFFFF;
        for _ in 0..ticks.min(16) {
            let bit = (self.lfsr ^ (self.lfsr >> 1)) & 1;
            self.lfsr = (self.lfsr >> 1) | (bit << 14);
            if self.width_7bit {
                self.lfsr = (self.lfsr & !(1 << 6)) | (bit << 6);
            }
        }
        let polarity = if (self.lfsr & 1) == 0 { 1 } else { -1 };
        let amp = polarity * i32::from(self.volume);
        apply_psg_pan_i32(amp, self.pan)
    }
}

#[inline]
const fn apply_psg_pan_i32(amp: i32, pan: i8) -> (i32, i32) {
    if pan < -42 {
        (amp, 0)
    } else if pan > 42 {
        (0, amp)
    } else {
        (amp, amp)
    }
}

/// 4-channel DMG PSG unit for [`AccuracySynth`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct PsgUnit {
    sq1: PsgSquare,
    sq2: PsgSquare,
    wave: PsgWave,
    noise: PsgNoise,
}

impl PsgUnit {
    const fn new() -> Self {
        Self {
            sq1: PsgSquare::new(),
            sq2: PsgSquare::new(),
            wave: PsgWave::new(),
            noise: PsgNoise::new(),
        }
    }

    fn reset(&mut self) {
        *self = Self::new();
    }

    fn stop(&mut self, channel: usize) {
        match channel {
            0 => self.sq1.active = false,
            1 => self.sq2.active = false,
            2 => self.wave.active = false,
            3 => self.noise.active = false,
            _ => {}
        }
    }

    #[inline]
    fn step(&mut self) -> (i32, i32) {
        let (l0, r0) = self.sq1.step();
        let (l1, r1) = self.sq2.step();
        let (l2, r2) = self.wave.step();
        let (l3, r3) = self.noise.step();
        (l0 + l1 + l2 + l3, r0 + r1 + r2 + r3)
    }
}

/// Hardware-accurate Dual-FIFO + 4-channel DMG PSG synthesizer (`#![no_std]`).
///
/// Mirrors the Destination / Skyworks Hybrid engine:
/// - `FIFO_A` (`10,512 Hz`): 2 (Rev1) or 4 (Rev2) software-mixed music PCM channels using 18.14
///   fixed-point pitch stepping, clamped to signed 8-bit GBA FIFO range (`-128..=127`).
/// - `FIFO_B` (`10,261 Hz`): 2-channel 1:1 SFX PCM mixer clocked via exact integer Bresenham
///   ratio (`sfx_rate_hz / music_rate_hz`), clamped to signed 8-bit GBA FIFO range (`-128..=127`).
/// - 4 DMG PSG channels (Square 1, Square 2, Wave, Noise) mixed with `SOUNDCNT_L` L/R panning.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AccuracySynth {
    revision: Revision,
    music_rate_hz: u32,
    sfx_rate_hz: u32,
    sfx_clock_acc: u32,
    last_fifo_b: i8,
    music_voices: [MusicPcmVoice; MUSIC_PCM_CHANNELS],
    sfx_voices: [SfxPcmVoice; SFX_PCM_CHANNELS],
    psg: PsgUnit,
}

impl AccuracySynth {
    /// Creates an [`AccuracySynth`] configured for `revision` at native GBA rates
    /// (`FIFO_A` = `10,512 Hz`, `FIFO_B` = `10,261 Hz`).
    #[must_use]
    pub const fn new(revision: Revision) -> Self {
        Self::with_rates(revision, MUSIC_SAMPLE_RATE_HZ, SFX_SAMPLE_RATE_HZ)
    }

    /// Creates an [`AccuracySynth`] with explicit `FIFO_A` (music) and `FIFO_B` (SFX) rates.
    #[must_use]
    pub const fn with_rates(revision: Revision, music_rate_hz: u32, sfx_rate_hz: u32) -> Self {
        let m_rate = if music_rate_hz == 0 {
            MUSIC_SAMPLE_RATE_HZ
        } else {
            music_rate_hz
        };
        let s_rate = if sfx_rate_hz == 0 {
            SFX_SAMPLE_RATE_HZ
        } else {
            sfx_rate_hz
        };
        Self {
            revision,
            music_rate_hz: m_rate,
            sfx_rate_hz: s_rate,
            sfx_clock_acc: 0,
            last_fifo_b: 0,
            music_voices: [MusicPcmVoice::inactive(); MUSIC_PCM_CHANNELS],
            sfx_voices: [SfxPcmVoice::inactive(); SFX_PCM_CHANNELS],
            psg: PsgUnit::new(),
        }
    }

    /// Returns the configured engine revision.
    #[must_use]
    pub const fn revision(&self) -> Revision {
        self.revision
    }

    /// Returns the configured `FIFO_A` music sample rate in Hz.
    #[must_use]
    pub const fn music_sample_rate_hz(&self) -> u32 {
        self.music_rate_hz
    }

    /// Returns the configured `FIFO_B` SFX sample rate in Hz.
    #[must_use]
    pub const fn sfx_sample_rate_hz(&self) -> u32 {
        self.sfx_rate_hz
    }

    /// Returns the number of active music PCM channels for the configured revision (2 or 4).
    #[must_use]
    pub const fn active_music_pcm_channels(&self) -> usize {
        self.revision.music_pcm_channels()
    }

    /// Triggers a music PCM voice (`channel` in `0..active_music_pcm_channels()`).
    pub fn trigger_music_pcm(
        &mut self,
        channel: usize,
        sample_index: u8,
        sample_len: usize,
        step_q14: u32,
        loop_start: Option<usize>,
    ) {
        if channel < self.active_music_pcm_channels() {
            if let Some(v) = self.music_voices.get_mut(channel) {
                v.trigger(sample_index, sample_len, step_q14, loop_start);
            }
        }
    }

    /// Stops a music PCM voice (`0..4`).
    pub fn stop_music_pcm(&mut self, channel: usize) {
        if let Some(v) = self.music_voices.get_mut(channel) {
            v.stop();
        }
    }

    /// Triggers an SFX PCM voice (`channel` in `0..2`) on `FIFO_B`.
    pub fn trigger_sfx_pcm(
        &mut self,
        channel: usize,
        sample_index: u8,
        sample_len: usize,
        looped: bool,
    ) {
        if let Some(v) = self.sfx_voices.get_mut(channel) {
            v.trigger(sample_index, sample_len, looped);
        }
    }

    /// Stops an SFX PCM voice (`0..2`).
    pub fn stop_sfx_pcm(&mut self, channel: usize) {
        if let Some(v) = self.sfx_voices.get_mut(channel) {
            v.stop();
        }
    }

    /// Triggers DMG PSG Square 1 (`channel == 0`) or Square 2 (`channel == 1`).
    pub fn trigger_psg_square(
        &mut self,
        channel: usize,
        freq_hz: u32,
        duty: u8,
        volume: u8,
        pan: i8,
    ) {
        match channel {
            0 => self
                .psg
                .sq1
                .trigger(freq_hz, duty, volume, pan, self.music_rate_hz),
            1 => self
                .psg
                .sq2
                .trigger(freq_hz, duty, volume, pan, self.music_rate_hz),
            _ => {}
        }
    }

    /// Triggers DMG PSG Wave (Channel 2) with 16-byte 4-bit Wave RAM.
    pub fn trigger_psg_wave(
        &mut self,
        freq_hz: u32,
        wave_ram: [u8; 16],
        volume_shift: u8,
        pan: i8,
    ) {
        self.psg
            .wave
            .trigger(freq_hz, wave_ram, volume_shift, pan, self.music_rate_hz);
    }

    /// Triggers DMG PSG Noise (Channel 3).
    pub fn trigger_psg_noise(&mut self, freq_hz: u32, width_7bit: bool, volume: u8, pan: i8) {
        self.psg
            .noise
            .trigger(freq_hz, width_7bit, volume, pan, self.music_rate_hz);
    }

    /// Stops a DMG PSG channel (`0..4`).
    pub fn stop_psg(&mut self, channel: usize) {
        self.psg.stop(channel);
    }

    /// Resets all music PCM, SFX PCM, and PSG voices to silence.
    pub fn reset(&mut self) {
        self.music_voices = [MusicPcmVoice::inactive(); MUSIC_PCM_CHANNELS];
        self.sfx_voices = [SfxPcmVoice::inactive(); SFX_PCM_CHANNELS];
        self.psg.reset();
        self.sfx_clock_acc = 0;
        self.last_fifo_b = 0;
    }

    /// Mixes up to 4 music PCM voices directly into a signed 8-bit `FIFO_A` buffer.
    ///
    /// Mirrors the engine's software mixer: active channels are averaged/accumulated and clamped
    /// to the GBA's signed 8-bit FIFO range (`-128..=127`).
    pub fn mix_music_fifo_i8(
        voices: &mut [MusicPcmVoice; MUSIC_PCM_CHANNELS],
        samples: &[&[u8]],
        active_channels: usize,
        out: &mut [i8],
    ) {
        const CHUNK: usize = 256;
        let ch_limit = active_channels.min(MUSIC_PCM_CHANNELS);
        let mut acc_buf = [0i32; CHUNK];
        let mut cnt_buf = [0u8; CHUNK];

        for out_chunk in out.chunks_mut(CHUNK) {
            let n = out_chunk.len();
            let acc = &mut acc_buf[..n];
            let cnt = &mut cnt_buf[..n];
            acc.fill(0);
            cnt.fill(0);

            for v in voices[..ch_limit].iter_mut() {
                if v.active {
                    if let Some(pcm) = samples.get(v.sample_index as usize) {
                        v.mix_block_into(pcm, acc, cnt);
                    } else {
                        v.active = false;
                    }
                }
            }

            // Hardware averages additional channels via `(dst + src) >> 1` when >1 channel is active.
            for ((slot, &sum), &c) in out_chunk.iter_mut().zip(acc.iter()).zip(cnt.iter()) {
                let mixed = if c > 1 { sum >> 1 } else { sum };
                *slot = mixed.clamp(-128, 127) as i8;
            }
        }
    }

    /// Renders interleaved stereo `i16` frames (`[L, R, L, R, ...]`) at `music_sample_rate_hz()`.
    ///
    /// Returns the number of stereo frames written (`out.len() / 2`).
    pub fn render_interleaved_i16(
        &mut self,
        music_samples: &[&[u8]],
        sfx_samples: &[&[u8]],
        out: &mut [i16],
    ) -> usize {
        const CHUNK: usize = 256;
        let frames = out.len() / 2;
        let ch_limit = self.active_music_pcm_channels();
        let m_rate = self.music_rate_hz;
        let s_rate = self.sfx_rate_hz;
        let mut fifo_a_buf = [0i8; CHUNK];

        for chunk_pairs in out[..frames * 2].chunks_mut(CHUNK * 2) {
            let n = chunk_pairs.len() / 2;
            let fifo_a_slice = &mut fifo_a_buf[..n];

            // 1. FIFO_A: channel-outer software-mixed music PCM @ 10,512 Hz
            Self::mix_music_fifo_i8(
                &mut self.music_voices,
                music_samples,
                ch_limit,
                fifo_a_slice,
            );

            // 2. FIFO_B + 3. 4 DMG PSG channels
            for (pair, &fifo_a) in chunk_pairs.chunks_exact_mut(2).zip(fifo_a_slice.iter()) {
                self.sfx_clock_acc = self.sfx_clock_acc.wrapping_add(s_rate);
                if self.sfx_clock_acc >= m_rate {
                    self.sfx_clock_acc -= m_rate;
                    let mut acc_b = 0i32;
                    for v in &mut self.sfx_voices {
                        if v.active {
                            if let Some(pcm) = sfx_samples.get(v.sample_index as usize) {
                                acc_b += v.step_sample(pcm);
                            } else {
                                v.active = false;
                            }
                        }
                    }
                    self.last_fifo_b = acc_b.clamp(-128, 127) as i8;
                }
                let fifo_b = self.last_fifo_b;

                let (psg_l, psg_r) = self.psg.step();

                let ds = (i32::from(fifo_a) + i32::from(fifo_b)) << 7;
                let out_l = ds + (psg_l << 7);
                let out_r = ds + (psg_r << 7);

                pair[0] = out_l.clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16;
                pair[1] = out_r.clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16;
            }
        }

        frames
    }
}

/// `#![no_std]` Newton-Raphson square root for equal-power stereo panning.
#[inline]
fn sqrt_f32(x: f32) -> f32 {
    if !x.is_finite() || x <= 0.0 {
        return 0.0;
    }
    let mut g = if x >= 1.0 { x * 0.5 } else { 0.5 * (x + 1.0) };
    g = 0.5 * (g + x / g);
    g = 0.5 * (g + x / g);
    g = 0.5 * (g + x / g);
    g = 0.5 * (g + x / g);
    0.5 * (g + x / g)
}

#[inline]
fn equal_power_gains(pan: f32) -> (f32, f32) {
    let p = if pan.is_finite() {
        pan.clamp(-1.0, 1.0)
    } else {
        0.0
    };
    let right_t = 0.5 * (p + 1.0);
    let left_t = 1.0 - right_t;
    (sqrt_f32(left_t), sqrt_f32(right_t))
}

/// 2-sample PolyBLEP residual for band-limited square wave anti-aliasing.
#[inline]
fn poly_blep(t: f32, dt: f32) -> f32 {
    if dt <= 0.0 || dt >= 0.5 {
        return 0.0;
    }
    if t < dt {
        let x = t / dt;
        x + x - x * x - 1.0
    } else if t > 1.0 - dt {
        let x = (t - 1.0) / dt;
        x * x + x + x + 1.0
    } else {
        0.0
    }
}

/// Fractional-phase linear-interpolating PCM voice for [`StudioSynth`].
#[derive(Debug, Clone, Copy, PartialEq)]
struct StudioPcmVoice {
    sample_index: u8,
    phase: f64,
    phase_step: f64,
    end: usize,
    loop_start: Option<usize>,
    active: bool,
    gain: f32,
    pan: f32,
    gain_l: f32,
    gain_r: f32,
}

impl StudioPcmVoice {
    fn new() -> Self {
        let (gl, gr) = equal_power_gains(0.0);
        Self {
            sample_index: 0,
            phase: 0.0,
            phase_step: 0.0,
            end: 0,
            loop_start: None,
            active: false,
            gain: 1.0,
            pan: 0.0,
            gain_l: gl,
            gain_r: gr,
        }
    }

    fn set_pan(&mut self, pan: f32) {
        let p = if pan.is_finite() {
            pan.clamp(-1.0, 1.0)
        } else {
            0.0
        };
        self.pan = p;
        let (gl, gr) = equal_power_gains(p);
        self.gain_l = gl * self.gain;
        self.gain_r = gr * self.gain;
    }

    fn set_gain(&mut self, gain: f32) {
        let g = if gain.is_finite() {
            gain.clamp(0.0, 4.0)
        } else {
            0.0
        };
        self.gain = g;
        let (gl, gr) = equal_power_gains(self.pan);
        self.gain_l = gl * g;
        self.gain_r = gr * g;
    }

    fn trigger(
        &mut self,
        sample_index: u8,
        sample_len: usize,
        phase_step: f64,
        loop_start: Option<usize>,
    ) {
        if sample_len == 0 || !phase_step.is_finite() || phase_step <= 0.0 {
            self.active = false;
            return;
        }
        self.sample_index = sample_index;
        self.phase = 0.0;
        self.phase_step = phase_step;
        self.end = sample_len;
        self.loop_start = loop_start.filter(|&lp| lp < sample_len);
        self.active = true;
    }

    #[inline]
    fn step_linear(&mut self, pcm: &[u8]) -> (f32, f32) {
        if !self.active || pcm.is_empty() {
            self.active = false;
            return (0.0, 0.0);
        }
        let limit = self.end.min(pcm.len());
        if limit == 0 {
            self.active = false;
            return (0.0, 0.0);
        }

        let idx = self.phase as usize;
        if idx >= limit {
            match self.loop_start {
                Some(lp) if lp < limit => {
                    let loop_len = (limit - lp) as f64;
                    self.phase = lp as f64 + ((self.phase - limit as f64) % loop_len);
                }
                _ => {
                    self.active = false;
                    return (0.0, 0.0);
                }
            }
        }

        let i0 = (self.phase as usize).min(limit - 1);
        let frac = (self.phase - i0 as f64) as f32;
        let s0 = f32::from(pcm[i0] as i8) * (1.0 / 128.0);
        let s1 = if i0 + 1 < limit {
            f32::from(pcm[i0 + 1] as i8) * (1.0 / 128.0)
        } else if let Some(lp) = self.loop_start {
            f32::from(pcm[lp] as i8) * (1.0 / 128.0)
        } else {
            0.0
        };
        let sample = s0 + (s1 - s0) * frac;

        self.phase += self.phase_step;
        if (self.phase as usize) >= limit {
            match self.loop_start {
                Some(lp) if lp < limit => {
                    let loop_len = (limit - lp) as f64;
                    self.phase = lp as f64 + ((self.phase - limit as f64) % loop_len);
                }
                _ => self.active = false,
            }
        }

        (sample * self.gain_l, sample * self.gain_r)
    }
}

/// PolyBLEP anti-aliased DMG Square oscillator for [`StudioSynth`].
#[derive(Debug, Clone, Copy, PartialEq)]
struct StudioPsgSquare {
    active: bool,
    duty: f32,
    phase: f32,
    dt: f32,
    gain_l: f32,
    gain_r: f32,
}

impl StudioPsgSquare {
    const DUTY_RATIOS: [f32; 4] = [0.125, 0.25, 0.5, 0.75];

    const fn new() -> Self {
        Self {
            active: false,
            duty: 0.5,
            phase: 0.0,
            dt: 0.0,
            gain_l: 0.0,
            gain_r: 0.0,
        }
    }

    fn trigger(&mut self, freq_hz: u32, duty: u8, volume: u8, pan: f32, output_rate_hz: u32) {
        if freq_hz == 0 || volume == 0 || output_rate_hz == 0 {
            self.active = false;
            return;
        }
        let dt = (freq_hz as f32) / (output_rate_hz as f32);
        if !dt.is_finite() || dt <= 0.0 || dt >= 0.5 {
            self.active = false;
            return;
        }
        let amp = (f32::from(volume.min(15)) / 15.0) * 0.25;
        let (gl, gr) = equal_power_gains(pan);
        self.duty = Self::DUTY_RATIOS[(duty & 3) as usize];
        self.phase = 0.0;
        self.dt = dt;
        self.gain_l = amp * gl;
        self.gain_r = amp * gr;
        self.active = true;
    }

    #[inline]
    fn step(&mut self) -> (f32, f32) {
        if !self.active {
            return (0.0, 0.0);
        }
        let t = self.phase;
        let dt = self.dt;
        let mut s = if t < self.duty { 1.0 } else { -1.0 };
        s += poly_blep(t, dt);
        let t_fall = if t >= self.duty {
            t - self.duty
        } else {
            t - self.duty + 1.0
        };
        s -= poly_blep(t_fall, dt);

        self.phase = t + dt;
        if self.phase >= 1.0 {
            self.phase -= 1.0;
        }
        (s * self.gain_l, s * self.gain_r)
    }
}

/// 48 kHz `f32` studio-quality stereo synthesizer for the Destination / Skyworks Hybrid engine.
///
/// Combines fractional linear-interpolating music PCM (`FIFO_A`) and SFX PCM (`FIFO_B`) voices,
/// PolyBLEP anti-aliased PSG square channels, interpolated DMG Wave and LFSR Noise channels,
/// equal-power stereo panning, NaN/Inf input sanitization, and guaranteed finite output clamped
/// to `[-1.0, 1.0]`.
#[derive(Debug, Clone)]
pub struct StudioSynth {
    revision: Revision,
    output_rate_hz: u32,
    music_voices: [StudioPcmVoice; MUSIC_PCM_CHANNELS],
    sfx_voices: [StudioPcmVoice; SFX_PCM_CHANNELS],
    sq1: StudioPsgSquare,
    sq2: StudioPsgSquare,
    wave: PsgWave,
    wave_gain_l: f32,
    wave_gain_r: f32,
    noise: PsgNoise,
    noise_gain_l: f32,
    noise_gain_r: f32,
}

impl StudioSynth {
    /// Creates a 48,000 Hz [`StudioSynth`] for `revision`.
    #[must_use]
    pub fn new(revision: Revision) -> Self {
        Self::with_output_rate(revision, STUDIO_SAMPLE_RATE_HZ)
    }

    /// Creates a [`StudioSynth`] with an explicit output sample rate in Hz.
    #[must_use]
    pub fn with_output_rate(revision: Revision, output_rate_hz: u32) -> Self {
        let out_rate = if output_rate_hz == 0 {
            STUDIO_SAMPLE_RATE_HZ
        } else {
            output_rate_hz
        };
        Self {
            revision,
            output_rate_hz: out_rate,
            music_voices: [StudioPcmVoice::new(); MUSIC_PCM_CHANNELS],
            sfx_voices: [StudioPcmVoice::new(); SFX_PCM_CHANNELS],
            sq1: StudioPsgSquare::new(),
            sq2: StudioPsgSquare::new(),
            wave: PsgWave::new(),
            wave_gain_l: 0.0,
            wave_gain_r: 0.0,
            noise: PsgNoise::new(),
            noise_gain_l: 0.0,
            noise_gain_r: 0.0,
        }
    }

    /// Returns the configured engine revision.
    #[must_use]
    pub const fn revision(&self) -> Revision {
        self.revision
    }

    /// Returns the configured studio output sample rate in Hz.
    #[must_use]
    pub const fn output_rate_hz(&self) -> u32 {
        self.output_rate_hz
    }

    /// Returns the number of active music PCM channels for the configured revision (2 or 4).
    #[must_use]
    pub const fn active_music_pcm_channels(&self) -> usize {
        self.revision.music_pcm_channels()
    }

    /// Sets equal-power stereo pan (`-1.0` = Left, `0.0` = Center, `+1.0` = Right) for a music PCM channel.
    ///
    /// Non-finite (`NaN`/`Inf`) inputs are sanitized to `0.0` (center).
    pub fn set_music_pan(&mut self, channel: usize, pan: f32) {
        if let Some(v) = self.music_voices.get_mut(channel) {
            v.set_pan(pan);
        }
    }

    /// Sets linear gain (`0.0..=4.0`) for a music PCM channel (`NaN`/`Inf` sanitized to `0.0`).
    pub fn set_music_gain(&mut self, channel: usize, gain: f32) {
        if let Some(v) = self.music_voices.get_mut(channel) {
            v.set_gain(gain);
        }
    }

    /// Sets equal-power stereo pan (`-1.0..=1.0`) for an SFX PCM channel (`0..2`).
    pub fn set_sfx_pan(&mut self, channel: usize, pan: f32) {
        if let Some(v) = self.sfx_voices.get_mut(channel) {
            v.set_pan(pan);
        }
    }

    /// Sets linear gain (`0.0..=4.0`) for an SFX PCM channel (`0..2`).
    pub fn set_sfx_gain(&mut self, channel: usize, gain: f32) {
        if let Some(v) = self.sfx_voices.get_mut(channel) {
            v.set_gain(gain);
        }
    }

    /// Triggers a music PCM sample with 18.14 fixed-point `step_q14` (`0x4000` = 1.0x @ 10,512 Hz).
    pub fn trigger_music_pcm(
        &mut self,
        channel: usize,
        sample_index: u8,
        sample_len: usize,
        step_q14: u32,
        loop_start: Option<usize>,
    ) {
        if channel < self.active_music_pcm_channels() {
            let ratio = (f64::from(MUSIC_SAMPLE_RATE_HZ) / f64::from(self.output_rate_hz))
                * (f64::from(step_q14) / f64::from(PCM_STEP_UNITY));
            if let Some(v) = self.music_voices.get_mut(channel) {
                v.trigger(sample_index, sample_len, ratio, loop_start);
            }
        }
    }

    /// Stops a music PCM channel (`0..4`).
    pub fn stop_music_pcm(&mut self, channel: usize) {
        if let Some(v) = self.music_voices.get_mut(channel) {
            v.active = false;
        }
    }

    /// Triggers an SFX PCM sample (`channel` in `0..2`) resampled from `10,261 Hz` to `output_rate_hz`.
    pub fn trigger_sfx_pcm(
        &mut self,
        channel: usize,
        sample_index: u8,
        sample_len: usize,
        looped: bool,
    ) {
        let ratio = f64::from(SFX_SAMPLE_RATE_HZ) / f64::from(self.output_rate_hz);
        let loop_start = if looped { Some(0) } else { None };
        if let Some(v) = self.sfx_voices.get_mut(channel) {
            v.trigger(sample_index, sample_len, ratio, loop_start);
        }
    }

    /// Stops an SFX PCM channel (`0..2`).
    pub fn stop_sfx_pcm(&mut self, channel: usize) {
        if let Some(v) = self.sfx_voices.get_mut(channel) {
            v.active = false;
        }
    }

    /// Triggers PolyBLEP anti-aliased PSG Square 1 (`channel == 0`) or Square 2 (`channel == 1`).
    pub fn trigger_psg_square(
        &mut self,
        channel: usize,
        freq_hz: u32,
        duty: u8,
        volume: u8,
        pan: f32,
    ) {
        match channel {
            0 => self
                .sq1
                .trigger(freq_hz, duty, volume, pan, self.output_rate_hz),
            1 => self
                .sq2
                .trigger(freq_hz, duty, volume, pan, self.output_rate_hz),
            _ => {}
        }
    }

    /// Triggers DMG PSG Wave (Channel 2) with equal-power stereo panning.
    pub fn trigger_psg_wave(
        &mut self,
        freq_hz: u32,
        wave_ram: [u8; 16],
        volume_shift: u8,
        pan: f32,
    ) {
        let (gl, gr) = equal_power_gains(pan);
        self.wave_gain_l = gl * (1.0 / 64.0);
        self.wave_gain_r = gr * (1.0 / 64.0);
        self.wave
            .trigger(freq_hz, wave_ram, volume_shift, 0, self.output_rate_hz);
    }

    /// Triggers DMG PSG Noise (Channel 3) with equal-power stereo panning.
    pub fn trigger_psg_noise(&mut self, freq_hz: u32, width_7bit: bool, volume: u8, pan: f32) {
        let (gl, gr) = equal_power_gains(pan);
        self.noise_gain_l = gl * (1.0 / 64.0);
        self.noise_gain_r = gr * (1.0 / 64.0);
        self.noise
            .trigger(freq_hz, width_7bit, volume, 0, self.output_rate_hz);
    }

    /// Stops a PSG channel (`0..4`).
    pub fn stop_psg(&mut self, channel: usize) {
        match channel {
            0 => self.sq1.active = false,
            1 => self.sq2.active = false,
            2 => self.wave.active = false,
            3 => self.noise.active = false,
            _ => {}
        }
    }

    /// Resets all voices and PSG oscillators to silence.
    pub fn reset(&mut self) {
        for v in &mut self.music_voices {
            v.active = false;
            v.phase = 0.0;
        }
        for v in &mut self.sfx_voices {
            v.active = false;
            v.phase = 0.0;
        }
        self.sq1 = StudioPsgSquare::new();
        self.sq2 = StudioPsgSquare::new();
        self.wave = PsgWave::new();
        self.noise = PsgNoise::new();
    }

    /// Renders interleaved stereo `f32` frames (`[L, R, L, R, ...]`) clamped to `[-1.0, 1.0]`.
    ///
    /// Guarantees every output sample is finite (never `NaN` or `±Inf`).
    /// Returns the number of stereo frames written (`out.len() / 2`).
    pub fn render_interleaved_f32(
        &mut self,
        music_samples: &[&[u8]],
        sfx_samples: &[&[u8]],
        out: &mut [f32],
    ) -> usize {
        let frames = out.len() / 2;
        let ch_limit = self.active_music_pcm_channels();
        let music_scale = 0.5f32;
        let sfx_scale = 0.5f32;

        for pair in out[..frames * 2].chunks_exact_mut(2) {
            let mut l = 0.0f32;
            let mut r = 0.0f32;

            for v in &mut self.music_voices[..ch_limit] {
                if v.active {
                    if let Some(pcm) = music_samples.get(v.sample_index as usize) {
                        let (vl, vr) = v.step_linear(pcm);
                        l += vl * music_scale;
                        r += vr * music_scale;
                    } else {
                        v.active = false;
                    }
                }
            }

            for v in &mut self.sfx_voices {
                if v.active {
                    if let Some(pcm) = sfx_samples.get(v.sample_index as usize) {
                        let (vl, vr) = v.step_linear(pcm);
                        l += vl * sfx_scale;
                        r += vr * sfx_scale;
                    } else {
                        v.active = false;
                    }
                }
            }

            let (s1l, s1r) = self.sq1.step();
            let (s2l, s2r) = self.sq2.step();
            l += s1l + s2l;
            r += s1r + s2r;

            let (wl, _) = self.wave.step();
            if wl != 0 {
                let wf = wl as f32;
                l += wf * self.wave_gain_l;
                r += wf * self.wave_gain_r;
            }
            let (nl, _) = self.noise.step();
            if nl != 0 {
                let nf = nl as f32;
                l += nf * self.noise_gain_l;
                r += nf * self.noise_gain_r;
            }

            pair[0] = if l.is_finite() {
                l.clamp(-1.0, 1.0)
            } else {
                0.0
            };
            pair[1] = if r.is_finite() {
                r.clamp(-1.0, 1.0)
            } else {
                0.0
            };
        }

        frames
    }
}
