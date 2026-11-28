# skyworks-hybrid

**Zero-dependency, `#![no_std]`, `#![forbid(unsafe_code)]` parser, sequence decoder, dual software synthesizers, WAV16 exporter, and SoundFont 2.04 (`.sf2`) builder for the Destination / Skyworks 10.5 kHz Hybrid PSG+PCM GBA audio engine.**

[![License](https://img.shields.io/badge/license-MIT%2FApache--2.0-blue.svg)](#license)
[![no_std](https://img.shields.io/badge/no__std-compatible-success.svg)](#features)
[![MSRV](https://img.shields.io/badge/MSRV-1.81%2B-informational.svg)](#features)

> **Looking for a ready-to-use CLI?** You can scan GBA ROMs, extract WAV samples, and compile SoundFont 2.04 (`.sf2`) banks directly from the command line using our **[gbakit](https://github.com/JidouGhost-TL/gbakit)** toolkit (`gbakit audio scan`, `gbakit audio export`, `gbakit audio soundfont`).

---

## Architecture

The Destination / Skyworks Hybrid PSG+PCM engine combines all four Game Boy Advance DMG PSG channels with two independent double-buffered DirectSound FIFO streams:

- **DirectSound A (`FIFO_A`, `10,512 Hz`)**: Software-mixed music PCM channels (`2` in `Revision::Rev1`, `4` in `Revision::Rev2`) using 18.14 fixed-point pitch stepping (`0x4000` = 1.0x), `176` (`0xB0`) signed 8-bit samples per VBlank frame (`TM0CNT = 0x0080F9C4`, `DMA1CNT = 0xBE400000`).
- **DirectSound B (`FIFO_B`, `10,261 Hz`)**: 2-channel 1:1 SFX PCM mixer (`176` signed 8-bit samples per VBlank frame, `TM1CNT = 0x0080F99D`, `DMA2CNT = 0xBE400000`).
- **4 DMG PSG Channels**: Hardware GBA PSG (`SOUND1CNT`–`SOUND4CNT`, `SOUNDCNT_L`) driven by 36-byte instrument descriptors with optional volume, pitch, and arpeggio envelopes.
- **Two Revisions**:
  - `Revision::Rev1`: 6 music channels (4 PSG + 2 PCM), 28-byte song table entries.
  - `Revision::Rev2`: 8 music channels (4 PSG + 4 PCM), 36-byte song table entries.

---

## Features

- **Zero External Dependencies**: Pure Rust, `#![no_std]` compatible (optional `alloc` / `std` features), `#![forbid(unsafe_code)]`, MSRV `1.81+`.
- **Zero-String Binary Detection & Hardened Parsing**: `chunks_exact(4)` single-`u32` literal-pool and pitch-table scanning, `SkyworksHybridVersion::detect_from_bytes`, checked offset arithmetic, and allocation-bomb caps (`MAX_SAMPLE_BYTES`, `MAX_TOTAL_PCM_BYTES`).
- **Zero-Allocation Sequence Decoders**: `FusedIterator` decoders for 32-bit track order lists (`TrackIter`) and 3-byte pattern streams (`PatternIter`).
- **Dual Synthesis Pipelines** (100% `#![no_std]`, zero heap allocation):
  - **`AccuracySynth`**: Hardware-accurate Dual-FIFO (`FIFO_A` 10,512 Hz 18.14 fixed-point music PCM + `FIFO_B` 10,261 Hz 1:1 SFX PCM) + 4 DMG PSG channel mixer with GBA signed 8-bit FIFO clamping, outputting interleaved stereo `i16` frames.
  - **`StudioSynth`**: 48,000 Hz `f32` studio-quality stereo renderer with fractional linear interpolation for music & SFX PCM, PolyBLEP anti-aliased PSG square oscillators, equal-power stereo panning, NaN/Inf input sanitization, and guaranteed finite output clamped to `[-1.0, 1.0]`.
- **Single-Allocation WAV16 & SF2 2.04 Export**: Streams signed 8-bit PCM directly to 16-bit RIFF WAV or SoundFont 2.04 (`.sf2`) with `(offset, byte_len)` ROM deduplication, collision-free bank assignment, and zero intermediate PCM copies.

---

## Quickstart

```rust
use skyworks_hybrid::{AccuracySynth, Revision, StudioSynth, PCM_STEP_UNITY};

let music_pcm: [u8; 8] = [0, 32, 64, 96, 64, 32, 0, (-32i8) as u8];
let sfx_pcm: [u8; 8] = [48, 24, 0, (-24i8) as u8, (-48i8) as u8, (-24i8) as u8, 0, 24];
let music_bank: [&[u8]; 1] = [&music_pcm];
let sfx_bank: [&[u8]; 1] = [&sfx_pcm];

// Hardware-accurate Dual-FIFO (FIFO_A 10,512 Hz + FIFO_B 10,261 Hz) + 4 DMG PSG mixer
let mut acc = AccuracySynth::new(Revision::Rev2);
acc.trigger_music_pcm(0, 0, music_pcm.len(), PCM_STEP_UNITY, Some(0));
acc.trigger_sfx_pcm(0, 0, sfx_pcm.len(), false);
acc.trigger_psg_square(0, 440, 2, 10, 0);
let mut out_i16 = [0i16; 64];
let frames = acc.render_interleaved_i16(&music_bank, &sfx_bank, &mut out_i16);
assert_eq!(frames, 32);
assert!(out_i16.iter().any(|&s| s != 0));

// 48 kHz f32 studio renderer with linear interpolation, PolyBLEP squares, and equal-power pan
let mut studio = StudioSynth::new(Revision::Rev2);
studio.set_music_pan(0, -0.5);
studio.trigger_music_pcm(0, 0, music_pcm.len(), PCM_STEP_UNITY, Some(0));
studio.trigger_psg_square(0, 440, 2, 10, 0.5);
let mut out_f32 = [0.0f32; 64];
studio.render_interleaved_f32(&music_bank, &sfx_bank, &mut out_f32);
assert!(out_f32.iter().all(|s| s.is_finite()));
```

---

## Benchmarks

```sh
cargo bench --bench bench_audio
```

| Benchmark | Latency | Throughput |
|---|---:|---:|
| `detect` (256 KiB ROM) | 8.36 µs/iter | ~31.37 GB/s |
| `parse` (256 KiB ROM, 16 music + 4 SFX) | 44.4 µs/iter | ~5.90 GB/s |
| `export_wav` (4 KiB PCM8 → WAV) | 118.1 ns/iter | ~34.67 GSamples/s |
| `build_sf2` (20 samples, ~75 KiB PCM8) | 3.35 µs/iter | ~22.91 GSamples/s |
| `AccuracySynth::mix_music_fifo_i8` (4 ch, 1,024f) | 798.5 ns/iter | ~1.28 GFrames/s |
| `AccuracySynth::render_interleaved_i16` (7 ch, 1,024f) | 5.58 µs/iter | ~183.4 MFrames/s |
| `StudioSynth::render_interleaved_f32` (48 kHz, 7 ch, 1,024f) | 17.31 µs/iter | ~59.2 MFrames/s |

---

## Community & Support

Come discuss the wonders of GBA reverse engineering, modding, and audio preservation — also the best way to report issues or bugs, or ask for help on your own project: https://discord.gg/khwxFSVNrS

---

## License

Licensed under either of:

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))
