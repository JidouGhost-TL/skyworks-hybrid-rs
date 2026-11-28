//! Unit tests for `skyworks-hybrid` (compatible with both default `std` and `--no-default-features`).

use skyworks_hybrid::{
    detect, detect_details, parse, AccuracySynth, Error, MusicPcmVoice, PatternEvent, PatternIter,
    Revision, SkyworksHybridVersion, SongEntry, StudioSynth, TrackCmd, TrackIter, FRAME_SAMPLES,
    GBA_ROM_BASE, MAX_CHANNELS, MUSIC_PCM_CHANNELS, PCM_STEP_UNITY,
};

fn put_u32(buf: &mut [u8], off: usize, val: u32) {
    buf[off..off + 4].copy_from_slice(&val.to_le_bytes());
}

/// Constructs a synthetic minimal ROM image containing all Skyworks Hybrid tables.
fn build_synthetic_rom(rev: Revision) -> [u8; 4096] {
    let mut rom = [0u8; 4096];

    // 1. VBlank DMA/Timer literal pool at 0x100
    put_u32(&mut rom, 0x100, 0x0400_0100); // TM0CNT_L
    put_u32(&mut rom, 0x104, 0x0400_00C4); // DMA1CNT
    put_u32(&mut rom, 0x108, 0x0400_00C0); // DMA1DAD
    put_u32(&mut rom, 0x10C, 0x0400_00A0); // FIFO_A
    put_u32(&mut rom, 0x110, 0x0300_15E0); // IWRAM buf A
    put_u32(&mut rom, 0x114, 0x0080_F9C4); // TM0CNT (~10,512 Hz)
    put_u32(&mut rom, 0x118, 0xBE40_0000); // DMA1CNT/DMA2CNT
    put_u32(&mut rom, 0x11C, 0x0400_00CC); // DMA2DAD
    put_u32(&mut rom, 0x120, 0x0400_00A4); // FIFO_B
    put_u32(&mut rom, 0x124, 0x0300_17D0); // IWRAM buf B
    put_u32(&mut rom, 0x128, 0x0080_F99D); // TM1CNT (~10,261 Hz)

    // 2. 96-entry PCM 18.14 pitch table at 0x200 (indices 24..32 at 0x260)
    let slice: [u32; 8] = [
        0xFD64, 0xEF3E, 0xE1C8, 0xD51B, 0xC932, 0xBDD2, 0xB327, 0xA902,
    ];
    for (i, &v) in slice.iter().enumerate() {
        put_u32(&mut rom, 0x200 + (24 + i) * 4, v);
    }

    // 3. Literal pool referencing PCM pitch table (0x400) + Music PCM table (0x404)
    put_u32(&mut rom, 0x400, GBA_ROM_BASE + 0x200);
    put_u32(&mut rom, 0x404, GBA_ROM_BASE + 0x700); // MUSIC_PCM_TABLE @ 0x700

    // 4. Literal pool for SFX PCM table & SOUNDCNT_H
    if rev == Revision::Rev2 {
        put_u32(&mut rom, 0x480, GBA_ROM_BASE + 0x6C0); // SFX_PCM_TABLE @ 0x6C0 (-20 from 0x494)
        put_u32(&mut rom, 0x494, 0x0400_0082); // SOUNDCNT_H
    } else {
        put_u32(&mut rom, 0x454, GBA_ROM_BASE + 0x6C0); // SFX_PCM_TABLE @ 0x6C0 (-64 from 0x494)
        put_u32(&mut rom, 0x494, 0x0400_0082); // SOUNDCNT_H
    }

    // 5. Literal pool for PSG inst table (0x4A0) + PSG pitch hi (0x4A4)
    put_u32(&mut rom, 0x4A0, GBA_ROM_BASE + 0xA00); // PSG inst pointer table
    put_u32(&mut rom, 0x4A4, GBA_ROM_BASE + 0x800 + 0x61); // PSG pitch hi

    // 6. SFX PCM table at 0x6C0 (2 slots: 1 valid + 1 empty, up to 0x700)
    put_u32(&mut rom, 0x6C0, GBA_ROM_BASE + 0xC00); // PCM data @ 0xC00
    put_u32(&mut rom, 0x6C4, 2); // 2 frames = 352 bytes
    put_u32(&mut rom, 0x6C8, 0); // one-shot
    put_u32(&mut rom, 0x6CC, 0x80);

    // 7. Music PCM table at 0x700 (2 samples: 1 one-shot, 1 looped)
    put_u32(&mut rom, 0x700, GBA_ROM_BASE + 0xE00);
    put_u32(&mut rom, 0x704, 128);
    put_u32(&mut rom, 0x708, 1); // one-shot
    put_u32(&mut rom, 0x70C, 0);

    put_u32(&mut rom, 0x710, GBA_ROM_BASE + 0xE80);
    put_u32(&mut rom, 0x714, 128);
    put_u32(&mut rom, 0x718, 0); // loop from 0
    put_u32(&mut rom, 0x71C, 0);

    // Non-zero PCM bytes for samples
    for i in 0..(2 * FRAME_SAMPLES) {
        rom[0xC00 + i] = ((i % 64) as i8).wrapping_sub(32) as u8;
    }
    for i in 0..256 {
        rom[0xE00 + i] = ((i % 128) as i8).wrapping_sub(64) as u8;
    }

    // 8. PSG pitch table at 0x800 (192 bytes + 4 bytes alignment -> song table at 0x8C4)
    let psg_prefix: [u8; 16] = [
        0x9D, 0x07, 0x6B, 0xCA, 0x23, 0x78, 0xC7, 0x12,
        0x59, 0x9C, 0xDB, 0x17, 0x4F, 0x84, 0xB6, 0xE5,
    ];
    rom[0x800..0x810].copy_from_slice(&psg_prefix);

    // 9. Track order list at 0x980, Pattern at 0x9B0, Duration table at 0x9E0
    put_u32(&mut rom, 0x980, 0x67);
    put_u32(&mut rom, 0x984, 0xFF);
    put_u32(&mut rom, 0x988, 0x64);
    put_u32(&mut rom, 0x98C, GBA_ROM_BASE + 0x9B0);
    put_u32(&mut rom, 0x990, 0);
    put_u32(&mut rom, 0x994, 2);
    put_u32(&mut rom, 0x998, 0x61); // End

    // Pattern at 0x9B0: NoteOn(48, 0, 1), Rest(0, 2), EndOfPattern(0x65)
    rom[0x9B0] = 48;
    rom[0x9B1] = 0;
    rom[0x9B2] = 1;
    rom[0x9B3] = 0x60;
    rom[0x9B4] = 0;
    rom[0x9B5] = 2;
    rom[0x9B6] = 0x65;

    // Duration table at 0x9E0 (small tick counts < 0x60)
    put_u32(&mut rom, 0x9E0, 6);
    put_u32(&mut rom, 0x9E4, 12);
    put_u32(&mut rom, 0x9E8, 24);

    // 10. Song table at 0x8C4 (1 song)
    let ch = rev.channel_count();
    for c in 0..ch {
        put_u32(&mut rom, 0x8C4 + c * 4, GBA_ROM_BASE + 0x980);
    }
    put_u32(&mut rom, 0x8C4 + ch * 4, GBA_ROM_BASE + 0x9E0);

    // 11. PSG instrument pointer table at 0xA00 (1 instrument at 0xA40)
    put_u32(&mut rom, 0xA00, GBA_ROM_BASE + 0xA40);
    put_u32(&mut rom, 0xA40, 0x0000_0001); // control
    put_u32(&mut rom, 0xA44, 0x0000_0080); // reg_lo
    put_u32(&mut rom, 0xA48, 0x0000_00F0); // reg_hi

    rom
}

#[test]
fn rejects_empty_and_non_matching_buffers() {
    assert!(!detect(&[]));
    assert!(!detect(&[0u8; 512]));
    assert_eq!(parse(&[]).unwrap_err(), Error::RomTooShort);
    assert_eq!(parse(&[0u8; 512]).unwrap_err(), Error::NotDetected);
    assert_eq!(SkyworksHybridVersion::detect_from_bytes(&[0u8; 512]), None);
}

#[test]
fn error_implements_core_error_and_display() {
    let err = Error::InvalidSampleRate(0);
    let dyn_err: &dyn core::error::Error = &err;
    let _ = dyn_err;
}

#[test]
fn detects_and_parses_rev2_synthetic_rom() {
    let rom = build_synthetic_rom(Revision::Rev2);
    assert!(detect(&rom));
    assert_eq!(
        SkyworksHybridVersion::detect_from_bytes(&rom),
        Some(Revision::Rev2)
    );
    let det = detect_details(&rom).expect("should detect Rev2");
    assert_eq!(det.revision, Revision::Rev2);
    assert_eq!(det.dma_pool_offset, 0x100);
    assert_eq!(det.pcm_pitch_table_offset, 0x200);
    assert_eq!(det.song_table_offset, 0x8C4);
    assert_eq!(det.music_pcm_table_offset, 0x700);
    assert_eq!(det.sfx_pcm_table_offset, Some(0x6C0));
    assert_eq!(det.psg_inst_table_offset, Some(0xA00));

    let audio = parse(&rom).expect("should parse Rev2");
    assert_eq!(audio.revision(), Revision::Rev2);
    assert_eq!(audio.music_sample_count(), 2);
    assert_eq!(audio.sfx_valid_count(), 1);
    assert_eq!(audio.song_count(), 1);
    assert_eq!(audio.psg_instrument_count(), 1);

    let m0 = audio.music_sample(0).expect("music sample 0");
    assert!(!m0.is_looped);
    assert_eq!(m0.pcm.len(), 128);
    let m1 = audio.music_sample(1).expect("music sample 1");
    assert!(m1.is_looped);
    assert_eq!(m1.loop_start, 0);
    assert_eq!(m1.loop_end, 128);

    let s0 = audio.sfx_sample(0).expect("sfx sample 0");
    assert_eq!(s0.frame_count, 2);
    assert_eq!(s0.pcm.len(), 2 * FRAME_SAMPLES);

    let song = audio.song(0).expect("song 0");
    assert_eq!(song.channel_count, 8);
    let track = audio.track_bytes(&song, 0).expect("track 0");
    let mut titer = TrackIter::new(track);
    assert_eq!(titer.next(), Some(TrackCmd::SetStereoPan(0xFF)));
    let pat_va = match titer.next() {
        Some(TrackCmd::PlayPattern {
            pattern_va,
            transpose: 0,
            repeat: 2,
        }) => pattern_va,
        other => panic!("unexpected cmd: {other:?}"),
    };
    assert_eq!(titer.next(), Some(TrackCmd::End));
    assert_eq!(titer.next(), None);
    assert_eq!(titer.next(), None); // FusedIterator

    let pat = audio.pattern_bytes_by_va(pat_va).expect("pattern bytes");
    let mut piter = PatternIter::new(pat);
    assert_eq!(
        piter.next(),
        Some(PatternEvent::NoteOn {
            note: 48,
            instrument: 0,
            duration_idx: 1
        })
    );
    assert_eq!(
        piter.next(),
        Some(PatternEvent::Rest {
            instrument: 0,
            duration_idx: 2
        })
    );
    assert_eq!(piter.next(), Some(PatternEvent::EndOfPattern));
    assert_eq!(piter.next(), None);
    assert_eq!(piter.next(), None); // FusedIterator
}

#[test]
fn crafted_song_entry_does_not_panic_in_track_bytes() {
    let rom = build_synthetic_rom(Revision::Rev2);
    let audio = parse(&rom).expect("should parse");
    let crafted = SongEntry {
        index: 0,
        channel_count: 255,
        track_offsets: [0; MAX_CHANNELS],
        duration_table_offset: 0,
    };
    assert!(audio.track_bytes(&crafted, MAX_CHANNELS).is_none());
    assert!(audio.track_bytes(&crafted, 200).is_none());
}

#[test]
fn pattern_iter_rejects_out_of_range_notes_and_is_fused() {
    let bad = [0x61u8, 0, 0, 48, 0, 1, 0x65];
    let mut it = PatternIter::new(&bad);
    assert_eq!(it.next(), None);
    assert_eq!(it.next(), None);
}

#[test]
fn detects_and_parses_rev1_synthetic_rom() {
    let rom = build_synthetic_rom(Revision::Rev1);
    let audio = parse(&rom).expect("should parse Rev1");
    assert_eq!(audio.revision(), Revision::Rev1);
    assert_eq!(audio.song_count(), 1);
    assert_eq!(audio.song(0).expect("song 0").channel_count, 6);
    assert_eq!(audio.music_sample_count(), 2);
    assert_eq!(audio.sfx_valid_count(), 1);
}

#[test]
fn accuracy_synth_renders_dual_fifo_and_psg() {
    let music_pcm: [u8; 16] = [
        0, 32, 64, 96, 120, 96, 64, 32, 0, (-32i8) as u8, (-64i8) as u8, (-96i8) as u8,
        (-120i8) as u8, (-96i8) as u8, (-64i8) as u8, (-32i8) as u8,
    ];
    let sfx_pcm: [u8; 8] = [40, 20, 0, (-20i8) as u8, (-40i8) as u8, (-20i8) as u8, 0, 20];
    let music_bank: [&[u8]; 1] = [&music_pcm];
    let sfx_bank: [&[u8]; 1] = [&sfx_pcm];

    let mut synth = AccuracySynth::new(Revision::Rev2);
    let mut out = [0i16; 128];

    // Silence when nothing is triggered
    assert_eq!(synth.render_interleaved_i16(&music_bank, &sfx_bank, &mut out), 64);
    assert!(out.iter().all(|&s| s == 0));

    // Trigger looped music PCM, SFX PCM, and all 4 PSG channels
    synth.trigger_music_pcm(0, 0, music_pcm.len(), PCM_STEP_UNITY, Some(0));
    synth.trigger_sfx_pcm(0, 0, sfx_pcm.len(), true);
    synth.trigger_psg_square(0, 440, 2, 10, -80);
    synth.trigger_psg_square(1, 660, 1, 8, 80);
    synth.trigger_psg_wave(220, [0x3C; 16], 1, 0);
    synth.trigger_psg_noise(4000, true, 6, 0);

    let frames = synth.render_interleaved_i16(&music_bank, &sfx_bank, &mut out);
    assert_eq!(frames, 64);
    assert!(out.iter().any(|&s| s != 0));

    // Direct 8-bit FIFO_A clamping check
    let loud = [120u8; 8];
    let loud_bank: [&[u8]; 1] = [&loud];
    let mut voices = [MusicPcmVoice::inactive(); MUSIC_PCM_CHANNELS];
    for v in &mut voices {
        v.trigger(0, loud.len(), PCM_STEP_UNITY, Some(0));
    }
    let mut fifo = [0i8; 8];
    AccuracySynth::mix_music_fifo_i8(&mut voices, &loud_bank, MUSIC_PCM_CHANNELS, &mut fifo);
    assert!(fifo.iter().all(|&s| s == 127));
}

#[test]
fn studio_synth_renders_finite_stereo_and_sanitizes_nan() {
    let music_pcm: [u8; 16] = [
        0, 32, 64, 96, 120, 96, 64, 32, 0, (-32i8) as u8, (-64i8) as u8, (-96i8) as u8,
        (-120i8) as u8, (-96i8) as u8, (-64i8) as u8, (-32i8) as u8,
    ];
    let sfx_pcm: [u8; 8] = [40, 20, 0, (-20i8) as u8, (-40i8) as u8, (-20i8) as u8, 0, 20];
    let music_bank: [&[u8]; 1] = [&music_pcm];
    let sfx_bank: [&[u8]; 1] = [&sfx_pcm];

    let mut studio = StudioSynth::new(Revision::Rev2);
    studio.set_music_pan(0, f32::NAN);
    studio.set_music_gain(0, f32::INFINITY);
    studio.set_music_gain(0, 1.0);
    studio.set_music_pan(0, -1.0); // hard left
    studio.trigger_music_pcm(0, 0, music_pcm.len(), PCM_STEP_UNITY, Some(0));

    let mut out = [0.0f32; 128];
    let frames = studio.render_interleaved_f32(&music_bank, &sfx_bank, &mut out);
    assert_eq!(frames, 64);
    assert!(out.iter().all(|s| s.is_finite() && *s >= -1.0 && *s <= 1.0));
    // Hard-left pan: left channel active, right channel silent
    assert!(out.chunks_exact(2).any(|p| p[0].abs() > 0.01));
    assert!(out.chunks_exact(2).all(|p| p[1].abs() < 1e-6));

    // Also test PSG PolyBLEP squares + wave + noise + SFX
    studio.trigger_sfx_pcm(0, 0, sfx_pcm.len(), true);
    studio.trigger_psg_square(0, 440, 2, 12, f32::NAN);
    studio.trigger_psg_wave(220, [0x3C; 16], 1, 0.5);
    studio.trigger_psg_noise(4000, false, 8, -0.5);
    studio.render_interleaved_f32(&music_bank, &sfx_bank, &mut out);
    assert!(out.iter().all(|s| s.is_finite() && *s >= -1.0 && *s <= 1.0));
}

#[cfg(feature = "alloc")]
#[test]
fn exports_valid_wav16_and_sf2_204() {
    let rom = build_synthetic_rom(Revision::Rev2);
    let audio = parse(&rom).expect("should parse");

    let m0 = audio.music_sample(0).expect("m0");
    let wav = skyworks_hybrid::export_music_sample_wav(&m0).expect("music wav");
    assert_eq!(&wav[0..4], b"RIFF");
    assert_eq!(&wav[8..12], b"WAVE");
    assert_eq!(wav.len(), 44 + m0.pcm.len() * 2);

    // Invalid sample rates rejected
    assert_eq!(
        skyworks_hybrid::export_wav(&[0u8; 8], 0),
        Err(Error::InvalidSampleRate(0))
    );
    assert_eq!(
        skyworks_hybrid::export_wav(&[0u8; 8], 200_000),
        Err(Error::InvalidSampleRate(200_000))
    );

    let s0 = audio.sfx_sample(0).expect("s0");
    let sfx_wav = skyworks_hybrid::export_sfx_sample_wav(&s0).expect("sfx wav");
    assert_eq!(&sfx_wav[0..4], b"RIFF");
    assert_eq!(sfx_wav.len(), 44 + s0.pcm.len() * 2);

    let sf2 = skyworks_hybrid::build_sf2(&audio, "TESTBANK").expect("sf2");
    assert_eq!(&sf2[0..4], b"RIFF");
    assert_eq!(&sf2[8..12], b"sfbk");
    // Verify SoundFont 2.04 ifil chunk bytes: "ifil", size=4, major=2, minor=4
    let ifil_sig = [b'i', b'f', b'i', b'l', 4, 0, 0, 0, 2, 0, 4, 0];
    assert!(sf2.windows(ifil_sig.len()).any(|w| w == ifil_sig));

    // Verify SF2 deduplicates identical (offset, byte_len) music samples and avoids Bank 1 collision
    // when >128 music samples are present.
    let mut big_rom = vec![0u8; 32 * 1024];
    let base = build_synthetic_rom(Revision::Rev2);
    big_rom[..base.len()].copy_from_slice(&base);
    // Relocate Music PCM table to 0x2000 (clearing old 0x700..0x720 entries) with 130 entries
    // all aliasing the same 128-byte PCM at 0xE00.
    big_rom[0x700..0x720].fill(0);
    put_u32(&mut big_rom, 0x404, GBA_ROM_BASE + 0x2000);
    for i in 0..130usize {
        let entry = 0x2000 + i * 16;
        put_u32(&mut big_rom, entry, GBA_ROM_BASE + 0xE00);
        put_u32(&mut big_rom, entry + 4, 128);
        put_u32(&mut big_rom, entry + 8, 1); // one-shot
        put_u32(&mut big_rom, entry + 12, 0);
    }
    let big_audio = parse(&big_rom).expect("should parse 130-sample ROM");
    assert_eq!(big_audio.music_sample_count(), 130);
    assert_eq!(big_audio.sfx_valid_count(), 1);
    let big_sf2 = skyworks_hybrid::build_sf2(&big_audio, "BIGBANK").expect("big sf2");
    // All 130 music samples share 1 unique 128-byte PCM slice + 1 SFX slice (352 bytes):
    // smpl payload should be tiny (~(128+46+352+46)*2 = 1144 bytes), not 130*128*2!
    assert!(big_sf2.len() < 32_000, "expected deduped sf2, got {} bytes", big_sf2.len());
    // Find phdr chunk and verify no duplicate (bank, preset) pairs across all 131 presets.
    let phdr_pos = big_sf2
        .windows(4)
        .position(|w| w == b"phdr")
        .expect("phdr chunk");
    let phdr_body = &big_sf2[phdr_pos + 8..];
    let mut seen_bank_preset = Vec::new();
    for i in 0..131usize {
        let rec = &phdr_body[i * 38..(i + 1) * 38];
        let preset = u16::from_le_bytes([rec[20], rec[21]]);
        let bank = u16::from_le_bytes([rec[22], rec[23]]);
        assert!(
            !seen_bank_preset.contains(&(bank, preset)),
            "collision at (bank={bank}, preset={preset})"
        );
        seen_bank_preset.push((bank, preset));
    }
    // Last entry is SFX slot 0, which must be in Bank 2 (since music uses Banks 0 and 1).
    assert_eq!(seen_bank_preset[130], (2, 0));
}
