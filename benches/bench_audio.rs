use std::hint::black_box;
use std::time::Instant;

use skyworks_hybrid::{
    build_sf2, detect, export_wav, parse, AccuracySynth, MusicPcmVoice, Revision, StudioSynth,
    FRAME_SAMPLES, GBA_ROM_BASE, MUSIC_PCM_CHANNELS, MUSIC_SAMPLE_RATE_HZ, PCM_STEP_UNITY,
};

fn put_u32(buf: &mut [u8], off: usize, v: u32) {
    buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
}

fn build_bench_rom() -> Vec<u8> {
    let mut rom = vec![0u8; 256 * 1024];

    // 1. VBlank DMA/Timer literal pool at 0x10_000
    let pool = 0x10_000usize;
    put_u32(&mut rom, pool, 0x0400_0100);
    put_u32(&mut rom, pool + 4, 0x0400_00C4);
    put_u32(&mut rom, pool + 8, 0x0400_00C0);
    put_u32(&mut rom, pool + 12, 0x0400_00A0);
    put_u32(&mut rom, pool + 0x14, 0x0080_F9C4);
    put_u32(&mut rom, pool + 0x18, 0xBE40_0000);
    put_u32(&mut rom, pool + 0x28, 0x0080_F99D);

    // 2. 96-entry 18.14 PCM pitch table at 0x10_200
    let slice: [u32; 8] = [
        0xFD64, 0xEF3E, 0xE1C8, 0xD51B, 0xC932, 0xBDD2, 0xB327, 0xA902,
    ];
    for (i, &v) in slice.iter().enumerate() {
        put_u32(&mut rom, 0x10_200 + (24 + i) * 4, v);
    }

    // 3. Literal pool referencing PCM pitch table + Music PCM table (0x11_000)
    put_u32(&mut rom, 0x10_400, GBA_ROM_BASE + 0x10_200);
    put_u32(&mut rom, 0x10_404, GBA_ROM_BASE + 0x11_000);

    // 4. SFX PCM table ref (-20 from SOUNDCNT_H at 0x10_494)
    put_u32(&mut rom, 0x10_480, GBA_ROM_BASE + 0x10_F00);
    put_u32(&mut rom, 0x10_494, 0x0400_0082);

    // 5. SFX PCM table at 0x10_F00 (4 samples * 16 frames = 4 * 2816 bytes)
    let mut sfx_cursor = 0x20_000usize;
    for i in 0..4usize {
        let entry = 0x10_F00 + i * 16;
        put_u32(&mut rom, entry, GBA_ROM_BASE + sfx_cursor as u32);
        put_u32(&mut rom, entry + 4, 16);
        put_u32(&mut rom, entry + 8, 0);
        put_u32(&mut rom, entry + 12, 0x80);
        sfx_cursor += 16 * FRAME_SAMPLES;
    }

    // 6. Music PCM table at 0x11_000 (16 samples * 4 KiB = 64 KiB)
    let mut pcm_cursor = 0x24_000usize;
    for i in 0..16usize {
        let entry = 0x11_000 + i * 16;
        put_u32(&mut rom, entry, GBA_ROM_BASE + pcm_cursor as u32);
        put_u32(&mut rom, entry + 4, 4096);
        put_u32(&mut rom, entry + 8, if i % 2 == 0 { 0 } else { 1 });
        put_u32(&mut rom, entry + 12, 0);
        pcm_cursor += 4096;
    }

    for (i, b) in rom[0x20_000..0x34_000].iter_mut().enumerate() {
        *b = (((i as i32 % 32) - 16) * 4) as i8 as u8;
    }

    // 7. PSG pitch table at 0x12_000 -> song table at 0x12_0C4
    let psg_prefix: [u8; 16] = [
        0x9D, 0x07, 0x6B, 0xCA, 0x23, 0x78, 0xC7, 0x12,
        0x59, 0x9C, 0xDB, 0x17, 0x4F, 0x84, 0xB6, 0xE5,
    ];
    rom[0x12_000..0x12_010].copy_from_slice(&psg_prefix);
    put_u32(&mut rom, 0x12_200, 0x61); // Track End
    put_u32(&mut rom, 0x12_240, 12); // Duration table
    for c in 0..8usize {
        put_u32(&mut rom, 0x12_0C4 + c * 4, GBA_ROM_BASE + 0x12_200);
    }
    put_u32(&mut rom, 0x12_0C4 + 8 * 4, GBA_ROM_BASE + 0x12_240);

    rom
}

fn bench_rate<F: FnMut()>(
    name: &str,
    units_per_iter: usize,
    unit_label: &str,
    iters: usize,
    mut f: F,
) {
    for _ in 0..20 {
        f();
    }
    let start = Instant::now();
    for _ in 0..iters {
        f();
    }
    let elapsed = start.elapsed();
    let ns_per_iter = elapsed.as_nanos() as f64 / iters as f64;
    let throughput = ((iters * units_per_iter) as f64 / elapsed.as_secs_f64()) / 1_000_000.0;
    println!("{name:<54} {ns_per_iter:10.1} ns/iter ({throughput:8.2} M{unit_label}/s)");
}

fn main() {
    println!("=== skyworks-hybrid Performance Benchmarks ===");
    let rom = build_bench_rom();
    let audio = parse(&rom).expect("synthetic bench ROM must parse");
    let first_music = audio.music_sample(0).expect("music sample 0");

    bench_rate("detect (256 KiB ROM)", rom.len(), "B", 10_000, || {
        black_box(detect(black_box(&rom)));
    });

    bench_rate(
        "parse (256 KiB ROM, 16 music + 4 SFX)",
        rom.len(),
        "B",
        10_000,
        || {
            let _ = black_box(parse(black_box(&rom)));
        },
    );

    bench_rate(
        "export_wav (4 KiB PCM8 -> WAV)",
        first_music.pcm.len(),
        "Samples",
        50_000,
        || {
            let _ = black_box(export_wav(
                black_box(first_music.pcm),
                MUSIC_SAMPLE_RATE_HZ,
            ));
        },
    );

    let total_sf2_samples = 16 * 4096 + 4 * 16 * FRAME_SAMPLES;
    bench_rate(
        "build_sf2 (20 samples, ~75 KiB PCM8)",
        total_sf2_samples,
        "Samples",
        5_000,
        || {
            let _ = black_box(build_sf2(black_box(&audio), "BenchBank"));
        },
    );

    let pcm: Vec<u8> = (0i32..4096)
        .map(|i| (((i % 32) - 16) * 4) as i8 as u8)
        .collect();
    let sample_slices: [&[u8]; 1] = [&pcm];

    let mut fifo_out = [0i8; 1024];
    bench_rate(
        "AccuracySynth::mix_music_fifo_i8 (4ch, 1024f)",
        1024,
        "Frames",
        50_000,
        || {
            let mut voices = [MusicPcmVoice::inactive(); MUSIC_PCM_CHANNELS];
            for v in &mut voices {
                v.trigger(0, pcm.len(), PCM_STEP_UNITY, Some(0));
            }
            AccuracySynth::mix_music_fifo_i8(
                &mut voices,
                black_box(&sample_slices),
                MUSIC_PCM_CHANNELS,
                &mut fifo_out,
            );
            black_box(&fifo_out);
        },
    );

    let mut acc = AccuracySynth::new(Revision::Rev2);
    for ch in 0..4 {
        acc.trigger_music_pcm(ch, 0, pcm.len(), PCM_STEP_UNITY, Some(0));
    }
    acc.trigger_sfx_pcm(0, 0, pcm.len(), true);
    acc.trigger_psg_square(0, 440, 2, 10, 0);
    acc.trigger_psg_wave(220, [0x3C; 16], 1, 0);
    let mut acc_out = vec![0i16; 1024 * 2];
    bench_rate(
        "AccuracySynth::render_interleaved_i16 (7ch, 1024f)",
        1024,
        "Frames",
        20_000,
        || {
            black_box(acc.render_interleaved_i16(
                black_box(&sample_slices),
                black_box(&sample_slices),
                &mut acc_out,
            ));
            black_box(&acc_out);
        },
    );

    let mut studio = StudioSynth::new(Revision::Rev2);
    for ch in 0..4 {
        studio.trigger_music_pcm(ch, 0, pcm.len(), PCM_STEP_UNITY, Some(0));
    }
    studio.trigger_sfx_pcm(0, 0, pcm.len(), true);
    studio.trigger_psg_square(0, 440, 2, 10, 0.0);
    studio.trigger_psg_wave(220, [0x3C; 16], 1, 0.0);
    let mut studio_out = vec![0.0f32; 1024 * 2];
    bench_rate(
        "StudioSynth::render_interleaved_f32 (48kHz, 7ch)",
        1024,
        "Frames",
        10_000,
        || {
            black_box(studio.render_interleaved_f32(
                black_box(&sample_slices),
                black_box(&sample_slices),
                &mut studio_out,
            ));
            black_box(&studio_out);
        },
    );
}
