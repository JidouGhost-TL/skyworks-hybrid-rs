//! 16-bit PCM WAV encoder and SoundFont 2.04 (`.sf2`) bank builder (requires `alloc`).

use alloc::vec::Vec;

use crate::error::{Error, Result};
use crate::parse::{
    MusicSample, SfxSample, SkyworksHybrid, MAX_SAMPLE_BYTES, MAX_TOTAL_PCM_BYTES,
};
use crate::{MUSIC_SAMPLE_RATE_HZ, ROOT_KEY, SFX_SAMPLE_RATE_HZ};

const SF2_SAMPLE_PAD: usize = 46;
const SF2_MAX_INAM_BYTES: usize = 255;

#[inline]
fn write_wav_header(out: &mut Vec<u8>, sample_rate: u32, data_bytes: u32) -> Result<()> {
    let riff_size = data_bytes.checked_add(36).ok_or(Error::SizeOverflow)?;
    let byte_rate = sample_rate.checked_mul(2).ok_or(Error::SizeOverflow)?;

    out.extend_from_slice(b"RIFF");
    out.extend_from_slice(&riff_size.to_le_bytes());
    out.extend_from_slice(b"WAVE");

    // fmt chunk (PCM, mono, 16-bit)
    out.extend_from_slice(b"fmt ");
    out.extend_from_slice(&16u32.to_le_bytes());
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&sample_rate.to_le_bytes());
    out.extend_from_slice(&byte_rate.to_le_bytes());
    out.extend_from_slice(&2u16.to_le_bytes());
    out.extend_from_slice(&16u16.to_le_bytes());

    // data chunk
    out.extend_from_slice(b"data");
    out.extend_from_slice(&data_bytes.to_le_bytes());
    Ok(())
}

/// Encodes signed 8-bit PCM bytes as a 16-bit signed mono PCM RIFF WAVE file in a single allocation.
///
/// Validates `1 <= sample_rate <= 192_000` and enforces [`MAX_TOTAL_PCM_BYTES`].
pub fn export_wav(pcm: &[u8], sample_rate: u32) -> Result<Vec<u8>> {
    if sample_rate == 0 || sample_rate > 192_000 {
        return Err(Error::InvalidSampleRate(sample_rate));
    }
    if pcm.len() > MAX_TOTAL_PCM_BYTES {
        return Err(Error::LimitExceeded("wav_pcm8_bytes"));
    }
    let data_bytes_usize = pcm.len().checked_mul(2).ok_or(Error::SizeOverflow)?;
    let data_bytes = u32::try_from(data_bytes_usize).map_err(|_| Error::SizeOverflow)?;
    let total_len = 44usize
        .checked_add(data_bytes_usize)
        .ok_or(Error::SizeOverflow)?;

    let mut out = Vec::with_capacity(total_len);
    write_wav_header(&mut out, sample_rate, data_bytes)?;
    out.resize(total_len, 0);
    for (dst, &b) in out[44..].chunks_exact_mut(2).zip(pcm.iter()) {
        dst[0] = 0;
        dst[1] = b;
    }
    Ok(out)
}

/// Encodes a [`MusicSample`] as a 16-bit mono WAV at the native music rate (`10,512 Hz`).
pub fn export_music_sample_wav(sample: &MusicSample<'_>) -> Result<Vec<u8>> {
    export_wav(sample.pcm, MUSIC_SAMPLE_RATE_HZ)
}

/// Encodes an [`SfxSample`] as a 16-bit mono WAV at the native SFX rate (`10,261 Hz`).
pub fn export_sfx_sample_wav(sample: &SfxSample<'_>) -> Result<Vec<u8>> {
    export_wav(sample.pcm, SFX_SAMPLE_RATE_HZ)
}

#[inline]
fn write_chunk_header(out: &mut Vec<u8>, id: &[u8; 4], body_len: usize) -> Result<()> {
    let size = u32::try_from(body_len).map_err(|_| Error::SizeOverflow)?;
    out.extend_from_slice(id);
    out.extend_from_slice(&size.to_le_bytes());
    Ok(())
}

#[inline]
fn write_list_header(out: &mut Vec<u8>, list_type: &[u8; 4], body_len: usize) -> Result<()> {
    let payload_len = body_len.checked_add(4).ok_or(Error::SizeOverflow)?;
    let size = u32::try_from(payload_len).map_err(|_| Error::SizeOverflow)?;
    out.extend_from_slice(b"LIST");
    out.extend_from_slice(&size.to_le_bytes());
    out.extend_from_slice(list_type);
    Ok(())
}

#[inline]
fn push_gen(out: &mut Vec<u8>, oper: u16, amount: u16) {
    out.extend_from_slice(&oper.to_le_bytes());
    out.extend_from_slice(&amount.to_le_bytes());
}

#[inline]
fn push_fixed20(out: &mut Vec<u8>, s: &[u8]) {
    let mut buf = [0u8; 20];
    let n = s.len().min(19);
    buf[..n].copy_from_slice(&s[..n]);
    out.extend_from_slice(&buf);
}

#[inline]
fn push_name20(out: &mut Vec<u8>, prefix: &[u8], idx: usize) {
    let mut buf = [0u8; 20];
    let p_len = prefix.len().min(4);
    buf[..p_len].copy_from_slice(&prefix[..p_len]);
    let mut tmp = [0u8; 10];
    let mut v = idx;
    let mut d = 0usize;
    if v == 0 {
        tmp[0] = b'0';
        d = 1;
    } else {
        while v > 0 && d < tmp.len() {
            tmp[d] = b'0' + (v % 10) as u8;
            v /= 10;
            d += 1;
        }
    }
    let mut pos = p_len;
    while d > 0 && pos < 19 {
        d -= 1;
        buf[pos] = tmp[d];
        pos += 1;
    }
    out.extend_from_slice(&buf);
}

/// Builds a SoundFont 2.04 (`.sf2`) bank containing all Music PCM samples (starting at Bank 0)
/// and all valid SFX PCM samples (starting at the first unused bank >= 1).
///
/// Deduplicates identical `(offset, byte_len)` ROM slices, enforces [`MAX_SAMPLE_BYTES`] and
/// [`MAX_TOTAL_PCM_BYTES`], clamps `INAM` to 255 bytes, and streams directly into a single
/// pre-sized allocation without intermediate PCM copies.
pub fn build_sf2(audio: &SkyworksHybrid<'_>, bank_name: &str) -> Result<Vec<u8>> {
    struct ShdrEntry {
        prefix: u8,
        local_idx: usize,
        bank_idx: u16,
        prog_idx: u16,
        start: u32,
        end: u32,
        loop_start: u32,
        loop_end: u32,
        sample_rate: u32,
        looped: bool,
    }

    let capacity_hint = audio.total_pcm_samples();
    let mut unique_ranges: Vec<(usize, usize, u32, u32)> = Vec::with_capacity(capacity_hint);
    let mut unique_pcms: Vec<&[u8]> = Vec::with_capacity(capacity_hint);
    let mut entries: Vec<ShdrEntry> = Vec::with_capacity(capacity_hint);
    let mut cursor_samples: u32 = 0;
    let mut total_unique_pcm_bytes: usize = 0;
    let mut looped_count: usize = 0;

    // 1a. Music PCM samples @ 10,512 Hz (Banks 0..)
    let mut max_music_bank: Option<u16> = None;
    for sample in audio.music_samples() {
        if sample.pcm.is_empty() {
            continue;
        }
        if sample.pcm.len() > MAX_SAMPLE_BYTES {
            return Err(Error::LimitExceeded("music_sample_bytes"));
        }

        let (start, end) = if let Some(&(_, _, s, e)) = unique_ranges
            .iter()
            .find(|&&(off, len, _, _)| off == sample.offset && len == sample.pcm.len())
        {
            (s, e)
        } else {
            total_unique_pcm_bytes = total_unique_pcm_bytes
                .checked_add(sample.pcm.len())
                .ok_or(Error::SizeOverflow)?;
            if total_unique_pcm_bytes > MAX_TOTAL_PCM_BYTES {
                return Err(Error::LimitExceeded("total_pcm_bytes"));
            }
            let len = u32::try_from(sample.pcm.len()).map_err(|_| Error::SizeOverflow)?;
            let s = cursor_samples;
            let e = s.checked_add(len).ok_or(Error::SizeOverflow)?;
            cursor_samples = e
                .checked_add(SF2_SAMPLE_PAD as u32)
                .ok_or(Error::SizeOverflow)?;
            unique_ranges.push((sample.offset, sample.pcm.len(), s, e));
            unique_pcms.push(sample.pcm);
            (s, e)
        };

        let sample_len_u32 = end.checked_sub(start).ok_or(Error::SizeOverflow)?;
        let (loop_start, loop_end, looped) =
            if sample.is_looped && sample.loop_start < sample.loop_end && sample.loop_end <= sample_len_u32 {
                let ls = start
                    .checked_add(sample.loop_start)
                    .ok_or(Error::SizeOverflow)?;
                let le = start
                    .checked_add(sample.loop_end)
                    .ok_or(Error::SizeOverflow)?;
                looped_count = looped_count.checked_add(1).ok_or(Error::SizeOverflow)?;
                (ls, le, true)
            } else {
                (start, end, false)
            };

        let bank_idx = u16::try_from(sample.index / 128).map_err(|_| Error::SizeOverflow)?;
        let prog_idx = u16::try_from(sample.index % 128).map_err(|_| Error::SizeOverflow)?;
        max_music_bank = Some(max_music_bank.map_or(bank_idx, |m| m.max(bank_idx)));

        entries.push(ShdrEntry {
            prefix: b'M',
            local_idx: sample.index,
            bank_idx,
            prog_idx,
            start,
            end,
            loop_start,
            loop_end,
            sample_rate: MUSIC_SAMPLE_RATE_HZ,
            looped,
        });
    }

    // Start SFX banks strictly after the highest music bank (always >= 1).
    let sfx_base_bank = match max_music_bank {
        Some(m) => m.checked_add(1).ok_or(Error::SizeOverflow)?,
        None => 1,
    };

    // 1b. SFX PCM samples @ 10,261 Hz (Banks sfx_base_bank..)
    for sample in audio.sfx_samples() {
        if sample.pcm.is_empty() {
            continue;
        }
        if sample.pcm.len() > MAX_SAMPLE_BYTES {
            return Err(Error::LimitExceeded("sfx_sample_bytes"));
        }

        let (start, end) = if let Some(&(_, _, s, e)) = unique_ranges
            .iter()
            .find(|&&(off, len, _, _)| off == sample.offset && len == sample.pcm.len())
        {
            (s, e)
        } else {
            total_unique_pcm_bytes = total_unique_pcm_bytes
                .checked_add(sample.pcm.len())
                .ok_or(Error::SizeOverflow)?;
            if total_unique_pcm_bytes > MAX_TOTAL_PCM_BYTES {
                return Err(Error::LimitExceeded("total_pcm_bytes"));
            }
            let len = u32::try_from(sample.pcm.len()).map_err(|_| Error::SizeOverflow)?;
            let s = cursor_samples;
            let e = s.checked_add(len).ok_or(Error::SizeOverflow)?;
            cursor_samples = e
                .checked_add(SF2_SAMPLE_PAD as u32)
                .ok_or(Error::SizeOverflow)?;
            unique_ranges.push((sample.offset, sample.pcm.len(), s, e));
            unique_pcms.push(sample.pcm);
            (s, e)
        };

        let looped = sample.is_looped && start < end;
        if looped {
            looped_count = looped_count.checked_add(1).ok_or(Error::SizeOverflow)?;
        }

        let bank_off = u16::try_from(sample.slot_index / 128).map_err(|_| Error::SizeOverflow)?;
        let bank_idx = sfx_base_bank
            .checked_add(bank_off)
            .ok_or(Error::SizeOverflow)?;
        let prog_idx = u16::try_from(sample.slot_index % 128).map_err(|_| Error::SizeOverflow)?;

        entries.push(ShdrEntry {
            prefix: b'X',
            local_idx: sample.slot_index,
            bank_idx,
            prog_idx,
            start,
            end,
            loop_start: start,
            loop_end: end,
            sample_rate: SFX_SAMPLE_RATE_HZ,
            looped,
        });
    }

    if entries.is_empty() {
        return Err(Error::EmptyBank);
    }

    let n_samples = entries.len();
    let n_bags = u16::try_from(n_samples).map_err(|_| Error::SizeOverflow)?;

    // 2. Compute exact chunk sizes for a single pre-sized RIFF allocation.
    let name = if bank_name.is_empty() {
        "SkyworksHybrid"
    } else {
        bank_name
    };
    let inam_raw_len = name.len().min(SF2_MAX_INAM_BYTES);
    let inam_with_nul = inam_raw_len.checked_add(1).ok_or(Error::SizeOverflow)?;
    let inam_padded_len = if (inam_with_nul & 1) != 0 {
        inam_with_nul.checked_add(1).ok_or(Error::SizeOverflow)?
    } else {
        inam_with_nul
    };

    // INFO body: ifil(8+4=12) + isng(8+8=16) + INAM(8+inam_padded_len)
    let info_body_len = 12usize
        .checked_add(16)
        .and_then(|v| v.checked_add(8))
        .and_then(|v| v.checked_add(inam_padded_len))
        .ok_or(Error::SizeOverflow)?;

    let smpl_byte_len = (cursor_samples as usize)
        .checked_mul(2)
        .ok_or(Error::SizeOverflow)?;
    let _ = u32::try_from(smpl_byte_len).map_err(|_| Error::SizeOverflow)?;
    let sdta_body_len = 8usize
        .checked_add(smpl_byte_len)
        .ok_or(Error::SizeOverflow)?;

    let n_plus_1 = n_samples.checked_add(1).ok_or(Error::SizeOverflow)?;
    let phdr_len = n_plus_1.checked_mul(38).ok_or(Error::SizeOverflow)?;
    let pbag_len = n_plus_1.checked_mul(4).ok_or(Error::SizeOverflow)?;
    let pmod_len = 10usize;
    let pgen_len = n_plus_1.checked_mul(4).ok_or(Error::SizeOverflow)?;
    let inst_len = n_plus_1.checked_mul(22).ok_or(Error::SizeOverflow)?;
    let ibag_len = n_plus_1.checked_mul(4).ok_or(Error::SizeOverflow)?;
    let imod_len = 10usize;
    let igen_count = n_samples
        .checked_add(looped_count)
        .ok_or(Error::SizeOverflow)?;
    let igen_len = igen_count
        .checked_add(1)
        .and_then(|v| v.checked_mul(4))
        .ok_or(Error::SizeOverflow)?;
    let shdr_len = n_plus_1.checked_mul(46).ok_or(Error::SizeOverflow)?;

    let pgen_end = u16::try_from(n_samples).map_err(|_| Error::SizeOverflow)?;
    let igen_end = u16::try_from(igen_count).map_err(|_| Error::SizeOverflow)?;

    let pdta_body_len = (9usize * 8)
        .checked_add(phdr_len)
        .and_then(|v| v.checked_add(pbag_len))
        .and_then(|v| v.checked_add(pmod_len))
        .and_then(|v| v.checked_add(pgen_len))
        .and_then(|v| v.checked_add(inst_len))
        .and_then(|v| v.checked_add(ibag_len))
        .and_then(|v| v.checked_add(imod_len))
        .and_then(|v| v.checked_add(igen_len))
        .and_then(|v| v.checked_add(shdr_len))
        .ok_or(Error::SizeOverflow)?;

    let sfbk_body_len = 12usize
        .checked_add(info_body_len)
        .and_then(|v| v.checked_add(12))
        .and_then(|v| v.checked_add(sdta_body_len))
        .and_then(|v| v.checked_add(12))
        .and_then(|v| v.checked_add(pdta_body_len))
        .ok_or(Error::SizeOverflow)?;

    let riff_size = u32::try_from(sfbk_body_len.checked_add(4).ok_or(Error::SizeOverflow)?)
        .map_err(|_| Error::SizeOverflow)?;
    let total_len = 12usize
        .checked_add(sfbk_body_len)
        .ok_or(Error::SizeOverflow)?;

    // 3. Stream RIFF sfbk directly into a single pre-sized allocation.
    let mut out = Vec::with_capacity(total_len);
    out.extend_from_slice(b"RIFF");
    out.extend_from_slice(&riff_size.to_le_bytes());
    out.extend_from_slice(b"sfbk");

    // INFO list
    write_list_header(&mut out, b"INFO", info_body_len)?;
    write_chunk_header(&mut out, b"ifil", 4)?;
    out.extend_from_slice(&[2, 0, 4, 0]);
    write_chunk_header(&mut out, b"isng", 8)?;
    out.extend_from_slice(b"EMU8000\0");
    write_chunk_header(&mut out, b"INAM", inam_padded_len)?;
    out.extend_from_slice(&name.as_bytes()[..inam_raw_len]);
    let after_inam = out
        .len()
        .checked_add(inam_padded_len - inam_raw_len)
        .ok_or(Error::SizeOverflow)?;
    out.resize(after_inam, 0);

    // sdta list + smpl chunk (SIMD-friendly [0, b] expansion directly into out)
    write_list_header(&mut out, b"sdta", sdta_body_len)?;
    write_chunk_header(&mut out, b"smpl", smpl_byte_len)?;
    for pcm8 in &unique_pcms {
        let pcm_start = out.len();
        let pcm_bytes = pcm8.len().checked_mul(2).ok_or(Error::SizeOverflow)?;
        let pad_bytes = SF2_SAMPLE_PAD * 2;
        let next_len = pcm_start
            .checked_add(pcm_bytes)
            .and_then(|v| v.checked_add(pad_bytes))
            .ok_or(Error::SizeOverflow)?;
        out.resize(next_len, 0);
        for (dst, &b) in out[pcm_start..pcm_start + pcm_bytes]
            .chunks_exact_mut(2)
            .zip(pcm8.iter())
        {
            dst[0] = 0;
            dst[1] = b;
        }
    }

    // pdta list
    write_list_header(&mut out, b"pdta", pdta_body_len)?;

    // phdr
    write_chunk_header(&mut out, b"phdr", phdr_len)?;
    for (idx, e) in entries.iter().enumerate() {
        let idx_u16 = u16::try_from(idx).map_err(|_| Error::SizeOverflow)?;
        push_name20(&mut out, b"P", idx);
        out.extend_from_slice(&e.prog_idx.to_le_bytes());
        out.extend_from_slice(&e.bank_idx.to_le_bytes());
        out.extend_from_slice(&idx_u16.to_le_bytes());
        out.extend_from_slice(&[0u8; 12]);
    }
    push_fixed20(&mut out, b"EOP");
    out.extend_from_slice(&[0u8; 4]);
    out.extend_from_slice(&n_bags.to_le_bytes());
    out.extend_from_slice(&[0u8; 12]);

    // pbag
    write_chunk_header(&mut out, b"pbag", pbag_len)?;
    for idx in 0..n_samples {
        let idx_u16 = u16::try_from(idx).map_err(|_| Error::SizeOverflow)?;
        out.extend_from_slice(&idx_u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
    }
    out.extend_from_slice(&pgen_end.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());

    // pmod
    write_chunk_header(&mut out, b"pmod", pmod_len)?;
    out.extend_from_slice(&[0u8; 10]);

    // pgen
    write_chunk_header(&mut out, b"pgen", pgen_len)?;
    for idx in 0..n_samples {
        let idx_u16 = u16::try_from(idx).map_err(|_| Error::SizeOverflow)?;
        push_gen(&mut out, 41, idx_u16);
    }
    out.extend_from_slice(&[0u8; 4]);

    // inst
    write_chunk_header(&mut out, b"inst", inst_len)?;
    for idx in 0..n_samples {
        let idx_u16 = u16::try_from(idx).map_err(|_| Error::SizeOverflow)?;
        push_name20(&mut out, b"I", idx);
        out.extend_from_slice(&idx_u16.to_le_bytes());
    }
    push_fixed20(&mut out, b"EOI");
    out.extend_from_slice(&n_bags.to_le_bytes());

    // ibag
    write_chunk_header(&mut out, b"ibag", ibag_len)?;
    let mut igen_cursor: u16 = 0;
    for e in &entries {
        out.extend_from_slice(&igen_cursor.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        igen_cursor = igen_cursor
            .checked_add(if e.looped { 2 } else { 1 })
            .ok_or(Error::SizeOverflow)?;
    }
    out.extend_from_slice(&igen_end.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());

    // imod
    write_chunk_header(&mut out, b"imod", imod_len)?;
    out.extend_from_slice(&[0u8; 10]);

    // igen
    write_chunk_header(&mut out, b"igen", igen_len)?;
    for (idx, e) in entries.iter().enumerate() {
        let idx_u16 = u16::try_from(idx).map_err(|_| Error::SizeOverflow)?;
        if e.looped {
            push_gen(&mut out, 54, 1);
        }
        push_gen(&mut out, 53, idx_u16);
    }
    out.extend_from_slice(&[0u8; 4]);

    // shdr
    write_chunk_header(&mut out, b"shdr", shdr_len)?;
    for e in &entries {
        let pfx = [e.prefix];
        push_name20(&mut out, &pfx, e.local_idx);
        out.extend_from_slice(&e.start.to_le_bytes());
        out.extend_from_slice(&e.end.to_le_bytes());
        out.extend_from_slice(&e.loop_start.to_le_bytes());
        out.extend_from_slice(&e.loop_end.to_le_bytes());
        out.extend_from_slice(&e.sample_rate.to_le_bytes());
        out.push(ROOT_KEY);
        out.push(0);
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&1u16.to_le_bytes());
    }
    push_fixed20(&mut out, b"EOS");
    out.extend_from_slice(&[0u8; 26]);

    debug_assert_eq!(out.len(), total_len);
    Ok(out)
}
