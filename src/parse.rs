//! Clean-room parser for Destination / Skyworks Hybrid PSG+PCM audio banks, samples, and songs.

use crate::detect::{
    detect_details, is_track_opcode, read_u32_le, va_to_offset, Detection, Revision,
};
pub use crate::error::{Error, Result};
use crate::{FRAME_SAMPLES, GBA_ROM_BASE};

/// Maximum number of music channels per song (Rev2 = 8; Rev1 = 6).
pub const MAX_CHANNELS: usize = 8;

/// Maximum single music PCM sample size in bytes (4 MiB safety cap).
pub const MAX_SAMPLE_BYTES: usize = 4 * 1024 * 1024;

/// Maximum total unique PCM bytes allowed during WAV or SoundFont export (32 MiB safety cap).
pub const MAX_TOTAL_PCM_BYTES: usize = 32 * 1024 * 1024;

/// Maximum number of music PCM samples extracted per ROM.
const MAX_MUSIC_SAMPLES: usize = 256;

/// Maximum number of SFX PCM sample slots scanned per ROM.
const MAX_SFX_SLOTS: usize = 512;

/// Maximum number of songs scanned per ROM.
const MAX_SONGS: usize = 128;

/// Maximum number of PSG instruments scanned per ROM.
const MAX_PSG_INSTRUMENTS: usize = 256;

/// Maximum single SFX sample frame count (20,000 frames ~= 3.5 MB).
const MAX_SFX_FRAMES: u32 = 20_000;

/// A 16-byte Music PCM sample table entry and its signed 8-bit PCM payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MusicSample<'a> {
    /// Zero-based index in the Music PCM sample table.
    pub index: usize,
    /// ROM file offset of the signed 8-bit PCM payload.
    pub offset: usize,
    /// Byte length of the signed 8-bit PCM payload.
    pub byte_len: usize,
    /// Raw field `+0x08` (`1` = one-shot, `0` = loop from 0, or custom loop start offset/VA).
    pub raw_loop_field: u32,
    /// Raw field `+0x0C` (`0` for one-shot, or loop end/length).
    pub raw_loop_param: u32,
    /// Resolved loop start offset in samples (valid when [`Self::is_looped`] is `true`).
    pub loop_start: u32,
    /// Resolved loop end offset in samples (valid when [`Self::is_looped`] is `true`).
    pub loop_end: u32,
    /// Whether this music PCM sample loops.
    pub is_looped: bool,
    /// Signed 8-bit PCM sample bytes.
    pub pcm: &'a [u8],
}

/// A 16-byte SFX PCM sample table entry and its signed 8-bit PCM payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SfxSample<'a> {
    /// Zero-based slot index in the SFX PCM sample table (may have gaps for empty slots).
    pub slot_index: usize,
    /// ROM file offset of the signed 8-bit PCM payload.
    pub offset: usize,
    /// Number of 176-byte (`0xB0`) VBlank frames in this SFX.
    pub frame_count: u32,
    /// Raw field `+0x08` (loop flag in Rev2; frame count / param in Rev1).
    pub raw_flag: u32,
    /// Raw field `+0x0C` (volume/pan parameter, typically `0x80` in Rev2 or `0` in Rev1).
    pub raw_param: u32,
    /// Whether this SFX sample loops continuously (Rev2 `raw_flag == 1`).
    pub is_looped: bool,
    /// Signed 8-bit PCM sample bytes (`frame_count * 176`).
    pub pcm: &'a [u8],
}

/// A song entry from the song pointer table.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SongEntry {
    /// Zero-based song index.
    pub index: usize,
    /// Number of active channels (`6` for Rev1, `8` for Rev2).
    pub channel_count: u8,
    /// ROM file offsets of each channel's track order list (entries `channel_count..8` are 0).
    pub track_offsets: [u32; MAX_CHANNELS],
    /// ROM file offset of the song's duration lookup table (`u32` tick counts).
    pub duration_table_offset: u32,
}

/// A 36-byte (9-word) PSG instrument descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PsgInstrument {
    /// Zero-based instrument index.
    pub index: usize,
    /// ROM file offset of this 36-byte descriptor.
    pub offset: usize,
    /// Word 0: channel control / high byte flags.
    pub control: u32,
    /// Word 1: duty / length / low register byte.
    pub reg_lo: u32,
    /// Word 2: envelope / high register byte.
    pub reg_hi: u32,
    /// Word 4: optional ROM pointer to volume envelope table (0 if none).
    pub vol_env_va: u32,
    /// Word 6: optional ROM pointer to pitch/vibrato envelope table (0 if none).
    pub pitch_env_va: u32,
    /// Word 8: optional ROM pointer to arpeggio table (0 if none).
    pub arp_env_va: u32,
}

/// Parsed view of a Destination / Skyworks Hybrid PSG+PCM ROM.
#[derive(Debug, Clone, Copy)]
pub struct SkyworksHybrid<'a> {
    rom: &'a [u8],
    detection: Detection,
    music_sample_count: usize,
    sfx_slot_count: usize,
    sfx_valid_count: usize,
    song_count: usize,
    psg_inst_count: usize,
}

/// Detects and parses all audio tables in `rom`.
pub fn parse(rom: &[u8]) -> Result<SkyworksHybrid<'_>> {
    if rom.len() < 0x2C {
        return Err(Error::RomTooShort);
    }
    let detection = detect_details(rom).ok_or(Error::NotDetected)?;

    let music_sample_count = count_music_samples(rom, detection.music_pcm_table_offset);
    let (sfx_slot_count, sfx_valid_count) = match detection.sfx_pcm_table_offset {
        Some(sfx_off) => count_sfx_samples(rom, sfx_off, detection.music_pcm_table_offset),
        None => (0, 0),
    };
    let song_count = count_songs(rom, detection.song_table_offset, detection.revision);
    let psg_inst_count = match detection.psg_inst_table_offset {
        Some(off) => count_psg_instruments(rom, off),
        None => 0,
    };

    if music_sample_count == 0 && sfx_valid_count == 0 && song_count == 0 {
        return Err(Error::EmptyBank);
    }

    Ok(SkyworksHybrid {
        rom,
        detection,
        music_sample_count,
        sfx_slot_count,
        sfx_valid_count,
        song_count,
        psg_inst_count,
    })
}

impl<'a> SkyworksHybrid<'a> {
    /// Returns the underlying detection metadata.
    #[must_use]
    pub const fn detection(&self) -> Detection {
        self.detection
    }

    /// Returns the detected engine revision.
    #[must_use]
    pub const fn revision(&self) -> Revision {
        self.detection.revision
    }

    /// Returns the number of Music PCM samples in the ROM.
    #[must_use]
    pub const fn music_sample_count(&self) -> usize {
        self.music_sample_count
    }

    /// Returns the total number of SFX PCM slots (including empty slots up to the last valid slot).
    #[must_use]
    pub const fn sfx_slot_count(&self) -> usize {
        self.sfx_slot_count
    }

    /// Returns the number of non-empty valid SFX PCM samples in the ROM.
    #[must_use]
    pub const fn sfx_valid_count(&self) -> usize {
        self.sfx_valid_count
    }

    /// Returns the total number of valid PCM samples (music + SFX).
    #[must_use]
    pub const fn total_pcm_samples(&self) -> usize {
        self.music_sample_count.saturating_add(self.sfx_valid_count)
    }

    /// Returns the number of songs in the song table.
    #[must_use]
    pub const fn song_count(&self) -> usize {
        self.song_count
    }

    /// Returns the number of PSG instruments in the PSG instrument table.
    #[must_use]
    pub const fn psg_instrument_count(&self) -> usize {
        self.psg_inst_count
    }

    /// Returns the `index`-th Music PCM sample, if in bounds.
    #[must_use]
    pub fn music_sample(&self, index: usize) -> Option<MusicSample<'a>> {
        if index >= self.music_sample_count {
            return None;
        }
        let entry_off = self
            .detection
            .music_pcm_table_offset
            .checked_add(index.checked_mul(16)?)?;
        let ptr_va = read_u32_le(self.rom, entry_off)?;
        let byte_len_u32 = read_u32_le(self.rom, entry_off.checked_add(4)?)?;
        let raw_loop_field = read_u32_le(self.rom, entry_off.checked_add(8)?)?;
        let raw_loop_param = read_u32_le(self.rom, entry_off.checked_add(12)?)?;

        let offset = va_to_offset(ptr_va, self.rom.len())?;
        let byte_len = usize::try_from(byte_len_u32).ok()?;
        if byte_len == 0 || byte_len > MAX_SAMPLE_BYTES {
            return None;
        }
        let pcm = self.rom.get(offset..offset.checked_add(byte_len)?)?;

        let (is_looped, loop_start, loop_end) =
            resolve_music_loop(ptr_va, byte_len_u32, raw_loop_field, raw_loop_param);

        Some(MusicSample {
            index,
            offset,
            byte_len,
            raw_loop_field,
            raw_loop_param,
            loop_start,
            loop_end,
            is_looped,
            pcm,
        })
    }

    /// Returns an iterator over all Music PCM samples.
    pub fn music_samples(&self) -> impl Iterator<Item = MusicSample<'a>> + '_ {
        (0..self.music_sample_count).filter_map(|i| self.music_sample(i))
    }

    /// Returns the SFX PCM sample at `slot_index`, or `None` if empty or out of bounds.
    #[must_use]
    pub fn sfx_sample(&self, slot_index: usize) -> Option<SfxSample<'a>> {
        if slot_index >= self.sfx_slot_count {
            return None;
        }
        let base = self.detection.sfx_pcm_table_offset?;
        let entry_off = base.checked_add(slot_index.checked_mul(16)?)?;
        let ptr_va = read_u32_le(self.rom, entry_off)?;
        let frame_count = read_u32_le(self.rom, entry_off.checked_add(4)?)?;
        let raw_flag = read_u32_le(self.rom, entry_off.checked_add(8)?)?;
        let raw_param = read_u32_le(self.rom, entry_off.checked_add(12)?)?;

        if ptr_va == 0 || frame_count == 0 || frame_count > MAX_SFX_FRAMES {
            return None;
        }
        let offset = va_to_offset(ptr_va, self.rom.len())?;
        let byte_len = usize::try_from(frame_count)
            .ok()?
            .checked_mul(FRAME_SAMPLES)?;
        let pcm = self.rom.get(offset..offset.checked_add(byte_len)?)?;
        let is_looped = self.detection.revision == Revision::Rev2 && raw_flag == 1;

        Some(SfxSample {
            slot_index,
            offset,
            frame_count,
            raw_flag,
            raw_param,
            is_looped,
            pcm,
        })
    }

    /// Returns an iterator over all non-empty valid SFX PCM samples.
    pub fn sfx_samples(&self) -> impl Iterator<Item = SfxSample<'a>> + '_ {
        (0..self.sfx_slot_count).filter_map(|i| self.sfx_sample(i))
    }

    /// Returns the `index`-th [`SongEntry`], if in bounds.
    #[must_use]
    pub fn song(&self, index: usize) -> Option<SongEntry> {
        if index >= self.song_count {
            return None;
        }
        let stride_bytes = self.detection.revision.song_stride_words().checked_mul(4)?;
        let entry_off = self
            .detection
            .song_table_offset
            .checked_add(index.checked_mul(stride_bytes)?)?;
        let ch_count = self.detection.revision.channel_count();
        let mut track_offsets = [0u32; MAX_CHANNELS];
        for (ch, slot) in track_offsets.iter_mut().enumerate().take(ch_count) {
            let va = read_u32_le(self.rom, entry_off.checked_add(ch.checked_mul(4)?)?)?;
            let off = va_to_offset(va, self.rom.len())?;
            *slot = u32::try_from(off).ok()?;
        }
        let dur_va = read_u32_le(self.rom, entry_off.checked_add(ch_count.checked_mul(4)?)?)?;
        let dur_off = va_to_offset(dur_va, self.rom.len())?;
        Some(SongEntry {
            index,
            channel_count: u8::try_from(ch_count).ok()?,
            track_offsets,
            duration_table_offset: u32::try_from(dur_off).ok()?,
        })
    }

    /// Returns an iterator over all songs in the song table.
    pub fn songs(&self) -> impl Iterator<Item = SongEntry> + '_ {
        (0..self.song_count).filter_map(|i| self.song(i))
    }

    /// Returns the slice starting at a song channel's track order list.
    #[must_use]
    pub fn track_bytes(&self, song: &SongEntry, channel: usize) -> Option<&'a [u8]> {
        let limit = usize::from(song.channel_count).min(MAX_CHANNELS);
        if channel >= limit {
            return None;
        }
        let &raw_off = song.track_offsets.get(channel)?;
        let off = usize::try_from(raw_off).ok()?;
        self.rom.get(off..)
    }

    /// Returns the pattern byte slice starting at a GBA ROM virtual address (`0x08xxxxxx`).
    #[must_use]
    pub fn pattern_bytes_by_va(&self, pattern_va: u32) -> Option<&'a [u8]> {
        let off = va_to_offset(pattern_va, self.rom.len())?;
        self.rom.get(off..)
    }

    /// Returns the `index`-th [`PsgInstrument`], if available and in bounds.
    #[must_use]
    pub fn psg_instrument(&self, index: usize) -> Option<PsgInstrument> {
        if index >= self.psg_inst_count {
            return None;
        }
        let tbl_off = self.detection.psg_inst_table_offset?;
        let ptr_va = read_u32_le(self.rom, tbl_off.checked_add(index.checked_mul(4)?)?)?;
        let offset = va_to_offset(ptr_va, self.rom.len())?;
        if offset.checked_add(36)? > self.rom.len() {
            return None;
        }
        Some(PsgInstrument {
            index,
            offset,
            control: read_u32_le(self.rom, offset)?,
            reg_lo: read_u32_le(self.rom, offset.checked_add(4)?)?,
            reg_hi: read_u32_le(self.rom, offset.checked_add(8)?)?,
            vol_env_va: read_u32_le(self.rom, offset.checked_add(16)?)?,
            pitch_env_va: read_u32_le(self.rom, offset.checked_add(24)?)?,
            arp_env_va: read_u32_le(self.rom, offset.checked_add(32)?)?,
        })
    }

    /// Returns an iterator over all parsed PSG instruments.
    pub fn psg_instruments(&self) -> impl Iterator<Item = PsgInstrument> + '_ {
        (0..self.psg_inst_count).filter_map(|i| self.psg_instrument(i))
    }
}

fn resolve_music_loop(
    ptr_va: u32,
    byte_len: u32,
    raw_loop_field: u32,
    raw_loop_param: u32,
) -> (bool, u32, u32) {
    if byte_len == 0 || raw_loop_field == 1 {
        return (false, 0, byte_len);
    }
    if raw_loop_field == 0 {
        return (true, 0, byte_len);
    }
    if raw_loop_field >= GBA_ROM_BASE {
        let Some(start) = raw_loop_field.checked_sub(ptr_va) else {
            return (false, 0, byte_len);
        };
        if start >= byte_len {
            return (false, 0, byte_len);
        }
        let end = if raw_loop_param > start && raw_loop_param <= byte_len {
            raw_loop_param
        } else {
            byte_len
        };
        if start < end {
            return (true, start, end);
        }
        return (false, 0, byte_len);
    }
    if raw_loop_field < byte_len {
        let end = if raw_loop_param > raw_loop_field && raw_loop_param <= byte_len {
            raw_loop_param
        } else {
            byte_len
        };
        if raw_loop_field < end {
            return (true, raw_loop_field, end);
        }
    }
    (false, 0, byte_len)
}

fn count_music_samples(rom: &[u8], table_off: usize) -> usize {
    let mut count = 0usize;
    while count < MAX_MUSIC_SAMPLES {
        let Some(off) = table_off.checked_add(count * 16) else {
            break;
        };
        let Some(len_off) = off.checked_add(4) else {
            break;
        };
        let (Some(ptr_va), Some(len_u32)) = (read_u32_le(rom, off), read_u32_le(rom, len_off))
        else {
            break;
        };
        let Some(data_off) = va_to_offset(ptr_va, rom.len()) else {
            break;
        };
        let Ok(len) = usize::try_from(len_u32) else {
            break;
        };
        if len == 0 || len > MAX_SAMPLE_BYTES {
            break;
        }
        match data_off.checked_add(len) {
            Some(end) if end <= rom.len() => count += 1,
            _ => break,
        }
    }
    count
}

fn count_sfx_samples(rom: &[u8], sfx_off: usize, music_off: usize) -> (usize, usize) {
    let max_slots = if music_off > sfx_off {
        ((music_off - sfx_off) / 16).min(MAX_SFX_SLOTS)
    } else {
        MAX_SFX_SLOTS
    };
    let mut slots = 0usize;
    let mut valid = 0usize;
    let mut last_valid_end = 0usize;
    let mut consecutive_empty = 0usize;
    while slots < max_slots {
        let Some(off) = sfx_off.checked_add(slots * 16) else {
            break;
        };
        let Some(frames_off) = off.checked_add(4) else {
            break;
        };
        let (Some(ptr_va), Some(frames)) = (read_u32_le(rom, off), read_u32_le(rom, frames_off))
        else {
            break;
        };
        if ptr_va == 0 && frames == 0 {
            slots += 1;
            consecutive_empty += 1;
            // Avoid scanning hundreds of trailing zero-padded slots when sfx_off > music_off.
            if music_off <= sfx_off && consecutive_empty >= 32 {
                break;
            }
            continue;
        }
        let Some(data_off) = va_to_offset(ptr_va, rom.len()) else {
            break;
        };
        if frames == 0 || frames > MAX_SFX_FRAMES {
            break;
        }
        let Some(byte_len) = usize::try_from(frames)
            .ok()
            .and_then(|f| f.checked_mul(FRAME_SAMPLES))
        else {
            break;
        };
        match data_off.checked_add(byte_len) {
            Some(end) if end <= rom.len() => {
                valid += 1;
                slots += 1;
                last_valid_end = slots;
                consecutive_empty = 0;
            }
            _ => break,
        }
    }
    (last_valid_end, valid)
}

fn count_songs(rom: &[u8], song_off: usize, rev: Revision) -> usize {
    let stride_words = rev.song_stride_words();
    let stride_bytes = stride_words * 4;
    let mut count = 0usize;
    while count < MAX_SONGS {
        let Some(off) = song_off.checked_add(count * stride_bytes) else {
            break;
        };
        if off.checked_add(stride_bytes).map_or(true, |e| e > rom.len()) {
            break;
        }
        let mut all_valid = true;
        let mut ch0_off = 0usize;
        for w in 0..stride_words {
            let Some(word_off) = off.checked_add(w * 4) else {
                all_valid = false;
                break;
            };
            let Some(va) = read_u32_le(rom, word_off) else {
                all_valid = false;
                break;
            };
            let Some(target_off) = va_to_offset(va, rom.len()) else {
                all_valid = false;
                break;
            };
            if w == 0 {
                ch0_off = target_off;
            }
        }
        if !all_valid {
            break;
        }
        // Verify channel 0 points to a valid track order list opcode.
        let Some(first_op) = read_u32_le(rom, ch0_off) else {
            break;
        };
        if !is_track_opcode(first_op) {
            break;
        }
        count += 1;
    }
    count
}

fn count_psg_instruments(rom: &[u8], tbl_off: usize) -> usize {
    let mut count = 0usize;
    while count < MAX_PSG_INSTRUMENTS {
        let Some(off) = tbl_off.checked_add(count * 4) else {
            break;
        };
        let Some(va) = read_u32_le(rom, off) else {
            break;
        };
        let Some(inst_off) = va_to_offset(va, rom.len()) else {
            break;
        };
        if inst_off.checked_add(36).map_or(true, |e| e > rom.len()) {
            break;
        }
        count += 1;
    }
    count
}
