//! Zero-string binary signature detector for the Destination / Skyworks Hybrid PSG+PCM engine.

use crate::GBA_ROM_BASE;

/// Engine revision distinguished by music channel count and song table stride.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Revision {
    /// 6 music channels (4 PSG + 2 PCM), 28-byte (7-word) song table entries.
    Rev1,
    /// 8 music channels (4 PSG + 4 PCM), 36-byte (9-word) song table entries.
    Rev2,
}

/// Alias matching the Wave-2 `<Engine>Version` naming convention.
pub type SkyworksHybridVersion = Revision;

impl Revision {
    /// Detects the engine revision directly from a GBA ROM slice, if present.
    #[must_use]
    pub fn detect_from_bytes(rom: &[u8]) -> Option<Self> {
        detect_details(rom).map(|d| d.revision)
    }

    /// Returns the number of music channels supported by this revision.
    #[must_use]
    pub const fn channel_count(self) -> usize {
        match self {
            Revision::Rev1 => 6,
            Revision::Rev2 => 8,
        }
    }

    /// Returns the number of software-mixed music PCM channels (`FIFO_A`).
    #[must_use]
    pub const fn music_pcm_channels(self) -> usize {
        match self {
            Revision::Rev1 => 2,
            Revision::Rev2 => 4,
        }
    }

    /// Returns the song table entry stride in 32-bit words (`channels + 1`).
    #[must_use]
    pub const fn song_stride_words(self) -> usize {
        self.channel_count() + 1
    }
}

/// Detailed structural locations recovered during binary detection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Detection {
    /// Detected engine revision (`Rev1` = 6-ch, `Rev2` = 8-ch).
    pub revision: Revision,
    /// ROM file offset of the VBlank DMA/Timer literal pool (`0x04000100` entry).
    pub dma_pool_offset: usize,
    /// ROM file offset of the 96-entry 18.14 fixed-point PCM pitch table.
    pub pcm_pitch_table_offset: usize,
    /// ROM file offset of the literal pool entry referencing the PCM pitch table.
    pub pcm_pitch_ref_offset: usize,
    /// ROM file offset of the 192-byte PSG pitch table (lo + hi byte arrays).
    pub psg_pitch_table_offset: usize,
    /// ROM file offset of the song pointer table (`psg_pitch_table_offset + 0xC4`).
    pub song_table_offset: usize,
    /// ROM file offset of the Music PCM sample table (16-byte entries).
    pub music_pcm_table_offset: usize,
    /// Optional ROM file offset of the SFX PCM sample table (16-byte entries).
    pub sfx_pcm_table_offset: Option<usize>,
    /// Optional ROM file offset of the PSG instrument pointer table.
    pub psg_inst_table_offset: Option<usize>,
}

const TM0CNT_L_ADDR: u32 = 0x0400_0100;
const DMA1CNT_ADDR: u32 = 0x0400_00C4;
const DMA1DAD_ADDR: u32 = 0x0400_00C0;
const FIFO_A_ADDR: u32 = 0x0400_00A0;
const TIMER0_WORD: u32 = 0x0080_F9C4;
const DMA_CTRL_WORD: u32 = 0xBE40_0000;
const TIMER1_WORD: u32 = 0x0080_F99D;
const SOUNDCNT_H_ADDR: u32 = 0x0400_0082;

/// Entries 24..31 of the 96-entry 18.14 fixed-point PCM pitch table (8 `u32` words).
const PCM_PITCH_SLICE_WORDS: [u32; 8] = [
    0x0000_FD64,
    0x0000_EF3E,
    0x0000_E1C8,
    0x0000_D51B,
    0x0000_C932,
    0x0000_BDD2,
    0x0000_B327,
    0x0000_A902,
];

/// First 16 bytes of the 96-entry PSG low-byte pitch table.
const PSG_PITCH_PREFIX: [u8; 16] = [
    0x9D, 0x07, 0x6B, 0xCA, 0x23, 0x78, 0xC7, 0x12,
    0x59, 0x9C, 0xDB, 0x17, 0x4F, 0x84, 0xB6, 0xE5,
];

/// First `u32` word of [`PSG_PITCH_PREFIX`] in little-endian (`0xCA6B_079D`).
const PSG_PITCH_FIRST_WORD: u32 = u32::from_le_bytes([0x9D, 0x07, 0x6B, 0xCA]);

/// Returns `true` if `rom` contains the Destination / Skyworks Hybrid PSG+PCM audio driver.
#[must_use]
pub fn detect(rom: &[u8]) -> bool {
    detect_core(rom, false).is_some()
}

/// Scans `rom` for the driver's structural binary signatures and returns [`Detection`] metadata.
#[must_use]
pub fn detect_details(rom: &[u8]) -> Option<Detection> {
    detect_core(rom, true)
}

fn detect_core(rom: &[u8], resolve_optional: bool) -> Option<Detection> {
    if rom.len() < 96 * 4 {
        return None;
    }

    // Single-pass `chunks_exact(4)` scan locating the VBlank DMA/Timer literal pool,
    // the 96-entry 18.14 PCM pitch table, and the 4-byte-aligned PSG pitch + song table.
    let dma_limit = rom.len().saturating_sub(0x28);
    let min_slice_off = 24 * 4;
    let tail_needed = (96 - 24) * 4;
    let pcm_scan_end = rom.len().saturating_sub(tail_needed - 4);
    let pcm_first_word = PCM_PITCH_SLICE_WORDS[0];

    let mut dma_pool_offset: Option<usize> = None;
    let mut pcm_pitch_table_offset: Option<usize> = None;
    let mut psg_and_song: Option<(usize, usize, Revision)> = None;

    for (word_idx, chunk) in rom.chunks_exact(4).enumerate() {
        let word = u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
        if word != TM0CNT_L_ADDR && word != pcm_first_word && word != PSG_PITCH_FIRST_WORD {
            continue;
        }
        let idx = word_idx * 4;

        if dma_pool_offset.is_none()
            && word == TM0CNT_L_ADDR
            && idx < dma_limit
            && read_u32_le(rom, idx + 0x04) == Some(DMA1CNT_ADDR)
            && read_u32_le(rom, idx + 0x08) == Some(DMA1DAD_ADDR)
            && read_u32_le(rom, idx + 0x0C) == Some(FIFO_A_ADDR)
            && read_u32_le(rom, idx + 0x14) == Some(TIMER0_WORD)
            && read_u32_le(rom, idx + 0x18) == Some(DMA_CTRL_WORD)
            && read_u32_le(rom, idx + 0x28) == Some(TIMER1_WORD)
        {
            dma_pool_offset = Some(idx);
            if pcm_pitch_table_offset.is_some() && psg_and_song.is_some() {
                break;
            }
        } else if pcm_pitch_table_offset.is_none()
            && word == pcm_first_word
            && idx >= min_slice_off
            && idx < pcm_scan_end
            && matches_pcm_pitch_slice(rom, idx)
        {
            pcm_pitch_table_offset = Some(idx - min_slice_off);
            if dma_pool_offset.is_some() && psg_and_song.is_some() {
                break;
            }
        } else if psg_and_song.is_none()
            && word == PSG_PITCH_FIRST_WORD
            && rom.get(idx..idx + PSG_PITCH_PREFIX.len()) == Some(&PSG_PITCH_PREFIX[..])
        {
            if let Some(song_off) = idx.checked_add(0xC4) {
                if song_off.checked_add(36).is_some_and(|e| e <= rom.len()) {
                    if let Some(rev) = detect_revision(rom, song_off) {
                        psg_and_song = Some((idx, song_off, rev));
                        if dma_pool_offset.is_some() && pcm_pitch_table_offset.is_some() {
                            break;
                        }
                    }
                }
            }
        }
    }

    let dma_pool_offset = dma_pool_offset?;
    let pcm_pitch_table_offset = pcm_pitch_table_offset?;
    let (psg_pitch_table_offset, song_table_offset, revision) = match psg_and_song {
        Some(found) => found,
        None => find_psg_pitch_and_song_table(rom)?,
    };

    // Resolve literal-pool pointers to `pcm_pitch_table` (-> `music_pcm_table`) and, when
    // requested, `psg_pitch_hi` (-> `psg_inst_table`), checking the driver window around
    // `dma_pool_offset` first before falling back to a single full-ROM scan.
    let pcm_table_va = GBA_ROM_BASE.checked_add(u32::try_from(pcm_pitch_table_offset).ok()?)?;
    let psg_hi_va = if resolve_optional {
        psg_pitch_table_offset
            .checked_add(0x61)
            .and_then(|o| u32::try_from(o).ok())
            .and_then(|o| GBA_ROM_BASE.checked_add(o))
    } else {
        None
    };

    let win_start = dma_pool_offset.saturating_sub(0x4000) & !3usize;
    let win_end = dma_pool_offset.saturating_add(0x8000).min(rom.len());
    let (mut pcm_ref_and_music, mut psg_inst_table_offset) =
        find_table_refs_in_range(rom, win_start, win_end, pcm_table_va, psg_hi_va);

    if pcm_ref_and_music.is_none() || (psg_hi_va.is_some() && psg_inst_table_offset.is_none()) {
        let (full_pcm, full_psg) = find_table_refs_in_range(
            rom,
            0,
            rom.len(),
            pcm_table_va,
            if psg_inst_table_offset.is_some() {
                None
            } else {
                psg_hi_va
            },
        );
        if pcm_ref_and_music.is_none() {
            pcm_ref_and_music = full_pcm;
        }
        if psg_inst_table_offset.is_none() {
            psg_inst_table_offset = full_psg;
        }
    }

    let (pcm_pitch_ref_offset, music_pcm_table_offset) = pcm_ref_and_music?;

    // Optionally locate the SFX PCM sample table via the SOUNDCNT_H literal pool entry.
    let sfx_pcm_table_offset = if resolve_optional {
        find_sfx_pcm_table(rom, pcm_pitch_ref_offset)
    } else {
        None
    };

    Some(Detection {
        revision,
        dma_pool_offset,
        pcm_pitch_table_offset,
        pcm_pitch_ref_offset,
        psg_pitch_table_offset,
        song_table_offset,
        music_pcm_table_offset,
        sfx_pcm_table_offset,
        psg_inst_table_offset,
    })
}

#[inline]
fn matches_pcm_pitch_slice(rom: &[u8], slice_off: usize) -> bool {
    for (k, &expected) in PCM_PITCH_SLICE_WORDS.iter().enumerate().skip(1) {
        if read_u32_le(rom, slice_off + k * 4) != Some(expected) {
            return false;
        }
    }
    true
}

fn find_table_refs_in_range(
    rom: &[u8],
    start: usize,
    end: usize,
    pcm_table_va: u32,
    psg_hi_va: Option<u32>,
) -> (Option<(usize, usize)>, Option<usize>) {
    let Some(window) = rom.get(start..end) else {
        return (None, None);
    };
    let mut pcm_found: Option<(usize, usize)> = None;
    let mut psg_found: Option<usize> = None;

    for (word_idx, chunk) in window.chunks_exact(4).enumerate() {
        let word = u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
        if pcm_found.is_none() && word == pcm_table_va {
            let ref_off = start + word_idx * 4;
            if let Some(music_va) = ref_off.checked_add(4).and_then(|o| read_u32_le(rom, o)) {
                if let Some(music_off) = va_to_offset(music_va, rom.len()) {
                    pcm_found = Some((ref_off, music_off));
                    if psg_hi_va.is_none() || psg_found.is_some() {
                        break;
                    }
                }
            }
        } else if psg_found.is_none() && psg_hi_va == Some(word) {
            let ref_off = start + word_idx * 4;
            if let Some(inst_va) = ref_off.checked_sub(4).and_then(|o| read_u32_le(rom, o)) {
                if let Some(tbl_off) = va_to_offset(inst_va, rom.len()) {
                    psg_found = Some(tbl_off);
                    if pcm_found.is_some() {
                        break;
                    }
                }
            }
        }
    }

    (pcm_found, psg_found)
}

fn find_psg_pitch_and_song_table(rom: &[u8]) -> Option<(usize, usize, Revision)> {
    let mut pos = 0usize;
    while let Some(psg_off) = find_bytes(rom, &PSG_PITCH_PREFIX, pos) {
        if let Some(song_off) = psg_off.checked_add(0xC4) {
            if song_off.checked_add(36).is_some_and(|e| e <= rom.len()) {
                if let Some(rev) = detect_revision(rom, song_off) {
                    return Some((psg_off, song_off, rev));
                }
            }
        }
        pos = psg_off.saturating_add(1);
    }
    None
}

fn detect_revision(rom: &[u8], song_table_offset: usize) -> Option<Revision> {
    // Check word 6 of song 0:
    // - In Rev1 (6 channels), word 6 is the duration lookup table pointer (entries are small tick counts < 0x60).
    // - In Rev2 (8 channels), word 6 is PCM track channel 6 (starts with track opcode 0x60..=0x69).
    let w6 = read_u32_le(rom, song_table_offset.checked_add(6 * 4)?)?;
    let w6_off = va_to_offset(w6, rom.len())?;
    let first_word = read_u32_le(rom, w6_off)?;
    if first_word < 0x60 {
        Some(Revision::Rev1)
    } else if is_track_opcode(first_word) {
        // Verify word 8 is a valid ROM pointer (duration table).
        let w8 = read_u32_le(rom, song_table_offset.checked_add(8 * 4)?)?;
        let _ = va_to_offset(w8, rom.len())?;
        Some(Revision::Rev2)
    } else {
        None
    }
}

fn find_sfx_pcm_table(rom: &[u8], pcm_pitch_ref_offset: usize) -> Option<usize> {
    let start = pcm_pitch_ref_offset.saturating_sub(0x2000) & !3usize;
    let end = pcm_pitch_ref_offset.saturating_add(0x1000).min(rom.len());
    let window = rom.get(start..end)?;
    for (word_idx, chunk) in window.chunks_exact(4).enumerate() {
        if u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]) != SOUNDCNT_H_ADDR {
            continue;
        }
        let idx = start.checked_add(word_idx * 4)?;
        // Rev2 places SFX_PCM_TABLE at -0x14 (-20); Rev1 places it at -0x40 (-64).
        for delta in [20usize, 64usize] {
            if let Some(off) = idx.checked_sub(delta) {
                if let Some(va) = read_u32_le(rom, off) {
                    if let Some(tbl_off) = va_to_offset(va, rom.len()) {
                        return Some(tbl_off);
                    }
                }
            }
        }
    }
    None
}

pub(crate) fn is_track_opcode(word: u32) -> bool {
    matches!(word, 0x60 | 0x61 | 0x62 | 0x64 | 0x66 | 0x67 | 0x69)
}

pub(crate) fn va_to_offset(va: u32, rom_len: usize) -> Option<usize> {
    if va < GBA_ROM_BASE {
        return None;
    }
    let off = usize::try_from(va - GBA_ROM_BASE).ok()?;
    if off < rom_len {
        Some(off)
    } else {
        None
    }
}

pub(crate) fn read_u32_le(rom: &[u8], off: usize) -> Option<u32> {
    let bytes = rom.get(off..off.checked_add(4)?)?;
    Some(u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
}

pub(crate) fn find_bytes(haystack: &[u8], needle: &[u8], start: usize) -> Option<usize> {
    if needle.is_empty() || start >= haystack.len() {
        return None;
    }
    let slice = haystack.get(start..)?;
    if needle.len() > slice.len() {
        return None;
    }
    let first = needle[0];
    let last_idx = slice.len() - needle.len();
    let mut i = 0usize;
    while i <= last_idx {
        if slice[i] == first && slice.get(i..i + needle.len()) == Some(needle) {
            return Some(start + i);
        }
        i += 1;
    }
    None
}
