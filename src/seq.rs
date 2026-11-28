//! Track order list (`u32` command stream) and 3-byte pattern event decoders.

use core::iter::FusedIterator;

use crate::detect::read_u32_le;

/// Decoded command from a channel's 32-bit track order list.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TrackCmd {
    /// `0x60 <arg1> <arg2>`: 3-word control command.
    Cmd60 {
        /// First argument word.
        arg1: u32,
        /// Second argument word.
        arg2: u32,
    },
    /// `0x61`: End of track (silences channel).
    End,
    /// `0x62 <word_index>`: Unconditional jump/loop to `word_index` in the track order list.
    Jump {
        /// Target 32-bit word index within the track order list.
        word_index: u32,
    },
    /// `0x64 <pattern_va> <transpose> <repeat>`: Call/play a 3-byte pattern stream.
    PlayPattern {
        /// GBA ROM virtual address (`0x08xxxxxx`) of the pattern byte stream.
        pattern_va: u32,
        /// Signed semitone transpose offset applied to pattern notes.
        transpose: i32,
        /// Number of times to play the pattern before advancing.
        repeat: u32,
    },
    /// `0x66 <value>`: 2-word global/channel parameter command.
    SetParam66(u32),
    /// `0x67 <value>`: 2-word PSG stereo routing / `SOUNDCNT_L` command.
    SetStereoPan(u32),
    /// `0x69 <value>`: 2-word global/channel parameter command.
    SetParam69(u32),
}

/// Zero-allocation iterator over a channel's 32-bit track order list.
///
/// Stops automatically on [`TrackCmd::End`], [`TrackCmd::Jump`], unknown opcodes, or EOF.
#[derive(Debug, Clone)]
pub struct TrackIter<'a> {
    data: &'a [u8],
    pos: usize,
    done: bool,
}

impl<'a> TrackIter<'a> {
    /// Creates a new track order list iterator starting at byte offset 0 of `data`.
    #[must_use]
    pub const fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            pos: 0,
            done: false,
        }
    }

    #[inline]
    fn read_word(&self, rel_bytes: usize) -> Option<u32> {
        read_u32_le(self.data, self.pos.checked_add(rel_bytes)?)
    }
}

impl Iterator for TrackIter<'_> {
    type Item = TrackCmd;

    fn next(&mut self) -> Option<Self::Item> {
        if self.done {
            return None;
        }
        let Some(op) = self.read_word(0) else {
            self.done = true;
            return None;
        };
        match op {
            0x60 => {
                let (Some(arg1), Some(arg2)) = (self.read_word(4), self.read_word(8)) else {
                    self.done = true;
                    return None;
                };
                self.pos = self.pos.saturating_add(12);
                Some(TrackCmd::Cmd60 { arg1, arg2 })
            }
            0x61 => {
                self.pos = self.pos.saturating_add(4);
                self.done = true;
                Some(TrackCmd::End)
            }
            0x62 => {
                let Some(word_index) = self.read_word(4) else {
                    self.done = true;
                    return None;
                };
                self.pos = self.pos.saturating_add(8);
                self.done = true;
                Some(TrackCmd::Jump { word_index })
            }
            0x64 => {
                let (Some(pattern_va), Some(transpose_u32), Some(repeat)) =
                    (self.read_word(4), self.read_word(8), self.read_word(12))
                else {
                    self.done = true;
                    return None;
                };
                self.pos = self.pos.saturating_add(16);
                Some(TrackCmd::PlayPattern {
                    pattern_va,
                    transpose: transpose_u32 as i32,
                    repeat,
                })
            }
            0x66 => {
                let Some(val) = self.read_word(4) else {
                    self.done = true;
                    return None;
                };
                self.pos = self.pos.saturating_add(8);
                Some(TrackCmd::SetParam66(val))
            }
            0x67 => {
                let Some(val) = self.read_word(4) else {
                    self.done = true;
                    return None;
                };
                self.pos = self.pos.saturating_add(8);
                Some(TrackCmd::SetStereoPan(val))
            }
            0x69 => {
                let Some(val) = self.read_word(4) else {
                    self.done = true;
                    return None;
                };
                self.pos = self.pos.saturating_add(8);
                Some(TrackCmd::SetParam69(val))
            }
            _ => {
                self.done = true;
                None
            }
        }
    }
}

impl FusedIterator for TrackIter<'_> {}

/// Decoded event from a 3-byte pattern stream.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PatternEvent {
    /// Note-on event (`note < 0x60`).
    NoteOn {
        /// Pitch index (`0..=95`).
        note: u8,
        /// PSG instrument index (channels 0..3) or Music PCM sample index (channels 4..7).
        instrument: u8,
        /// Index into the song's duration lookup table.
        duration_idx: u8,
    },
    /// Rest / note-off event (`note == 0x60`).
    Rest {
        /// Associated instrument byte.
        instrument: u8,
        /// Index into the song's duration lookup table.
        duration_idx: u8,
    },
    /// Pattern terminator (`0x65`).
    EndOfPattern,
}

/// Zero-allocation iterator over a 3-byte pattern stream.
///
/// Stops cleanly on [`PatternEvent::EndOfPattern`] (`0x65`), out-of-range note bytes (`> 0x60`),
/// truncated events, or EOF.
#[derive(Debug, Clone)]
pub struct PatternIter<'a> {
    data: &'a [u8],
    pos: usize,
    done: bool,
}

impl<'a> PatternIter<'a> {
    /// Creates a new pattern iterator starting at byte offset 0 of `data`.
    #[must_use]
    pub const fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            pos: 0,
            done: false,
        }
    }
}

impl Iterator for PatternIter<'_> {
    type Item = PatternEvent;

    fn next(&mut self) -> Option<Self::Item> {
        if self.done {
            return None;
        }
        let Some(&note) = self.data.get(self.pos) else {
            self.done = true;
            return None;
        };
        if note == 0x65 {
            self.pos = self.pos.saturating_add(1);
            self.done = true;
            return Some(PatternEvent::EndOfPattern);
        }
        if note > 0x60 {
            self.done = true;
            return None;
        }
        let Some(&instrument) = self.pos.checked_add(1).and_then(|i| self.data.get(i)) else {
            self.done = true;
            return None;
        };
        let Some(&duration_idx) = self.pos.checked_add(2).and_then(|i| self.data.get(i)) else {
            self.done = true;
            return None;
        };
        self.pos = self.pos.saturating_add(3);
        if note == 0x60 {
            Some(PatternEvent::Rest {
                instrument,
                duration_idx,
            })
        } else {
            Some(PatternEvent::NoteOn {
                note,
                instrument,
                duration_idx,
            })
        }
    }
}

impl FusedIterator for PatternIter<'_> {}
