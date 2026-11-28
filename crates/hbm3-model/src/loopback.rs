//! JESD238B.01 section 6.8: AWORD and DWORD MISR/LFSR loopback test state.
//! Figure 68's Galois structure shifts toward bit 0 and feeds bit 0 back
//! into the top bit and every lower polynomial term, so one clock is
//! S' = (S >> 1) ^ (S0 ? taps : 0) ^ D, with WDR bit i as flip-flop i.
//! Tables 116/117/123 fix the bit order; lanes are logical signals, so lane
//! repair never moves a MISR bit (section 6.8.2 e).
use crate::pins::Logic;
use serde::{Deserialize, Serialize};

/// x^38 + x^6 + x^5 + x + 1 (section 6.8.1.1).
pub const AWORD_TAPS: u64 = 0x20_0000_0031;
/// x^40 + x^38 + x^21 + x^19 + 1 (section 6.8.1.2).
pub const DWORD_TAPS: u64 = 0xA0_0014_0000;
pub const AWORD_WIDTH: u32 = 38;
pub const DWORD_WIDTH: u32 = 40;
/// Section 6.8.2 i: rise bits 1, fall bits 0.
pub const AWORD_PRESET: u64 = 0x2A_AAAA_AAAA;
pub const DWORD_PRESET: u64 = 0xAA_AAAA_AAAA;
/// Table 117 / Table 123 AWORD lane order, most significant first.
pub const AWORD_LANES: [&str; 19] = [
    "R1", "R2", "R3", "R0", "R4", "R5", "R6", "R7", "R8", "R9", "ARFU", "C7", "C6", "C5", "C4",
    "C3", "C2", "C1", "C0",
];

/// A register value with a known mask (bit set = known).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct Word {
    pub value: u64,
    pub known: u64,
}
impl Word {
    pub const fn known(value: u64, width: u32) -> Self {
        let mask = (1u64 << width) - 1;
        Self {
            value: value & mask,
            known: mask,
        }
    }
    pub const fn unknown() -> Self {
        Self { value: 0, known: 0 }
    }
    pub fn bit(&self, i: u32) -> Logic {
        if self.known >> i & 1 == 0 {
            Logic::X
        } else if self.value >> i & 1 == 1 {
            Logic::One
        } else {
            Logic::Zero
        }
    }
    pub fn set(&mut self, i: u32, bit: Logic) {
        self.value &= !(1 << i);
        self.known &= !(1 << i);
        if let Some(b) = bit.known() {
            self.known |= 1 << i;
            self.value |= u64::from(b) << i;
        }
    }
    fn xor(self, other: Self) -> Self {
        let known = self.known & other.known;
        Self {
            value: (self.value ^ other.value) & known,
            known,
        }
    }
    /// Bitwise agreement of two candidate values: equal known bits stay.
    pub fn merge(self, other: Self) -> Self {
        let known = self.known & other.known & !(self.value ^ other.value);
        Self {
            value: self.value & known,
            known,
        }
    }
}
/// One autonomous clock of the Galois LFSR.
pub fn step(s: Word, width: u32, taps: u64) -> Word {
    let mask = (1u64 << width) - 1;
    let shifted = Word {
        value: s.value >> 1,
        known: (s.known >> 1) | (1 << (width - 1)),
    };
    let feedback = match s.bit(0) {
        Logic::One => Word::known(taps, width),
        Logic::Zero => Word::known(0, width),
        _ => Word {
            value: 0,
            known: mask & !taps,
        },
    };
    let mut out = shifted.xor(feedback);
    out.known &= mask;
    // The top bit has no shifted-in content: it is the feedback alone.
    if s.bit(0).known().is_none() {
        out.known &= !(1 << (width - 1));
    }
    out
}
/// One MISR clock: S' = step(S) ^ D.
pub fn compress(s: Word, data: Word, width: u32, taps: u64) -> Word {
    step(s, width, taps).xor(data)
}
/// DWORD lane within a byte: 0 = ECC/SEV, 1..=8 = DQ0..DQ7, 9 = DBI; its
/// Qk bit in the byte's 40-bit word (Table 116: Q0 most significant).
pub fn dword_bit(lane: u32, q: u32) -> u32 {
    4 * lane + (3 - q)
}
/// AWORD lane position p (0 = R1, Table 117 order) and edge (rise/fall).
pub fn aword_bit(position: u32, fall: bool) -> u32 {
    37 - 2 * position - u32::from(fall)
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RegisterStorage {
    /// Only UI4-7 are kept; reads repeat them (Table 19 note 2).
    SecondHalf,
    /// UI0-7 are kept; the WDR still reads UI4-7.
    All,
}
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct AwordConfig {
    pub enabled: bool,
    /// Bits [1:0]: 00 Preset, 01 Compare, 10 Register, 11 MISR (Table 119).
    pub mode: u8,
    /// Section 6.8.2 n: the first CK cycle after a Preset is not processed.
    pub filter_pending: bool,
}
/// Per-channel loopback state. Contents are unknown until preset or seeded.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct LoopbackState {
    pub dword: [Word; 8],
    /// Register mode with all-UI storage: the UI0-3 group of the most recent
    /// register write per byte.
    pub dword_first_half: [Option<Word>; 8],
    /// 10 sticky bits per byte, lane L at bit L (Table 123).
    pub dword_sticky: [Word; 8],
    pub aword: Word,
    /// 19 sticky bits, Table 123 order: position p at bit 18 - p.
    pub aword_sticky: Word,
    pub aword_config: AwordConfig,
    /// The last data capture that updated each MISR (tSMISR, Table 134).
    pub dword_updated: Option<crate::types::SimTime>,
    pub aword_updated: Option<crate::types::SimTime>,
    /// tCMISR: an AWORD_MISR_CONFIG update is valid from this time on.
    pub config_valid_at: Option<crate::types::SimTime>,
    /// Raw DBI/SEV lanes received for a loopback WRITE beat, keyed
    /// "transfer#index", until the beat is committed.
    #[serde(default)]
    pub raw_inputs: std::collections::BTreeMap<String, RawLanes>,
    /// WRITE data groups being assembled (4 bytes of one PC per transfer).
    #[serde(default)]
    pub write_groups: std::collections::BTreeMap<String, [Word; 4]>,
    /// READ output groups (UI0-3, UI4-7) per byte, fixed at the first beat.
    #[serde(default)]
    pub read_groups: std::collections::BTreeMap<String, [[Word; 2]; 4]>,
    /// Raw DBI/SEV of a produced loopback READ beat and its DPAR copy,
    /// keyed "transfer#index", until the pin outputs take them.
    #[serde(default)]
    pub read_raw: std::collections::BTreeMap<String, (RawLanes, crate::pins::Logic)>,
}
impl Default for LoopbackState {
    fn default() -> Self {
        Self {
            dword: [Word::unknown(); 8],
            dword_first_half: [None; 8],
            dword_sticky: [Word::unknown(); 8],
            aword: Word::unknown(),
            aword_sticky: Word::unknown(),
            aword_config: AwordConfig::default(),
            dword_updated: None,
            aword_updated: None,
            config_valid_at: None,
            raw_inputs: Default::default(),
            write_groups: Default::default(),
            read_groups: Default::default(),
            read_raw: Default::default(),
        }
    }
}
/// Raw DBI0-3 and SEV0-1 lanes of one pseudo channel in one UI.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RawLanes {
    pub dbi: u8,
    pub dbi_known: u8,
    pub sev: u8,
    pub sev_known: u8,
}
/// MR7 OP0: DWORD loopback enabled (Table 18).
pub fn enabled(mr7: u8) -> bool {
    mr7 & 1 != 0
}
/// The MR7 OP[5:3] DWORD modes (Table 18).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DwordMode {
    Preset,
    Lfsr,
    Register,
    Misr,
    Compare,
}
impl DwordMode {
    pub fn from_mr7(mr7: u8) -> Option<Self> {
        match (mr7 >> 3) & 7 {
            0 => Some(Self::Preset),
            1 => Some(Self::Lfsr),
            2 => Some(Self::Register),
            3 => Some(Self::Misr),
            4 => Some(Self::Compare),
            _ => None,
        }
    }
}
impl LoopbackState {
    /// MR7 OP[5:3] = 000: DWORD MISR preset and DWORD sticky cleared; the
    /// AWORD sticky becomes undefined (section 13.5.14).
    pub fn dword_preset(&mut self) {
        self.dword = [Word::known(DWORD_PRESET, DWORD_WIDTH); 8];
        self.dword_first_half = [None; 8];
        self.dword_sticky = [Word::known(0, 10); 8];
        self.aword_sticky = Word::unknown();
    }
    /// AWORD_MISR_CONFIG mode 00: AWORD preset, AWORD sticky cleared, first
    /// cycle filter armed; the DWORD sticky becomes undefined.
    pub fn aword_preset(&mut self) {
        self.aword = Word::known(AWORD_PRESET, AWORD_WIDTH);
        self.aword_sticky = Word::known(0, 19);
        self.aword_config.filter_pending = true;
        self.dword_sticky = [Word::unknown(); 8];
    }
    /// One WRITE data group (UI0-3 or UI4-7) of one byte in `mode`.
    pub fn dword_write_group(&mut self, mode: DwordMode, byte: usize, data: Word, first: bool) {
        let s = self.dword[byte];
        match mode {
            DwordMode::Preset | DwordMode::Lfsr => {}
            DwordMode::Register => {
                if first {
                    self.dword_first_half[byte] = Some(data);
                }
                self.dword[byte] = data;
            }
            DwordMode::Misr => {
                self.dword_first_half[byte] = None;
                self.dword[byte] = compress(s, data, DWORD_WIDTH, DWORD_TAPS);
            }
            DwordMode::Compare => {
                self.dword_first_half[byte] = None;
                let mut sticky = self.dword_sticky[byte];
                for lane in 0..10 {
                    let mut lane_result = sticky.bit(lane);
                    for q in 0..4 {
                        let bit = dword_bit(lane, q);
                        let mismatch = match (s.bit(bit).known(), data.bit(bit).known()) {
                            (Some(a), Some(b)) => Logic::from(a != b),
                            _ => Logic::X,
                        };
                        lane_result = sticky_or(lane_result, mismatch);
                    }
                    sticky.set(lane, lane_result);
                }
                self.dword_sticky[byte] = sticky;
                self.dword[byte] = step(s, DWORD_WIDTH, DWORD_TAPS);
            }
        }
    }
    /// The two output groups (UI0-3, UI4-7) of one byte for a READ.
    /// `storage` None = vendor choice unknown.
    pub fn dword_read(
        &self,
        mode: DwordMode,
        sticky: bool,
        byte: usize,
        storage: Option<RegisterStorage>,
    ) -> [Word; 2] {
        if sticky {
            // Each lane's sticky bit, static for the whole burst.
            let st = self.dword_sticky[byte];
            let mut out = Word::unknown();
            for lane in 0..10 {
                for q in 0..4 {
                    out.set(dword_bit(lane, q), st.bit(lane));
                }
            }
            return [out, out];
        }
        let s = self.dword[byte];
        match mode {
            // The state advances as each group is sent (Figure 71); the
            // caller commits one step per group.
            DwordMode::Lfsr => [s, step(s, DWORD_WIDTH, DWORD_TAPS)],
            DwordMode::Register => {
                let first = match (storage, self.dword_first_half[byte]) {
                    (Some(RegisterStorage::All), Some(f)) => f,
                    (None, Some(f)) => f.merge(s),
                    _ => s,
                };
                [first, s]
            }
            _ => [s, s],
        }
    }
    /// One AWORD CK cycle (rise and fall samples, 19 lanes each in Table 117
    /// position order, bit p = position p).
    pub fn aword_cycle(&mut self, rise: [Logic; 19], fall: [Logic; 19]) {
        if !self.aword_config.enabled {
            return;
        }
        if self.aword_config.filter_pending {
            self.aword_config.filter_pending = false;
            return;
        }
        let mut data = Word::known(0, AWORD_WIDTH);
        for p in 0..19 {
            data.set(aword_bit(p, false), rise[p as usize]);
            data.set(aword_bit(p, true), fall[p as usize]);
        }
        let s = self.aword;
        match self.aword_config.mode {
            0b00 => {}
            0b01 => {
                let mut sticky = self.aword_sticky;
                for p in 0..19 {
                    let mut lane = sticky.bit(18 - p);
                    for fall in [false, true] {
                        let bit = aword_bit(p, fall);
                        let mismatch = match (s.bit(bit).known(), data.bit(bit).known()) {
                            (Some(a), Some(b)) => Logic::from(a != b),
                            _ => Logic::X,
                        };
                        lane = sticky_or(lane, mismatch);
                    }
                    sticky.set(18 - p, lane);
                }
                self.aword_sticky = sticky;
                self.aword = step(s, AWORD_WIDTH, AWORD_TAPS);
            }
            0b10 => self.aword = data,
            _ => self.aword = compress(s, data, AWORD_WIDTH, AWORD_TAPS),
        }
    }
    /// Table 116: 320 bits, byte b at [40b+39:40b].
    pub fn dword_bits(&self) -> Vec<Logic> {
        (0..320)
            .map(|i| self.dword[i / 40].bit((i % 40) as u32))
            .collect()
    }
    pub fn load_dword_bits(&mut self, bits: &[Logic]) {
        for (i, bit) in bits.iter().enumerate().take(320) {
            self.dword[i / 40].set((i % 40) as u32, *bit);
        }
        self.dword_first_half = [None; 8];
    }
    pub fn aword_bits(&self) -> Vec<Logic> {
        (0..38).map(|i| self.aword.bit(i)).collect()
    }
    /// Table 123: DWORD0 bytes [39:0], AWORD [58:40], DWORD1 [98:59].
    pub fn sticky_bits(&self) -> Vec<Logic> {
        let mut bits = Vec::with_capacity(99);
        let (dword0, dword1) = self.dword_sticky.split_at(4);
        for byte in dword0 {
            bits.extend((0..10).map(|l| byte.bit(l)));
        }
        bits.extend((0..19).map(|i| self.aword_sticky.bit(i)));
        for byte in dword1 {
            bits.extend((0..10).map(|l| byte.bit(l)));
        }
        bits
    }
    /// WRST_n (section 13.3.4): MISR contents undefined, AWORD disabled; no
    /// defined sticky reset value.
    pub fn wrapper_reset(&mut self) {
        let dword_updated = self.dword_updated;
        let aword_updated = self.aword_updated;
        // A READ already in progress keeps sending, but its data are no
        // longer defined.
        let reads: std::collections::BTreeMap<_, _> = self
            .read_groups
            .keys()
            .map(|k| (k.clone(), [[Word::unknown(); 2]; 4]))
            .collect();
        *self = Self::default();
        self.dword_updated = dword_updated;
        self.aword_updated = aword_updated;
        self.read_groups = reads;
    }
}
/// A sticky bit stays 1 once set; X only while it is not yet known to be 1.
fn sticky_or(a: Logic, b: Logic) -> Logic {
    match (a, b) {
        (Logic::One, _) | (_, Logic::One) => Logic::One,
        (Logic::Zero, Logic::Zero) => Logic::Zero,
        _ => Logic::X,
    }
}
impl From<bool> for Logic {
    fn from(b: bool) -> Self {
        if b { Logic::One } else { Logic::Zero }
    }
}
