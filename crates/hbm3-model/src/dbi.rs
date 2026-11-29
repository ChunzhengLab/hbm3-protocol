//! Byte-wise DBIac encoder shared by logical parity and READ pin output.
use crate::{memory::Beat, pins::Logic};
use serde::{Deserialize, Serialize};
#[derive(Debug, Clone, Serialize, Deserialize)]
pub(crate) struct DbiEncoder {
    pub last: Beat,
    pub last_dbi: [Logic; 4],
}
impl Default for DbiEncoder {
    fn default() -> Self {
        Self {
            last: Beat {
                value: 0,
                known_mask: u32::MAX,
                ..Default::default()
            },
            last_dbi: [Logic::Zero; 4],
        }
    }
}
impl DbiEncoder {
    pub fn encode(&mut self, beat: Beat, enabled: bool) -> (Beat, [Logic; 4]) {
        let mut encoded = beat;
        if enabled {
            for byte in 0..4 {
                let shift = byte * 8;
                let mask = 0xffu32 << shift;
                let comparable = (self.last.known_mask & beat.known_mask & mask) >> shift;
                let fixed = (((self.last.value ^ beat.value) >> shift) & comparable).count_ones();
                let uncertain = 8 - comparable.count_ones();
                let mut choice = None;
                let mut ambiguous = false;
                for count in fixed..=fixed + uncertain {
                    for prior in [false, true] {
                        if self.last_dbi[byte]
                            .known()
                            .is_some_and(|known| known != prior)
                        {
                            continue;
                        }
                        let invert = count > 4 || (count == 4 && prior);
                        if choice.is_some_and(|previous| previous != invert) {
                            ambiguous = true;
                        }
                        choice = Some(invert);
                    }
                }
                // Some count/prior pair always matches, so `choice` is set;
                // without one the byte stays unknown, as when ambiguous.
                if ambiguous || choice.is_none() {
                    encoded.known_mask &= !mask;
                    encoded.value &= !mask;
                    self.last_dbi[byte] = Logic::X;
                } else if let Some(invert) = choice {
                    self.last_dbi[byte] = if invert { Logic::One } else { Logic::Zero };
                    if invert {
                        encoded.value ^= mask & encoded.known_mask;
                    }
                }
            }
        } else {
            self.last_dbi = [Logic::Zero; 4];
        }
        self.last = encoded;
        (encoded, self.last_dbi)
    }
}
