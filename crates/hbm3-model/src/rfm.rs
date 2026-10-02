//! RFM/ARFM accounting, JESD238B.01 §6.3.2.7 and Table 120.
//! These activity counters never service ordinary refresh obligations.
use crate::{device::BankKey, device_id::RfmParameters};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub(crate) struct RaaState {
    counts: BTreeMap<BankKey, u64>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RaaViolation {
    pub bank: BankKey,
    pub count: u64,
    pub initial_threshold: u64,
    pub maximum_threshold: u64,
    pub refresh_decrement: u64,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RaaLevelChangeViolation {
    pub bank: BankKey,
    pub count: u64,
    pub previous_level: u8,
    pub requested_level: u8,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RaaView {
    pub required: bool,
    pub level: u8,
    pub initial_threshold: Option<u64>,
    pub maximum_threshold: Option<u64>,
    pub refresh_decrement: Option<u64>,
    pub evidence: crate::contracts::RuleRef,
    /// Omitted banks have count zero.
    pub counts: Vec<(BankKey, u64)>,
}
impl RaaState {
    pub fn view(
        &self,
        level: u8,
        required: bool,
        parameters: Option<&RfmParameters>,
        evidence: crate::contracts::RuleRef,
    ) -> RaaView {
        RaaView {
            required,
            level,
            initial_threshold: parameters.map(|p| u64::from(p.initial_threshold)),
            maximum_threshold: parameters
                .map(|p| u64::from(p.initial_threshold) * u64::from(p.maximum_multiplier)),
            refresh_decrement: parameters
                .map(|p| u64::from(p.initial_threshold) / if p.decrement_half { 2 } else { 1 }),
            evidence,
            counts: self.counts.iter().map(|(b, n)| (*b, *n)).collect(),
        }
    }
    pub fn assess_activate(&self, bank: BankKey, p: &RfmParameters) -> Option<RaaViolation> {
        let count = self.counts.get(&bank).copied().unwrap_or(0);
        let initial_threshold = u64::from(p.initial_threshold);
        let maximum_threshold = initial_threshold * u64::from(p.maximum_multiplier);
        (count >= maximum_threshold).then_some(RaaViolation {
            bank,
            count,
            initial_threshold,
            maximum_threshold,
            refresh_decrement: initial_threshold / if p.decrement_half { 2 } else { 1 },
        })
    }
    pub fn increment(&mut self, bank: BankKey) {
        *self.counts.entry(bank).or_default() += 1;
    }
    pub fn decrement(&mut self, targets: &[BankKey], amount: u64) {
        for bank in targets {
            if let Some(count) = self.counts.get_mut(bank) {
                *count = count.saturating_sub(amount);
                if *count == 0 {
                    self.counts.remove(bank);
                }
            }
        }
    }
    pub fn nonzero_banks(&self) -> impl Iterator<Item = (BankKey, u64)> + '_ {
        self.counts.iter().map(|(bank, count)| (*bank, *count))
    }
    pub fn clear(&mut self) {
        self.counts.clear();
    }
}
