//! Table 93 upper bounds tRAS(max) and tPD(max), both 9 x tREFI (REF:11159,
//! REF:11309). A row stays open from ACT's activation edge until the bank
//! starts precharging (explicit PRE/PREab or the auto precharge start); the
//! device stays in power-down from PDE until PDX. Each is a controller
//! obligation that expires by time alone: elapsed time never fulfils it, and
//! refresh credit has no bearing on it.
//!
//! The bound is measured in base tREFI scaled by the Table 44 rate in force
//! (`progress` accrues rate x fs). With a constant rate this is exactly
//! 9 x effective tREFI; across a band change it is the project's declared
//! policy (the standard gives no conversion), the same phase reading as the
//! refresh accounting. Without a declared tREFI the bound has no deadline
//! and is never certified.
use crate::{device::BankKey, types::SimTime};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BoundKind {
    /// tRAS(max) of one bank.
    RowOpen(BankKey),
    /// tPD(max) of the channel (power-down covers both PCs).
    PowerDown,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DurationBound {
    pub id: u64,
    pub kind: BoundKind,
    /// The command that started it (ACT or PDE).
    pub origin: String,
    pub started: SimTime,
    /// The last instant at which fulfilment is in time; None without a
    /// declared tREFI.
    pub deadline: Option<SimTime>,
    progress: u128,
    anchor: u64,
    rate: u64,
}
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DurationBounds {
    next_id: u64,
    open: Vec<DurationBound>,
}
impl DurationBound {
    fn settle(&mut self, at: u64) {
        self.progress += u128::from(at.saturating_sub(self.anchor)) * u128::from(self.rate);
        self.anchor = at.max(self.anchor);
    }
    fn place(&mut self, limit: Option<u64>) {
        self.deadline = limit.map(|limit| {
            let left = u128::from(limit).saturating_sub(self.progress);
            let steps = left.div_ceil(u128::from(self.rate));
            SimTime(
                self.anchor
                    .saturating_add(u64::try_from(steps).unwrap_or(u64::MAX)),
            )
        });
    }
}
impl DurationBounds {
    pub fn open(&self) -> &[DurationBound] {
        &self.open
    }
    /// Start a bound at `at`; `limit` is 9 x base tREFI. Returns it for
    /// scheduling its audit. A kind already open keeps its first start.
    pub(crate) fn start(
        &mut self,
        kind: BoundKind,
        origin: &str,
        at: u64,
        rate: u64,
        limit: Option<u64>,
    ) -> Option<DurationBound> {
        if self.open.iter().any(|b| b.kind == kind) {
            return None;
        }
        let mut bound = DurationBound {
            id: self.next_id,
            kind,
            origin: origin.into(),
            started: SimTime(at),
            deadline: None,
            progress: 0,
            anchor: at,
            rate: rate.max(1),
        };
        bound.place(limit);
        self.next_id += 1;
        self.open.push(bound.clone());
        Some(bound)
    }
    /// The bound of `kind` ends at `at`. Returns it if it ended late (its
    /// audit has not yet reported it); an in-time end needs no report.
    pub(crate) fn end(&mut self, kind: BoundKind, at: u64) -> Option<DurationBound> {
        let index = self.open.iter().position(|b| b.kind == kind)?;
        let bound = self.open.remove(index);
        bound.deadline.filter(|d| at > d.0).map(|_| bound)
    }
    /// Reset or a destructive access: every open bound is withdrawn.
    pub(crate) fn cancel_all(&mut self) {
        self.open.clear();
    }
    /// The audit for `id` at `at`: the bound if it is still open and past
    /// its deadline (a stale audit after a rate change finds nothing).
    pub(crate) fn due(&mut self, id: u64, at: u64) -> Option<DurationBound> {
        let index = self
            .open
            .iter()
            .position(|b| b.id == id && b.deadline.is_some_and(|d| at > d.0))?;
        Some(self.open.remove(index))
    }
    /// A Table 44 rate change at `at`: open bounds keep their progress and
    /// accrue at the new rate. Returns the moved bounds for rescheduling.
    pub(crate) fn set_rate(
        &mut self,
        at: u64,
        rate: u64,
        limit: Option<u64>,
    ) -> Vec<DurationBound> {
        for bound in &mut self.open {
            bound.settle(at);
            bound.rate = rate.max(1);
            bound.place(limit);
        }
        self.open.clone()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn deadline_is_inclusive_and_rate_changes_keep_progress() {
        let mut b = DurationBounds::default();
        // 9 x tREFI = 90 fs at rate 1 from t = 10: deadline 100.
        let bound = b
            .start(BoundKind::PowerDown, "pde", 10, 1, Some(90))
            .unwrap();
        assert_eq!(bound.deadline, Some(SimTime(100)));
        assert!(b.end(BoundKind::PowerDown, 100).is_none());
        b.start(BoundKind::PowerDown, "pde", 10, 1, Some(90))
            .unwrap();
        assert!(b.end(BoundKind::PowerDown, 101).is_some());
        // Half the limit at rate 1, then rate 2: 45 left at 2 per fs.
        let bound = b
            .start(BoundKind::PowerDown, "pde", 0, 1, Some(90))
            .unwrap();
        let moved = b.set_rate(45, 2, Some(90));
        assert_eq!(moved[0].deadline, Some(SimTime(68)));
        assert!(b.due(bound.id, 68).is_none());
        assert!(b.due(bound.id, 69).is_some());
    }
}
