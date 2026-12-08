//! The staged counter shared by the Espressif watchdogs (timer-group MWDT, RTC WDT): four stages,
//! each with a timeout and an action, a counter that restarts on a feed, and a write-protect key.
//! Register layouts, clocks and what each action does stay with the device that owns the
//! watchdog; this module only counts and reports which stage expired.

/// The key both watchdogs take in their WPROTECT register (mwdt_ll.h `MWDT_LL_WKEY_VALUE`,
/// rwdt_ll.h `RWDT_LL_WDT_WKEY_VALUE`).
pub const WDT_KEY: u32 = 0x50d8_3aa1;

/// Behaviours the counter cannot take from documentation for every watchdog, chosen by its owner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StagePolicy {
    /// What follows the expiry of stage 3.
    pub after_last: AfterLastStage,
    /// What a stage whose action is OFF (0) does.
    pub off_stage: OffStage,
    /// Whether a zero timeout fires at once (`true`) or is reported as unverified.
    pub zero_timeout_fires: bool,
    /// `(action, counts)`: after a stage with this action expires, the next stage starts only once
    /// `counts` more watchdog clock cycles have passed.
    pub settle_after_action: Option<(u32, u64)>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AfterLastStage { WrapToFirst, Unverified }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OffStage { SkipWithoutCounting, Unverified }

/// What `advance` stopped on, if anything.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum StageStop {
    /// The owner asked to stop at an expiry (a reset).
    ByOwner,
    /// The policy declares the next behaviour unverified; the text says which.
    Unverified(String),
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct WatchdogStages {
    stage: usize,
    /// Watchdog clock cycles counted in the current stage.
    elapsed: u64,
    /// Source ticks not yet making a whole watchdog clock cycle.
    fraction: u64,
    /// Watchdog clock cycles still to pass before the current stage starts counting
    /// (`StagePolicy::settle_after_action`).
    settle: u64,
}

impl WatchdogStages {
    pub fn stage(&self) -> usize { self.stage }

    /// Back to stage 0 with nothing counted (a feed, or the watchdog being enabled or disabled).
    pub fn feed(&mut self) { *self = Self::default(); }

    /// Forget a partial prescaler count (a new prescaler value).
    pub fn clear_fraction(&mut self) { self.fraction = 0; }

    /// Count `ticks` of the source clock divided by `divisor` (non-zero), calling `on_expiry(stage,
    /// action)` for each stage that expires, in order. `on_expiry` returns `true` to stop counting
    /// there (the counter then stays at the next stage). `timeouts` and `actions` are per stage.
    pub fn advance(&mut self, ticks: u64, divisor: u64, timeouts: [u64; 4], actions: [u32; 4], policy: StagePolicy,
                   mut on_expiry: impl FnMut(usize, u32) -> bool) -> Option<StageStop> {
        debug_assert!(divisor != 0);
        let total = self.fraction + ticks;
        self.fraction = total % divisor;
        self.elapsed += total / divisor;
        loop {
            if self.settle > 0 {
                let taken = self.settle.min(self.elapsed);
                self.settle -= taken;
                self.elapsed -= taken;
                if self.settle > 0 { return None; }
            }
            if self.stage >= 4 {
                match policy.after_last {
                    AfterLastStage::WrapToFirst => self.stage = 0,
                    AfterLastStage::Unverified => return Some(StageStop::Unverified("stage 3 expired".into())),
                }
            }
            let (timeout, action) = (timeouts[self.stage], actions[self.stage]);
            if action == 0 {
                match policy.off_stage {
                    OffStage::SkipWithoutCounting => {
                        self.stage += 1;
                        if actions.iter().all(|&a| a == 0) { return None; }   // nothing would ever expire
                        continue;
                    }
                    OffStage::Unverified if self.elapsed >= timeout => {
                        return Some(StageStop::Unverified(format!("stage {} expired with action OFF", self.stage)));
                    }
                    OffStage::Unverified => return None,
                }
            }
            if timeout == 0 && !policy.zero_timeout_fires {
                return Some(StageStop::Unverified(format!("stage {} has a zero timeout", self.stage)));
            }
            if self.elapsed < timeout { return None; }
            self.elapsed -= timeout;
            let stage = self.stage;
            self.stage += 1;
            if let Some((settling_action, counts)) = policy.settle_after_action {
                if settling_action == action { self.settle = counts; }
            }
            if on_expiry(stage, action) { return Some(StageStop::ByOwner); }
        }
    }

    /// Source ticks until the counter next has something to report (an expiry, or an unverified
    /// case the policy names). Stages the policy skips, and the wrap after the last stage, are
    /// followed as `advance` follows them. `None` when nothing can expire.
    pub fn ticks_to_expiry(&self, divisor: u64, timeouts: [u64; 4], actions: [u32; 4], policy: StagePolicy) -> Option<u64> {
        if divisor == 0 { return None; }
        let mut stage = self.stage;
        // Four skipped stages and one wrap are enough to reach any stage that counts.
        for _ in 0..5 {
            if stage >= 4 {
                if policy.after_last != AfterLastStage::WrapToFirst { return None; }
                stage = 0;
            }
            if actions[stage] == 0 && policy.off_stage == OffStage::SkipWithoutCounting {
                stage += 1;
                continue;
            }
            let left = (self.settle + timeouts[stage]).saturating_sub(self.elapsed);
            return Some(left.saturating_mul(divisor).saturating_sub(self.fraction));
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const REPORT: StagePolicy = StagePolicy { after_last: AfterLastStage::Unverified, off_stage: OffStage::Unverified, zero_timeout_fires: false, settle_after_action: None };
    const SKIP_WRAP: StagePolicy = StagePolicy { after_last: AfterLastStage::WrapToFirst, off_stage: OffStage::SkipWithoutCounting, zero_timeout_fires: true, settle_after_action: None };

    #[test]
    fn stages_expire_in_order_and_one_long_advance_equals_many_short_ones() {
        let (timeouts, actions) = ([3, 5, 7, 9], [1, 1, 1, 1]);
        let mut long = WatchdogStages::default();
        let mut fired = Vec::new();
        long.advance(3 * 15, 3, timeouts, actions, SKIP_WRAP, |s, _| { fired.push(s); false });
        let mut short = WatchdogStages::default();
        let mut fired_short = Vec::new();
        for _ in 0..45 { short.advance(1, 3, timeouts, actions, SKIP_WRAP, |s, _| { fired_short.push(s); false }); }
        assert_eq!(fired, [0, 1, 2]);
        assert_eq!(fired, fired_short);
        assert_eq!(long, short);
    }

    #[test]
    fn the_owner_can_stop_at_an_expiry() {
        let mut w = WatchdogStages::default();
        let stop = w.advance(100, 1, [1, 1, 1, 1], [1, 3, 1, 1], REPORT, |_, action| action == 3);
        assert_eq!(stop, Some(StageStop::ByOwner));
        assert_eq!(w.stage(), 2);
    }

    #[test]
    fn the_policy_decides_what_unverified_cases_do() {
        let mut w = WatchdogStages::default();
        assert_eq!(w.advance(4, 1, [1, 1, 1, 1], [1, 1, 1, 1], REPORT, |_, _| false), Some(StageStop::Unverified("stage 3 expired".into())));
        let mut w = WatchdogStages::default();
        let mut fired = 0;
        assert_eq!(w.advance(6, 1, [1, 1, 1, 1], [1, 1, 1, 1], SKIP_WRAP, |_, _| { fired += 1; false }), None);
        assert_eq!(fired, 6, "wraps to stage 0");

        let mut w = WatchdogStages::default();
        assert_eq!(w.advance(1, 1, [1, 1, 1, 1], [1, 0, 1, 1], REPORT, |_, _| false), None);
        assert_eq!(w.advance(1, 1, [1, 1, 1, 1], [1, 0, 1, 1], REPORT, |_, _| false), Some(StageStop::Unverified("stage 1 expired with action OFF".into())));
        let mut w = WatchdogStages::default();
        let mut stages = Vec::new();
        w.advance(2, 1, [1, 5, 1, 1], [1, 0, 1, 0], SKIP_WRAP, |s, _| { stages.push(s); false });
        assert_eq!(stages, [0, 2], "an OFF stage is skipped without counting");

        let mut w = WatchdogStages::default();
        assert_eq!(w.advance(0, 1, [0, 1, 1, 1], [1, 1, 1, 1], REPORT, |_, _| false), Some(StageStop::Unverified("stage 0 has a zero timeout".into())));
    }

    #[test]
    fn ticks_to_expiry_accounts_for_the_divisor_and_the_partial_count() {
        let mut w = WatchdogStages::default();
        w.advance(5, 4, [10, 1, 1, 1], [1, 1, 1, 1], REPORT, |_, _| false);
        assert_eq!(w.ticks_to_expiry(4, [10, 1, 1, 1], [1, 1, 1, 1], REPORT), Some(35));
        assert_eq!(w.ticks_to_expiry(4, [10, 1, 1, 1], [0, 1, 1, 1], REPORT), Some(35), "an OFF stage's expiry is reported");
        assert_eq!(w.ticks_to_expiry(4, [10, 3, 1, 1], [0, 1, 1, 1], SKIP_WRAP), Some(7), "the next stage that counts");
        assert_eq!(w.ticks_to_expiry(4, [10, 1, 1, 1], [0, 0, 0, 0], SKIP_WRAP), None, "nothing can expire");
        let mut w = WatchdogStages::default();
        w.advance(4, 1, [1, 1, 1, 1], [1, 1, 1, 1], SKIP_WRAP, |_, _| false);
        assert_eq!(w.ticks_to_expiry(1, [1, 1, 1, 1], [1, 1, 1, 1], SKIP_WRAP), Some(1), "after the wrap");
        assert_eq!(w.ticks_to_expiry(1, [1, 1, 1, 1], [0, 1, 1, 0], SKIP_WRAP), Some(1), "skipping OFF stages at the wrap");
    }

    #[test]
    fn a_settling_action_delays_the_next_stage_and_its_deadline() {
        let policy = StagePolicy { settle_after_action: Some((2, 8)), ..SKIP_WRAP };
        let (timeouts, actions) = ([10, 5, 1, 1], [2, 1, 0, 0]);
        let mut w = WatchdogStages::default();
        let mut fired = Vec::new();
        w.advance(10, 1, timeouts, actions, policy, |s, _| { fired.push(s); false });
        assert_eq!(fired, [0], "the settling stage's action comes at its timeout");
        assert_eq!(w.ticks_to_expiry(1, timeouts, actions, policy), Some(13), "8 settling counts, then stage 1's 5");
        w.advance(12, 1, timeouts, actions, policy, |s, _| { fired.push(s); false });
        assert_eq!(fired, [0]);
        w.advance(1, 1, timeouts, actions, policy, |s, _| { fired.push(s); false });
        assert_eq!(fired, [0, 1]);
        let mut long = WatchdogStages::default();
        let mut once = Vec::new();
        long.advance(23, 1, timeouts, actions, policy, |s, _| { once.push(s); false });
        assert_eq!((once, long), (fired, w), "one long advance equals the short ones");
    }
}
