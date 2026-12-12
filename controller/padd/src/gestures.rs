//! Hardware-independent gesture recognition. All times are monotonic milliseconds.
const DOUBLE_MS: u64 = 300;
const HOLD_MS: u64 = 350;
const CHORD_MS: u64 = 140;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Button { A, X, Lb, Rb, Up }
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action { Pick, Roll, March, HopC1, Soma, Flamingo, Headstand, Tumble }
impl Action {
    pub fn skill(self) -> &'static str {
        match self {
            Self::Pick => "ground_pick", Self::Roll => "roulade", Self::March => "march",
            Self::HopC1 => "replica_hop_c1", Self::Soma => "soma_step",
            Self::Flamingo => "flamingo", Self::Headstand => "headstand_capture", Self::Tumble => "tumble",
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Tap { down_at: Option<u64>, released_at: Option<u64>, resolved: bool }
#[derive(Default)]
pub struct Gestures {
    down: [bool; 5], taps: [Tap; 2], bump: [Option<u64>; 2],
    bump_used: [bool; 2], chord: bool, blocked: bool,
    queued: Vec<Action>, roll_hold: bool,
}
impl Gestures {
    /// Forget pending actions. Held buttons must return to neutral before rearming.
    pub fn cancel(&mut self) {
        self.taps = [Tap::default(); 2]; self.bump = [None; 2]; self.bump_used = [false; 2];
        self.chord = false; self.queued.clear(); self.roll_hold = false; self.blocked = true;
    }
    /// Sampled levels also clear a lost release after device reconnect.
    pub fn synchronize(&mut self, levels: [bool; 5]) {
        if self.blocked {
            self.down = levels;
            if !levels.iter().any(|v| *v) { self.blocked = false; }
        }
    }
    pub fn rolling(&self) -> bool { self.roll_hold && !self.blocked && self.down[1] }
    pub fn edge(&mut self, button: Button, pressed: bool, now: u64) {
        let i = match button { Button::A=>0, Button::X=>1, Button::Lb=>2, Button::Rb=>3, Button::Up=>4 };
        if self.down[i] == pressed { return; } // repeat events never become double taps
        self.down[i] = pressed;
        if self.blocked { return; }
        if i < 2 {
            let t = &mut self.taps[i];
            if pressed {
                if t.released_at.is_some_and(|at| now.saturating_sub(at) <= DOUBLE_MS) {
                    *t = Tap { down_at: Some(now), released_at: None, resolved: true };
                    self.queued.push(if i==0 { Action::Flamingo } else { Action::Tumble });
                    if i==1 { self.roll_hold=false; }
                } else {
                    // A late second press cannot erase an already due single tap.
                    if t.released_at.is_some() {
                        self.queued.push(if i==0 { Action::Pick } else { Action::Roll });
                    }
                    *t=Tap { down_at:Some(now), ..Tap::default() };
                }
            } else {
                if !t.resolved && t.down_at.is_some() { t.released_at=Some(now); }
                else { *t=Tap::default(); }
                if i==1 { self.roll_hold=false; }
            }
        } else if i < 4 {
            let b=i-2; let other=1-b;
            if pressed && !self.chord {
                if self.down[other+2] {
                    // A late chord must not add a jump to an already fired march.
                    if !self.bump_used[other] && self.bump[other].is_some_and(|at| now.saturating_sub(at)<=CHORD_MS) {
                        self.queued.push(Action::Soma);
                    }
                    self.chord=true; self.bump=[None;2]; self.bump_used=[true;2];
                } else { self.bump[b]=Some(now); self.bump_used[b]=false; }
            }
            if !self.down[2] && !self.down[3] && self.chord {
                self.chord=false; self.bump_used=[false;2];
            }
        } else if pressed { self.queued.push(Action::Headstand); }
    }
    pub fn poll(&mut self, now: u64) -> Vec<Action> {
        if self.blocked { return Vec::new(); }
        for i in 0..2 {
            let t=&mut self.taps[i];
            let due = t.released_at.is_some_and(|at| now.saturating_sub(at)>DOUBLE_MS)
                || (self.down[i] && !t.resolved && t.down_at.is_some_and(|at| now.saturating_sub(at)>=HOLD_MS));
            if due {
                self.queued.push(if i==0 { Action::Pick } else { Action::Roll });
                t.released_at=None; t.resolved=true;
                if i==1 { self.roll_hold=self.down[i]; }
            }
            if self.bump[i].is_some_and(|at| now.saturating_sub(at)>=CHORD_MS) && !self.bump_used[i] {
                self.queued.push(if i==0 { Action::March } else { Action::HopC1 });
                self.bump[i]=None; self.bump_used[i]=true;
            }
        }
        // Conflicting actions in a single polling frame must not run back-to-back.
        if self.queued.len() > 1 { self.cancel(); return Vec::new(); }
        std::mem::take(&mut self.queued)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test] fn all_six_names() {
        assert_eq!([Action::March,Action::HopC1,Action::Soma,Action::Flamingo,Action::Headstand,Action::Tumble].map(Action::skill),
            ["march","replica_hop_c1","soma_step","flamingo","headstand_capture","tumble"]);
    }
    #[test] fn singles_wait_for_double_window() {
        for (b,a) in [(Button::A,Action::Pick),(Button::X,Action::Roll)] {
            let mut g=Gestures::default();g.edge(b,true,0);g.edge(b,false,40);
            assert!(g.poll(340).is_empty());assert_eq!(g.poll(341),vec![a]);assert!(g.poll(500).is_empty());
        }
    }
    #[test] fn double_does_not_fire_single_or_hold_repeat() {
        for (b,a) in [(Button::A,Action::Flamingo),(Button::X,Action::Tumble)] {
            let mut g=Gestures::default();g.edge(b,true,0);g.edge(b,false,40);g.edge(b,true,180);
            assert_eq!(g.poll(180),vec![a]);assert!(g.poll(900).is_empty());assert!(!g.rolling());
            g.edge(b,false,950);assert!(g.poll(1500).is_empty());
        }
    }
    #[test] fn repeated_down_is_not_double() {
        let mut g=Gestures::default();g.edge(Button::A,true,0);g.edge(Button::A,true,90);
        assert_eq!(g.poll(350),vec![Action::Pick]);assert!(g.poll(999).is_empty());
    }
    #[test] fn x_hold_retains_original_roll_chain_after_decision() {
        let mut g=Gestures::default();g.edge(Button::X,true,0);assert!(!g.rolling());
        assert_eq!(g.poll(350),vec![Action::Roll]);assert!(g.rolling());
        g.edge(Button::X,false,500);assert!(!g.rolling());
    }
    #[test] fn chord_in_either_order_only_soma() {
        for (a,b) in [(Button::Lb,Button::Rb),(Button::Rb,Button::Lb)] {
            let mut g=Gestures::default();g.edge(a,true,0);g.edge(b,true,90);
            assert_eq!(g.poll(90),vec![Action::Soma]);assert!(g.poll(700).is_empty());
            g.edge(a,false,710);g.edge(a,true,720);assert!(g.poll(900).is_empty());
            g.edge(a,false,910);g.edge(b,false,920);
            g.edge(Button::Rb,true,1000);assert_eq!(g.poll(1140),vec![Action::HopC1]);
        }
    }
    #[test] fn individual_bumpers_once() {
        for (b,a) in [(Button::Lb,Action::March),(Button::Rb,Action::HopC1)] {
            let mut g=Gestures::default();g.edge(b,true,0);g.edge(b,false,50);
            assert!(g.poll(139).is_empty());assert_eq!(g.poll(140),vec![a]);assert!(g.poll(500).is_empty());
        }
    }
    #[test] fn late_chord_never_triggers_second_action() {
        let mut g=Gestures::default();g.edge(Button::Lb,true,0);assert_eq!(g.poll(140),vec![Action::March]);
        g.edge(Button::Rb,true,250);assert!(g.poll(700).is_empty());
    }
    #[test] fn separate_bumper_taps_are_not_chord() {
        let mut g=Gestures::default();g.edge(Button::Lb,true,0);g.edge(Button::Lb,false,20);g.edge(Button::Rb,true,90);
        assert!(g.poll(230).is_empty()); // ambiguous batch is discarded, not replayed
        assert!(g.poll(500).is_empty());
    }
    #[test] fn dpad_up_is_one_shot_even_when_held() {
        let mut g=Gestures::default();g.edge(Button::Up,true,0);
        assert_eq!(g.poll(0),vec![Action::Headstand]);assert!(g.poll(4000).is_empty());
    }
    #[test] fn cancellation_and_reconnect_require_release() {
        let mut g=Gestures::default();g.edge(Button::Rb,true,0);g.cancel();
        g.synchronize([false,false,false,true,false]);assert!(g.poll(500).is_empty());
        g.synchronize([false;5]);assert!(g.poll(510).is_empty());
        g.edge(Button::Rb,true,600);assert_eq!(g.poll(740),vec![Action::HopC1]);
    }
    #[test] fn cancel_pending_single_does_not_replay() {
        let mut g=Gestures::default();g.edge(Button::A,true,0);g.edge(Button::A,false,50);g.cancel();g.synchronize([false;5]);
        assert!(g.poll(900).is_empty());
    }
    #[test] fn late_second_tap_preserves_first_single() {
        let mut g=Gestures::default();g.edge(Button::A,true,0);g.edge(Button::A,false,20);g.edge(Button::A,true,400);
        assert_eq!(g.poll(400),vec![Action::Pick]);g.edge(Button::A,false,440);
        assert_eq!(g.poll(741),vec![Action::Pick]);
    }
}
