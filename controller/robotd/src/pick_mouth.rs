//! Runtime jaw scheduling, following xgoduck_runtime_arduino pick phase 0.4.
//! The 14 policy actions, their filters, HOME and gain remain independent.
pub const CLOSE_PHASE: f64 = 0.4;

pub fn opening(phase: f64) -> f64 {
    if phase.is_finite() && phase >= 0.0 && phase < CLOSE_PHASE { 1.0 } else { 0.0 }
}

/// Scripted pickup owns the jaw; other mouth owners resume outside that skill.
/// Held, homing, limp and sensor-fault states never receive a new jaw override.
pub fn resolve(driving: bool, scripted: Option<f64>, manual: f64,
               instrument_active: bool) -> Option<f64> {
    if !driving { None }
    else if scripted.is_some() { scripted }
    else if instrument_active { None }
    else { Some(manual) }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn open_on_descent_close_in_the_hold_before_rise() {
        for phase in [0.0, 0.2, 0.375, 0.399999] { assert_eq!(opening(phase),1.0); }
        for phase in [0.4, 0.425, 0.6, 0.699] { assert_eq!(opening(phase),0.0); }
    }
    #[test]
    fn invalid_phase_never_opens_the_jaw() {
        for phase in [f64::NAN, f64::INFINITY, -0.1] { assert_eq!(opening(phase),0.0); }
    }
    #[test]
    fn pick_closure_wins_over_trigger_and_instrument() {
        assert_eq!(resolve(true,Some(0.0),1.0,true),Some(0.0));
        assert_eq!(resolve(true,Some(1.0),0.0,false),Some(1.0));
    }
    #[test]
    fn stop_and_other_modes_release_scripted_ownership() {
        assert_eq!(resolve(false,Some(1.0),1.0,false),None);
        assert_eq!(resolve(true,None,0.25,false),Some(0.25));
        assert_eq!(resolve(true,None,0.25,true),None);
    }
}
