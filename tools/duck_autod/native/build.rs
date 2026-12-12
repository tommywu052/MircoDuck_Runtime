fn main() {
    let source="../../duck_map_navigation/upstream/autod__src__brain.rs";
    println!("cargo:rerun-if-changed={source}");
    let original=std::fs::read_to_string(source).unwrap();
    // Expose only the existing read-only state accessor for recording.
    // Keep upstream steering/safety unchanged; expose state selection and an
    // explicit goal for returning inside the operator's activity radius.
    let needle="    #[cfg(test)]\n    pub fn state(&self) -> State";
    let normalized=original.replace("\r\n","\n");
    assert_eq!(normalized.matches(needle).count(),1);
    let mut instrumented=normalized.replace(needle,"    pub fn state(&self) -> State");
    instrumented.push_str("\nimpl Brain { pub fn exercise_state(&mut self, state: State) { self.enter(state); } }\n");
    instrumented.push_str("\nimpl Brain { pub fn explore_toward(&mut self, goal: [f64; 2]) { self.enter(State::Wander); self.goal = Some(goal); self.bout = Bout::starting(self.here(), goal); } }\n");
    std::fs::write("brain_instrumented.rs",instrumented).unwrap();
}
