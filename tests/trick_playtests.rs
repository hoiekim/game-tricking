use game_tricking::{
    demo_scripts::DemoSequence,
    physics::ParkourWorld,
    tricks::{RecognizedTrick, TrickDetector, TrickPhase},
};

struct PlaytestSummary {
    entered_mid_trick: bool,
    entered_hand_plant: bool,
    min_time_scale: f32,
    max_flip_deg: f32,
    max_twist_deg: f32,
    peak_height: f32,
    min_torso_up_dot: f32,
    completed: Vec<RecognizedTrick>,
}

fn run_playtest(seq: DemoSequence, experience: f32) -> PlaytestSummary {
    let mut world = ParkourWorld::new();
    let mut detector = TrickDetector::new(experience);

    let real_dt = 1.0 / 60.0;
    let sim_dt = 1.0 / 60.0;
    let total_steps = ((seq.duration() + 0.8) / sim_dt) as usize;

    let mut summary = PlaytestSummary {
        entered_mid_trick: false,
        entered_hand_plant: false,
        min_time_scale: 1.0,
        max_flip_deg: 0.0,
        max_twist_deg: 0.0,
        peak_height: 0.0,
        min_torso_up_dot: 1.0,
        completed: Vec::new(),
    };

    for i in 0..total_steps {
        let t = i as f32 * sim_dt;
        let input = seq.sample_input(t);
        let telem = world.step(sim_dt, input);
        detector.update(real_dt, sim_dt, &telem, &input);

        if detector.is_mid_trick() {
            summary.entered_mid_trick = true;
        }
        if detector.phase == TrickPhase::HandPlantEntry {
            summary.entered_hand_plant = true;
        }
        summary.min_time_scale = summary.min_time_scale.min(detector.time_scale);
        summary.max_flip_deg = summary.max_flip_deg.max(detector.flip_deg);
        summary.max_twist_deg = summary.max_twist_deg.max(detector.twist_deg);
        summary.peak_height = summary.peak_height.max(telem.pelvis_pos[1]);
        summary.min_torso_up_dot = summary.min_torso_up_dot.min(telem.torso_up_dot);
    }

    summary.completed = detector
        .completed_history
        .iter()
        .map(|c| c.trick.clone())
        .collect();
    summary
}

#[test]
fn test_running_is_not_mid_trick() {
    let res = run_playtest(DemoSequence::RunOnly, 90.0);
    println!(
        "[RunOnly] mid_trick={}, min_time_scale={:.3}, max_flip={:.1}, max_twist={:.1}",
        res.entered_mid_trick, res.min_time_scale, res.max_flip_deg, res.max_twist_deg
    );
    assert!(
        !res.entered_mid_trick,
        "Running normally must NOT trigger mid-trick state"
    );
    assert!(
        (res.min_time_scale - 1.0).abs() < 0.01,
        "Running normally must keep time_scale at 1.0x"
    );
}

#[test]
fn test_experience_scales_slow_motion() {
    let low_exp = run_playtest(DemoSequence::Corkscrew, 10.0);
    let high_exp = run_playtest(DemoSequence::Corkscrew, 95.0);
    println!(
        "[SlowMo Scaling] exp=10 -> min_scale={:.3}x | exp=95 -> min_scale={:.3}x",
        low_exp.min_time_scale, high_exp.min_time_scale
    );
    assert!(low_exp.entered_mid_trick && high_exp.entered_mid_trick);
    assert!(
        high_exp.min_time_scale < low_exp.min_time_scale - 0.20,
        "Higher experience must slow time significantly more (exp10={:.3}, exp95={:.3})",
        low_exp.min_time_scale,
        high_exp.min_time_scale
    );
}

#[test]
fn test_corkscrew_playtest() {
    let res = run_playtest(DemoSequence::Corkscrew, 80.0);
    println!(
        "[Corkscrew] mid_trick={}, min_scale={:.3}x, flip={:.1} deg, twist={:.1} deg, peak_h={:.2}m, min_up={:.2}, completed={:?}",
        res.entered_mid_trick,
        res.min_time_scale,
        res.max_flip_deg,
        res.max_twist_deg,
        res.peak_height,
        res.min_torso_up_dot,
        res.completed
    );
    assert!(res.entered_mid_trick, "Corkscrew must trigger mid-trick slow-mo");
    assert!(res.min_time_scale < 0.35, "Slow-motion must engage during Corkscrew");
    assert!(
        res.completed.contains(&RecognizedTrick::Corkscrew),
        "Corkscrew limb sequence must produce a recognized Corkscrew (got {:?})",
        res.completed
    );
}

#[test]
fn test_cart_full_playtest() {
    let res = run_playtest(DemoSequence::CartFull, 80.0);
    println!(
        "[Cart-Full] mid_trick={}, hand_plant={}, min_scale={:.3}x, flip={:.1} deg, twist={:.1} deg, peak_h={:.2}m, min_up={:.2}, completed={:?}",
        res.entered_mid_trick,
        res.entered_hand_plant,
        res.min_time_scale,
        res.max_flip_deg,
        res.max_twist_deg,
        res.peak_height,
        res.min_torso_up_dot,
        res.completed
    );
    assert!(
        res.entered_hand_plant,
        "Bending over to plant hands on ground must trigger HandPlantEntry mid-trick state"
    );
    assert!(res.min_time_scale < 0.35, "Slow-motion must engage during Cart-Full");
    assert!(
        res.completed.contains(&RecognizedTrick::CartFull),
        "Cart-Full limb sequence must produce a recognized Cart-Full (got {:?})",
        res.completed
    );
}
