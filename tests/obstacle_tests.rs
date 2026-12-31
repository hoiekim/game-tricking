//! Running into things: every kind of outcome of the named runs in `obstacle_cases`.

use game_tricking::{
    character::RigBone,
    falling::FallPhase,
    obstacle_cases::{ObstacleCase, Pace, COURSES, DT},
    physics::{BodyPart, LimbInput, ParkourWorld},
    walls::{AtWall, SQUARE_ON},
};
use rapier3d::prelude::Vector;

/// What becomes of a run into an obstacle.
#[derive(Debug)]
struct Outcome {
    /// Fastest movement towards the obstacle before the hit, and away from it afterwards (m/s).
    speed: f32,
    rebound: f32,
    stumbled: bool,
    fell: bool,
    /// Deepest that any visible part went into anything (m).
    depth: f32,
    /// Most that the hips rose above where they were (m).
    rise: f32,
    /// Farthest that the hips got past the obstacle's face (m).
    past: f32,
    end_up: f32,
    end_speed: f32,
    /// Highest a hand was in front of the shoulders right before the hit (m above the hips).
    hands: f32,
}

fn run(name: &str) -> Outcome {
    let case = ObstacleCase::find(name).unwrap_or_else(|| panic!("no case {name}"));
    let c = case.course;
    let mut w = case.start();
    let mut o = Outcome {
        speed: 0.0, rebound: 0.0, stumbled: false, fell: false, depth: 0.0, rise: 0.0, past: f32::MIN,
        end_up: 0.0, end_speed: 0.0, hands: f32::MIN,
    };
    let start = w.compute_telemetry().pelvis_pos[1];
    for _ in 0..(case.seconds() / DT) as usize {
        let t = w.step(DT, case.input());
        // Towards the face of the obstacle.
        let v = -(t.pelvis_vel[0] * c.normal[0] + t.pelvis_vel[2] * c.normal[1]);
        let gone = -((t.pelvis_pos[0] - c.at[0]) * c.normal[0] + (t.pelvis_pos[2] - c.at[1]) * c.normal[1]);
        if w.collisions.hit.is_none() {
            o.speed = o.speed.max(v);
            let j = w.rendered_bones().joints();
            let hands = j[RigBone::LeftHand as usize].y.min(j[RigBone::RightHand as usize].y);
            o.hands = hands - j[RigBone::Pelvis as usize].y;
        } else {
            o.rebound = o.rebound.max(-v);
        }
        o.stumbled |= t.fall_phase == FallPhase::Recovering;
        o.fell |= matches!(t.fall_phase, FallPhase::Bracing | FallPhase::Limp);
        o.depth = o.depth.max(w.visible_depth_in_obstacles());
        // (Falling over a barrel, the hips go up while the trunk goes down.)
        if !o.fell {
            o.rise = o.rise.max(t.pelvis_pos[1] - start);
        }
        o.past = o.past.max(gone);
        (o.end_up, o.end_speed) = (t.torso_up_dot, t.speed_horiz);
    }
    println!("{name}: {o:.2?}");
    o
}

/// Tall things that nobody gets over.
const SOLID: [&str; 5] = ["crate", "container", "wall", "column", "rail"];

#[test]
fn a_walk_into_something_tall_stops_on_its_feet() {
    for course in SOLID.into_iter().chain(["barrel"]) {
        let o = run(&format!("{course}-walk"));
        assert!(!o.stumbled && !o.fell, "{course}: nobody loses balance at a walk");
        assert!(o.end_up > 0.98 && o.end_speed < 0.15, "{course}: stands still at it");
        assert!(o.past < 0.0, "{course}: stays in front of it");
    }
}

#[test]
fn a_jog_into_something_tall_bumps_back_and_is_caught() {
    for course in SOLID.into_iter().chain(["barrel"]) {
        let o = run(&format!("{course}-jog"));
        assert!(o.speed > 1.8, "{course}: comes in at a jog");
        assert!(o.rebound > 0.05, "{course}: is pushed back");
        assert!(o.stumbled && !o.fell, "{course}: a few steps to find its feet, no fall");
        assert!(o.end_up > 0.9, "{course}: stands again");
    }
}

/// The start of a case with the trunk pushed by a few mm/s.
fn nudged(case: &ObstacleCase, nudge: f32) -> ParkourWorld {
    let mut w = case.start();
    let torso = w.part_handle(BodyPart::Torso);
    let v = *w.rigid_body_set[torso].linvel() + Vector::new(0.6, 0.2, 1.0) * 0.001 * nudge;
    w.rigid_body_set[torso].set_linvel(v, true);
    w
}

/// How a sprint into something tall went on.
struct Thrown {
    /// Fastest away from it, and how far the hips went back from where they were closest (m/s, m).
    rebound: f32,
    back: f32,
    /// From the hit until it lay on the floor (s).
    down: f32,
    /// How much farther from it the head ended than the hips (m).
    head: f32,
}

/// Plays a sprint against a face with this normal until 1 s after the fall.
fn thrown_back(what: &str, mut w: ParkourWorld, input: LimbInput, normal: [f32; 2], hz: f32) -> Thrown {
    let n = Vector::new(normal[0], 0.0, normal[1]);
    let away = |w: &ParkourWorld, p: BodyPart| w.rigid_body_set[w.part_handle(p)].translation().dot(&n);
    let (mut hit, mut fell, mut lands) = (None, None, false);
    let (mut rebound, mut back, mut closest) = (0.0_f32, 0.0, f32::MAX);
    for f in 0..(4.0 * hz) as usize {
        let t = w.step(1.0 / hz, input);
        let now = f as f32 / hz;
        let vel = w.compute_com_state().1;
        assert!(vel.norm() < 7.0, "{what}: something hurls the body away");
        if hit.is_none() && w.collisions.hit.is_some() {
            hit = Some(now);
        }
        let Some(hit) = hit else { continue };
        assert!(t.fall_phase != FallPhase::None || now - hit < 0.25, "{what}: must not stay up");
        if !lands {
            rebound = rebound.max(vel.dot(&n));
            closest = closest.min(away(&w, BodyPart::Pelvis));
            back = away(&w, BodyPart::Pelvis) - closest;
            lands = t.pelvis_pos[1] < 0.30;
        }
        if t.fall_phase == FallPhase::Limp {
            fell.get_or_insert(now);
        }
        if fell.is_some_and(|fell| now > fell + 1.0) {
            break;
        }
    }
    let down = fell.unwrap_or_else(|| panic!("{what}: must fall")) - hit.unwrap();
    Thrown { rebound, back, down, head: away(&w, BodyPart::Head) - away(&w, BodyPart::Pelvis) }
}

#[test]
fn a_sprint_into_something_tall_bounces_back_and_falls_every_time() {
    for course in SOLID.into_iter().chain(["barrel", "wall_slant"]) {
        let case = ObstacleCase::find(&format!("{course}-sprint")).unwrap();
        for (nudge, hz) in (-5..=5).flat_map(|i| [(i as f32, 60.0), (i as f32, 120.0)]) {
            let what = format!("{course}, nudged by {nudge}, {hz} Hz");
            let t = thrown_back(&what, nudged(&case, nudge), case.input(), case.course.normal, hz);
            // Somebody who runs into a wall at 5.8 m/s keeps less than half of that.
            assert!((0.5..2.9).contains(&t.rebound), "{what}: comes back at {:.1} m/s", t.rebound);
            assert!(t.down < 1.6, "{what}: down after {:.1} s", t.down);
            assert!(t.back > 0.2, "{what}: the hips come back only {:.2} m", t.back);
            assert!(t.head > 0.0, "{what}: goes over backwards, the head is {:.2} m behind the hips", t.head);
        }
    }
}

#[test]
fn a_sprint_into_the_crate_steps_back_and_lands_hips_first_from_every_start() {
    // It used to sink to its knees or end on its side from some starts, and to land on its head.
    let case = ObstacleCase::find("crate-sprint").unwrap();
    let away = |w: &ParkourWorld| {
        let p = w.rigid_body_set[w.part_handle(BodyPart::Pelvis)].translation();
        p.x * case.course.normal[0] + p.z * case.course.normal[1]
    };
    let (mut head_first, mut backs) = (0, vec![]);
    for i in -40..=40 {
        let nudge = 0.125 * i as f32;
        let mut w = nudged(&case, nudge);
        let (mut deepest, mut nearest, mut hips, mut head) = (0.0_f32, f32::MAX, None, None);
        for frame in 0..180 {
            w.step(1.0 / 60.0, case.input());
            let bones = w.rendered_bones();
            deepest = deepest.max(-bones.lowest_skin());
            if w.collisions.hit.is_some() {
                nearest = nearest.min(away(&w));
                let skin = bones.skin_heights();
                if skin[0].min(skin[1]) < 0.035 {
                    hips.get_or_insert(frame);
                }
                if skin[4] < 0.03 {
                    head.get_or_insert(frame);
                }
            }
        }
        assert!(deepest < 0.078, "nudged by {nudge}: skin {:.1} cm below the floor", 100.0 * deepest);
        let chest = w.rigid_body_set[w.part_handle(BodyPart::Torso)].rotation() * -Vector::z();
        assert!(chest.y > 0.71, "nudged by {nudge}: it doesn't end on its back, the chest points {:.2} up", chest.y);
        head_first += head.is_some_and(|h| hips.is_none_or(|l| h < l)) as usize;
        backs.push(away(&w) - nearest);
    }
    backs.sort_by(f32::total_cmp);
    println!("head first {head_first}, back {:.2} to {:.2}, middle {:.2} m", backs[0], backs[80], backs[40]);
    assert!(head_first <= 4, "the head lands before the hips from {head_first} of 81 starts");
    assert!(backs[0] > 0.5 && backs[40] > 1.0, "comes back only {:.2} m, {:.2} m in the middle", backs[0], backs[40]);
}

#[test]
fn a_sprint_throws_back_from_any_stride_and_a_little_off_straight() {
    let (mut back, mut over) = (vec![], 0);
    for course in SOLID.into_iter().filter(|c| *c != "rail").chain(["barrel"]) {
        let c = ObstacleCase::find(&format!("{course}-sprint")).unwrap().course;
        for (i, off) in (0..8).flat_map(|i| [-12.0_f32, 0.0, 12.0].map(|off| (i, off))) {
            let (sin, cos) = off.to_radians().sin_cos();
            let d = [c.dir[0] * cos - c.dir[1] * sin, c.dir[0] * sin + c.dir[1] * cos];
            let (stick, from) = (if i % 2 == 0 { 1.0 } else { 0.72 }, 4.0 + 0.23 * i as f32);
            let input = LimbInput { move_dir: [d[0] * stick, -d[1] * stick], ..Default::default() };
            let w = ParkourWorld::with_running_start([c.at[0] - d[0] * from, c.at[1] - d[1] * from], input, 2.5);
            let t = thrown_back(&format!("{course}, {off} degrees off, stick {stick}, from {from:.2} m"), w, input, c.normal, 60.0);
            back.push(t.back);
            over += (t.head > 0.0) as usize;
        }
    }
    back.sort_by(f32::total_cmp);
    let middle = back[back.len() / 2];
    assert!(middle > 0.4, "half of them come back only {middle:.2} m");
    assert!(over * 10 > back.len() * 8, "only {over} of {} go over backwards", back.len());
}

/// Hoie, 2026-12-29: catch itself after brushes and low trips at full speed ("Yes, save those").
#[test]
fn a_brush_or_a_low_trip_at_a_run_can_be_caught() {
    // Knee high at a sprint is still too much for anybody.
    for name in ["pallets-sprint", "plinth-sprint"] {
        let o = run(name);
        assert!(o.fell, "{name}: legs swept away at full speed end in a fall");
        let past = if name.starts_with("plinth") { -0.3 } else { 0.2 };
        assert!(o.past > past, "{name}: forward, over what caught it");
    }
    for (name, most) in [("pallet-sprint", 7), ("ramp_side-jog", 9), ("plinth-jog", 4), ("crate_angled-sprint", 5), ("wall_angled-sprint", 3)] {
        let case = ObstacleCase::find(name).unwrap();
        let fell = (0..20).filter(|i| {
            // From one side of the line to the other and a little nearer or farther.
            let (off, early) = (0.012 * *i as f32 - 0.114, 0.015 * (i * 7 % 20) as f32 - 0.14);
            let [dx, dz] = case.course.dir;
            let back = case.pace.speed() * (case.arrival() + early);
            let from = [case.course.at[0] - dx * back - dz * off, case.course.at[1] - dz * back + dx * off];
            let mut w = ParkourWorld::with_running_start(from, case.input(), 2.5);
            (0..((case.arrival() + 1.5) / DT) as usize).any(|_| w.step(DT, case.input()).fall_phase == FallPhase::Limp)
        });
        let fell = fell.count();
        println!("{name}: fell {fell} of 20");
        assert!(fell <= most, "{name}: falls {fell} times in 20");
    }
}

/// A save comes from the feet. Nothing lifts the body in front of an edge that no foot stands on.
#[test]
fn nobody_who_trips_over_the_plinth_hangs_in_the_air() {
    let case = ObstacleCase::find("plinth-jog").unwrap();
    for nudge in -5..=5 {
        let mut w = nudged(&case, nudge as f32);
        let start = w.compute_telemetry().pelvis_pos[1];
        let mut hangs = 0.0;
        for _ in 0..((case.arrival() + 1.5) / DT) as usize {
            let t = w.step(DT, case.input());
            let up = t.left_foot_pos[1].min(t.right_foot_pos[1]) > 0.15 && t.pelvis_pos[1] > start + 0.05;
            hangs = if up { hangs + DT } else { 0.0 };
            assert!(hangs < 0.15, "nudged by {nudge}: hangs in the air for {hangs:.2} s");
        }
    }
}

#[test]
fn a_walk_or_a_jog_lifts_the_feet_over_low_things() {
    // The foot is somewhere else in its stride from every distance. A jog goes over one pallet too.
    const WALKS: [f32; 3] = [0.2, 0.25, 0.3];
    for (name, sticks) in [("pallet", WALKS), ("ramp_side", WALKS), ("pallets", WALKS), ("pallet", [0.35, 0.4, 0.5])] {
        let c = COURSES.iter().find(|c| c.name == name).unwrap();
        for (stick, i) in sticks.into_iter().flat_map(|s| (0..8).map(move |i| (s, i))) {
            let input = LimbInput { move_dir: [c.dir[0] * stick, -c.dir[1] * stick], ..Default::default() };
            let back = 1.2 + 0.09 * i as f32;
            let from = [c.at[0] - c.dir[0] * back, c.at[1] - c.dir[1] * back];
            let mut w = ParkourWorld::with_running_start(from, input, 2.5);
            let (mut stands_on_it, mut depth) = (false, 0.0_f32);
            let mut past = -back;
            while past < 1.3 {
                let t = w.step(DT, input);
                past += (t.pelvis_vel[0] * c.dir[0] + t.pelvis_vel[2] * c.dir[1]) * DT;
                assert!(t.fall_phase == FallPhase::None, "{name}, stick {stick}, start {i}: {:?}", t.fall_phase);
                stands_on_it |= w.visual.foot_lock.solves.iter().flatten().any(|s| s.planted && s.contact[1] > 0.10);
                depth = depth.max(w.visible_depth_in_obstacles());
            }
            assert!(w.collisions.hit.is_none(), "{name}, stick {stick}, start {i}: no leg catches on it");
            assert!(stands_on_it, "{name}, stick {stick}, start {i}: a foot is put down on top of it");
            assert!(depth < 0.10, "{name}, stick {stick}, start {i}: a visible foot is {depth:.2} m deep in it");
        }
    }
}

#[test]
fn whoever_goes_down_after_a_trip_reaches_ahead() {
    // From a jog it steps on for a moment first, which turns the body a little to one side: then at least the
    // hand on the far side gets ahead.
    for (name, hands) in [("pallets-sprint", 2), ("pallets-jog", 1)] {
        let case = ObstacleCase::find(name).unwrap();
        let (mut fell, mut misses) = (0, vec![]);
        for nudge in -5..=5 {
            let mut w = nudged(&case, nudge as f32);
            let mut farthest = [f32::MIN; 2];
            for _ in 0..(case.seconds() / DT) as usize {
                match w.step(DT, case.input()).fall_phase {
                    FallPhase::Limp => {
                        let up = w.compute_telemetry().torso_up_dot;
                        let reach = farthest.iter().filter(|a| **a > 0.20).count();
                        if up >= 0.5 || reach < hands {
                            misses.push(format!("nudged by {nudge}: trunk {up:.2}, hands {farthest:.2?} m ahead of the shoulders"));
                        }
                        fell += 1;
                        break;
                    }
                    FallPhase::Bracing => {
                        let j = w.rendered_bones().joints();
                        let arms = [(RigBone::LeftHand, RigBone::LeftUpperArm), (RigBone::RightHand, RigBone::RightUpperArm)];
                        for (far, (hand, arm)) in farthest.iter_mut().zip(arms) {
                            let to = j[hand as usize] - j[arm as usize];
                            *far = far.max(to.x * case.course.dir[0] + to.z * case.course.dir[1]);
                        }
                    }
                    _ => {}
                }
            }
        }
        // (Every stumble before it ends a little differently. Now and then one turns too far to get a hand ahead.)
        assert!(misses.len() <= 2, "{name}: {misses:#?}");
        assert!(fell > 7, "{name}: hardly anybody stays up from this one, not {} of 11", 11 - fell);
    }
}

#[test]
fn a_trip_tips_the_body_over_and_speeds_nothing_up() {
    for name in ["ramp_side-jog", "pallet-sprint", "ramp_side-sprint", "pallets-jog"] {
        let case = ObstacleCase::find(name).unwrap();
        let mut w = case.start();
        let body = |w: &ParkourWorld| {
            let (mut m, mut p) = (0.0, Vector::zeros());
            for b in BodyPart::ALL {
                let rb = &w.rigid_body_set[w.part_handle(b)];
                m += rb.mass();
                p += rb.linvel() * rb.mass();
            }
            (p / m).xz().norm()
        };
        let (mut came_in, mut fastest, mut snap) = (0.0_f32, 0.0_f32, 0.0_f32);
        let mut since = 0.0;
        while since < 0.7 {
            let t = w.step(DT, case.input());
            if w.collisions.hit.is_none() {
                came_in = came_in.max(body(&w));
                continue;
            }
            since += DT;
            if w.fall.phase == FallPhase::Limp || w.fall.phase == FallPhase::Bracing && t.hands_grounded {
                break; // Whatever happens on the floor is another matter.
            }
            fastest = fastest.max(body(&w));
            snap = snap.max(w.rigid_body_set[w.part_handle(BodyPart::Torso)].angvel().norm());
        }
        assert!(fastest < came_in + 0.5, "{name}: comes in at {came_in:.1} m/s and leaves at {fastest:.1}");
        // (Up to 17 since the legs fight on after a trip, when a step pulls the trunk back up.)
        assert!(snap < 19.0, "{name}: the trunk goes over, it doesn't snap: {snap:.0} rad/s");
    }
}

#[test]
fn nobody_rises_from_the_floor_without_getting_up() {
    for case in ObstacleCase::all() {
        let mut w = case.start();
        let mut low = 0.0;
        for _ in 0..(3.0 / DT) as usize {
            let t = w.step(DT, case.input());
            if w.fall.phase == FallPhase::Recovering {
                let hips = t.pelvis_pos[1] - w.floor_stood_on(w.fall.floor);
                low = if hips < 0.50 { low + DT } else { 0.0 };
                assert!(low < 0.05, "{}: still fights for balance with the hips at {hips:.2} m", case.name());
            }
        }
    }
}

#[test]
fn a_neck_never_bends_too_far() {
    for case in ObstacleCase::all() {
        let mut w = case.start();
        for _ in 0..(3.0 / DT) as usize {
            w.step(DT, case.input());
            if w.fall.phase == FallPhase::Limp {
                let (neck, lim) = (w.measure_joint_angles().neck, &w.joint_limits);
                let past = |v: f32, l: [f32; 2]| (l[0] - v).max(v - l[1]).to_degrees();
                let past = past(neck[0], lim.neck_x).max(past(neck[2], lim.neck_z));
                assert!(past < 16.0, "{}: the neck is {past:.0} degrees past its limit", case.name());
            }
        }
    }
}

#[test]
fn nobody_staggers_on_for_long() {
    for case in ObstacleCase::all() {
        let mut w = case.start();
        let mut fast = 0.0;
        for _ in 0..(3.0 / DT) as usize {
            let t = w.step(DT, case.input());
            let staggers = w.fall.phase == FallPhase::Recovering && t.speed_horiz > 1.8;
            fast = if staggers { fast + DT } else { 0.0 };
            assert!(fast < 1.2, "{}: has staggered on at speed for {fast:.1} s", case.name());
        }
    }
}

#[test]
fn hands_come_up_in_front_of_something_tall() {
    for course in ["wall", "container", "column"] {
        for pace in ["jog", "sprint"] {
            let o = run(&format!("{course}-{pace}"));
            assert!(o.hands > 0.06, "{course}-{pace}: both hands are up at the hit, not {:.2}", o.hands);
        }
    }
}

#[test]
fn a_glancing_hit_turns_and_staggers() {
    let case = ObstacleCase::find("column_glancing-jog").unwrap();
    // (A single run may end either way, and differs from build to build.)
    let (mut stumble, mut fall) = (0, 0);
    for nudge in 0..24 {
        let mut w = nudged(&case, nudge as f32);
        let phases: Vec<_> = (0..(case.seconds() / DT) as usize).map(|_| w.step(DT, case.input()).fall_phase).collect();
        stumble += phases.contains(&FallPhase::Recovering) as usize;
        fall += phases.contains(&FallPhase::Limp) as usize;
    }
    println!("column_glancing-jog: {stumble} of 24 stumble, {fall} fall");
    assert!(stumble == 24 && fall <= 8, "a shoulder against a column costs balance, seldom more: {fall} of 24 fall");
    let o = run("column_glancing-sprint");
    assert!(o.stumbled || o.fell, "at a sprint it may well end on the floor");
}

#[test]
fn nothing_is_passed_through_or_slid_up() {
    for case in ObstacleCase::all() {
        let o = run(&case.name());
        // A soft body and a wrist give a few centimetres.
        assert!(o.depth < 0.15, "{}: {:.0} cm inside", case.name(), o.depth * 100.0);
        let tall = !["pallet", "ramp_side", "pallets"].contains(&case.course.name);
        assert!(!tall || o.rise < 0.12, "{}: rose {:.2} m", case.name(), o.rise);
    }
}

#[test]
fn brushing_past_costs_nothing() {
    // Along the wall with the shoulder nearly touching it.
    for (z, stick) in [(6.30, 0.4), (6.30, 1.0)] {
        let mut w = ParkourWorld::with_running_start([-6.0, z], LimbInput { move_dir: [stick, 0.0], ..Default::default() }, 2.5);
        for _ in 0..180 {
            let t = w.step(DT, LimbInput { move_dir: [stick, 0.0], ..Default::default() });
            assert_eq!(t.fall_phase, FallPhase::None, "no fall and no stumble from brushing a wall");
        }
    }
}

#[test]
fn the_same_run_ends_the_same_way() {
    let play = || {
        let case = ObstacleCase::find("crate-sprint").unwrap();
        let mut w = case.start();
        for _ in 0..200 {
            w.step(DT, case.input());
        }
        w.compute_telemetry().pelvis_pos
    };
    assert_eq!(play(), play());
}

#[test]
fn a_vault_made_in_time_is_no_collision() {
    // The key pressed at the last moment, from a sprint.
    for x in [-5.5, -5.2] {
        let mut w = ParkourWorld::new_at(Vector::new(x, 0.94, 1.6));
        let mut vaulted = false;
        for _ in 0..170 {
            let ready = w.compute_telemetry().obstacle_vault_ready && !vaulted;
            let keys = LimbInput {
                move_dir: [0.0, 1.0],
                arm_raise: if ready { -1.0 } else { 0.0 },
                push_off: ready,
                ..Default::default()
            };
            let t = w.step(1.0 / 60.0, keys);
            vaulted |= t.just_vaulted;
        }
        let t = w.compute_telemetry();
        assert!(vaulted && t.pelvis_pos[2] < -3.0, "over the crate, z {:.2}", t.pelvis_pos[2]);
    }
}

/// Holds the stick towards the front wall at `degrees` from straight at it.
struct WallRun {
    does: AtWall,
    changes: usize,
    /// Mean angle between where the body faces and where it goes (rad), while it moves.
    slip: f32,
    /// In the last second: speed of the feet (m/s) and of the body.
    feet: f32,
    speed: f32,
    /// Largest distance from a palm to the wall (m), and how many hands are on it.
    palm: f32,
    hands: usize,
    facing: f32,
    calm: bool,
}

fn up_to_wall(degrees: f32, stick: f32) -> WallRun {
    let a = degrees.to_radians();
    let keys = LimbInput { move_dir: [stick * a.sin(), -stick * a.cos()], ..Default::default() };
    let back = 1.8 / a.cos().max(0.35);
    let mut w = ParkourWorld::with_running_start([-3.0 - back * a.sin(), 6.65 - back * a.cos()], keys, 2.5);
    let mut r = WallRun {
        does: AtWall::Free, changes: 0, slip: 0.0, feet: 0.0, speed: 0.0, palm: 0.0, hands: 0, facing: 0.0, calm: true,
    };
    let (mut moving, mut last) = (0, None);
    let total = 540;
    for i in 0..total {
        let t = w.step(DT, keys);
        r.calm &= t.fall_phase == FallPhase::None;
        if std::mem::discriminant(&w.walls.does) != std::mem::discriminant(&r.does) {
            r.changes += 1;
        }
        r.does = w.walls.does;
        if t.speed_horiz > 0.35 {
            let way = (-t.pelvis_vel[0]).atan2(-t.pelvis_vel[2]);
            r.slip += (way - t.facing_yaw).sin().atan2((way - t.facing_yaw).cos()).abs();
            moving += 1;
        }
        let j = w.rendered_bones().joints();
        let feet = [j[RigBone::LeftFoot as usize], j[RigBone::RightFoot as usize]];
        if let (Some(l), true) = (last, i >= total - 120) {
            let l: [bevy::math::Vec3; 2] = l;
            r.feet += ((feet[0] - l[0]).length() + (feet[1] - l[1]).length()) / 2.0;
            r.speed = r.speed.max(t.speed_horiz);
        }
        last = Some(feet);
        r.hands = 0;
        for (hand, palm) in [RigBone::LeftHand, RigBone::RightHand].into_iter().zip(w.walls.palms()) {
            if palm.is_some_and(|(_, weight)| weight > 0.99) {
                // The palm is 3 cm in front of the wrist.
                r.palm = r.palm.max((j[hand as usize].z + 0.03 - 6.65).abs());
                r.hands += 1;
            }
        }
        // 0 faces the wall.
        r.facing = t.facing_yaw.sin().atan2(-t.facing_yaw.cos());
    }
    r.slip /= moving.max(1) as f32;
    r
}

#[test]
fn facing_a_wall_the_legs_stop_and_a_hand_catches_it() {
    for degrees in [0.0f32, 10.0, 20.0, 27.0] {
        assert!(degrees.to_radians() < SQUARE_ON);
        for side in [-1.0, 1.0] {
            let r = up_to_wall(degrees * side, Pace::Walk.stick());
            let what = format!("{} degrees", degrees * side);
            assert!(r.does == AtWall::Stops && r.changes == 1, "{what}: stops, and only once");
            assert!(r.feet < 0.10 && r.speed < 0.10, "{what}: feet {:.2} m, body {:.2} m/s", r.feet, r.speed);
            assert!(r.hands >= 1, "{what}: a hand on the wall");
            assert!(r.palm < 0.02, "{what}: palm {:.1} cm off the wall", r.palm * 100.0);
            assert!(r.slip < 0.12, "{what}: no sliding sideways, {:.2}", r.slip);
            assert!(r.calm);
        }
    }
}

#[test]
fn at_a_slant_it_turns_along_the_wall() {
    for degrees in [33.0f32, 45.0, 60.0, 80.0] {
        for (side, pace) in [(-1.0, Pace::Walk), (1.0, Pace::Walk), (1.0, Pace::Jog)] {
            let r = up_to_wall(degrees * side, pace.stick());
            let what = format!("{} degrees at a {}", degrees * side, pace.name());
            assert!(matches!(r.does, AtWall::Along([x, _]) if x * side > 0.99), "{what}: along it, the way it was going");
            assert_eq!(r.changes, 1, "{what}: and doesn't change its mind");
            assert!((r.facing.abs().to_degrees() - 90.0).abs() < 3.0, "{what}: faces along it, {:.0}", r.facing.to_degrees());
            assert!(r.slip < 0.10, "{what}: the body goes where it faces, {:.2}", r.slip);
            assert!(r.speed > 0.8 * pace.speed(), "{what}: keeps its pace");
            assert!(r.calm);
        }
    }
}

#[test]
fn a_corner_stops_it_and_the_end_of_a_wall_lets_go() {
    // Along the front wall into the corner with the left one.
    let a = 50.0f32.to_radians();
    let keys = LimbInput { move_dir: [-0.25 * a.sin(), -0.25 * a.cos()], ..Default::default() };
    let mut w = ParkourWorld::with_running_start([-8.4, 5.6], keys, 2.5);
    for _ in 0..600 {
        w.step(DT, keys);
    }
    let t = w.compute_telemetry();
    assert_eq!(w.walls.does, AtWall::Stops, "stands in the corner");
    assert!(t.speed_horiz < 0.08, "still, {:.2}", t.speed_horiz);

    // Past the end of the container the stick counts again.
    let keys = LimbInput { move_dir: [0.4 * 0.5, 0.4 * 0.866], ..Default::default() };
    let (mut w, mut along) = (ParkourWorld::with_running_start([3.0, -3.0], keys, 2.5), false);
    for _ in 0..900 {
        w.step(DT, keys);
        along |= matches!(w.walls.does, AtWall::Along(_));
    }
    let t = w.compute_telemetry();
    assert!(along, "follows the container's side");
    assert!(t.pelvis_pos[0] > 4.4 && t.pelvis_pos[2] < -6.0, "and turns round its end: {:?}", t.pelvis_pos);
}

/// A run from standing at `at`, with a tiny difference `nudge` in the speed of the trunk.
fn from_standing(at: [f32; 3], nudge: f32) -> ParkourWorld {
    let mut w = ParkourWorld::new_at(Vector::from(at));
    let trunk = w.part_handle(BodyPart::Torso);
    let v = *w.rigid_body_set[trunk].linvel() + Vector::new(0.6, 0.2, 1.0) * 0.001 * nudge;
    w.rigid_body_set[trunk].set_linvel(v, true);
    w
}

#[test]
fn tiny_differences_never_slow_a_speed_vault_down() {
    for nudge in -5..=5 {
        let mut w = from_standing([-5.5, 0.94, 1.4], nudge as f32);
        let (mut slowest, mut vaulted) = (f32::MAX, false);
        for i in 0..132 {
            let ready = w.compute_telemetry().obstacle_vault_ready && w.vault_cooldown <= 0.0;
            let arm_raise = if ready { -1.0 } else { 0.0 };
            let input = LimbInput { move_dir: [0.0, 1.0], arm_raise, push_off: ready, ..Default::default() };
            let t = w.step(1.0 / 60.0, input);
            vaulted |= t.just_vaulted;
            if i > 26 {
                slowest = slowest.min(t.speed_horiz);
            }
        }
        assert!(vaulted && slowest > 1.65, "nudged by {nudge}: down to {slowest:.2} m/s");
    }
}

#[test]
fn landing_a_big_jump_in_front_of_a_wall_is_no_crash() {
    for nudge in -5..=5 {
        let mut w = from_standing([-5.6, 0.94, -6.8], nudge as f32);
        let mut jumped = false;
        for i in 0..220 {
            let t = w.compute_telemetry();
            let push_off = !jumped && t.on_ramp && t.ground_y > 0.60;
            jumped |= push_off;
            let stick = if i < 145 { 1.0 } else { 0.0 };
            w.step(1.0 / 60.0, LimbInput { move_dir: [0.0, stick], push_off, ..Default::default() });
        }
        let t = w.compute_telemetry();
        assert!(jumped && t.torso_up_dot > 0.97, "nudged by {nudge}: ends leaning, up {:.2}", t.torso_up_dot);
    }
}

/// Bumped back by something tall, the head used to hang and swing as if the character had passed out.
#[test]
fn whoever_stumbles_back_from_a_hit_holds_the_head_up() {
    for name in ["wall-jog", "column-jog", "container-jog", "crate-jog"] {
        let case = ObstacleCase::find(name).unwrap();
        let mut tilts = vec![];
        for nudge in -2..=2 {
            let mut w = nudged(&case, nudge as f32);
            for _ in 0..(case.seconds() / DT) as usize {
                if w.step(DT, case.input()).fall_phase == FallPhase::Recovering {
                    let head = w.rigid_body_set[w.part_handle(BodyPart::Head)].position().rotation * Vector::y();
                    tilts.push(head.y.clamp(-1.0, 1.0).acos().to_degrees());
                }
            }
        }
        tilts.sort_by(f32::total_cmp);
        let most = tilts[tilts.len() * 8 / 10];
        println!("[head] {name}: within {most:.0} degrees of level for four fifths of the stumble");
        assert!(most < 27.0, "{name}: the head tilts by {most:.0} degrees");
    }
}
