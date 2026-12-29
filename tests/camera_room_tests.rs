//! The camera stops at walls, columns and containers and keeps the character in view, in every
//! camera preset.

use bevy::math::Vec3;
use game_tricking::{
    camera_room::{gap_to_solid, in_sight, look_lead, CameraRoom, CAMERA_PRESETS},
    chase_camera::{ChaseCamera, Motion},
    demo_scripts::{RoomCase, ROOM_CASES},
    falling::FallPhase,
    physics::{BodyPart, LimbInput, ParkourWorld},
    tricks::TrickDetector,
};

const DT: f32 = 1.0 / 60.0;

#[derive(Clone, Copy)]
struct Frame {
    cam: Vec3,
    head: Vec3,
    /// Gap from the camera to the nearest solid thing, and to the character's body (m).
    gap: f32,
    body: f32,
    /// How far the head is below the middle of the picture (rad).
    low: f32,
    /// Head and chest both visible.
    in_sight: bool,
}

/// Plays a scene with the game's own camera follow, steering and room keeping.
fn play(case: &RoomCase, preset: usize, orbit_pitch: f32) -> Vec<Frame> {
    let mut world = ParkourWorld::new_at(rapier3d::prelude::Vector::new(case.start[0], 0.94, case.start[1]));
    let (mut chase, mut room) = (ChaseCamera::default(), CameraRoom::default());
    let mut detector = TrickDetector::new(55.0);
    let (mut orbit, mut cam, mut view) = (0.0f32, Vec3::ZERO, 0.0f32);
    let mut motion = Motion { grounded: true, ..Default::default() };
    let (dist, pitch, height) = CAMERA_PRESETS[preset];
    let pitch = (orbit_pitch + pitch).clamp(-0.18, 0.78);
    let mut frames = Vec::new();
    for i in 0..(case.seconds / DT) as usize {
        let raw = (case.script)(i as f32 * DT);
        let move_dir = chase.steer(raw.move_dir, view, orbit, motion, DT);
        let input = LimbInput { move_dir, ..raw };
        let t = world.step(DT, input);
        detector.update(DT, DT, &t, &input);
        motion = Motion {
            facing_yaw: t.facing_yaw,
            speed: t.speed_horiz,
            grounded: t.feet_grounded,
            in_trick: detector.is_mid_trick(),
            fallen: t.fall_phase != FallPhase::None,
        };
        orbit = chase.follow(orbit, motion, DT);
        let at = |part| Vec3::from_array(world.part_pose(part).translation);
        let head = Vec3::from_array(world.head_for_camera());
        let pivot = Vec3::new(head.x, head.y.max(0.42), head.z);
        let d = dist * (1.0 + 0.08 * (t.speed_horiz / 6.2).clamp(0.0, 1.0));
        let offset = Vec3::new(d * orbit.sin() * pitch.cos(), height + d * pitch.sin(), d * orbit.cos() * pitch.cos());
        let follow = if i == 0 { 1.0 } else { 1.0 - (-DT * 8.5f32).exp() };
        let (to, ahead) = room.place(&world, pivot, at(BodyPart::Pelvis), offset, cam, follow, DT);
        cam = to;
        let look = pivot + ahead - cam;
        let below = |d: Vec3| (-d.y).atan2(Vec3::new(d.x, 0.0, d.z).length());
        view = (-look.x).atan2(-look.z);
        let body = [BodyPart::Head, BodyPart::Torso, BodyPart::Pelvis, BodyPart::LeftShin, BodyPart::RightShin]
            .map(|p| (at(p) - cam).length())
            .into_iter()
            .fold(f32::MAX, f32::min);
        frames.push(Frame { cam, head, gap: gap_to_solid(&world, cam), body, low: below(head - cam) - below(look), in_sight: in_sight(&world, head, cam) && in_sight(&world, (head + at(BodyPart::Pelvis)) / 2.0, cam) });
    }
    frames
}

/// Longest stretch (s) for which `hidden` holds.
fn longest(frames: &[Frame], hidden: impl Fn(&Frame) -> bool) -> f32 {
    let (mut run, mut worst) = (0, 0);
    for f in frames {
        run = if hidden(f) { run + 1 } else { 0 };
        worst = worst.max(run);
    }
    worst as f32 * DT
}

/// Seconds from each time the camera starts drawing in or moving out by more than `by` metres to
/// the next time it turns round. Short ones are pumping.
fn in_and_out(frames: &[Frame], by: f32) -> Vec<f32> {
    let d = |f: &Frame| (f.cam - f.head).length();
    let (mut spells, mut dir, mut ext, mut at, mut since) = (Vec::new(), 0.0f32, d(&frames[0]), 0, None);
    for (i, f) in frames.iter().enumerate() {
        let x = d(f);
        if (x - ext) * dir > 0.0 {
            (ext, at) = (x, i);
        } else if (x - ext).abs() > by {
            dir = (x - ext).signum();
            if let Some(from) = since.replace(at) {
                spells.push((at - from) as f32 * DT);
            }
            (ext, at) = (x, i);
        }
    }
    spells
}

#[test]
fn camera_keeps_out_of_solids_and_the_character_in_view() {
    for case in &ROOM_CASES {
        for preset in 0..CAMERA_PRESETS.len() {
            // The usual height, and tilted down as low as the mouse goes.
            for tilt in [0.06, -0.18] {
                let frames = play(case, preset, tilt);
                let gap = frames.iter().map(|f| f.gap).fold(f32::MAX, f32::min);
                let body = frames.iter().map(|f| f.body).fold(f32::MAX, f32::min);
                let low = frames.iter().map(|f| f.low).fold(0.0, f32::max).to_degrees();
                let hidden = longest(&frames, |f| !f.in_sight);
                let step = frames.windows(2).map(|w| ((w[1].cam - w[1].head) - (w[0].cam - w[0].head)).length() / DT).fold(0.0, f32::max);
                // (The head goes a third of a metre forward and down in the crouch for a back flip.)
                let spells = in_and_out(&frames, 0.40);
                let what = format!("{} preset {preset} tilt {tilt}", case.name);
                println!("{what:36}: gap {gap:.2} m, body {body:.2} m, hidden {hidden:.2} s, head {low:.0} deg low, fastest {step:.1} m/s, in/out {spells:.1?}");
                assert!(gap > 0.18, "{what}: the camera was {gap:.2} m from something solid");
                assert!(body > 0.6, "{what}: the camera was {body:.2} m from the character");
                // The bottom edge of the picture is 31 degrees below its middle.
                assert!(low < 25.0, "{what}: the head was {low:.0} degrees below the middle of the picture");
                assert!(hidden < 0.5, "{what}: the character was hidden for {hidden:.2} s");
                // The wide camera swings round twice as far out, so it moves twice as fast.
                // (Running into the wall at the end of a scene stops the head at once, not the camera.)
                assert!(step < if preset == 2 { 16.0 } else { 11.5 }, "{what}: the camera jumped at {step:.1} m/s");
                // (Going down into a landing and up again takes half a second and shows from the wide camera.
                // Turning over, the head of a back flip goes a metre away from it in 0.43 s.)
                assert!(spells.iter().all(|s| *s > 0.40), "{what}: the camera pumped in and out, {spells:.1?} s");
            }
        }
    }
}

#[test]
fn camera_is_left_alone_in_the_open() {
    // On an empty floor the camera is exactly where the orbit wants it.
    let world = ParkourWorld::new_runway_at(rapier3d::prelude::Vector::new(0.0, 0.94, 0.0));
    let mut room = CameraRoom::default();
    let (head, pelvis) = (Vec3::new(0.0, 1.6, 0.0), Vec3::new(0.0, 0.94, 0.0));
    for yaw in [0.0f32, 1.0, 2.5, -2.0] {
        let offset = Vec3::new(3.4 * yaw.sin(), 0.6, 3.4 * yaw.cos());
        let (cam, ahead) = room.place(&world, head, pelvis, offset, Vec3::ZERO, 1.0, DT);
        assert!((cam - head - offset).length() < 1e-3 && ahead.length() < 1e-3);
    }
}

#[test]
fn columns_passing_by_do_not_pump_the_camera() {
    // Straight down the hall right beside a row of columns.
    let past = RoomCase {
        name: "past_columns",
        // Between the barrel and the pallet.
        start: [-8.9, 3.9],
        seconds: 2.2,
        preset: 0,
        tilt: 0.06,
        script: |_| LimbInput { move_dir: [0.0, 1.0], ..Default::default() },
    };
    for preset in 0..CAMERA_PRESETS.len() {
        let frames = play(&past, preset, past.tilt);
        assert!(frames.last().unwrap().head.z < -4.0, "the run stopped short");
        // From a standing start by the wall the camera moves out once, then stays.
        assert!(in_and_out(&frames, 0.1).len() <= 1, "preset {preset}: {:.1?}", in_and_out(&frames, 0.1));
        assert!(longest(&frames, |f| !f.in_sight) < 0.05);
    }
}

/// Passing the camera close by, the character used to be left beside the picture: it looked as far
/// ahead of them as from its usual distance.
#[test]
fn a_fast_body_close_to_the_camera_is_not_left_beside_the_picture() {
    let head = Vec3::new(0.0, 1.6, 0.0);
    for level in [0.5f32, 1.0, 2.0, 3.45, 5.0] {
        let side = look_lead(Vec3::new(4.0, 0.0, 0.0), head, Vec3::new(0.0, 1.9, level)).x;
        assert!(side.atan2(level).to_degrees() < 12.0, "turned away by {side} m at {level} m");
    }
}
