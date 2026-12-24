//! The inversion-following camera (`[V]` / `INV CAM`) turns over once per inversion, one way round,
//! comes back upright once, and stays still while the body only bends, leans or wobbles.

use bevy::math::Vec3;
use game_tricking::demo_scripts::{InversionCase, INVERSION_CASES};
use game_tricking::inversion_camera::{trunk_up, InversionCamera};
use game_tricking::physics::{BodyPart, ParkourWorld};
use game_tricking::tricks::TrickDetector;

/// Fastest comfortable roll of the picture (deg/s). The old camera reached 1370.
const FASTEST: f32 = 460.0;

/// Roll of the camera in degrees, picture by picture. Runs on past a half turn.
struct Track {
    roll: Vec<f32>,
    inversion: InversionCamera,
}

impl Track {
    fn new() -> Self {
        Track { roll: vec![0.0], inversion: InversionCamera::default() }
    }

    fn step(&mut self, dt: f32, trunk: Vec3, view: Vec3) {
        let up = self.inversion.update(dt, trunk, view, true);
        assert!(up.is_finite() && up.dot(view).abs() < 1e-3, "up {up} against view {view}");
        // What the picture shows, joined up by the shorter way round.
        let right = view.cross(Vec3::Y).normalize();
        let shown = up.dot(right).atan2(up.dot(right.cross(view))).to_degrees();
        let last = *self.roll.last().unwrap();
        self.roll.push(last + (shown - last + 180.0).rem_euclid(360.0) - 180.0);
    }

    /// Times the roll turns round after moving at least 2 degrees one way.
    fn reversals(&self) -> usize {
        let (mut turn, mut way, mut count) = (self.roll[0], 0.0_f32, 0);
        for &r in &self.roll {
            if way == 0.0 {
                if (r - turn).abs() > 2.0 {
                    way = (r - turn).signum();
                    turn = r;
                }
            } else if (r - turn) * way > 0.0 {
                turn = r;
            } else if (turn - r) * way > 2.0 {
                way = -way;
                turn = r;
                count += 1;
            }
        }
        count
    }

    fn fastest(&self, dt: f32) -> f32 {
        self.roll.windows(2).map(|w| (w[1] - w[0]).abs() / dt).fold(0.0, f32::max)
    }

    fn end(&self) -> f32 {
        *self.roll.last().unwrap()
    }
}

/// Plays one move with the camera behind the character as in play, slow motion included.
fn watch(case: &InversionCase, experience: f32, dt: f32) -> Track {
    let mut world = case.start();
    let mut detector = TrickDetector::new(experience);
    let mut track = Track::new();
    let head = |w: &ParkourWorld| Vec3::from_array(w.part_pose(BodyPart::Head).translation);
    let behind = |h: Vec3| Vec3::new(h.x + 0.55, h.y.max(0.42) + 0.6, h.z + 3.4);
    let (mut look, mut eye) = (head(&world), behind(head(&world)));
    let mut t = 0.0;
    // Half a second of play after the move, for the camera to come to rest.
    let mut after = 0.0;
    while after < 0.5 {
        let input = (case.script)(t);
        let sim_dt = dt * detector.time_scale;
        let telemetry = world.step(sim_dt, input);
        detector.update(dt, sim_dt, &telemetry, &input);
        t += sim_dt;
        if t >= case.seconds {
            after += dt;
        }
        eye = eye.lerp(behind(head(&world)), 1.0 - (-dt * 8.5).exp());
        look = look.lerp(head(&world), 1.0 - (-dt * 12.5).exp());
        track.step(dt, trunk_up(&world), (look - eye).normalize());
    }
    track
}

#[test]
fn every_move_turns_the_camera_one_way_round_and_back_upright() {
    let mut wrong = Vec::new();
    for case in &INVERSION_CASES {
        for (experience, fps) in [(0.0, 60.0), (55.0, 60.0), (55.0, 24.0), (100.0, 60.0)] {
            let track = watch(case, experience, 1.0 / fps);
            let line = format!(
                "{:<16} experience {experience:>3}, {fps} fps: turned {:+.0} deg, {} reversals, fastest {:.0} deg/s",
                case.name, track.end(), track.reversals(), track.fastest(1.0 / fps),
            );
            println!("[Inversion camera] {line}");
            // One full turn per inversion, half over and half back, all the same way round.
            let whole = (track.end().abs() - 360.0 * case.inversions as f32).abs() < 1.0;
            if !whole || track.reversals() > 0 || track.fastest(1.0 / fps) > FASTEST {
                wrong.push(line);
            }
        }
    }
    assert!(wrong.is_empty(), "camera goes back and forth, or not once round:\n{}", wrong.join("\n"));
}

/// The trunk tipped over by `angle` degrees, forward (away from the camera) when positive, leaning
/// `side` degrees to the right on top of that.
fn tipped(angle: f32, side: f32) -> Vec3 {
    let (a, s) = (angle.to_radians(), side.to_radians());
    Vec3::new(s.sin(), a.cos() * s.cos(), -a.sin() * s.cos())
}

const DT: f32 = 1.0 / 60.0;
const VIEW: Vec3 = Vec3::new(0.0, 0.0, -1.0);

#[test]
fn a_wobbly_handstand_turns_the_camera_over_once_and_back_once() {
    let mut track = Track::new();
    for i in 0..300 {
        let t = i as f32 * DT;
        // Up in half a second, held for three with a wobble, down the way it went up.
        let up = (t / 0.5).min(1.0) * ((4.0 - t) / 0.5).clamp(0.0, 1.0);
        track.step(DT, tipped(180.0 * up + 25.0 * up * (9.0 * t).sin(), 20.0 * up * (13.0 * t).cos()), VIEW);
        if (1.2..3.4).contains(&t) {
            assert!((track.end().abs() - 180.0).abs() < 1.0, "camera at {:.0} at {t:.2} s", track.end());
        }
    }
    assert_eq!(track.reversals(), 1, "over once and back once");
    assert!(track.end().abs() < 1.0, "ends upright, not at {:.0}", track.end());
}

#[test]
fn tipping_to_level_and_wobbling_there_leaves_the_camera_alone() {
    for heading in [0.0_f32, 90.0, 200.0] {
        let mut track = Track::new();
        let (sin, cos) = heading.to_radians().sin_cos();
        for i in 0..300 {
            let t = i as f32 * DT;
            let v = tipped((t * 180.0).min(90.0) + 12.0 * (7.0 * t).sin(), 15.0 * (11.0 * t).sin());
            track.step(DT, Vec3::new(v.x * cos - v.z * sin, v.y, v.x * sin + v.z * cos), VIEW);
        }
        assert!(track.roll.iter().all(|r| r.abs() < 0.5), "camera moved while the body was only level");
    }
}

#[test]
fn switching_it_off_upside_down_brings_the_camera_upright() {
    let mut camera = InversionCamera::default();
    for _ in 0..90 {
        camera.update(DT, Vec3::NEG_Y, VIEW, true);
    }
    assert!(camera.update(DT, Vec3::NEG_Y, VIEW, true).y < -0.99);
    for _ in 0..90 {
        camera.update(DT, Vec3::NEG_Y, VIEW, false);
    }
    assert!(camera.update(DT, Vec3::NEG_Y, VIEW, false).y > 0.99);
}
