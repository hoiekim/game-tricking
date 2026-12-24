use bevy::math::Vec3;
use game_tricking::{
    demo_scripts::DemoSequence,
    physics::{BodyPart, LimbInput, ParkourWorld},
    touch_controls::camera_relative_move_dir,
};

const DT: f32 = 1.0 / 60.0;

/// User Feedback #5: Holding ARMS UP (U / touch ARMS UP) must smoothly raise both arms overhead,
/// settle rock-steady with ZERO jumping/oscillation, and maintain strictly positive clearance from
/// the head & torso (zero self-collision!).
#[test]
fn test_arms_up_hold_stable_no_jumping_no_self_collision() {
    let mut world = ParkourWorld::new();
    let arms_up = LimbInput {
        arm_raise: 1.0,
        ..Default::default()
    };

    let mut worst_clr = f32::MAX;
    let mut worst_pair = "";
    let mut prev_l = world.measure_joint_angles().l_shoulder;
    let mut prev_r = world.measure_joint_angles().r_shoulder;

    let mut settled_max_step_deg = 0.0_f32;
    let mut settled_min_lx = f32::MAX;
    let mut settled_max_lx = f32::MIN;
    let mut settled_min_rx = f32::MAX;
    let mut settled_max_rx = f32::MIN;

    for f in 0..180 {
        let _telem = world.step(DT, arms_up);
        let a = world.measure_joint_angles();
        let clr = world.measure_self_clearances();
        if clr.worst_clearance < worst_clr {
            worst_clr = clr.worst_clearance;
            worst_pair = clr.worst_pair;
        }

        if f % 20 == 0 || f == 179 {
            println!(
                "  f={f:3} l_sh=({:5.1},{:5.1},{:5.1}) r_sh=({:5.1},{:5.1},{:5.1}) clr={:+.3}m ({})",
                a.l_shoulder[0].to_degrees(),
                a.l_shoulder[1].to_degrees(),
                a.l_shoulder[2].to_degrees(),
                a.r_shoulder[0].to_degrees(),
                a.r_shoulder[1].to_degrees(),
                a.r_shoulder[2].to_degrees(),
                clr.worst_clearance,
                clr.worst_pair
            );
        }

        if f >= 50 {
            for axis in 0..3 {
                let dl = (a.l_shoulder[axis] - prev_l[axis]).abs().to_degrees();
                let dr = (a.r_shoulder[axis] - prev_r[axis]).abs().to_degrees();
                settled_max_step_deg = settled_max_step_deg.max(dl).max(dr);
            }
            let lx = a.l_shoulder[0].to_degrees();
            let rx = a.r_shoulder[0].to_degrees();
            settled_min_lx = settled_min_lx.min(lx);
            settled_max_lx = settled_max_lx.max(lx);
            settled_min_rx = settled_min_rx.min(rx);
            settled_max_rx = settled_max_rx.max(rx);
        }
        prev_l = a.l_shoulder;
        prev_r = a.r_shoulder;
    }

    let final_a = world.measure_joint_angles();
    let drift_l = settled_max_lx - settled_min_lx;
    let drift_r = settled_max_rx - settled_min_rx;
    println!(
        "[ARMS UP 3s Hold] final L={:.1}deg R={:.1}deg | settled step={:.2}deg/f, drift=({:.2},{:.2})deg | worst_clr={:+.3}m ({})",
        final_a.l_shoulder[0].to_degrees(),
        final_a.r_shoulder[0].to_degrees(),
        settled_max_step_deg,
        drift_l,
        drift_r,
        worst_clr,
        worst_pair
    );

    assert!(
        final_a.l_shoulder[0].to_degrees() > 115.0 && final_a.r_shoulder[0].to_degrees() > 115.0,
        "Holding ARMS UP must raise both arms clearly overhead (got L={:.1}deg, R={:.1}deg)",
        final_a.l_shoulder[0].to_degrees(),
        final_a.r_shoulder[0].to_degrees()
    );
    assert!(
        settled_max_step_deg < 2.5,
        "Held ARMS UP must NOT jump or oscillate (settled max step = {:.2} deg/frame)",
        settled_max_step_deg
    );
    assert!(
        drift_l < 5.0 && drift_r < 5.0,
        "Held ARMS UP must hold steady overhead without bouncing (drift L={:.2}deg, R={:.2}deg)",
        drift_l,
        drift_r
    );
    assert!(
        worst_clr >= 0.005,
        "Holding ARMS UP must have zero self-collision with head/torso (worst={:+.3}m on {})",
        worst_clr,
        worst_pair
    );
}

/// User Feedback #2: Movement controls (WASD / thumbstick) must always move relative to
/// where the camera is looking, not fixed world axes.
#[test]
fn test_camera_relative_movement_all_headings() {
    let approx = |a: [f32; 2], b: [f32; 2]| (a[0] - b[0]).abs() < 1e-4 && (a[1] - b[1]).abs() < 1e-4;

    // Camera looking toward -Z (default): W -> [0, +1], D -> [+1, 0], S -> [0, -1], A -> [-1, 0]
    assert!(approx(camera_relative_move_dir([0.0, 1.0], Vec3::NEG_Z), [0.0, 1.0]));
    assert!(approx(camera_relative_move_dir([1.0, 0.0], Vec3::NEG_Z), [1.0, 0.0]));
    assert!(approx(camera_relative_move_dir([0.0, -1.0], Vec3::NEG_Z), [0.0, -1.0]));
    assert!(approx(camera_relative_move_dir([-1.0, 0.0], Vec3::NEG_Z), [-1.0, 0.0]));

    // Camera orbited 90 deg right (looking toward +X): W -> [+1, 0], D -> [0, -1] (+Z)
    assert!(approx(camera_relative_move_dir([0.0, 1.0], Vec3::X), [1.0, 0.0]));
    assert!(approx(camera_relative_move_dir([1.0, 0.0], Vec3::X), [0.0, -1.0]));

    // Camera orbited 90 deg left (looking toward -X): W -> [-1, 0], D -> [0, +1] (-Z)
    assert!(approx(camera_relative_move_dir([0.0, 1.0], Vec3::NEG_X), [-1.0, 0.0]));
    assert!(approx(camera_relative_move_dir([1.0, 0.0], Vec3::NEG_X), [0.0, 1.0]));

    // Camera orbited 180 deg (looking toward +Z): W -> [0, -1], D -> [-1, 0]
    assert!(approx(camera_relative_move_dir([0.0, 1.0], Vec3::Z), [0.0, -1.0]));
    assert!(approx(camera_relative_move_dir([1.0, 0.0], Vec3::Z), [-1.0, 0.0]));

    // End-to-end physics check: camera looking toward +X (pitched down slightly), player holds W!
    let mut world = ParkourWorld::new();
    let start_pos = world.compute_telemetry().pelvis_pos;
    let cam_fwd = Vec3::new(1.0, -0.35, 0.0).normalize();
    let move_dir = camera_relative_move_dir([0.0, 1.0], cam_fwd);
    for _ in 0..75 {
        world.step(DT, LimbInput { move_dir, ..Default::default() });
    }
    let end_pos = world.compute_telemetry().pelvis_pos;
    let dx = end_pos[0] - start_pos[0];
    let dz = end_pos[2] - start_pos[2];
    println!("[Cam-Relative W @ +X] displacement = ({dx:+.2}, {dz:+.2})m");
    assert!(
        dx > 3.0 && dz.abs() < 0.6,
        "Holding W while camera looks +X must run strongly along +X (got dx={dx:.2}, dz={dz:.2})"
    );
}

/// User Feedback #1: Head turns smoothly on Q/E (driving head-orbit camera pan), and head
/// world-up inverts cleanly during aerial tricks (driving the optional inversion-following camera).
#[test]
fn test_head_turn_pan_and_inversion_orientation() {
    let mut world = ParkourWorld::new();
    for _ in 0..45 {
        world.step(DT, LimbInput { head_turn: -1.0, ..Default::default() });
    }
    let yaw_left_deg = world.measure_joint_angles().neck[1].to_degrees();

    for _ in 0..60 {
        world.step(DT, LimbInput { head_turn: 1.0, ..Default::default() });
    }
    let yaw_right_deg = world.measure_joint_angles().neck[1].to_degrees();
    println!("[Head Pan] Q(left)={yaw_left_deg:+.1}deg, E(right)={yaw_right_deg:+.1}deg");
    assert!(
        yaw_left_deg > 45.0 && yaw_right_deg < -45.0,
        "Head turn Q/E must produce clean opposing neck yaw for camera pan (L={yaw_left_deg:.1}, R={yaw_right_deg:.1})"
    );

    // Verify Head pose goes genuinely upside-down during Cart-Full so inversion-follow camera responds
    world.reset();
    let mut min_head_up_y = 1.0_f32;
    let mut t = 0.0_f32;
    while t < DemoSequence::CartFull.duration() {
        world.step(DT, DemoSequence::CartFull.sample_input(t));
        let hp = world.part_pose(BodyPart::Head);
        let q = bevy::math::Quat::from_array(hp.rotation).normalize();
        let head_up = q * Vec3::Y;
        min_head_up_y = min_head_up_y.min(head_up.y);
        t += DT;
    }
    println!("[Head Inversion] Cart-Full min head_up.y = {min_head_up_y:+.2}");
    assert!(
        min_head_up_y < -0.55,
        "Head must cleanly invert during Cart-Full to drive inversion-following camera (min_y={min_head_up_y:.2})"
    );
}

/// User Feedback #4: Walking and running feel naturally limb/hip-driven rather than towed by the chest:
/// upright relaxed walking chest, smooth start, and expressive subconscious limb stride.
#[test]
fn test_natural_limb_driven_walk_and_run_no_chest_pull() {
    let mut world = ParkourWorld::new();
    let walk_in = LimbInput {
        move_dir: [0.0, 0.45],
        ..Default::default()
    };

    let mut max_walk_chest_lean_deg = 0.0_f32;
    let mut min_l_hip = f32::MAX;
    let mut max_l_hip = f32::MIN;
    let mut min_l_sh = f32::MAX;
    let mut max_l_sh = f32::MIN;

    for f in 0..100 {
        let telem = world.step(DT, walk_in);
        let a = world.measure_joint_angles();
        if f >= 10 {
            let lean_deg = telem.torso_up_dot.clamp(-1.0, 1.0).acos().to_degrees();
            max_walk_chest_lean_deg = max_walk_chest_lean_deg.max(lean_deg);
            min_l_hip = min_l_hip.min(a.l_hip[0].to_degrees());
            max_l_hip = max_l_hip.max(a.l_hip[0].to_degrees());
            min_l_sh = min_l_sh.min(a.l_shoulder[0].to_degrees());
            max_l_sh = max_l_sh.max(a.l_shoulder[0].to_degrees());
        }
    }
    let hip_arc = max_l_hip - min_l_hip;
    let arm_arc = max_l_sh - min_l_sh;
    println!(
        "[Natural Walk] max_chest_lean={max_walk_chest_lean_deg:.1}deg, hip_arc={hip_arc:.1}deg, arm_arc={arm_arc:.1}deg"
    );

    // Input 0.45 settles near 2.5 m/s, a jog, and a jogging trunk leans forward about 10-15
    // degrees (more lean asked for on Dec 24). The concern here is the chest towing the body,
    // so this only rules out leans past a runner's.
    assert!(
        max_walk_chest_lean_deg < 14.0,
        "Walking chest must stay relaxed and upright, not pulled forward (lean={max_walk_chest_lean_deg:.1}deg)"
    );
    assert!(
        hip_arc > 32.0 && arm_arc > 24.0,
        "Subconscious walk must clearly drive both legs and arms (hip_arc={hip_arc:.1}, arm_arc={arm_arc:.1})"
    );
}
