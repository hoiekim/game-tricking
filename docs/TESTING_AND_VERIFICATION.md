# Testing, Visual Verification & CI Reference

**STRIDE** enforces physics accuracy, biomechanical naturalness, and gameplay feel through **203 automated integration tests** across 26 suites (198 active, 5 `#[ignore]`), **70 unit tests** in `src/` and `examples/motion_guard`, and **9 deterministic headless visual-capture modes**.

---

## 1. Running the Automated Test Suite

```bash
# Run all tests
cargo test

# Run with detailed biomechanical telemetry printouts
cargo test -- --nocapture

# Run a single suite
cargo test --test user_feedback_tests -- --nocapture
cargo test --test physical_fidelity_tests -- --nocapture
cargo test --test motion_naturalness_audit -- --nocapture
```

To see how a change alters the way the character moves, as videos next to the approved version, use
the [motion guard](MOTION_GUARD.md): `cargo motion-guard`.

---

## 2. Inventory of the Automated Tests

### `tests/motion_quality_criteria_tests.rs` (11 tests, 1 ignored)
1. `criterion_01_no_body_self_collision_across_all_motions` — Checks exact 3D capsule-segment clearances across 12 non-adjacent limb pairs through idle, walk, sprint, jump, crouch, vault, roll, Corkscrew, and Cart-Full.
2. `criterion_02_anatomical_joint_rom_and_angular_smoothness` — Verifies all 10 joints stay strictly inside `AnatomicalJointLimits` with smooth frame-to-frame joint steps.
3. `criterion_03_stylish_natural_walking_motion` — Verifies relaxed upright walk posture, contralateral rhythm, and smooth grounded cadence.
4. `criterion_04_stylish_athletic_running_motion` — Verifies high-knee drive, heel-fold recovery, contralateral arm-leg correlation, spine counter-twist, and athletic sprint lean.
5. `criterion_05_smooth_jump_with_anticipation_extension_and_landing` — Verifies counter-movement coil dip, arm backswing -> overhead launch extension, apex, airborne knee tuck, and cushioned landing recovery.
6. `criterion_06_natural_acceleration_turns_and_braking` — Verifies smooth start acceleration, `>= 5°` inward turn banking + `>= 10°` head lead on 90° sprint turns, and upright braking settle.
7. `criterion_07_alive_idle_stability_and_foot_grounding` — Verifies sub-millimeter idle stability with subtle breathing and flush floor contact.
8. `criterion_08_authentic_environment_contacts` — Verifies wall hand-bracing without clipping. (`criterion_08b_crate_vault`, clean crate vault contact, is skipped while the speed vault is paused.)
9. `criterion_09_smooth_subconscious_to_conscious_transitions` — Verifies smooth slew-limited blending when abruptly pressing/releasing conscious limb controls.
10. `criterion_10_continuous_full_body_trick_flow` — Verifies end-to-end Corkscrew and Cart-Full flow, clearances, and clean upright recovery.

### `tests/goals_scenario_tests.rs` (10 tests, 1 ignored)
1. `test_goal1_directional_turns_persistent_facing_and_walk_vs_sprint` — Persistent heading after stopping, East/West turns, and walk vs. sprint stride differentiation.
2. `test_goal1_plain_jump_cushioned_landing_and_knockdown_recovery` — Neutral jump, soft landing dip, and a knockdown that stays down until the get up input.
3. `test_goal2_human_sequential_corkscrew_both_sides_and_headings` — Sequential human-timed Corkscrews on both left/right sides and off-axis headings.
4. `test_goal2_human_sequential_cartfull_off_axis_and_anti_single_button` — Off-axis Cart-Fulls + verification that single-button pressing cannot trigger tricks.
5. `test_goal3_warehouse_wall_containment_and_bracing` — Containment and hand-bracing against all 4 perimeter warehouse walls.
6. `test_goal3_elevated_obstacles_jump_stand_run_and_drop` — Jumping onto, standing steadily on, and dropping cleanly off the 0.70 m plinth and 1.50 m shipping container.
7. `test_goal3_airborne_wall_kick` — A kick near the top of the jump throws the body off the wall. (`test_goal3_obstacle_hand_vault`, vaulting the teal crate, is skipped while the speed vault is paused.)
8. `test_goal2_and_3_mobile_single_thumb_cork_and_container_drop_trick` — Mobile 1-limb-at-a-time Corkscrew timing and container-drop Corkscrew.
9. `test_biomechanical_realism_corkscrew_and_cartfull` — Strict quantitative audit of head clearance (`>= 0.36 m`), apex height (`1.75..2.45 m`), takeoff smoothness, tight wrap hand distance (`<= 0.40 m`), pinched feet (`<= 0.42 m`), and athletic landing height (`>= 0.68 m`).

### `tests/physical_fidelity_tests.rs` (8 tests)
1. `fidelity_f1_conservation_of_angular_momentum_in_free_fall` — Verifies `Q`, `E`, and `Shift + Q` in a neutral jump create zero phantom helicopter spin (`dL/dt ≈ 0`).
2. `fidelity_f2_mid_air_tuck_plus_head_turn_never_untucks` — Verifies pressing `Q/E` while holding `Shift` in mid-air keeps knees tucked and arms wrapped.
3. `fidelity_f3_grounded_tuck_bends_legs_crouches_and_recovers` — Verifies holding `Shift` on ground bends both knees (~90°), lowers pelvis rock-steady (`~0.66 m`), and stands back up cleanly.
4. `fidelity_f4_inertia_conservation_accelerates_existing_spin_only` — Verifies tucking speeds up active flip spin (`L = I * omega`) without creating spin from zero.
5. `fidelity_f5_frohlich_tilt_twist_requires_existing_flip_momentum` — Verifies head turn + wrap converts active backflip momentum into a full twist (`>= 180°`).
6. `fidelity_f6_ballistic_horizontal_trajectory_no_air_steering` — Verifies `WASD` produces zero horizontal CoM deflection in free fall.
7. `fidelity_f7_no_magic_upside_down_midair_righting` — Verifies upside-down free-fall bodies follow ballistic rotation without magical mid-air flipping upright.
8. `fidelity_f8_single_limb_honesty_matrix_ground_and_air` — Exhaustive matrix checking every single conscious input in isolation on ground and in air.

### `tests/push_off_tests.rs` (13 tests)
1. `a_standing_jump_coils_before_it_leaves_the_ground`: the center of mass dips before toe-off and the takeoff takes a real crouch.
2. `a_push_in_midair_shakes_the_body_and_moves_it_nowhere`: joints twitch, the fall and the angular momentum stay the same.
3. `holding_push_through_a_landing_does_not_jump` and
4. `a_jump_right_after_a_drop_is_prepared_too`: a landing is cushioned, and the next jump gathers first.
5. `one_foot_gives_a_smaller_jump_than_two`.
6. `a_finished_bend_gives_a_small_hop_and_no_rotation`: bend, arch and roll, held and complete before the push.
7. `a_bend_thrown_with_the_push_turns_the_body_its_own_way`: forward, back and to the side.
8. `angular_momentum_stays_constant_in_the_air`, whatever is pressed.
9. `a_flip_needs_a_tuck_to_come_around`.
10. `the_lean_sets_the_direction`: forward, back, left and right.
11. `crouching_first_saves_the_coil`.
12. `a_runner_can_jump_from_any_part_of_the_stride`.
13. `walking_off_a_ledge_mid_coil_cancels_the_jump`.

### `tests/player_behavior_tests.rs` (6 tests)
1. `test_idle_standing_no_bounce` — Zero vertical pelvis bounce over extended idle standing.
2. `test_subconscious_coordinated_forward_run` — Holding `W` alone coordinates legs, arms, spine, and head cleanly.
3. `test_subconscious_dominance_hierarchy` — Verifies `head (0.92)` levels strongly while `arms (0.42)` yield immediately to `U + Q`.
4. `test_realistic_joint_range_of_motion_limits` — Adversarial extreme key-mashing ROM enforcement across all 10 joints.
5. `test_full_player_session_sequence` — Multi-phase simulated play session (idle -> run -> jump -> raise arms -> turn -> trick -> land).
6. `test_touch_joystick_and_input_merging` — Deadzone, radial clamping, and keyboard + touch input merging.

### `tests/pilot_launch_criteria_tests.rs` (6 tests, 1 ignored)
1. `pilot_p8_kicker_ramp_climb_and_big_air_launch` — Running up the 18.5° kicker ramp and launching into a high-altitude flip.
2. `pilot_p8_container_step_climb` — Climbing the 0.72 m step block onto the 1.50 m shipping container. (`pilot_p8_steel_rail_speed_vault`, vaulting the 0.96 m steel rail, is skipped while the speed vault is paused.)
3. `pilot_p12_expanded_pure_physics_trick_repertoire` — Verifies Backflip, Frontflip, Sideflip, Butterfly Twist, and Wall-Kick Flip recognition.
4. `pilot_p11_and_p13_organic_xp_progression_combo_chain_and_style_grading` — Chaining Corkscrew -> Cart-Full within 4 s for x2 combo, S-Rank grading, XP gain, and deeper slow-mo.
5. `pilot_p17_parkour_safety_roll_and_side_sweep_speed_vault` — Full-speed Parkour Safety Roll and side-sweep Speed Vault traversal.

### `tests/motion_naturalness_audit.rs` (4 tests, 1 ignored)
1. `natural_01_sprint_gait_phase_knee_fold_arm_swing_and_smoothness` — 60 Hz audit of sprint knee-fold phase (swing recovery vs. stance), hip/arm arc, and Log Dimensionless Jerk (LDJ) smoothness.
2. `natural_02_speed_vault_full_speed_upright_sweep_no_faceplant` — Verifies 1.0x full-speed Speed Vault with upright sideways leg sweep and smooth LDJ. (Skipped while the speed vault is paused.)
3. `natural_03_parkour_safety_roll_full_speed_compact_360_clean_exit` — Verifies 1.0x full-speed compact 360° diagonal shoulder roll cleanly springing back into sprint.
4. `natural_04_corkscrew_and_cartfull_silhouette_and_landing_quality` — Audits full-body silhouettes, V-split handstand, wrap tightness, and non-over-rotated landings.

### `tests/trick_playtests.rs` (4 tests)
1. `test_running_is_not_mid_trick` — Confirms running stays `1.00x` (`TrickPhase::Normal`).
2. `test_experience_scales_slow_motion` — Confirms higher Experience produces stronger slow-motion time dilation.
3. `test_corkscrew_playtest` — End-to-end Corkscrew playtest.
4. `test_cart_full_playtest` — End-to-end Cart-Full playtest with Hand-Plant Slow-Mo entry.

### `tests/chase_camera_tests.rs` (11 tests)
The real character on an open floor with the camera's yaw simulated at 60 Hz: the camera ends up within a few degrees of behind after a side input either way (held, tapped, from a standstill and from a sprint); held side inputs of any strength never swing the camera back, spin it or make the curve waver for 12 s; a held side key goes all the way round; small steers and stick wobble stay small; running towards the camera, dragging the mouse, turning the head, tricks and falls each leave the camera as described in `PHYSICS_AND_MOTION.md`.

### `tests/inversion_camera_tests.rs` (4 tests)
The `INV CAM` roll through the moves of `INVERSION_CASES`: one full turn per inversion, all one way round, never faster than 460°/s; over and back once for a wobbly handstand; still while the body is only level. `--capture-demo-video DIR --inversion-review [CASE,...]` films the same moves from the player's camera and prints its roll.

### `tests/camera_room_tests.rs` (3 tests)
Plays `ROOM_CASES` in the warehouse with the real physics, steering and camera, in every camera preset at the usual tilt and at the lowest, and checks each frame: the camera at least 0.19 m from anything solid and 0.6 m from the body, head and chest never hidden for half a second, the head inside the picture, no jumps, and no drawing in and out within 0.6 s. Also that a row of columns passing by doesn't move the camera, and that on an open floor it is left alone.

### `tests/user_feedback_tests.rs` (4 tests)
1. `test_arms_up_hold_stable_no_jumping_no_self_collision` — 3-second (180-frame) continuous `ARMS UP` hold verifying `>115°` elevation, `<2.5°/frame` settled step, `<5°` peak-to-peak drift, and strictly positive self-collision clearance.
2. `test_camera_relative_movement_all_headings` — Unit + end-to-end physics verification of `camera_relative_move_dir` across `-Z`, `+X`, `-X`, `+Z`, and pitched camera directions.
3. `test_head_turn_pan_and_inversion_orientation` — Verifies `Q/E` head turn yaw (`±61°`) and inverted `BodyPart::Head` orientation (`head_up.y < -0.55`) during Cart-Full.
4. `test_natural_limb_driven_walk_and_run_no_chest_pull` — Verifies upright relaxed walking chest (`<10.5°`, measured ~`5.7°`) with strong subconscious hip and arm swing.

### `tests/falling_tests.rs` (8 tests)
1. `bad_landings_brace_then_go_limp_then_wait_for_get_up`: 9 drops (under-rotated flips, a trip, flat, on the side, head first, upright from 6 m) go through brace, limp and get up, ignore every other input, lie still and can run again afterwards.
2. The instinctive opening of a flip needs no outside help: angular momentum stays the same.
3. Body parts bounce individually after the impact.
4. Well-timed tricks never turn into a fall, and walking off the container needs no recovery at all.
5. Slightly changed starts all end lying still, on the floor and not in it, without parts inside each other.
6. Getting up from 36 ways of lying never jerks, sinks into the floor or slides on the standing foot, and uses different recordings for different ways of lying.
7. Moving as soon as the character stands ends the get up early.
8. Beside a wall or a crate the character still finds room to stand up.

### `tests/fall_ends_trick_tests.rs` (9 tests)
One for each trick: shoved over at many moments and in four directions, it falls, gets up and then only stands. No push, twist or flip that was still waiting goes on.

### `tests/after_the_hands_tests.rs` (23 tests)
What the keys make of a cartwheel after the push: push alone only jumps, a tap of the head and then a tuck is a cart-front (to both sides, over a grid of timings, looking ahead before the hips fold), bend and tuck after the tap a faster one from the same throw, head and tuck together a Cart-Full (to both sides, at any frame rate), the head alone an upright turn, and tuck alone a jump with the knees up. Keys pressed after take-off flip nothing, the momentum from the floor stays the same in the air, the cart-fronts land at any frame rate and fold about as tight as a person, and the plain jump lands deep in the knees. The back stays straight until the tuck, the hands stay where they are set down, a push never waits until the body has stopped, and the jump is as high as the speed and the turn that are left of the cartwheel. Out of a stand: two recorded plays, whose push comes between the last hand and the first foot, come all the way up before they jump; a push at any moment falls in at most 3 of 108 tries; and a full twist also lands when the tuck comes up to a fifth of a second after the push.

The keys of the front and the back flip are in `tests/flip_keys_tests.rs`: a tuck let go of in time lands from standing and out of a walk, a jog, a run and a sprint, on slow and fast screens; one never pressed, tapped or held into the floor falls; only the push gives height and turn; the body folds only while the key is held.

Head and tuck together gather both arms at the side the head turns to: `tests/arms_to_the_side_tests.rs` measures it in the corkscrew, the full twist out of a run and from standing, a turn in a jump and the side flip, both ways round. Elbows and hands stay within 8 cm of the chest, and the hands together.

The keys of the corkscrew are in `tests/corkscrew_keys_tests.rs`: a tuck let go of in time lands from standing and out of a walk, a jog, a run and sprints, on slow and fast screens; one never pressed, tapped or held into the floor falls; only a head that turns with the kick brings the twist; height and rotation come from the floor alone; and the arms are wrapped only while the tuck is held.

The keys of the butterfly twist are in `tests/butterfly_keys_tests.rs`: a tuck let go of in time lands at every speed, on slow and fast screens; one never pressed, let go of early or held into the floor falls; the head gives the side and the tuck the twist; height and rotation come from the floor alone, and a run carries it further; the arms are wrapped only while the tuck is held; the leg it jumped off folds under the hips, the left one when it turns left and the right one when it turns right; and with good timing it stands where it landed, with a tuck let go of too early it doesn't; and the body turns on over the first foot until the second one is down, then the turn fades.

The keys of the side flip off a run are in `tests/side_flip_keys_tests.rs`: a tuck let go of in time lands from both sides, out of a sprint and a jog, on slow and fast screens; one never pressed, tapped or held into the floor falls; a faster run jumps higher and turns faster; the body folds only while the key is held.

The keys of the kick off a wall are in `tests/wall_kick_keys_tests.rs`: a tuck let go of in time lands out of a run and a sprint, arched or leaned, on slow and fast screens; one never pressed, tapped or held into the floor falls; the leg pushes only with its sole on the wall and nothing but gravity acts after that; without a direction the kick turns nothing, and out of reach of the wall it does nothing.

The legs on the hands and the roll held with the push are in `tests/cartwheel_side_flip_tests.rs`: the feet stay apart upside down and never cross, roll and push give a side flip from standing, out of a run and bent over, push alone only jumps, an early turn of the head wins over a held roll, and a cartwheel that has stopped has no flip left.

### `tests/landing_tests.rs` (6 tests)
1. `falling_never_starts_on_the_way_up`: jumps, flips and pushes thrown off balance, at 0, 55 and 100 experience.
2. `plain_jumps_never_fall_or_stumble`.
3. `experience_keeps_the_head_cool`: a novice panics earlier in the same fall.
4. `an_unstable_landing_falls_at_once_and_stays_down`: fall mode within 0.1 s of touchdown, no support from then on, and only the get up raises the body.
5. `a_shaky_landing_is_saved_by_the_legs`: steps bring it back; every push goes through a foot on the floor, never pulls and stays within the grip of shoes.

### `tests/trick_quality_tests.rs` (7 tests)
What a player sees of the Cart-Full, the back, front and side flip, the butterfly twist, hand-plants, and wall-kick flips.
1. `feet_stand_on_the_floor_in_every_trick`: no foot more than 6.5 cm into the floor, no fall, the right name.
2. `the_cartwheel_shows`: the visible trunk goes upside down with the simulated one.
3. `a_cart_full_comes_round_to_its_feet`: 15° to 50° from upright at touchdown, bent forward and not back.
4. `a_cart_full_lands_at_any_frame_rate`: 24 to 144 pictures a second, with little and much experience: named, clean, and standing still after it.
5. `a_butterfly_twist_stays_level`: the head at most 45° below level.
6. `hand_plant_while_rolling_or_bending_moves_in_direction_without_foot_slide`: hand-plant initiation moves in the intended direction without foot sliding.
7. `wall_kick_flip_uses_foot_not_hands_and_flips_backward`: wall-kick flips push off the wall with the foot rather than hands and flip cleanly backward.

### `tests/obstacle_tests.rs` (23 tests)
Plays the runs of `src/obstacle_cases.rs` (14 courses at walk, jog and sprint).
- A walk into something tall stops on its feet, a jog bumps back and is caught, a sprint bounces back and falls over backwards every time, from any stride and a little off straight too; into the crate from 81 starts it steps back, lands hips first and ends on its back with nothing in the floor; low things trip; hands are up before the hit; a glancing hit staggers.
- A walk steps onto and over low things from any point of the stride, at three speeds, and a jog over a single pallet.
- A trip tips the trunk over evenly and never speeds the body up, and both hands are ahead when the chest lands.
- Nothing is passed through or slid up, brushing past costs nothing, a vault made in time is no collision, and a run repeats exactly.
- Tiny differences at the start change neither the speed of a vault nor a landing in front of a wall.
- Up to a wall: within 30 degrees the feet stop and a palm lies on it (within 2 cm); at a slant the character turns along it without sliding; corners and ends.

`cargo run --release --example obstacle_report` prints a table of all runs, and with a name (`rail-sprint`) one run step by step.

### `tests/vault_tests.rs` (3 tests)
1. `in_a_vault_only_the_hand_and_gravity_act_on_the_body`: adds up every force and moment in the air; what isn't gravity, a touch or air drag has to be one hand's push at the spot where it lies.
2. `a_vault_comes_off_from_nearly_every_run_up`: 64 run-ups at the crate and the rail. The hips never rise a second time and the body never stands up on top.
3. `too_slow_or_too_late_does_not_get_over_the_crate`.

### `tests/gait_contact_tests.rs` (3 tests, 1 ignored)
1. `gait_report_records_contacts_and_steps` — Sanity check that the gait recorder finds foot contacts and alternating strikes on the empty runway floor.
2. `sprint_feet_stay_planted_and_timing_is_human` (`#[ignore]` until physics-level mocap tracking replaces external support forces, issue #1) — Gait gate: planted-foot skate, step frequency, duty factor and flight time against motion-capture practice and published runner data. Run with `cargo test --release --test gait_contact_tests -- --ignored --nocapture`.
3. `visible_feet_stay_planted_while_running` — Gates rendered foot planting across slow jog (`0.25`), run (`0.65`), and sprint (`1.0`) inputs (`<= 10%` skate frames, `<= 0.30 m/s` mean speed while planted).

### `tests/gait_shape_tests.rs` (1 test)
1. `back_rounds_forward_while_jogging_and_sprinting` — Verifies that across every frame of a steady jog and sprint, the visible back rounds smoothly forward from lower through middle to upper spine thirds (never arching backward).

### `tests/turn_lean_tests.rs` (1 test)
1. `legs_and_hips_lean_into_curves` — Verifies that during curved running at jog and sprint speeds, both the hip line and the planted leg lean inward into the turn together.

### Visual foot planting (`src/foot_lock.rs`, issue #1)

While running, the rendered feet are planned instead of copied from the physics feet: each foot is planted for the stance part of its gait cycle (duty factor from runner data) where the hip passes over it at mid-stance, swings along an arc in between, and the thigh and shin are solved with two-bone IK; late in stance the heel lifts about the ball of the foot, and the visible pelvis drops up to 10 cm when a leg can't otherwise reach. The simulation is unchanged. `cargo run --release --example gait_report -- --visible` scores the rendered feet, and `visible_feet_stay_planted_while_running` gates them.

### Gait report & tuning sweep (`examples/gait_report.rs`, `examples/gait_sweep.rs`, issue #1)

```bash
cargo run --release --example gait_report [-- OUTPUT_DIR]
cargo run --release --example gait_sweep [-- --reference CYCLE_CSV]
```

`gait_report` runs the ragdoll straight ahead on an empty 400 m floor (`ParkourWorld::new_runway_at`) at three input speeds, writes one per-frame CSV per speed (feet, pelvis, assist force, shin contacts, gait phase, joint angles) and prints a Markdown table. `gait_sweep` runs a grid sweep over `LocomotionTuning` (`run_shin_friction`, `run_support_scale`, `run_propulsion_scale`) and prints a comparative table. Metrics live in `src/gait_metrics.rs` and use NVIDIA Kimodo's skate definitions: a foot is in contact when it is under 5 cm on this frame and the next, and a contact frame skates when the foot moves faster than 0.2 m/s horizontally. Assist share is the grounded support force (`ParkourWorld::ground_assist_force`) as a fraction of body weight.

---

## 3. Headless Visual & Video Capture Modes (`src/main.rs`)

All capture modes run deterministically and exit automatically after saving PNGs. On headless Linux servers, use software Vulkan (`llvmpipe`) with `xvfb-run` and `CARGO_MANIFEST_DIR`:

```bash
WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=/path/to/game-tricking \
  xvfb-run -a -s "-screen 0 1280x720x24" \
  cargo run --release -- <FLAG> <OUTPUT_DIR>
```

> **Note**: Avoid `WGPU_BACKEND=gl` on native Linux (the Bloom `Rg11b10Ufloat` render target requires Vulkan/Metal/DX12).

| CLI Flag | Output | Purpose |
| :--- | :--- | :--- |
| `--capture-run-video <dir> [--no-foot-lock]` | 216 frames @ 24 fps | Side-view straight runs at slow jog, run and sprint input (issue #1); `--no-foot-lock` renders without visual foot planting for before/after comparison |
| `--capture-run-video <dir> --gait-review` | 24 fps clips | Multi-angle jog clips from the side, the front, and through 180° and 90° turns for frame-by-frame locomotion review |
| `--capture-run-video <dir> --push-review [CASE,...]` | 84 frames per case @ 48 sim fps | Scripted push-offs (`PUSH_CASES`): standing, in midair, on one foot, from finished and unfinished bends; 24 fps playback is half speed |
| `--capture-run-video <dir> --obstacle-review [CASE,...]` | 30 sim fps (120 around contact) | Close-up films of the runs in `src/obstacle_cases.rs`; each frame number is its simulation step (`1/120 s`) |
| `--capture-fall-video <dir> [--clip N]` | 3420 frames @ 24 fps (228 with `--clip N`) | Seven falls and get ups (backflip short of height, trip off the container, off-axis side flip, upright from 6 m, flat on the back, front and side) plus eight landings |
| `--capture-steer-video <dir> [--obstacles [CASE,...]] [--fixed-camera] [--through-walls]` | 30 fps clips | Player's own camera through steering/turning clips (`STEER_CLIPS`), or `ROOM_CASES` near walls and containers with `--obstacles`; `--fixed-camera` / `--through-walls` disable chase/room avoidance for before/after comparison |
| `--capture-demo-video <dir> [--inversion-review [CASE,...]]` | 24 fps montage (30 fps with `--inversion-review`) | Full gameplay montage frames ready for `ffmpeg` MP4 encoding; `--inversion-review` records `INVERSION_CASES` from the player's camera with `INV CAM` enabled and prints camera roll |
| `--capture-demo <dir>` | 6 hero PNGs | Character front, closeup, warehouse establishing, Cart-Full hand-plant, Cart-Full twist apex, Corkscrew apex |
| `--capture-scenarios <dir>` | 6 scenario PNGs | Sprint stride, jump cushion, plinth stand, wall-brace, vault, container drop |
| `--capture-filmstrips <dir>` | Multi-angle trick strips | 3/4 + side-view biomechanics frames for Corkscrew and Cart-Full |
| `--capture-motion-audit <dir>` | 60-frame audit sets | Walk, sprint, jump, turn/wall, Corkscrew, and Cart-Full strips |
| `--capture-physics-audit <dir>` | 30-frame physics audit | Grounded tuck, mid-air tuck+head, mid-air head-only (`L = 0`), Corkscrew, Cart-Full |

---

## 4. CI & Deployment Workflows (`.github/workflows/`)

- **[`ci.yml`](../.github/workflows/ci.yml)**: Runs on every push and PR to `main` on `ubuntu-latest`, installing X11 build headers and executing `cargo test -- --nocapture` across all active integration tests (184 of 189; 5 `#[ignore]`) and 68 unit tests.
- **[`motion-guard.yml`](../.github/workflows/motion-guard.yml)**: Runs on every push and PR to `main` (and `workflow_dispatch`), comparing every scene in `motion_guard/requirements.md` against `motion_guard/baseline/`, posting the Markdown report to the workflow summary, and uploading rendered comparison videos and contact sheets as the `motion-guard` artifact for 14 days.
- **[`deploy-web.yml`](../.github/workflows/deploy-web.yml)**: Runs on every push to `main` (and `workflow_dispatch`), compiling the `wasm32-unknown-unknown` release bundle via `trunk build --release --public-url /game-tricking/` and publishing `dist/` directly to GitHub Pages.
