# Physics, Subconscious Motion & Camera Design

This document details the biomechanical control model, physical conservation laws, joint actuation, and camera math powering **STRIDE**.

---

## 1. Motion Architecture

Character motion combines a real-time 120 Hz articulated ragdoll with targeted visual and motion-capture layers:

1. **Conscious (`LimbInput`)** — Raw player intent (`move_dir`, `head_turn`, `torso_pitch`, `torso_roll`, `arm_raise`, `arm_tuck`, `kick_left`, `kick_right`, `push_off`, `get_up`).
2. **Subconscious (`src/subconscious.rs`)** — Procedural posture & coordination layer that computes target joint angles (`CoordinatedPoseTargets`), upright support height, and vestibular head-leveling, informed by a baked mocap jog cycle (`src/mocap_reference.rs`) and optional hand-edited offsets (`src/motion_edits.rs`, `src/move_edits.rs`).
3. **Physics (`src/physics.rs`)** — Gravity, rigid-body inertia, impulse-joint motors, ground/wall contacts, and free-fall angular momentum conservation.
4. **Rendered Locomotion & Retargeting (`src/posture.rs`, `src/foot_lock.rs`, `src/gait_profile.rs`, `src/character.rs`)** — Maps the 11 physics capsules onto the 21-bone glTF rig. During familiar grounded motion (standing, walking, running), `PostureAuthority`, 2-bone analytical foot-locking IK, and speed-blended gait profiles keep feet planted and posture natural; during tricks, jumps, vaults, impacts, and falls, authority drops to `0.0` so raw physics drives the skeleton. (Getting up from a fall plays kinematic mocap via `src/get_up.rs`.)

### Subconscious Dominance Hierarchy (`SubconsciousWeights`)

Not all body parts surrender equally to conscious overrides—mirroring real human motor control (you don't consciously think about keeping your head level, whereas your arms respond immediately):

| Body Region | Default Subconscious Weight | Behavior |
| :--- | :---: | :--- |
| **Head / Neck** | `0.92` | Strongest vestibular head-leveling reflex on ground; `Q/E` consciously turns yaw while pitch/roll stay level |
| **Pelvis / Core** | `0.85` | Maintains upright stance height (`~0.935 m`), sub-millimeter idle stability, and persistent heading alignment |
| **Torso / Spine** | `0.72` | Coordinates athletic sprint lean, turn banking, braking counter-lean, and yields to `I/K/J/L` |
| **Legs** | `0.65` | Drives walking/running stride, jump coil, landing crouch, grounded tuck, and yields to `1/2` kicks & airborne wraps |
| **Arms** | `0.42` | Lowest dominance—swings naturally during gait but yields almost immediately (`max_override = 0.98`) to `U/O/Shift` |

Blending uses `SubconsciousWeights::blend_angle(weight, sub_angle, con_angle, demand, max_override)`: when `demand == 0`, the subconscious owns 100% of the joint; as `demand -> 1`, conscious control dominates inversely proportional to `weight`.

---

## 2. Human Anatomical Range of Motion (`AnatomicalJointLimits`)

Every joint target is clamped in `subconscious.rs` and strictly projected top-down after every physics substep in `ParkourWorld::enforce_anatomical_joint_limits` (preserving welded anchors and damping outward velocity at stops):

| Joint | X (Pitch / Flexion) | Y (Yaw / Twist) | Z (Roll / Abduction) |
| :--- | :---: | :---: | :---: |
| **Spine** | `-72° .. +35°` | `-45° .. +45°` | `-35° .. +35°` |
| **Neck** | `-38° .. +42°` | `-68° .. +68°` | `-30° .. +30°` |
| **Left Shoulder** | `-50° .. +165°` | `-60° .. +60°` | `-150° .. +35°` |
| **Right Shoulder** | `-50° .. +165°` | `-60° .. +60°` | `-35° .. +150°` |
| **Elbows (1-DOF Hinge)** | `0° .. +135°` (no hyperextension) | `0°` | `0°` |
| **Left Hip** | `-35° .. +120°` | `-35° .. +35°` | `-60° .. +18°` |
| **Right Hip** | `-35° .. +120°` | `-35° .. +35°` | `-18° .. +60°` |
| **Knees (1-DOF Hinge)** | `-138° .. 0°` (no forward bend) | `0°` | `0°` |

---

## 3. Overhead `ARMS UP` Stability & Self-Collision Fix

### Root Cause of Overhead Arm Oscillation
Rapier 0.22's `SphericalJoint` angular position motors evaluate `2 * asin(q_rel.imag()[axis])` independently per axis. For large pitch elevation `rx > 90°` (`sin(rx/2) > cos(rx/2)`), the quaternion derivative couples `AngY` and `AngZ` with a 90°-rotated skew-symmetric Jacobian:
- At `rx = 142°`, `cos(71°) = 0.325` while `sin(71°) = 0.946` (3x stronger off-diagonal coupling).
- Any slight disturbance caused `AngY` and `AngZ` position motors to push sideways into a limit-cycle spiral, making held `ARMS UP` jump violently and collide with the head.
- In addition, using a fixed negative Z splay (`-0.24 rad`) above `90°` tilted raised arms **inward** toward the head instead of outward.

### Solution (`src/subconscious.rs`, `src/physics.rs`)
1. **Continuous Outward Splay**: `outward_z = -0.26 * lift.cos()` produces negative Z abduction when arms hang downward (`cos > 0`) and flips smoothly to positive Z outward splay when arms point overhead (`cos < 0`), keeping raised arms cleanly clear of the head at every angle.
2. **Critically-Damped Implicit 3D Quaternion-Error Velocity Motor**: When holding `ARMS UP` above `1.65 rad` (`95°`), `apply_shoulder` computes the exact shortest-arc error in the torso (`body1`) frame:
   - `q_cur_rel = torso_rot.inverse() * uarm_rot`
   - `q_err_local = q_des_rel * q_cur_rel.inverse()`
   - `w_target = clamp_norm(q_err_local.scaled_axis() * 42.0, 18.0)`
   - Drives all 3 axes via Rapier's 5-argument implicit `set_motor(axis, 0.0, w_target, 0.0, 480.0)`—explicitly zeroing residual spring stiffness (`0.0`) so `sh_kp * dt = 42/60 = 0.70 < 1.0` converges monotonically with zero overshoot, zero gravity sag, zero self-collision, and exact conservation of internal angular momentum.
   - Below `1.65 rad` (normal gait, tuck wraps, cartwheel), 5-argument `set_motor(axis, t[i], 0.0, sh_stiff, sh_damp)` resets `target_vel = 0.0` cleanly on every transition.

---

## 4. Natural Hip & Limb-Driven Locomotion

To avoid the "chest being pulled by an invisible rope" feel:
- **Hip-Driven Propulsion (`src/physics.rs`)**: Ground horizontal drive force is applied **84% to `Pelvis` / 16% to `Torso`** while moving (switching to 60% / 40% during hard braking so emergency stops lean back naturally), with a smooth `horiz_gain = 175 + 55 * run_blend` ramp.
- **Speed-Matched Gait Cadence & Mocap Reference (`src/mocap_reference.rs`)**: At jogging speeds (up to `1.9 m/s`, fading out by `2.7 m/s`), the joint motors track an averaged 64-sample gait cycle baked offline from the 100STYLE neutral forward run (`assets/mocap/run_neutral_cycle.csv`, advanced by distance traveled). Above jog speeds it transitions smoothly into procedural stride math and gait-profile cadence (`stride_time` relative to leg length).
- **Relaxed Walk vs. Athletic Sprint (`src/subconscious.rs`)**:
  - Walking holds an upright relaxed chest (`~5.7°` lean, zero sudden acceleration chest-yank), natural stance-leg hip adduction (`±0.03 * stride_sin`), and crisp contralateral arm/leg swing.
  - Sprinting opens organically into a ~13°–15° forward lean, `~100°+` swing-phase heel recovery fold (`c > 0`), and dynamic arm pumping.
- **Deep-Knee Landing Quad Cushion**: A downward-only quad cushion activates when `avg_vy < 0.0` and `0.35 < rel_h < 0.76` (disabled during intentional grounded tuck and never triggered by forward obstacle raycast steps) so high-apex trick landings absorb athletically around `0.70–0.86 m` without knee collapse.

### Rendered Locomotion, Posture Authority & Hand Edits

Because the physics body is supported by pelvis/torso forces during steady running, four visual/control layers keep the visible stride grounded and human without altering free-fall or impact physics:

- **Posture Authority (`src/posture.rs`)**: Tracks per-part subconscious authority (`torso`/`head`: `0.90`, `arms`/`legs`: `0.85`) during familiar grounded standing, walking, and running. It stiffens walk/jog joint motors once settled (`motor_gain`) and blends rendered bone orientations toward their pose targets in `character.rs`. The moment a trick, jump, vault, roll, collision, or fall begins—or another system lowers `familiar_motion_cap`—authority drops rapidly (`FALL_TIME = 0.06 s`) to `0.0` so raw physics shows through.
- **Visual Foot Planting & 2-Bone IK (`src/foot_lock.rs`)**: Plans where each rendered foot lands on the floor or steps, keeps it planted for its speed-dependent stance share (duty factor from `gait_profile.rs`), swings it along a clearance arc in between, rolls the heel up late in stance, and solves the rendered thigh and shin with 2-bone analytical IK from the physics hip (with smooth runner's pelvis bob). Right before an obstacle impact (`45 ms`), the simulation adopts the visible running pose so collisions match what is drawn.
- **Gait Profiles & Turn Banking (`src/gait_profile.rs`, `src/character.rs`, `src/physics.rs`)**: During settled running, `apply_gait_profile` shapes side-view trunk (three spine thirds), head, upper-arm, elbow, and swinging-foot angles by blending a baked 100STYLE jog profile (`assets/gait/jog.csv`) and a hand-authored sprint profile (`assets/gait/sprint.csv`) by dimensionless speed `v / sqrt(g * leg)`. In curves, the simulation tracks a conservative `turn_lean` while `visible_bank` and `travel_lead` lean the rendered legs, hips, and trunk together into the turn (`atan(v * turn_rate / g)`).
- **Hand-Edited Motion Offsets (`src/motion_edits.rs`, `src/move_edits.rs`)**: `assets/motion/run_edits.csv` stores per-phase curve and timing offsets for walking/jogging/sprinting and per-time joint-aim/parameter offsets for one-shot moves (jumps, tricks, landings, bracing, walls, and get-ups), authored in `cargo motion-editor` ([MOTION_EDITOR.md](MOTION_EDITOR.md)). For physics-driven moves, edits shift joint motor aims rather than forcing external trajectories, so conservation of angular momentum and impacts remain intact.

---

## 5. Push-Off & Free-Fall Physical Fidelity (`F1–F8`)

### Push-off (`src/push_off.rs`)

A push is a push against the ground. `PushOff` runs three phases:

1. **Gather**: the body coils (hips, knees, arms back). It starts only with a foot on or close to the ground, and it is skipped as far as the body is already crouched. A fall is cushioned first.
2. **Extend**: the legs straighten. Only now is there an outside force, the ground's reaction under the planted feet. Its line runs through the center of mass, so by itself it turns nothing. Its size and direction depend on:
   - *stance*: one foot pushes with less than two (a leg still swinging up adds part of the difference);
   - *posture*: the farther the trunk is bent, arched or rolled, or a leg is held up, the less stroke is left; feet that aren't under the body send the jump the way it leans;
   - *run-up*: horizontal speed is kept. Into a front flip both feet are planted ahead of the body and brake part of it.
3. **Flight**: the outside force ends the moment the feet are off the floor. With no foot down a press only makes the body try (`AirAttempt`): it twitches, and the center of mass keeps falling.

**Rotation comes from a limb that is still moving.** A bend, arch, roll, head turn or kick that begins with the push (held for at most `THROW_FRESH` before it) is drawn back in the coil and thrown during the extension, and the reaction to that throw is the only moment the feet put into the body. Once the motion is finished there is nothing left to throw, so a push from a held bend is a small hop without rotation. An untucked throw doesn't bring the body all the way round; tucking does.

A forward bend together with a turn of the head is a butterfly twist: the chest swings round low and the back leg up behind it, so the body turns and twists about level with the floor instead of going over head first.

**The butterfly twist has key poses of its own (`src/butterfly_form.rs`).** They are set by hand (`BUTTERFLY`), mirrored for the other side. The run goes into a wide step: the legs brake (`BRAKES_TO`), hips and chest turn side on, dip and swing round (`TURNS_IN`), the front foot comes down on its spot and stays there (`STEPS`, `SPOT`), and the back leg lets go of the floor and swings up (`LIFTS`). Only the front leg pushes. The push works towards the angular momentum the jump needs (`SPIN`) and never gets more of it than a push line `LEVER` off the center of mass gives. It is the same whatever the tuck does. In the air nothing is added and nothing steers. The trunk already leans towards the axis that the whole body turns about, so part of that turn is twist. The hips rise about 46 cm. A person's rise 35 cm in the same time, because the game's gravity is stronger. It lands bent over on the leg it jumped off. Putting the other one down next isn't a step to catch a fall (`put_down`), and the turn runs out on the feet, so it may end up facing back.

What becomes of the butterfly twist is up to the player. The dip and the head give the turn and its side, and a run adds to how far and how high the push sends the body (`JUMPS`). In the air the arms come in with the tuck and stay in for as long as it is held, at the side the head turns to (`arms_to_the_side`), or in front of the chest when the head is straight again (`ARMS_CROSSED`). The leg it jumped off folds with them (`NEAR_LEG_FOLDED`): the knee bent to about 70° and well below the hips, the foot close to the seat. Together that takes almost half off the inertia about the trunk, and the twist speeds up. When the tuck is let go of, the arms fly out (`ARMS_FLY_OUT`), that leg stretches (`LEG_OUT`) and both reach for the floor (`OPENS_FROM`), not when it would fit, nothing holds a tuck let go of early, and no reflex opens the body while it is held. Without the tuck, or with one let go of at 0.7 s, it doesn't get round and falls. A body that is still wrapped when the floor comes, or has had less than 0.03 s to open (`READY`), can't catch itself (`butterfly_misses_the_floor`). The tuck has to go 0.92 to 1.02 s after the press (game time), at any speed, and 0.94 to 1.00 s for a landing that stands: the leg reaches for the spot where it takes the turn of the landing (`REACHES`), the back stays bent and comes up slowly (`BENT`), because pulled up fast it shoves the whole body along, and it waits a little longer before it takes a step (`WAITS`). The first foot down is a pivot. The body turns on over the ball of it with what it has left (`PIVOTS`), and the other leg comes round with the body, from up behind (`BEHIND`) down beside it, about 0.18 s (`SECOND`) and 70° later: it aims for a spot under the turning body, not for one on the floor (`STRIDE`). The hips stay low until then, because on stretched legs it would hop round (`LEGS`). Both feet then take the rest of the turn out. In a motion capture of a person's butterfly kick the second foot comes 0.25 s and about 90° after the first. Nothing holds it. Let go of sooner or later the turn doesn't come out even, and it steps after itself or falls. What still goes by itself: the wind-up with its wide step, the swing of the arms, the back and the back leg, how hard the leg pushes and brakes the run, and an opened body that reaches for the floor, puts the second foot down and catches its balance.

**The corkscrew follows a person (`src/corkscrew_form.rs`).** From the wind-up until shortly before the landing the muscles aim at what a real person's joints do (`CORKSCREW`), mirrored for the other leg. The last step of the run goes into the kick: the legs brake (`BACK`, `BRAKES`), the hips turn towards the leg that will kick and come round again as it swings through, the trunk leans in and the arms are back (`COMES_ROUND`). It takes off from one leg: that foot comes down on a spot ahead of the hips as late as the rest of the way fits over it (`OVER_ONE_FOOT`) and stays there, the hips stay up (`RIDES_AT`), and the other knee swings up past them before the standing leg has straightened. The push keeps some of the run (`TRAVELS`). Arms and leg are up before the foot leaves the floor. The push works towards the same angular momentum every time (`SPIN`), wherever the jump will come down, and never gets more of it than a push line `LEVER` off the center of mass gives. It takes off slower than a full jump (`PUSH_SHARE`): the hips rise about 47 cm. A person's rise 33 cm in the same time, because the game's gravity is stronger. So the push has to turn the body faster than a person's does. It reaches for the floor with bent knees and the feet close together (`LANDS_ON`), lands folded over them, the legs and the back take the weight, and then they push the body up (`corkscrew_landing`).

What becomes of the jump is up to the player. The kick gives the rotation over backward (the first of `SPIN`, about 72 kg m²/s). The twist, about 26 kg m²/s about the vertical, comes only from a head that turns towards the standing leg before that foot has left the floor. Without it the same kick is a back flip off one leg, and a head that turns later has nothing to push against. In the air the body is wrapped exactly while the tuck is held, and stays so for as long as it is held (`HOLDS`). It opens when the tuck is let go of (`OPENS_FROM`), not when it would fit, nothing holds a tuck let go of early, and no reflex reaches for the floor while it is held. Arms and legs that are still wrapped when the floor comes, or have had less than 0.03 s to open (`READY`), can't catch the body (`corkscrew_misses_the_floor`). The tuck has to go 0.90 to 0.98 s after the press (game time), at any speed. What still goes by itself: the wind-up with its last step, the swing of the arms and of the back, how hard the leg pushes and brakes the run, how far the arms tilt the body into the twist while the head is turned (`steer_twist`), and an opened body that reaches for the floor and catches its balance.

**The form of the flips (`src/flip_form.rs`).** A plain front flip or back flip aims its joints for what real people do (`motion_guard/person/`): the trunk leans over the feet in the crouch while the arms are behind, the arms are up before the feet leave the floor, the hips fold at once, the hands go to the shins, and the feet land under a body that is still folded, sinks and only then stands up. `BACK` and `FRONT` hold all of the angles and times. These are aims for the muscles and shares of the legs' push and of the spin. No force is added. Side flips, kicks and twists don't use it.

Height and turn come from the push alone, by the same rule from standing and at any speed: how deep the legs are bent, whether both feet stand (the push waits up to 0.1 s for the second one), how much of a run they brake, and how long the trunk is still being thrown. The push line never passes farther from the middle of the body than a foot's length, and nobody throws harder than `turns` (52 kg m²/s forward, 46 to 50 backward). The middle of the body rises 33 to 39 cm in a front flip and 68 to 87 cm in a back flip, more the faster the run.

In the air both flips do nothing for the player. The body is folded exactly while the tuck is held, about 3 kg m² in a front flip and 4 in a back flip against 6 opened, and angular momentum does the rest. It opens when the tuck is let go of, not when it would fit, nothing holds a tuck let go of early, and no reflex reaches for the floor while the tuck is held. The tuck has to go about 0.70 to 0.74 s after the press in a front flip and 0.90 to 0.98 s in a back flip (game time). What still goes by itself: the crouch and the swing of the arms, the arms that keep the long axis square to the flip (`steer_twist`), and an opened body that reaches for the floor and catches its balance.

**The side flip off a run (`src/side_flip.rs`)** does nothing for the player in the air. The roll counts only with the push. The leg lifts by itself with 3.6 m/s, and the speed of the run (up to 5 m/s) adds to that and to the turn, so a jog jumps lower and turns slower than a sprint. In the air the body is folded exactly while the tuck is held (0.1 s to fold or open), and angular momentum does the rest: about 5 kg m² folded, 8 to 11 opened. It opens when the tuck is let go of, not when it would fit, and no reflex reaches for the floor while the tuck is held. Out of a sprint the tuck has to go 0.70 to 0.86 s after the press (game time), out of a jog 0.80 to 0.90 s. What still goes by itself: the arms keep the long axis square to the flip (`steer_twist`), and an opened body reaches for the floor and catches its balance. The side flip out of a cartwheel (`src/cart_roll.rs`) still folds and opens by itself.

**The visible feet.** The simulated legs end in a rounded tip. In the crouch, the push and the landing of the tricks in `SOLES_HELD` the visible foot stands flat on the floor, and where the ankle can't bend that far its heel comes up (`stand_on_the_soles`).

**The kick off a wall (`src/wall_kick.rs`)** is a leg that pushes for as long as its sole is on the wall. Who jumps at a wall swings the right foot up towards it as soon as the legs push off, higher while the body still rises fast. The sole stays on its spot (`hold_the_sole`). `Space` works the leg for a quarter of a second (`waits`): only when the sole meets the wall in that time does the wall push back, at that spot, with at most 5 kN (`strength`), less the faster the leg already stretches (`fastest`), and no steeper than a shoe holds (`grip`). It brakes the run first. That presses the shoe to the wall, and the grip this gives is what lifts the body. The turn is the push times how far it goes past the middle of the body, at most 30 cm (`lever`): `K` pushes past the front of it and goes over backward, `J` and `L` tilt that to a side, `Q` and `E` add a twist, and with none of them the push goes through the middle and turns nothing. How hard the player turns is set by how long the flight will be (`turn_to_land`), between 44 and 63 kg m²/s, and is only reached when the wall gives that much. After that only gravity acts: the body is folded exactly while the tuck is held, once the foot is off the wall, and nothing opens it, holds the turn or lifts the body.

So the kick has to come near the top of the jump. A body that still rises at more than about 3 m/s leaves the wall behind before the leg has stopped it, and falls short of the turn. That is what a jump right in front of the wall does. The jump that works starts about 2.6 m before the wall out of a jog (3.6 m/s), 3.4 to 3.7 m out of a run (4.8 m/s) and 3.5 to 4.4 m out of a sprint (5.7 m/s). Slower than a jog the wall gives too little to come round. `Space` counts from about 1.6 m to 0.8 m before the wall, and the tuck has to go 0.40 to 0.55 s after it (game time). What still goes by itself: the foot that goes up to the wall, how hard the leg turns the body, and an opened body that reaches for the floor and catches its balance.

The hand-plant push (Cart-Full) still uses its own `TakeoffDrive`.

`cargo run --release --example push_report` prints what each scripted push in `demo_scripts::PUSH_CASES` does (takeoff time, height, angular momentum), and `--capture-run-video <dir> --push-review` renders them.

### Speed vault (`src/vault.rs`)

What gets the body over an obstacle is what a person has:

1. **Run-up**: a vault can be asked for from 0.8 m plus half a second before the obstacle. The run goes on, and the last strides get a little shorter or longer so that a foot stands where the push has to come from.
2. **Push of a leg**: the push-off above, on one foot, no stronger than in a running jump. It passes a little beside the center of mass, which tips the body towards the hand.
3. **Flight**: only gravity acts. The legs fold up to the side.
4. **Hand**: the hand across from the foot that pushed (either one) goes onto the obstacle. While it is there, one force acts at the palm: up to 0.8 times the body's weight, never a pull, and no more sideways than skin holds on wood or steel. It lifts the body a little and, passing beside the center of mass, turns it back for the landing. A hand that has slipped off its spot pushes on nothing.
5. **Flight and landing**: the legs open once they are past the far edge. Nothing holds the body before a sole is within 6 cm of the floor. From there it is an ordinary landing at a run.

Nothing holds the height of the body or turns it upright on the way. Too slow, too close or too late, it runs into the obstacle or comes down on it, and what happens then is up to balance and falling.

`Style` holds the timing, the leans and the folds for a deep block, a rail and a low block, and what changes with the speed. A vault mixes them by the depth and height of its obstacle.

### Free fall

Once feet and hands leave support:
- **Strict Conservation of Angular Momentum (`dL/dt = 0`)**: External vestibular head-righting and upright stabilization torques turn off (`0.0`). Turning the head (`Q/E`) in mid-air from a plain jump produces internal neck/hip counter-rotation only—never phantom helicopter spin.
- **Orthogonal Grounded & Mid-Air Tuck (`Shift`)**:
  - On the ground, holding `Shift` bends both knees (~90°) and hips into a rock-steady athletic crouch (`~0.66 m`) without bouncing.
  - In mid-air, holding `Shift + Q/E` gathers both arms at the side the head turns to, in every trick (`arms_to_the_side`): that elbow goes back along the flank with its hand at the chest, the other arm comes across the chest, and the hands meet there. Both arms stay within a few centimetres of the trunk. The faster the body spins, the harder shoulders and elbows hold on (`SHOULDERS_ASIDE`, `ELBOWS_ASIDE`); without any spin they come in softly, or they would throw the body round. The knees stay tucked while turning the head cleanly (head turn never untucks the body).
- **Inertia-Change Spin Acceleration (`L = I * omega`)**: Whole-body angular momentum is measured at toe-off and held after every step (`hold_flight_momentum`), so tucking speeds up the spin only because the limbs really come closer to the axis.
- **Fröhlich Tilt-Twist Coupling**: When the takeoff gave real angular momentum, turning the head + wrapping tilts the body's long axis away from `L` at a limited rate, which turns part of the flip into twist. The total stays the same.
- **Opening for the Landing**: The subconscious opens a tuck in time to come down feet first, by posture alone. Letting go of a tuck too early, instinct keeps it a moment longer when the rotation would otherwise stop short (`finish_rotation`). The momentum stays the same; only the shape changes.
- **Ballistic Trajectory**: Zero mid-air horizontal steering (`WASD` does not push the CoM in free fall) and zero magic upside-down righting.

---

## Landings (`src/balance.rs`)

At touchdown `judge_landing` looks at the lean of the trunk a moment ahead and at the distance from the feet to the point where a foot would have to stand to stop the body. Vertical speed and experience move the limits. All thresholds are in `balance::tuning`.

- **Stable**: normal control goes on. Its support is cut down to what the ground can give through the soles (`limit_to_soles`): no pull, no more grip than shoes have, and only torques that fit a point under the feet.
- **Shaky** (`FallPhase::Recovering`): instinct fights for balance. The legs give and push, the feet step to the point that can stop the body (a linear inverted pendulum's capture point, up to 7 steps), arms and trunk work against the lean. The only outside force is `ground_reaction`: it pushes through a planted sole, stays inside the friction cone, and can't exceed what legs do. What the solver's own contacts already push is taken off first. It ends standing, running on, or in a fall. The neck keeps the head level (`level_head`), and a body that stands up straight after 2 s or 7 steps is saved. After running into something the legs step as in `HIT`, after a landing as in `LANDED`.
- **The steps of a stumble** are those of a person who catches the balance: few, 5 to 15 cm high and long, with a foot on the floor nearly all the time. For that the hips sink (`leg_reach`), come up slowly between steps (`rise`) and turn into the way it stumbles (`turns_to_step`), and a foot that has pushed off trails until its turn comes (`TRAILS`). Backward the hips let the legs reach less far, so the steps are shorter and quicker (`BACKWARD`). While the legs still take a landing, up to a first step that belongs to it, they work as in `LEGS_TAKE_IT`.
- **Lost**: nothing holds the body. It topples straight away, reaching for the floor, and only a get up brings it back.
- **Running landings**: a body that comes down facing where it goes, without a rotation left, carries on in stride with the support of the run. The foot in front is the first step (`carry_on_the_stride`), and with the stick let go the legs run the speed out (`run_out`).
- **Off an edge**: the last push of the foot takes out the rotation that the swinging legs leave (at most 0.35 m/s of push), and the feet come down under the body (`feet_reach`).
- **Vaults and safety rolls**: the hands on the obstacle carry the body for the first 0.45 s, the roll for 0.75 s.
- **Past saving**: once a foot would have to stand more than 0.5 m from under the body, the legs give way. A push that would turn the body over faster than it topples anyway is left out, and a stepping leg that gets stuck on the floor yields instead of springing open. Both would throw the body up or head first at the floor.
- **After a trick** the landing keeps its own shape, with the head bowed, until it is plain that this is a fight for balance (the second step, a trunk that tips, or 0.8 s). Then the neck tightens and keeps the head level, as after any stumble.

- **Lost, and then not**: a landing judged lost on the way down is judged again while the body goes over. If it comes up over its feet after all (`can_still_be_saved`), it fights for balance like any shaky landing. Until then the knees hold as long as it still turns up.

What still holds the body up otherwise: standing, walking and running use a balance and height force on hips and trunk (`apply_limb_controls`). It has no part in shaky or lost landings or in falls.

## Falls (`src/falling.rs`)

`FallPhase` runs `None -> Bracing -> Limp -> GettingUp -> None`, with `Recovering` for a landing that may still be saved. While it isn't `None`, `update_fall` drops every conscious input except get up.

- **Emergency**: each substep forecasts the landing on a ballistic path, with the body's rotation carried on at its current rate. A landing that is close and tipped over, or faster than 10.6 m/s, starts `Bracing`. A hard landing that ends on the trunk is a fall too, even if nothing saw it coming. It never starts during a push-off or while the body rises, only once it comes down from the peak at 1 m/s (novice) to 3 m/s (100 experience); experience also shortens the warning. A tuck that is held or still opening gets less warning, because opening it can still bring the feet round.
- **Bracing**: the reaction is `CancelFlip`, `Stall` or `Reach`, and all of them end with the eyes on the ground and hands and feet reaching for it. Only joint motors act, so angular momentum stays the same and the instinct often makes the landing worse. Feet that come down first are judged like any other landing.
- **What counts as a fall**: hips, back or head on the floor, whatever keys are held and whatever move was under way (only a safety roll and a vault may touch down that way). From there only a get up leads back onto the feet: no force lifts or rights a body that lies.
- **On the way down** arms and legs carry the weight like muscles do (`muscles_carry`): torques with a limit that yield and brake, in place of motors that only know the limb. Hands on the floor are no impact yet. The arms are thrown out with all that the shoulders can do (`throw_arms`), overhead by the front when the head comes first. The body goes limp once the trunk or the head is down, or once the hands have caught it. The neck keeps the head off the floor (`keeps_head_off`).
- **Limp**: arms let go within 0.1 s, back and legs within 0.3 s, and body parts get a slightly bouncy surface, less so after a hard hit. Whoever an obstacle has thrown lets go at once and bounces more. A body that comes down head first pulls the chin in and is let go at once, so it falls over instead of standing on its head (`upside_down`). Joint stops and contact between body parts run inside the solver instead of the hard limits and clearance pass, which move parts by hand and would push them into the floor. On the back the arms that caught the fall come out from under the body, or down from overhead, and slide along the floor to its sides (`lay_arms_beside`), so the back lies flat. Damping rises after 0.5 s. Nobody looks knocked out before the body is down, and nobody moves once it is: it lies where it came to rest until the get up. `can_get_up` turns on 1 to 2 s after the impact, later for a harder one.
- **What you see of a limp body**: the simulated parts are capsules, so `rendered_bones` lifts whatever skin would be below the floor (hands, elbows, feet) out of it. Limbs hanging over an edge stay there.
- **Getting up** (`src/get_up.rs`): six motion capture recordings from the back, the front and the side, fitted to the character offline (`scripts/bake_mocap_get_up.py`: hands, knees and feet planted while they carry weight, nothing below the floor, a last short step into the idle stance).
  - *Choice*: of all recordings and their mirror images, the one whose start is closest to the way the body lies, moved clear of walls, obstacles and ledges.
  - *Gathering*: over 0.45 to 1.5 s, longer the further the limbs have to go, trunk and limbs move from the limp pose into the recording. Hands and feet travel straight between the two places, so they stay out of the floor; a leg with far to go passes with the knee out to the side.
  - *Playing*: the recording runs at 1.25 times its speed. On a ramp it follows the floor under the feet. The simulated bodies are set to it after each solver step, so the visible bones and the physics agree and nothing slides. Control returns when it ends in the idle stance, or as soon as the character stands if the player wants to move.

## Running Into Things (`src/collisions.rs`)

The solver's contacts decide what a hit does. The code adds what a person does about one.

- **Seeing it come**: with something taller than 0.60 m in the way, the hands come up 0.42 s ahead. Anything lower goes unnoticed at a run, and trips.
- **Steps** (`src/steps.rs`): someone who walks (below 1.9 m/s) sees a rise of up to 0.50 m and lifts the feet, and a jogger (below 3.0 m/s) does so over a single pallet (up to 0.20 m). The planner of the visible feet (`FootLockSolver::update_over`) puts each foot on top of the step or in front of it, never on its edge, swings it clear, and lets the hips follow the lower foot. The simulated legs swing lower, so for that long their contact with the step doesn't count.
- **One body**: while running, the visible limbs follow the gait and not the simulated ones. Right before anything visible touches the obstacle (45 ms), the simulated body takes on the visible pose and motion and is what is shown, so what is seen to hit is what hits. The feet get toes for that time.
- **Letting go**: drive and upright support fade with the closing speed (from 1.0 to 1.8 m/s) for as long as the hit lasts. Nothing pushes the body back but the contact, with some bounce from flesh and bent arms.
- **Thrown back**: nobody stays up who runs at 4.0 m/s or faster into something hip high (0.80 m) or taller, within 30 degrees of straight ahead (`throws_back`). `apply_thrown` only sets joint motors, so what carries the body back are its contacts with what it hit and with the floor.
  - *Against a wall* or anything else taller than the shoulders (`BY_A_WALL`): the arms shove, hips and knees give and spring back, and flesh bounces in the contact. As soon as the body moves away (0.4 m/s) it stumbles back for 0.48 s with the same foot forces as every other stumble (`balance.rs`), only that nothing slows it down. Then the knees give way and it sits down onto its back. From 5.8 m/s it comes back at 1.0 to 2.8 m/s (median about 2.0), the hips travel about 1 m, and it is down after about 0.9 s. A recorded person who is shoved over goes back at 1.6 m/s and is down after 0.73 s. Hockey boards give a body back up to a quarter of its energy, which is half of its speed.
  - *Against the crate* or anything else that ends between the hips and the shoulders (1.0 to 1.3 m, `BY_A_CRATE`): the shoulders go on over it, so arms and hips first bring the trunk up again. Then it stumbles back for 0.35 s with the foot forces that every stumble has, and falls onto its back. The hips land first, about 1.4 m from where they were stopped, and the head 0.15 s later. The chin stays on the chest: a head that turns to look for the floor behind rolls the body onto its side. Elbows and knees stop softly before they are straight (`keep_limbs_bent`), or a locked arm under the body would throw it up. From 801 slightly different starts it always ends on its back.
  - *Against something that stops only the hips* (a barrel, a rail): the chest goes on over it, the knees fold, and the legs push the body off and over backwards, about 0.4 m.
  - Over 2160 sprints from other distances and angles it always falls, 96% of the time backwards. The 70 cm plinth stops the legs below the center of mass, so there the body still pitches forward over it.
- **What's left**: when the hit is over, `react_to_knock` (`falling.rs`) judges the body as it moves then: it carries on, fights for balance or falls. A leg caught by something lower than the hips counts at once, so the hands go forward right away.
- **Tripping**: with a leg caught, the floor carries the body from behind its center of mass and tips it over (`tipped_over_feet`), at no more than 4.5 rad/s. Trunk and legs tense again over 0.20 s, and the trunk is pulled upright only from 0.15 s on, over 0.35 s (`rights_itself`), so it doesn't jerk back. The hands reach for where the chest will be 0.45 s later and hold until chest or head lands (`Collisions::tripped`). A knee on the floor is a fall, since only a get up rises from there.
- **Stepping back**: knocked back, the body stays low for 0.8 s, and for up to 1.2 s when it is thrown back hard (`stays_low`; the straighter knee bends 43 degrees on average, the recorded person's 47), and leans against the way it is thrown (`leans_into_knock`), like recorded people do. Still faster than 1.5 m/s after 1.0 s, it goes over (`staggers_on`).
- **In front of something that can be vaulted** the run goes on until a vault can start: only a touch within 22 ms counts before that.
- **Hands first**: a body that is already stopping (stick let go) and meets a wall with its hands is judged by the speed it would have left when the trunk gets there.
- **Coming to rest**: 0.4 s after the hit, upright and slower than 0.6 m/s for a moment, the body has its balance (`stands_after_all`). A leg caught at a run takes at least 0.35 s to get going again, and hitting the thing with hips or chest after a trip is a fall.
- **Neck**: thrown to the floor by an obstacle, the neck is tensed and held at its limits (at most 12 degrees past them for a single step, over 882 runs from slightly different starts).
- **Never faster**: while fighting for balance after a hit, the legs can't push the body much beyond the speed that the hit left it (`no_faster_than_knocked`).
- **Afterwards** the stick does nothing until the body stands again, and into the same obstacle it is no more than a walk.
- **Moves made in time** (vault, wall kick, jump, roll) are none of this. A vault pressed after the body has taken over starts from the running body as it would have been.

The camera doesn't see the moment of taking over (`head_for_camera`).

## Walking Up to a Wall (`src/walls.rs`)

With the stick held into a wall under control, the angle between the movement and straight at the wall decides:

- **Within 30 degrees**: the character stops within reach, the legs stand still, and the hands lie on the wall (`place_hands`, two-bone reach to fixed spots). On things between 0.80 and 1.20 m high they lie on top.
- **More than that**: it turns and goes along the wall, the way it was already heading. At speed it sees the turn coming up to 0.6 s ahead; in front of something that can be vaulted it turns only right at it.

The choice holds until the angle is 4 degrees past the line. In a corner the second wall is judged by the same rule, and two walls that leave no way on stop the body. Past the end of a wall the stick counts again once the whole body is past. Whoever arrives faster than 1.7 m/s and square on can't stop in time, and hits the wall.

## 6. Head-Centered Camera, Inversion Toggle & Camera-Relative Steering

### Head-Centered Pivot & Head-Turn Pan (`src/main.rs`)
- **Pivot**: `head_pivot = Vec3::new(head_pos.x, head_pos.y.max(0.42), head_pos.z)` (floor-clamped during handstands/rolls).
- **Head-Turn Pan**: Relative neck yaw (`measure_joint_angles().neck[1]`) is exponentially smoothed into `rig.smoothed_neck_yaw` and added to the player's mouse-orbit angle:
  `effective_yaw = rig.orbit_yaw + rig.smoothed_neck_yaw * 1.15`
  Using relative neck yaw (rather than world head yaw) ensures pressing `Q`/`E` pans the camera smoothly around the head without creating any feedback-loop spinning when steering with camera-relative `WASD`.

### Inversion-Following Camera Toggle (`[V]` / `INV CAM`, `src/inversion_camera.rs`)
- Off (default): the camera's up is world up.
- On: the camera turns upside down with the body, one decision at a time.
  - *When*: it goes by how far the trunk (hips and chest) is tipped over in the world, not by how the head looks on screen, because in a flip seen from behind the head's up passes straight through the view axis and jumps to the other side. The trunk has to go well past level (about 40°) to count as upside down and come well back to count as upright, so bends, leans, wobbles and a level butterfly twist don't move the camera.
  - *Which way*: picked once, when the body goes over: the side it tips to on screen, or always the same way for a flip straight ahead or back. The camera turns on the same way to come upright, or back the way it came if the body does (a handstand).
  - *How fast*: the roll speeds up and slows down smoothly, up to a fixed top speed.
- `tests/inversion_camera_tests.rs` runs the moves of `INVERSION_CASES` and fails if the roll goes back and forth. `--capture-demo-video DIR --inversion-review [CASE,...]` records them from the player's camera and prints its roll.

### Camera-Relative Movement (`camera_relative_move_dir` in `src/touch_controls.rs`)
- Projects `cam_tf.forward()` onto the horizontal XZ plane: `fwd = normalize(cam_fwd.x, 0, cam_fwd.z)`, `right = (-fwd.z, 0, fwd.x)`.
- Maps player input `[raw_x, raw_y]` (`A/D`, `S/W` or analog thumbstick) into world vector `world = right * raw_x + fwd * raw_y`, returning `ParkourWorld`'s `[world.x, -world.z]` convention.
- Used for the direction a key or the thumbstick picks. What happens while it stays held is below.

### Camera That Swings Behind the Character (`src/chase_camera.rs`)
Steering is relative to the camera and the camera follows the character, which would be a loop if one were fed straight into the other. They are kept apart:
- **Heading** (`ChaseCamera::steer`): pressing or moving the control picks a heading relative to the view. While the control is then held still, the heading ignores the camera. Forward and back run straight; a control held to the side curves the run at `CURVE_RATE * sin(angle)` (at most 0.75 rad/s, a circle of about 8 m radius at a sprint) once the character has made its turn and the camera has come round. The turning code in `physics.rs` and its limits are unchanged.
- **Camera** (`ChaseCamera::follow`): `rig.orbit_yaw` eases round to `facing_yaw`, at most 2.2 rad/s, about 1.3 s for a quarter turn, with no overshoot. A tap to the side finishes its swing after release.
- **Running towards the camera** (straight back) leaves the camera where it is. Back and sideways together swings it round more slowly.
- **By hand**: a mouse drag wins at once and for 2 s after it ends; while standing the view stays where it was put. While the head is turned (`Q`/`E`) the camera pans as before and doesn't chase.
- **Air, tricks, falls**: the camera's yaw holds still from 0.15 s off the ground, during a trick and until the character is up again, then follows from the next steps.
- Scripted `F1`/`F2` demos keep their own chase camera.

### Camera Kept Out of Walls and Obstacles (`src/camera_room.rs`)
`CameraRoom::place` moves the camera towards where the orbit wants it, as far as there is room:
- **Outer walls**: the camera slides along the inside of the hall, inside the line of the columns, instead of going through.
- **Containers, crates, ledges**: balls are cast from the head and the chest to the camera's place, and to places up to 50 degrees round to each side. What blocks the middle counts fully, what blocks the sides less and less, so the camera draws in ahead of a swing (at most 9 m/s). It eases out again once the way has been clear for 0.5 s.
- **A wall right behind**: with under 1.7 m of room the camera moves over to 1.4 m above the head, looking as far ahead as keeps the whole character in the picture. Upside down it goes up over the whole body.
- **Columns and rails** hide little and for a moment, so they don't draw the camera in unless one stays in the way for 0.6 s. The camera itself still never enters one.
- Last, the camera is moved out of anything nearer than 0.20 m, just more than its near plane reaches (0.18 m), so the inside of a wall never shows.
- `--capture-steer-video <dir> --obstacles [CASE,...]` films `ROOM_CASES`; add `--through-walls` for the old camera.

`--capture-steer-video <dir>` films the player's own camera for a side input each way, a full turn and a sprint curve; add `--fixed-camera` for the old camera.

---

## 7. Motion-Based Slow Motion & Trick Classification (`src/tricks.rs`)

- **Slow-Motion Scaling**: `slowmo_scale(exp) = (0.68 - 0.53 * (exp / 100.0)).clamp(0.15, 0.70)` (`0 XP -> 0.68x`, `50 XP -> 0.415x`, `100 XP -> 0.15x`). It ends as soon as the body stands upright on its feet, or braces for a fall.
- **Full-Speed Traversal Exemption**: Walking, sprinting, neutral jumps, Speed Vaults (including upright post-vault drop-offs with no trick inputs), and Parkour Safety Rolls stay at `1.00x`.
- **13 Recognized Tricks**: `CartFull` (1500 pts / +9.0 XP), `Corkscrew` (1400 / +8.5), `WallKickFlip` (1250 / +7.5), `CartFront` (1200 / +7.0), `ButterflyTwist` (1150 / +7.0), `Backflip` / `Frontflip` / `Sideflip` (900 / +5.5), `Twist360` (650 / +4.0), `Cartwheel` (550 / +4.0), `ParkourRoll` (500 / +3.5), `SpeedVault` (450 / +3.0), `FreestyleTrick` (400 / +2.5).
- **Butterfly twist or corkscrew**: both twist all the way round. Taken forward with the head never more than 45° below level it is a butterfly twist; head first over, or backward, a corkscrew.
- **Combo & Style Grading**: Landing consecutive tricks within `4.0 s` increments the combo multiplier (`x1..x10`) and awards `S / A / B / C` grades based on clean touchdown, rotation, height, and combo score.
