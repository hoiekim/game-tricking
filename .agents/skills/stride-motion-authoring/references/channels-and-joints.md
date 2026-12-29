# STRIDE Motion Channels, Moves, and TrickProgram Joints

Exact names verified against `src/motion_edits.rs`, `src/move_edits.rs`, and `src/trick_program.rs`.

## 1. Cyclic Gait Channels (`key,<walk|jog|sprint>,<channel>,<phase>,<offset>`)

| Channel | Unit | Symmetry | Positive `+` direction |
| :--- | :---: | :--- | :--- |
| `hip_height` | cm | `EachStep` | up |
| `trunk_lean` | deg | `EachStep` | whole back leaning forward |
| `back_low` | deg | `EachStep` | lower back leaning forward |
| `back_mid` | deg | `EachStep` | middle back leaning forward |
| `back_top` | deg | `EachStep` | upper back leaning forward |
| `head_pitch` | deg | `EachStep` | head nodding forward |
| `chest_turn` | deg | `Mirrored` | chest turning left |
| `pelvis_turn` | deg | `Mirrored` | hip line turning left |
| `shoulder_swing` | deg | `EachLimb` | arm swinging forward |
| `shoulder_out` | deg | `EachLimb` | arm moving outward |
| `elbow_bend` | deg | `EachLimb` | elbow bending more |
| `foot_forward` | cm | `EachLimb` | swinging foot ahead of hip |
| `foot_height` | cm | `EachLimb` | swinging foot higher |
| `foot_pitch` | deg | `EachLimb` | toes tilting up |

**Gait scalar numbers (`number,<walk|jog|sprint>,<name>,<offset>`)**:
`contact_time`, `step_rate`, `landing_ahead`, `step_width`, `turn_lean`, `turn_rate`.

**Curve formulas (`curve,<gait|move>,<channel>,<mode>`)**:
`smooth` (Catmull-Rom, default), `linear`, `segments` (disjoint point pairs), `ease` (cubic smoothstep), `step` (hold).

---

## 2. One-Shot Moves (`joint,<move>,<channel>,<seconds>,<offset>`)

**Valid `<move>` ids**:
- Locomotion/stance: `stand`, `set-off`, `stop`, `turn-jog`, `turn-sprint`, `step-over`
- Jumps/tricks: `jump-standing`, `jump-running`, `push-midair`, `front-flip`, `back-flip`, `side-flip`, `butterfly-twist`, `corkscrew`, `cart-full`, `wall-kick-flip`, `speed-vault`, `safety-roll`
- Landings/falls/obstacles: `drop`, `land`, `catch`, `brace`, `at-wall`, `meet-obstacle`, `stagger`
- Get-ups: `getup-back-a`, `getup-back-b`, `getup-front-a`, `getup-front-b`, `getup-side-a`, `getup-side-b`

**Valid move joint channels**:
| Channel | Unit | Positive `+` direction |
| :--- | :---: | :--- |
| `hips_height` | cm | up |
| `bend` | deg | back bend forward |
| `side_lean` | deg | side lean to the right |
| `twist` | deg | chest turn left |
| `nod` | deg | head nod down |
| `look` | deg | head turn left |
| `l_arm` / `r_arm` | deg | arm forward and up |
| `l_arm_out` / `r_arm_out` | deg | arm away from body (outward) |
| `l_elbow` / `r_elbow` | deg | elbow more bent |
| `l_thigh` / `r_thigh` | deg | thigh forward and up |
| `l_thigh_out` / `r_thigh_out` | deg | thigh away from other leg |
| `l_knee` / `r_knee` | deg | knee more bent |

**Move scalar numbers (`number,<move>,<name>,<offset>`)**:
`push_strength` (%), `wind_up` (s), `notice` (%), `pace` (%), `hands_early` (%), `hand_height` (cm), `hands_apart` (cm), `wall_distance` (cm).

---

## 3. `TrickProgram` Joints (`pose,<joint>=<deg>,...` in `assets/tricks/*.trick`)

All 26 joints and their anatomical clamp bounds (`ProgramJoint::range`):

| Joint | Group | Bounds (deg) | Meaning of `+` |
| :--- | :--- | :---: | :--- |
| `bend` | Core & Head | `-35 .. +72` | Back bend forward |
| `side_lean` | Core & Head | `-35 .. +35` | Side lean right |
| `twist` | Core & Head | `-45 .. +45` | Chest turn left |
| `nod` | Core & Head | `-42 .. +38` | Head nod down |
| `look` | Core & Head | `-68 .. +68` | Head turn left |
| `head_tilt` | Core & Head | `-30 .. +30` | Head lateral ear tilt |
| `l_arm`, `r_arm` | Arms & Wrists | `-50 .. +165` | Arm forward / overhead |
| `l_arm_out`, `r_arm_out` | Arms & Wrists | `-35 .. +150` | Arm abduction outward |
| `l_arm_roll`, `r_arm_roll` | Arms & Wrists | `-60 .. +60` | Arm axial roll |
| `l_elbow`, `r_elbow` | Arms & Wrists | `0 .. +135` | Elbow flexion |
| `l_wrist`, `r_wrist` | Arms & Wrists | `-75 .. +75` | Wrist flexion |
| `l_thigh`, `r_thigh` | Legs & Ankles | `-35 .. +120` | Thigh forward / hip flexion |
| `l_thigh_out`, `r_thigh_out` | Legs & Ankles | `-18 .. +60` | Thigh abduction / split |
| `l_thigh_roll`, `r_thigh_roll` | Legs & Ankles | `-35 .. +35` | Thigh axial roll |
| `l_knee`, `r_knee` | Legs & Ankles | `0 .. +138` | Knee flexion |
| `l_ankle`, `r_ankle` | Legs & Ankles | `-55 .. +45` | Ankle / toes flexion |
