# Motion editor

A web page on your own computer that shows every motion of the game and lets you edit it: walking, jogging and sprinting stride by stride, and turns, jumps, vaults, tricks, landings, falls, getting up and meeting obstacles from start to end. The jog and the sprint stand beside recorded runners.

```bash
cargo motion-editor
```

Then open http://127.0.0.1:7878. `Ctrl+C` in the terminal stops it, and `cargo motion-editor --port 8000` uses another port. Only your computer can reach it.

![The motion editor on the jog](screenshots/motion_editor.png)

*Recorded jog: The 100STYLE Dataset - Ian Mason, CC BY 4.0.*

## Picking a motion

The list on the left has every scene of the [motion guard](MOTION_GUARD.md), in its groups, the walk, and three more ways of getting up. A dot marks motions with edits. Every scene has controls for all body parts (hips and back, head, arms, and legs); the camera scenes edit their underlying motion directly.

| Motion | What you can edit |
|---|---|
| Walking, jogging, sprinting | Every part over one stride, and the timing of the steps |
| Turns and curves | How far the body leans into the turn, how quickly it turns, and every joint through the turn (jog and sprint) |
| Standing | One held pose (every joint) |
| Setting off and stopping | Every joint over time (planted feet stay locked while swinging legs follow edits) |
| Jumps, speed vault, safety roll, all other tricks | Every joint over time; for most also how hard the push is and how long the wind-up takes |
| Landing | Every joint on the way down, after touchdown, and while catching a shaky landing |
| Falling | Every joint before the impact, and how early the character sees the fall coming |
| Getting up | Every joint over time and how quickly it gets up (hands and feet on the floor stay put while lifted limbs follow edits) |
| At a wall | Every joint, how high and how far apart the hands lie on the wall, and how far away the body stands (palms stay on the wall) |
| Running along a wall | The turn lean/rate and every joint through the jog turn |
| Walking over a pallet | Every joint while stepping over the pallet (planted feet stay put while swinging legs follow edits) |
| Hits and trips | How early the hands come up, every joint while stumbling, and the reach if it ends in a fall |
| Camera scenes | Every joint of the underlying motion (`turn-sprint`, `back-flip`, or `cart-full`) |

## Walking, jogging and sprinting

- **Three figures:** the recorded runner, our character, and both lined up at every landing, at normal speed or slowed 4x. Drag beside a figure to turn the view.
- **Curves:** each part of the motion over one stride. Blue is the recording, the dashed grey line is the motion without edits, orange is the motion with them, and the shaded band between the last two is the edit.
- **Numbers:** speed, time on the ground and in the air, step rate, lean, ankle lift, hip bounce, and how far the joints are from the recording on average.

The walk has no recording to compare with.

Our character is not a preview: after each change the tool runs the game's own simulation and draws the skeleton the game would show.

## Editing a stride

1. Drag a joint of our character, or a point on a curve. The back has two handles between the hips and the neck, one third and two thirds of the way up: drag them to change how it curves, or use the "Lower back", "Middle back" and "Upper back" curves. Both sides of the body change alike. "Neighbours that follow" sets how wide the change is.
2. **Shaping a curve:** use the **Formula** menu above the plot to switch that curve between *Smooth (Catmull-Rom)*, *Linear*, *Ease (cubic)* and *Step (hold)*. Double-click anywhere on the plot (or press **+ Add point**) to add a control point at any phase; right-click a point, press **− Remove point**, or press `Delete`/`Backspace` to remove it. Hold `Shift` while dragging a point (or type into the **At** / **Offset** boxes below the plot) to move it horizontally as well as vertically.
3. Use the sliders for the time each foot stays down, the steps per second, the landing spot and the distance between the feet.
4. **Check for regressions** shows what the edit does to every other movement (see below).
5. **Save to file** writes `assets/motion/run_edits.csv`. Nothing else is written.

```bash
git diff assets/motion/run_edits.csv
cargo run --release        # play with the edit
git commit -am "Lift the heel higher in the sprint"
```

`Space` plays and pauses, the left and right arrows step through the stride, `Delete`/`Backspace` removes the selected point, `Ctrl`/`Cmd` + `Z` undoes and `Ctrl`/`Cmd` + `S` saves.

## Editing a jump, a trick or another single motion

![The motion editor on the front flip](screenshots/motion_editor_trick.png)

The three figures are the motion without edits, with them, and both over the same spot. The curves run over the whole scene in seconds. The tinted part is the motion you're editing; the rest is its run-up and landing, which belong to other motions.

1. Move to a moment and drag a joint of the orange figure, or drag a point on a curve. Drag beside the figure to turn the view.
2. **Shaping a curve:** switch the **Formula** menu (*Smooth*, *Linear*, *Ease*, *Step*), double-click the plot or press **+ Add point** to add a point at any timestamp, right-click or press `Delete`/`Backspace`/**− Remove point** to remove a point, and `Shift`+drag (or edit **At** / **Offset** below the plot) to adjust its timing and offset directly.
3. "Left and right alike" changes both arms or both legs. It is on for motions that are even, like a back flip.
4. The sliders set how hard the push is and how long the wind-up takes.

What you set is **where a joint aims**, not where it ends up. The muscles pull towards the new aim, and physics does the rest: a tighter tuck turns the flip faster, an arm that meets a leg stops there, and nothing pushes the body from outside. When a drag ends, the editor moves the aim on until the joint shows about what you dragged. It says so when the joint can't get there, because it is at its limit or has too little time.

An edit belongs to the motion and not to the scene. An edited front flip changes every front flip in the game, and edits to setting off also reach the run-up of the tricks. So does an edited landing: jumps and tricks that come down cleanly share it, and all falls share how the body braces. The check shows where else an edit is felt.

### Falls

![The motion editor on tripping off a ledge](screenshots/motion_editor_fall.png)

A fall can be edited up to the impact. From then on the muscles let go and the body tumbles as physics decides, so there is no pose to drag: holding one would take a hidden force. What shapes the tumble is how the body arrives. Other arms or legs in the reach, or an earlier or later reaction, make it land and roll differently.

### Obstacles

![The motion editor on walking up to a wall](screenshots/motion_editor_wall.png)

A hit is like a fall: what the obstacle does to the body is up to physics, and you edit what the character does about it. Before a hit the hands come up; after it the character stumbles while the legs step where balance needs them. Arms held higher or a back bent further make the body bounce off differently, so look at the whole scene after an edit. The hands coming up are also part of the way to a vault or a wall kick.

Standing at a wall, palms stay on the wall while sliders and per-side arm edits move them along it and shape the elbows. A low obstacle isn't seen coming, so a trip has no hands to bring up.

### Getting up

Getting up plays one of six recordings, which the game picks by how the body lies. Each has edits of its own. Here a joint goes where you drag it, within what a joint can do, and hands and feet on the floor stay on their spots while the body moves between them. An edit to a fall can make the body lie differently, and then the page shows the recording that plays instead. A recording may play mirrored: "left" on the page is always the left you see, and the file counts sides as in the recording.

## Checking for regressions

The running motion is part of more than running: a jog edit also reaches turns, stepping off a ledge and the run-up of tricks. **Check for regressions** runs the [motion guard](MOTION_GUARD.md) on the edits on screen, saved or not, and shows the result in the page.

![Results of a check](screenshots/motion_editor_check.png)

*Green figure: The 100STYLE Dataset - Ian Mason, CC BY 4.0.*

- **First the numbers,** for every scene in `motion_guard/requirements.md`, in about 15 seconds: scenes that vary are played from 41 starts. Nothing is compiled: the editor already holds the guard.
- **Then a video of each movement that changed,** one after the other, the ones that break a limit first. You can keep editing meanwhile or stop them. "Show" makes one for a movement that stayed the same.
- **What it compares with:** the version kept in `motion_guard/baseline/`. A scene that has none yet is compared with the same game under the edits of the last commit, so a change shows there too.
- **`CHANGED` isn't wrong by itself.** An edit to the jog changes the jog. Look for what you didn't mean to change, undo or adjust, and press "Check again".

If you did mean a change, tick "I watched it, and this change is meant" on that movement, enter your name and press **Approve**. That writes its new version to `motion_guard/baseline/` under your name, and later checks compare with it. Only the movements you ticked are written, and only after the edits are saved, so that the approved motion is the one you commit. Commit both together:

```bash
git add assets/motion/run_edits.csv motion_guard/baseline
```

`git checkout motion_guard/baseline` takes back approvals that aren't committed. An AI agent must not press Approve or call its address on its own: it takes a person's word about that motion.

What can be missing:

- **ffmpeg:** the results show still pictures of the same eight moments instead of videos.
- **A graphics driver** (Vulkan, Metal or DirectX): the videos show the stick figures without the game's own graphics.
- **The editor's program is older than the code:** after a pull or a change in `src/`, the check asks you to start the editor again, because it would judge a motion that the game no longer has.

The results are in `target/motion-editor/`, which git ignores, and are replaced by the next check.

## The file

Every edited point is one line. Values are offsets added to what the code produces, so an empty file changes nothing.

```text
curve,<walk|jog|sprint|move>,<channel>,<smooth|linear|segments|ease|step>
key,<walk|jog|sprint>,<channel>,<phase>,<offset in deg or cm>
number,<walk|jog|sprint>,<contact_time|step_rate|landing_ahead|step_width|turn_lean|turn_rate>,<offset>
joint,<move>,<channel>,<seconds since it began>,<offset in deg or cm>
number,<move>,<push_strength|wind_up|notice|pace|hands_early|hand_height|hands_apart|wall_distance>,<offset in %, s or cm>
```

For strides (`key`), phase 0 is that side's foot landing and 0.5 is the other foot's; between the speeds of the walk (1.1 m/s), the jog (1.8 m/s) and the sprint (5.8 m/s) the neighbouring sets blend. A `curve` line is optional and only written when you change a curve's interpolation formula (`smooth`, `linear`, `segments` for disjoint point pairs `p0→p1, gap, p2→p3` with `0` in gaps, `ease`, or `step`) or add/remove/reposition its control points; without one, points sit on the default grid (8 or 16 points per stride, 0.05 s apart for moves, 0.1 s for getting up) with smooth Catmull-Rom interpolation. `src/motion_edits.rs` reads the file and lists the channels; `src/move_edits.rs` handles single moves and explains how to make another motion editable.

When the running code itself changes, saved offsets sit on top of the new motion. "Your edits" shows for each curve how far it is from the recording with and without the edit, in red when the motion would be closer without it, so an edit the code has caught up with is easy to find and clear.

## Recordings

- **Jog:** ships with the tool (`examples/motion_editor/jog_recording.csv`), from [The 100STYLE Dataset - Ian Mason](https://www.ianxmason.com/100style/), CC BY 4.0.
- **Sprint:** `sprint1_subject4.bvh` from the [Ubisoft La Forge Animation Dataset](https://github.com/ubisoft/ubisoft-laforge-animation-dataset) (LAFAN1), CC BY-NC-ND 4.0. Its licence doesn't allow sharing changed copies, so it isn't in this repository. Download the dataset, then choose the file in the tool, or put it in `motion_references/`, which git ignores. Without it the sprint can still be edited, with no recorded runner beside it.

"Copy the recorded curve" works for the jog only, because edits copied from the sprint recording would put a changed copy of it into this repository.

## Trick Studio (authoring custom physics tricks)

Click **Trick Studio** in the top bar (or open `#studio`) to create, clone, tune, combo-chain, and save brand-new data-driven tricks under `assets/tricks/*.trick` without writing Rust code — and trigger them directly in live gameplay.

Each `.trick` file defines an approach (`stand`, `walk`, `jog`, `sprint`), an arena (`flat`, `wall`, `crate`, `rail`, or `custom:dist:height:depth:width`), an optional combo-chain predecessor (`approach,...,<prev_trick_id>`), live gameplay trigger rules (`trigger,key=3..9|0,from=...,min_speed=...,combo_from=...`), and an ordered list of **event-gated physical phases** (`gather`, `push`, `tuck`, `open`, etc.):

- **Exit conditions:** advance phases on real physical events (`time`, `airborne_or`, `grounded_or`, `hand_down_or`, `inverted_or`, `upright_or`, `apex_or`, `height_below`), not just fixed seconds.
- **Physics-honest contacts, pushes & yaw turns:** takeoff impulses (`up`, `fwd`, `side`, `flip`, `twist`, `roll`, `duration`) and contact-gated horizontal reorientation (`yaw_turn`, `-180°..=180°` for Scoot/TDR/Round-off setups) are clamped to human athletic bounds and **only fire when the phase declares a real surface contact** (`both_feet`, `single_foot_left`, `single_foot_right`, `both_hands`, `left_hand`, `right_hand`, `wall_foot`) and that limb physically touches a surface. Midair phases (`contact=none`) strictly conserve angular momentum and ignore external pushes or yaw turns.
- **Complete 26-DOF pose targets (22 physics DOFs + 4 distal style DOFs):** every phase controls every joint of the ragdoll (`bend`, `side_lean`, `twist`, `nod`, `look`, `head_tilt`, `l/r_arm`, `l/r_arm_out`, `l/r_arm_roll`, `l/r_elbow`, `l/r_thigh`, `l/r_thigh_out`, `l/r_thigh_roll`, `l/r_knee`) plus visual distal style DOFs (`l/r_wrist`, `l/r_ankle`), grounded hip height, blend time, blend curve (`ease`, `linear`, `step`), and per-phase motor stiffness. The single-move curve editor (`move_edits.rs`) exposes all **27 channels** (`hips_height` + the same 26 DOFs).
- **In-phase joint curves:** any joint in any phase can carry a time-varying trajectory (`curve,<joint>,<mode>` + `key,<joint>,<u>,<deg>`) over normalized phase progress `u ∈ [0, 1]` using all five interpolation modes (`smooth`, `linear`, `segments`, `ease`, `step`).
- **Live gameplay triggers & combo chaining:** bind any `.trick` file to in-game hotkeys `[3]`–`[9]` or `[0]` with eligibility rules (`from`, `min_speed`, `combo_from`), preview combo chains in Trick Studio via **Chain after trick**, and press `[F5]` in-game to hot-reload newly saved `assets/tricks/*.trick` files.
- **Auto-Tune Landing:** runs a fast headless Rapier search over takeoff height, spin rate, and air-phase timing to find physically valid parameters that stick a clean upright landing on feet.

Ships with five verified pure-physics starter tricks (`assets/tricks/webster.trick`, `aerial.trick`, `gainer_flash.trick`, `kong_vault.trick`, and `scoot.trick`), tested by `tests/trick_program_tests.rs`.

## What can't be edited here yet

- A foot while it is planted on the ground during a stride, setting off, stopping, turning, stepping over a pallet, or getting up: planted feet stay locked so they never slide. Change the hip height, the swinging leg, the landing spot, the distance between the feet, or the time on the ground instead.
- The left and the right side of a steady stride separately.
- How a body tumbles after an impact, and what an obstacle does to the body in a hit or a trip, which physics decides.

The check has no scene for the walk and for the second and third ways of getting up, so it doesn't notice an edit to those by itself. The walk still shows in setting off, stopping and turning.
