# Motion editor

A web page on your own computer that shows the game's jog and sprint beside recorded runners and lets you edit them.

```bash
cargo motion-editor
```

Then open http://127.0.0.1:7878. `Ctrl+C` in the terminal stops it, and `cargo motion-editor --port 8000` uses another port. Only your computer can reach it.

![The motion editor on the jog](screenshots/motion_editor.png)

*Recorded jog: The 100STYLE Dataset - Ian Mason, CC BY 4.0.*

## What you see

- **Three figures:** the recorded runner, our character, and both lined up at every landing, at normal speed or slowed 4x. Drag beside a figure to turn the view.
- **Curves:** each part of the motion over one stride. Blue is the recording, the dashed grey line is the motion without edits, orange is the motion with them, and the shaded band between the last two is the edit.
- **Numbers:** speed, time on the ground and in the air, step rate, lean, ankle lift, hip bounce, and how far the joints are from the recording on average.

Our character is not a preview: after each change the tool runs the game's own simulation and draws the skeleton the game would show.

## Editing

1. Drag a joint of our character, or a point on a curve. The back has two handles between the hips and the neck, one third and two thirds of the way up: drag them to change how it curves, or use the "Lower back", "Middle back" and "Upper back" curves. Both sides of the body change alike. "Neighbours that follow" sets how wide the change is.
2. Use the sliders for the time each foot stays down, the steps per second, the landing spot and the distance between the feet.
3. **Check for regressions** shows what the edit does to every other movement (see below).
4. **Save to file** writes `assets/motion/run_edits.csv`. Nothing else is written.

```bash
git diff assets/motion/run_edits.csv
cargo run --release        # play with the edit
git commit -am "Lift the heel higher in the sprint"
```

`Space` plays and pauses, the left and right arrows step through the stride, `Ctrl`/`Cmd` + `Z` undoes and `Ctrl`/`Cmd` + `S` saves.

## Checking for regressions

The running motion is part of more than running: a jog edit also reaches turns, stepping off a ledge and the run-up of tricks. **Check for regressions** runs the [motion guard](MOTION_GUARD.md) on the edits on screen, saved or not, and shows the result in the page.

![Results of a check](screenshots/motion_editor_check.png)

*Green figure: The 100STYLE Dataset - Ian Mason, CC BY 4.0.*

- **First the numbers,** for every scene in `motion_guard/requirements.md`, in a second or two. Nothing is compiled: the editor already holds the guard.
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
key,<jog|sprint>,<channel>,<phase>,<offset in deg or cm>
number,<jog|sprint>,<contact_time|step_rate|landing_ahead|step_width>,<offset>
```

Phase 0 is that side's foot landing, 0.5 the other foot's. Between the jog (1.8 m/s) and the sprint (5.8 m/s) the two sets blend. `src/motion_edits.rs` reads the file and lists the channels.

When the running code itself changes, saved offsets sit on top of the new motion. "Your edits" shows for each curve how far it is from the recording with and without the edit, in red when the motion would be closer without it, so an edit the code has caught up with is easy to find and clear.

## Recordings

- **Jog:** ships with the tool (`examples/motion_editor/jog_recording.csv`), from [The 100STYLE Dataset - Ian Mason](https://www.ianxmason.com/100style/), CC BY 4.0.
- **Sprint:** `sprint1_subject4.bvh` from the [Ubisoft La Forge Animation Dataset](https://github.com/ubisoft/ubisoft-laforge-animation-dataset) (LAFAN1), CC BY-NC-ND 4.0. Its licence doesn't allow sharing changed copies, so it isn't in this repository. Download the dataset, then choose the file in the tool, or put it in `motion_references/`, which git ignores. Without it the sprint can still be edited, with no recorded runner beside it.

"Copy the recorded curve" works for the jog only, because edits copied from the sprint recording would put a changed copy of it into this repository.

## What can't be edited here yet

- The legs while the foot is on the ground: they are solved from the hip and the planted foot. Change the hip height, the landing spot, the distance between the feet or the time on the ground instead.
- The left and the right side separately.
- Everything but running straight ahead: standing, walking starts and stops, turns, jumps, tricks, falls and getting up.
