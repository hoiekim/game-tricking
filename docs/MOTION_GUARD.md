# Motion guard

The motion guard shows what a change does to the way the character moves. It plays every
requirement in [`motion_guard/requirements.md`](../motion_guard/requirements.md) as a fixed scene,
always the same, compares it with the approved version, and makes a video of both.

```bash
cargo motion-guard                    # everything; then open target/motion-guard/index.html
cargo motion-guard jog cart-full      # only these scenes
cargo motion-guard check              # only the numbers: about 15 seconds once it is built
cargo motion-guard list               # the scenes
cargo motion-guard note-gaps          # keep how far the tricks are from real people today
```

The videos need [ffmpeg](https://ffmpeg.org); without it there are only the contact sheets. The pictures in the game's graphics need Vulkan, Metal
or DirectX, but no window; `--no-game` leaves them out, `--changed` makes videos only of scenes that
changed or broke, and `--out DIR` writes elsewhere.

`--edits FILE` plays with the running edits in `FILE` instead of the saved ones, and `--before FILE`
compares scenes that have no kept version with the same game under the edits in `FILE`. The
[motion editor](MOTION_EDITOR.md#checking-for-regressions) uses both for its "Check for regressions" button.

## What it says

| Result | Meaning |
|---|---|
| `SAME` | It moves like the version kept in `motion_guard/baseline/`, and keeps its limits. |
| `CHANGED` | It moves differently, but breaks no limit that the kept version keeps. Somebody has to look. |
| `BROKEN` | It breaks a limit that the kept version keeps, or any limit if no version is kept, or it moved further away from [what real people do](#beside-real-people). |
| `KNOWN FAULT` | It breaks a limit, and the kept version breaks it too. Or no version is kept, and it is as unlike a real person as when that was noted. |
| `NEW` | There is no kept version yet. |

`CHANGED` and `BROKEN` end with exit code 1. "Differently" means more than the scene varies by
itself when its start is nudged by a hair, so a scene that ends in a tumble has more room than a jog.

### From 41 starts

After an impact a hair's difference grows, so one play shows only one of the ways a scene can go. A
scene that varies is therefore played from 41 starts, whose trunk speeds differ by at most 12 mm/s, and
compared with the 41 starts kept in `motion_guard/baseline/SCENE.starts`:

- **The motion:** `CHANGED` when the two groups are more than 2.5 cm further apart than the starts of
  one group are from each other, and when mixing the 82 plays and splitting them at random gets there at
  most once in 500 times. It finds a change in how a scene usually goes, even when the play in the video looks the same.
- **The limits:** the report says in how many starts each one breaks. The kept version counts that from
  401 starts, as 1 of 41 and 5 of 41 can be the same motion on two computers. `BROKEN` when so many
  would be luck at most once in 500 times: 3 of 41 where it never happened before, about 10 of 41 where it
  happens in 7% of the starts. Fewer are only mentioned.
- **Falls:** the report counts them where the scene measures them, and clearly more or fewer is `CHANGED`.

Scenes that don't vary have no `.starts` file. When one begins to vary, the 41 starts are played and
compared with the one motion it had.

Each video shows the approved version (blue), the current one (orange) and both on top of each other,
first at normal speed and then four times slower, with the numbers underneath and the game's own
picture beside them. The jog also shows the recorded person. The sprint does so only on a computer
that has the recording: its licence keeps it out of this repository.

### Beside real people

The approved version can't tell whether a motion is right, and a trick that nobody approved has none. So some
scenes also have real people on file, in `motion_guard/person/SCENE/`, as poses on the character's own bones:

| Scene | On file |
|---|---|
| `back-flip` | one from a video, three motion-capture takes of two people |
| `front-flip` | one from a video |
| `side-flip` | two from videos, one tucked tight and one loose, off a box onto the floor |
| `corkscrew` | one full corkscrew from flat ground, and two double corks for the wind-up, all from videos of one person |
| `butterfly-twist` | a butterfly *kick*, motion capture: the same jump without the twist. Only the wind-up and take-off can be compared. The game's key poses were set by hand beside a clip that may be looked at but not kept, so neither the clip nor poses made from it are here |
| `cart-full` | two motion-capture takes joined at take-off: a cartwheel into a back flip, and a back flip with a full twist |

- **What is compared:** the line "Like a person" in the requirement. For example `arms_up 30`: the arms may be raised at
  take-off up to 30° less than the least, or more than the most, of the people on file. The `pose_` numbers are the average
  distance of all joints from the nearest person's, with both taking off and touching down together.
- **What fails:** `motion_guard/person/gaps.csv` keeps how far off each number was when that was last noted. A gap that stays is
  only reported. One that grows by more than half its margin, or a new one, is `BROKEN`.
- **When it comes closer,** the report says so. `cargo motion-guard note-gaps SCENE` then keeps the smaller gap. Don't run it to
  hide one that grew.
- **Out of a cartwheel,** a scene also has numbers for the hands, the way down onto both feet, and the twist (`on_hands.rs`). Time with a
  hand on the floor doesn't count as flight. Game and person are lined up at the first hand, the last hand, the feet and take-off.
- **It approves nothing.** An approved scene stays approved however far it is from the people on file.
- **Style is not a fault.** The game pulls bodies down at 14.5 m/s², half as much again as the Earth, and jumps higher to make up for it.
  "Hips rise" is therefore off in every trick. Whether that is right is for a person to say.

The videos then show the person in green, the game in orange, and both over each other.
[The skill `video-to-motion-reference`](../.agents/skills/video-to-motion-reference/SKILL.md) says how to make such a take from a
new video, how good the poses are, and where these come from.

### Free fall

In the air nothing may pull at the body but gravity. `falls_at` is how fast the middle of the body really falls, and `off_free_fall`
how far it strays from the curve of something thrown. A hidden force that lifts, holds or steers a flip shows in one of the two.

## After a change that is meant

1. Watch the scenes that changed.
2. If a person says the new motion is right:
   `cargo motion-guard approve jog sprint --by NAME --note "why"`
3. Commit the files in `motion_guard/baseline/` together with the change.

Approving a scene that varies takes several seconds, for its 401 starts.

`cargo motion-guard record SCENE` keeps the current motion to compare with, without calling it
approved. The page says which scenes are approved, by whom and when, and which are only recorded.

## For an AI agent

1. Run `cargo motion-guard check` before and after your change. Exit code 0 means nothing moved
   differently.
2. For every scene that isn't `SAME`, run `cargo motion-guard SCENE ...` and read
   `target/motion-guard/report.md`. It says in words what changed. `report.json` has the same as data.
3. Look at the scene's contact sheet, `target/motion-guard/sheets/SCENE.png`: the same eight moments
   of the approved version, the current one and both together. Compare it with "Wanted" and "Look for"
   in the report. In particular:
   - **Back:** does it lean the way the body goes? It never arches backward in a run.
   - **Turns:** do hips, legs and trunk tilt into the turn together?
   - **Feet:** do they stay where they were put down? Do they sink into the floor?
   - **Knees and elbows:** do they bend the right way?
   - **Standing up:** does the body rise by pushing with arms and legs, or is it pulled up?
   - **Ghosting in the last row:** which limb is off, and does it grow over time?

   Eight moments can miss a quick swing. [Step 6 of the skill](../.agents/skills/video-to-motion-reference/SKILL.md) makes pictures of the
   moments in between, and says what to look for beside a real person.
4. Report each scene in one line: its name, the result, what a person would see, and whether your task
   asked for it. Attach the videos of what changed. Example: "turn-90-sprint: CHANGED. The hips tilt
   12° less into the turn. Not meant."
5. A change that nobody asked for is a regression: fix it. Never `approve` on your own; that takes a
   person's word about that motion. The same goes for "Approve" in the motion editor. Never widen a limit to make a scene pass.

A `KNOWN FAULT` is not yours to fix unless you were asked, but say so if your change makes it better
or worse.

## Adding a requirement

1. Add it to `motion_guard/requirements.md`: a heading with a short id, **Wanted**, **Look for**,
   **Limits** and **Asked**. A limit is a key from `NUMBERS` in `examples/motion_guard/measure.rs`
   with `<=`, `>=`, `=` or a range `a..b`.
2. Add a scene with the same id to `SCENARIOS` in `examples/motion_guard/scenario.rs`: where it
   starts, the keys that are held, how long it lasts and from where it is seen.
3. `cargo motion-guard SCENE`, watch it, then `record` or `approve` it.

## In CI

[`motion-guard.yml`](../.github/workflows/motion-guard.yml) runs on every pull request and on `main`.
It fails when a scene changed or broke, shows the report on the run's page, and keeps the videos and
the page as the artifact `motion-guard` for two weeks. It is separate from the tests and the deploy
and doesn't hold them up.

## What it can't catch

- **Movements without a scene.** It only sees what is on the list, with the keys the scene holds.
- **Whether it looks good.** It can say that a motion is different, and for a few tricks how it differs from
  real people, not that it is better. Where the approved version is wrong, the guard protects the mistake.
- **Small changes in a tumble.** In the scenes that vary most (`getup-side`, `trip-pallets-jog`,
  `wall-hit-sprint`) a change of less than about 5 to 15 cm can hide in what varies by itself.
- **Rare faults.** What goes wrong in one of a hundred starts is usually not among the 41.
- **The feel of the controls:** lag, slow motion, touch controls and sound.
- **The game's look and speed on real devices.** The pictures come from a plain floor without the
  warehouse, on a computer without a graphics card.
- **Part of the camera.** The camera scenes use the game's own code for following and turning over, but
  repeat the distance and easing from `src/main.rs`. A change to those numbers there isn't seen.
  They play in the open: `tests/camera_room_tests.rs` covers the camera near walls and containers.
