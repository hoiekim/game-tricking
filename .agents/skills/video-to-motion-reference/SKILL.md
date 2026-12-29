---
name: video-to-motion-reference
description: Turn a video (or motion capture) of a real person doing a trick into a 3D reference that the motion guard compares the game with. Use when asked to check or improve a trick, flip, jump or other movement against real footage, to add a reference or a new trick to the motion guard, or when the guard says "Unlike a real person".
---

# From a video to a motion guard reference

The motion guard (`docs/MOTION_GUARD.md`) compares every scene with its approved version. For some
scenes it also has real people on file, in `motion_guard/person/SCENE/`, and says where the game's
character moves unlike them. This is how such a take is made.

```text
clip.mp4 --pose.py--> joints.npz --bake.py--> motion_guard/person/SCENE/NAME.track + .csv
                                              requirements.md: "Like a person" --> cargo motion-guard
```

## 1. Find a clip

- **What works:** one take-off and one landing, the whole body in the picture, from the side, 50 or 60
  frames per second, at normal speed. The camera may turn to follow, but shouldn't walk or zoom.
- **Licence:** this repository is public. Commit poses only from clips whose licence allows changed copies
  (CC0, CC BY, MIT and the like; not NC or ND), and never commit the clip. Clips that you may only
  look at go in `motion_references/`, which git ignores, and so do the takes made of them (`--out`).
- **Whose it is:** a licence covers what its owner may license. Don't take a clip that somebody
  else plainly made, such as television footage in a code repository.
- **More people are better.** One person's habit isn't how the trick is done. The CMU recordings
  (<http://mocap.cs.cmu.edu>, free for all uses, BVH copies in `una-dinosauria/cmu-mocap` on GitHub) have back
  flips (87_03, 87_04, 88_01), a side flip (90_08, a low one with the legs split, more like an aerial), cartwheels (49_06 to 49_08, 90_02 to 90_04, 87_05), a cartwheel straight into a
  back flip (88_05, 0 to 2.6 s in the file), a back flip with a full twist (88_02, 26.0 to 27.35 s) and a butterfly kick (87_01). **No butterfly twist** was found on Dec 28, 2026 that may be used: not there, not in PkVision, not in a search of GitHub,
  Zenodo and Wikimedia. Sets that have one are made from other people's public videos. A clip to look at (`motion_references/`) can
  still set a direction: compare with a take made of it, set key poses by hand, and commit neither the clip nor the take.

The clips used so far are in the `.csv` files, on their `source` line.

## 2. Set up the pose model

```bash
python3 -m venv ~/pose && . ~/pose/bin/activate
pip install "torch==2.8.0" "torchvision==0.23.0" numpy opencv-python-headless
curl -LO https://github.com/isarandi/nlf/releases/download/v0.3.2/nlf_l_multi_0.3.2.torchscript
sha256sum nlf_l_multi_0.3.2.torchscript   # 52bee28edb6ea9148691331df87cfc238d7e3d9134dc60104a5aaed282a9ddad
```

NLF needs no account and no graphics card. Its weights are for **noncommercial research use**, and the
file carries data of the SMPL body model, which has terms of its own. The scripts take only joint positions from it. Ask the
owner before the game is sold with anything made from it. Keep the file out of the repository. Newer
versions of torch can't read it (TorchScript is gone).

Why NLF, tried on Dec 28, 2026 on a back flip and a front flip:

- **MediaPipe Pose (heavy, Apache 2.0)** needs no such permission, but it loses people who are upside down: it found
  nobody in 1 to 4 of 36 frames in the air, and put only 40 to 65% of the joints within a twentieth of the
  picture's side of where NLF, and the eye, see them. Turning the picture upright didn't help. On the ground it
  was right about 80 to 90% of the time, so it may do for a jump or a run that will be sold.
- **WHAM, GVHMR, 4D-Humans and TRAM** need the SMPL body model, for which somebody has to make an account and accept
  its terms, and a graphics card.

## 3. Find the joints

```bash
python3 scripts/video_reference/pose.py clip.mp4 joints.npz \
    --model nlf_l_multi_0.3.2.torchscript --person X Y SIDE --check joints.jpg
```

`X Y SIDE` is the middle and side, in pixels, of a square around the whole person in the first frame. It
takes about 1.2 s per frame on four cores.

**Look at `joints.jpg`.** The lines must lie on the limbs in every picture. Check above all the upside-down
ones, that left (green) and right (red) don't swap, and that it's the same person throughout. If they
don't fit: give a better square, cut the clip (`--cut FROM TO`), or take another clip. Don't go on with a bad one.

## 4. Put them on the game's character

```bash
python3 scripts/video_reference/bake.py joints.npz back-flip gym \
    --by "NAME, LICENCE" --source URL --model "NLF-L 0.3.2"
python3 scripts/video_reference/bake.py 87_03.bvh back-flip cmu-87_03 --by "..." --source "..."
```

When there is more in the file than the trick, `--cut FROM TO` takes a part of it. When the camera walks along, the floor seems to
rise or sink and the flight comes out wrong: read off the film when the feet leave and come back, and give it as `--feet OFF ON`.

Read what it prints:

| It says | Fine | Otherwise |
|---|---|---|
| free fall | 9 to 11 m/s2, less than 20° from straight down, less than 5 cm off a parabola | the camera walked, the person changed size, or take-off and touchdown are wrong: `--top` says about when the body is highest |
| clock | 0.9 to 1.1 for a clip at normal speed | slowed-down film, or a wrong frame rate in the file. The CMU copies say 120 and are about 60 per second, so 2.1 is right for them |
| views disagree | about 2 cm on average | the model was guessing: look at `joints.jpg` again |

**The other side:** a side flip or a cartwheel goes over one shoulder, and people have a favourite. When theirs isn't the
one in the guard's scene, `--mirror` swaps left and right. Text in the clip then reads the wrong way round in `film.py` too.

**When nobody on file does the whole trick,** two recordings can stand in for it: one for the way into the jump, one for the flight and landing.
Bake both, with `--out` somewhere outside the repository, then `python3 scripts/video_reference/join.py FIRST.track SECOND.track OUT.track`. The
`.csv` and the video say that it is two recordings. Say so too when you report, and don't judge the moment of take-off by it.

The clock comes from free fall: whatever the size of the person or the speed of the film, the take is played
so that the body falls at 9.81 m/s² in the character's size.

## 5. Tell the guard what to compare

In `motion_guard/requirements.md`, under the scene:

```markdown
- **Like a person:** `arms_up 30`, `hips_rise 20`, `tuck_knees 25`, `pose_air 20`
```

Each number may be that far outside what the people on file do. The numbers are in `TRAITS` in
`examples/motion_guard/person.rs`. Leave out what the clip can't tell: the landing and the height of a trick that
came off a box, or the turn of a double when the game does a single. Count the turns yourself: a double cork is easily taken for a single.

A side flip needs numbers of its own: the ones that say `turned` are about the axis from left to right, and a side flip turns
about the one from back to front. `flipped_` finds the axis by itself.

Don't widen a margin to make a scene pass. With three or more people on file, the margins should let each of
them pass beside the others (`a_real_back_flip_is_like_the_other_real_ones` checks the back flip), or they
measure one person's habits.

```bash
cargo motion-guard back-flip       # target/motion-guard/: video, contact sheet, report.md
cargo motion-guard note-gaps back-flip
cargo test --release --example motion_guard
```

Then look at the stick figures (step 6). For the film beside them:

```bash
python3 scripts/video_reference/film.py target/motion-guard back-flip clip.mp4 joints.npz out.mp4 \
    --focus 0 1.5 --mirror --credit "NAME, LICENCE"
```

`note-gaps` writes `motion_guard/person/gaps.csv`: how far off each number is today. From then on a gap that stays is a
`KNOWN FAULT`, and one that grows is `BROKEN`. Run it when a scene got a reference, or came closer to the person.
Never run it to hide a gap that grew.

**None of this approves a motion.** `cargo motion-guard approve` takes a person's word, however close to the
reference it is.

## 6. Look at the stick figures, picture by picture

**Always do this, also when every number is fine.** The numbers look at a few moments, and only at what somebody
thought of measuring. An agent can't play the video, so open the pictures. Reading `report.md` doesn't replace them.

**First the contact sheet,** `target/motion-guard/sheets/SCENE.png`: eight moments from left to right. The rows are the
real person (green), the game now (orange), both over each other, and the game's own picture. A scene with an
approved version has that too. The left arm and leg are dark, the right ones light, and the nose shows where the face points.

Check that the take itself is right before you judge the game by it: the person faces the same way as the game, turns the same way, and
leaves the floor and lands in the same columns. If not, go back to step 4.

**Then the moments in between.** Eight pictures are 0.2 s apart, and an arm can swing all the way round in that time. This makes four
pictures of the slowed-down part, each with eight moments 1/30 s apart: take-off, the middle of the flight, touchdown, and after it.

```bash
SCENE=back-flip
LAST=1.50        # the time over the last column of the contact sheet
python3 - $SCENE $LAST <<'EOF'
import json, subprocess, sys
scene, last = sys.argv[1], float(sys.argv[2])
video = f"target/motion-guard/videos/{scene}.mp4"
found = [s for s in json.load(open("target/motion-guard/report.json"))["scenes"] if s["id"] == scene][0]
off, on = found["person"]["take_off"][0], found["person"]["touchdown"][0]   # no person on file: read them off the sheet
length = float(subprocess.check_output(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", video]))
for name, t in [("1-take-off", off - 0.13), ("2-air", (off + on) / 2 - 0.13), ("3-touchdown", on - 0.13), ("4-after", on + 0.13)]:
    t = max(0.0, min(t, last - 0.27))
    out = f"target/motion-guard/sheets/{scene}-{name}.png"
    # The video ends with the slow part, four times slower and 60 pictures a second.
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-ss", str(length - 4 * (last - t)), "-i", video, "-vf",
                    r"select=not(mod(n\,8)),crop=iw:470:0:55,scale=900:-1,tile=2x4", "-frames:v", "1", out], check=True)
    print(out)
EOF
```

Open all four. The time is printed over each moment. For one moment in full size, with the game's picture and the
numbers: `ffmpeg -ss SECONDS -i VIDEO -frames:v 1 one.png`, with `SECONDS` as in the
script: `length - 4 * (last - t)`.

**What to look for,** the game beside the person:

| Where | Ask |
|---|---|
| Arms | Are they where the person's are, at the same moment? Do they lead the jump, or come up after it? Does one go behind the back, or do both fly somewhere the person's never go? |
| Back | Does it bend the way the person's does? Is it straight as a board where the person is already folding? |
| Hips and knees | Do they fold and open in the same order? Does a knee or an elbow bend the wrong way? |
| Turning | Is it even from picture to picture? Does the trunk stand up by itself, all at once, while the body is still in the air? |
| Feet | Do both leave the floor and land together, stay where they were put down, and stay above the grid? |
| After landing | Do the shoulders come down over the feet, or behind them? Does the body push itself up, or is it pulled? What do the arms do once the trick is over? |
| Both over each other | Which limb is off, and does it grow, or is it only late? Being higher up is mostly the game's gravity. |

The arm and leg away from the film's camera are the least certain part of the person. Where only they differ, look at the film.

**Write down what you saw** for each of the four, in a viewer's words, and next to it whether a number caught it. What no number
caught is the reason for this step: report it, and if it can be measured, propose a number for it.

**Measure before you name a fault.** A stick figure is flat, and a limb can hide behind the trunk. On Dec 28, 2026 the pictures
of the back flip showed four faults that no number named. Each has one now. (The game's back flip has been shaped after the people
since, in `src/flip_form.rs`.)

| Seen in the pictures | Number | Game then | Game now | Four real takes |
|---|---|---|---|---|
| Just after take-off the body is straight as a board. | `early_fold` | -20° | 44° | 19° to 42° |
| Upside down, the elbows are out to the sides at shoulder height. It looked as if only the right one were, behind the back: the left one was hidden. | `elbows_out` | 97° | 28° | 18° to 29° |
| The trunk stands up all at once before touchdown. It is the hips that open: the trunk itself turns only a third faster than a person's. | `late_unfold` | 63° | 4° | 5° to 27° |
| After landing, both arms swing back and up behind the body. | `arms_after` | 81° | 0° | 0° to 14° |

The chest of a recording needs two joints that aren't the same spot. In the CMU files `Spine1`, `Neck` and both shoulders have no
length of their own, and a chest that was aimed through two of them pointed anywhere until Dec 28, 2026. `bake.py` skips such joints now.
The takes were baked again, and the numbers above are the corrected ones.

On the same day the side flip showed three more. The third is what the open tuck of a loose flip looks like at its worst:

| Seen in the pictures | Number | Game | Two real takes |
|---|---|---|---|
| At take-off the body stands upright. People tip over the planted foot before they leave the floor. | `take_off_tip` | 25° | 63° to 92° |
| Both feet leave together. People go off one foot, with the other leg swinging up behind. | `feet_apart` | 51 cm | 93 to 122 cm |
| Halfway round, arms and legs fly out like a star and stay there until the floor. | `stays_folded` | 33° | 65° to 106° |

To add one: measure the game and every take on file first, choose what tells them apart clearly, and add it to `TRAITS` and `traits()`.
The margin must let each real take pass beside the others and must not flag nudged starts of the game. Then put the fault into a real take
in the test `each_fault_seen_in_the_pictures_has_its_number`, and only then run `note-gaps`.

## 7. Check that it catches something

A reference that nothing can fail is worth nothing. Spoil the motion and see `BROKEN`, then bring it closer to
the person and see the gap shrink:

```bash
for t in 0.40 0.45 0.50 0.55 0.60 0.65 0.70 0.75 0.80 0.85 0.90; do
  echo "joint,back-flip,l_knee,$t,-90"; echo "joint,back-flip,r_knee,$t,-90"
done > /tmp/stiff.csv
cargo motion-guard check back-flip --edits /tmp/stiff.csv     # legs that don't tuck: BROKEN
```

(An edit needs a point every 0.05 s. A single one only bends the curve next to it.)

## What to report

Per scene: which numbers are unlike a person and by how much, in words a viewer would use ("the arms hang at
take-off, people have them overhead"), with the video. Then what you saw in the
pictures that no number names (step 6). Say how many people are on file, and what the reference can't tell.

## How far to trust it

- **Between views:** three views of the same frame put the joints 1.6 cm (back flip), 1.8 cm (front flip) and
  2.1 cm (cork) apart on average, 4 to 7 cm in the worst frame, which is the one in which the body is folded and
  blurred. That is noise, not error: all three could be wrong together.
  The two side flips came out at 1.5 and 1.6 cm.
- **Against free fall:** the middle of the body stays within 1.5 to 4.4 cm of a parabola.
- **Against motion capture:** no take has a true answer to check with. The filmed back flip agrees with three
  recorded ones of two other people: 0.68 s in the air against 0.65 to 0.67 s, and the same turning.
- **Least certain:** the arm and leg away from the camera, hands, feet, the shape of the spine, and anything along
  the line of sight. Don't put a small margin on them.
