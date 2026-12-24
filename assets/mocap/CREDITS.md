# Motion capture credits

## 100STYLE

`run_neutral_cycle.csv` and `run_neutral_track.csv` are derived from `Neutral_FR.bvh` (neutral
style, forward run) of **The 100STYLE Dataset - Ian Mason**, licensed under the
[Creative Commons Attribution 4.0 International License](https://creativecommons.org/licenses/by/4.0/).
Dataset page: https://www.ianxmason.com/100style/

Changes made: retargeted to this game's 10-joint ragdoll, the nine steadiest gait cycles
averaged in phase and made left/right symmetric, resampled to 64 phase samples, and the foot and
pelvis track converted to metres in game axes. Produced with `scripts/bake_mocap_run.py`:

```bash
python3 scripts/bake_mocap_run.py Neutral_FR.bvh assets/mocap/run_neutral \
    --max-turn 1.2 --speed-band 0.25 --track all --symmetrize --harmonics 6
```

The motion editor's `examples/motion_editor/jog_recording.csv` is derived from the same recording: joint
positions of its steadiest strides (frames 455 to 585), averaged and resampled to 60 per stride.

`../gait/jog.csv` (the jog's gait profile) is also derived from `Neutral_FR.bvh`: four steady
strides between 1.4 and 2.2 m/s, measured as side-view joint angles and timing, averaged in
phase and resampled to 40 phase samples. Produced with `scripts/bake_gait_profile.py`:

```bash
python3 scripts/bake_gait_profile.py Neutral_FR.bvh assets/gait/jog.csv jog
```

`../gait/sprint.csv` is not derived from any recording: it is authored by hand with
`scripts/author_gait_profile.py`.

Citation for academic use:

> Ian Mason, Sebastian Starke, and Taku Komura. 2022. Real-Time Style Modelling of Human
> Locomotion via Feature-Wise Transformations and Local Motion Phases. Proceedings of the ACM on
> Computer Graphics and Interactive Techniques 5, 1, Article 6. https://doi.org/10.1145/3522618

## CMU Graphics Lab Motion Capture Database

`get_up.csv` is derived from recordings 139_16, 140_01, 140_03, 140_04, 140_08 and 140_09 (getting up
from the floor) of the CMU Graphics Lab Motion Capture Database, http://mocap.cs.cmu.edu, in the BVH
conversion by Bruce Hahne. The data is free for use in research and commercial projects worldwide.

> The data used in this project was obtained from mocap.cs.cmu.edu.
> The database was created with funding from NSF EIA-0196217.

Changes made: cut to the get up, retargeted to this game's 21-bone character, planted the hands,
knees and feet that carry weight, kept the skin out of the floor, added a last short step into the
game's idle stance, and resampled to 30 frames per second. Produced with
`scripts/bake_mocap_get_up.py`:

```bash
python3 scripts/bake_mocap_get_up.py path/to/cmu-mocap/data assets/mocap/get_up.csv
```
