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

Citation for academic use:

> Ian Mason, Sebastian Starke, and Taku Komura. 2022. Real-Time Style Modelling of Human
> Locomotion via Feature-Wise Transformations and Local Motion Phases. Proceedings of the ACM on
> Computer Graphics and Interactive Techniques 5, 1, Article 6. https://doi.org/10.1145/3522618
