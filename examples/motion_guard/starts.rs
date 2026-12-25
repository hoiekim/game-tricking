//! A scene from many slightly different starts. After an impact the smallest difference grows, so
//! that one play shows only one of the ways a scene can go: a change can hide behind that, and a
//! scene can keep its limits by luck. Two groups of plays show both.

use bevy::math::Vec3;
use game_tricking::motion_edits::RunEdits;

use super::list::Limit;
use super::measure::{measure, Values};
use super::scenario::{Played, Scenario};
use super::track::{Track, FPS, N};

/// Starts on each side of the scene as it is, and how far apart they are in `Scenario::play`'s nudge.
const EACH_SIDE: i32 = 20;
const STEP: f32 = 0.25;
pub const COUNT: usize = 2 * EACH_SIDE as usize + 1;
/// Two starts whose joints are further apart than this on average (m) at any time make a scene one
/// that varies, and so does a change between two groups that is larger than this one of motion.
const SLACK: f32 = 0.025;
/// Frames between two looks at the pose.
const EVERY: usize = 6;
/// The same plays, split into two groups at random this often, show what luck can do; a change is
/// one that luck reaches at most `LUCKY` times.
const SPLITS: usize = 500;
const LUCKY: usize = 1;
/// So many more starts than before have to break a limit before it counts.
const MORE: f32 = 3.0;
const MAGIC: &[u8; 4] = b"MGS1";

#[derive(Clone, Debug, PartialEq)]
pub struct Starts {
    keys: Vec<String>,
    /// What each start measured, in the order of `keys`.
    values: Vec<Vec<f32>>,
    /// Where each start's joints were, look after look, to a millimetre.
    spots: Vec<Vec<[i32; 3]>>,
}

/// How far two groups of starts are apart.
#[derive(Clone, Copy, Debug)]
pub struct Apart {
    /// The joints at the worst time (m), beyond what each group varies by itself.
    pub by: f32,
    /// That time (s).
    pub at: f32,
    /// Whether it is more than luck and more than a trifle.
    pub changed: bool,
}

fn spots(track: &Track) -> Vec<[i32; 3]> {
    let looks = track.frames.iter().step_by(EVERY);
    looks.flat_map(|f| f.pose.joints().into_iter().take(N).map(|j| j.to_array().map(|v| (1000.0 * v).round() as i32))).collect()
}

/// The joints' average distance (m) at each look.
fn between(a: &[[i32; 3]], b: &[[i32; 3]]) -> Vec<f32> {
    let point = |p: &[i32; 3]| Vec3::from_array(p.map(|v| v as f32 / 1000.0));
    a.chunks(N)
        .zip(b.chunks(N))
        .map(|(a, b)| a.iter().zip(b).map(|(p, q)| point(p).distance(point(q))).sum::<f32>() / N as f32)
        .collect()
}

impl Starts {
    fn of<'a>(plays: impl Iterator<Item = (Vec<[i32; 3]>, Values)> + 'a) -> Self {
        let mut out = Self { keys: Vec::new(), values: Vec::new(), spots: Vec::new() };
        for (spots, values) in plays {
            out.keys = values.iter().map(|v| v.0.to_string()).collect();
            out.values.push(values.iter().map(|v| v.1).collect());
            out.spots.push(spots);
        }
        out
    }

    fn played(scene: &Scenario, edits: &RunEdits, nudges: impl Iterator<Item = f32>) -> Self {
        Self::of(nudges.map(|n| {
            let p = scene.play(n, edits);
            (spots(&p.track), measure(scene, &p))
        }))
    }

    pub fn play(scene: &Scenario, edits: &RunEdits) -> Self {
        Self::played(scene, edits, (-EACH_SIDE..=EACH_SIDE).map(|i| i as f32 * STEP))
    }

    /// All starts, if the first and the last one show that the scene varies.
    pub fn play_if_it_varies(scene: &Scenario, played: &Played) -> Option<Self> {
        let end = EACH_SIDE as f32 * STEP;
        let mut few = Self::played(scene, &played.edits, [-end, end].into_iter());
        few.spots.push(spots(&played.track));
        few.vary().then(|| Self::play(scene, &played.edits))
    }

    /// A scene that didn't vary: every start went like this one.
    pub fn alike(track: &Track, numbers: &[(String, f32, f32)]) -> Self {
        Self {
            keys: numbers.iter().map(|n| n.0.clone()).collect(),
            values: vec![numbers.iter().map(|n| n.1).collect(); COUNT],
            spots: vec![spots(track); COUNT],
        }
    }

    pub fn vary(&self) -> bool {
        let n = self.spots.len();
        (0..n).any(|i| (0..i).any(|j| between(&self.spots[i], &self.spots[j]).iter().any(|&d| d > SLACK)))
    }

    /// In how many starts `key` is what `is` says; `None` if it wasn't measured.
    pub fn count(&self, key: &str, is: impl Fn(f32) -> bool) -> Option<usize> {
        let k = self.keys.iter().position(|x| x == key)?;
        Some(self.values.iter().filter(|v| is(v[k])).count())
    }

    pub fn breaking(&self, limit: &Limit) -> Option<usize> {
        self.count(limit.key, |v| !limit.holds(v))
    }

    /// How far these starts are from `then`: twice the average distance between a start of one group
    /// and one of the other, less the average distance within each. It is 0 for two groups of the
    /// same motion, however much that varies.
    pub fn apart(&self, then: &Self) -> Apart {
        let (n, m) = (self.spots.len(), then.spots.len());
        let all: Vec<&Vec<[i32; 3]>> = self.spots.iter().chain(&then.spots).collect();
        let mut pairs = Vec::new();
        for i in 0..n + m {
            pairs.extend((0..i).map(|j| (i, j, between(all[i], all[j]))));
        }
        let looks = pairs.iter().map(|p| p.2.len()).min().unwrap_or(0);
        // The worst look, when `first` says which plays are in the first group.
        let worst = |first: &[bool]| -> (f32, usize) {
            let mut sums = vec![[0.0f32; 3]; looks];
            for (i, j, d) in &pairs {
                let kind = first[*i] as usize + first[*j] as usize;
                sums.iter_mut().zip(d).for_each(|(s, d)| s[kind] += d);
            }
            let of = |k: usize| (k * k.saturating_sub(1) / 2).max(1) as f32;
            let apart = sums.iter().map(|s| 2.0 * s[1] / (n * m).max(1) as f32 - s[0] / of(m) - s[2] / of(n));
            apart.enumerate().fold((0.0, 0), |b, (i, d)| if d > b.0 { (d, i) } else { b })
        };
        let mut first: Vec<bool> = (0..n + m).map(|i| i < n).collect();
        let (by, look) = worst(&first);
        let changed = by > SLACK && {
            // (Always the same splits, so that a check always says the same.)
            let mut dice = 0x9E37_79B9_7F4A_7C15u64;
            let mut lucky = 0;
            for _ in 0..SPLITS {
                for i in (1..first.len()).rev() {
                    dice ^= dice << 13;
                    dice ^= dice >> 7;
                    dice ^= dice << 17;
                    first.swap(i, (dice % (i as u64 + 1)) as usize);
                }
                lucky += (worst(&first).0 >= by) as usize;
            }
            lucky <= LUCKY
        };
        Apart { by, at: (look * EVERY) as f32 / FPS, changed }
    }

    /// The differences from start to start: small numbers that git packs well.
    pub fn to_bytes(&self) -> Vec<u8> {
        let looks = self.spots.first().map_or(0, Vec::len);
        let mut out = MAGIC.to_vec();
        for n in [self.spots.len(), looks, self.keys.len()] {
            out.extend((n as u32).to_le_bytes());
        }
        out.extend(self.keys.iter().flat_map(|k| k.bytes().chain([b'\n'])));
        out.extend(self.values.iter().flatten().flat_map(|v| v.to_le_bytes()));
        // The first start whole, then what is different in each one after it.
        out.extend(self.spots.first().into_iter().flatten().flatten().flat_map(|v| v.to_le_bytes()));
        for s in self.spots.windows(2) {
            let steps = s[1].iter().flatten().zip(s[0].iter().flatten()).map(|(b, a)| (b - a).clamp(-32_768, 32_767) as i16);
            out.extend(steps.flat_map(i16::to_le_bytes));
        }
        out
    }

    pub fn from_bytes(bytes: &[u8]) -> Result<Self, String> {
        let bad = || "damaged file of starts".to_string();
        let mut rest = bytes.strip_prefix(MAGIC).ok_or_else(bad)?;
        let mut take = |n: usize| -> Result<&[u8], String> {
            let (a, b) = rest.split_at_checked(n).ok_or_else(bad)?;
            rest = b;
            Ok(a)
        };
        let mut sizes = [0usize; 3];
        for s in &mut sizes {
            *s = u32::from_le_bytes(take(4)?.try_into().unwrap()) as usize;
        }
        let [starts, looks, keys] = sizes;
        if starts > 1000 || looks > 1_000_000 || keys > 1000 {
            return Err(bad());
        }
        let mut names = Vec::new();
        for _ in 0..keys {
            let mut name = String::new();
            loop {
                match take(1)?[0] {
                    b'\n' => break,
                    c => name.push(c as char),
                }
            }
            names.push(name);
        }
        let mut values = Vec::new();
        for _ in 0..starts {
            values.push(take(4 * keys)?.chunks(4).map(|b| f32::from_le_bytes(b.try_into().unwrap())).collect());
        }
        let mut spots: Vec<Vec<[i32; 3]>> = Vec::new();
        for i in 0..starts {
            let steps: Vec<i32> = if i == 0 {
                take(12 * looks)?.chunks(4).map(|b| i32::from_le_bytes(b.try_into().unwrap())).collect()
            } else {
                take(6 * looks)?.chunks(2).map(|b| i16::from_le_bytes(b.try_into().unwrap()) as i32).collect()
            };
            let now = |k: usize, a: usize| spots.last().map_or(0, |s: &Vec<[i32; 3]>| s[k][a]) + steps[3 * k + a];
            let next = (0..looks).map(|k| std::array::from_fn(|a| now(k, a))).collect();
            spots.push(next);
        }
        Ok(Self { keys: names, values, spots })
    }
}

/// Whether `now` of `COUNT` starts is so many more than `then` that it isn't luck. (Where about half
/// of them do something anyway, that takes more than where none did.)
pub fn clearly_more(now: usize, then: usize) -> bool {
    let common = then.min(COUNT.saturating_sub(now)) as f32;
    now as f32 - then as f32 >= MORE * common.sqrt().max(1.0)
}

#[cfg(test)]
mod tests {
    use super::super::scenario::find;
    use super::*;

    fn group(scene: &str, edits: &RunEdits, shift: f32) -> Starts {
        let nudges = (-EACH_SIDE..=EACH_SIDE).map(|i| i as f32 * STEP + shift);
        Starts::played(find(scene).unwrap(), edits, nudges)
    }

    #[test]
    fn other_starts_of_the_same_motion_are_no_change_but_another_motion_is() {
        let shipped = RunEdits::shipped();
        for scene in ["wall-hit-sprint", "trip-pallets-jog"] {
            let then = group(scene, shipped, 0.0);
            assert!(then.vary(), "{scene}");
            let same = group(scene, shipped, 0.125).apart(&then);
            assert!(!same.changed, "{scene}: {same:?}");
        }
        // The body leans 6 degrees less on its way to the wall.
        let less: String = (0..10).map(|i| format!("key,sprint,trunk_lean,{:.2},-6\n", i as f32 / 20.0)).collect();
        let other = group("wall-hit-sprint", &RunEdits::parse(&less).unwrap(), 0.0);
        let apart = other.apart(&group("wall-hit-sprint", shipped, 0.0));
        assert!(apart.changed, "{apart:?}");
    }

    #[test]
    fn starts_survive_the_file() {
        let s = Starts::played(find("wall-hit-jog").unwrap(), RunEdits::shipped(), [-1.0, 0.0, 1.0].into_iter());
        assert_eq!(Starts::from_bytes(&s.to_bytes()).unwrap(), s);
        assert!(Starts::from_bytes(&s.to_bytes()[..500]).is_err());
    }

    #[test]
    fn one_or_two_odd_starts_are_luck() {
        assert!(!clearly_more(2, 0) && clearly_more(3, 0) && !clearly_more(3, 1) && clearly_more(8, 1));
        assert!(!clearly_more(25, 20) && clearly_more(41, 20) && !clearly_more(0, 5));
    }
}
