//! Pictures of the character as the game draws it: stored poses shown one after the other, in the
//! game's light, without a window and without running the simulation again. The warehouse is left
//! out, except for plain blocks where there is something to climb, vault or kick, so that nothing
//! distracts from the character. Faults like a limb through the jacket show here and not on a
//! stick figure.

use std::io::{Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use bevy::app::ScheduleRunnerPlugin;
use bevy::asset::AssetMetaCheck;
use bevy::core_pipeline::bloom::Bloom;
use bevy::core_pipeline::fxaa::Fxaa;
use bevy::pbr::{CascadeShadowConfig, CascadeShadowConfigBuilder, NotShadowCaster};
use bevy::prelude::*;
use bevy::render::camera::RenderTarget;
use bevy::render::gpu_readback::{Readback, ReadbackComplete};
use bevy::render::render_asset::RenderAssetUsages;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat, TextureUsages};
use bevy::render::RenderPlugin;
use bevy::winit::WinitPlugin;

use game_tricking::character::{
    setup_rigged_character_system, show_pose, spawn_parkour_character, CharacterSkeletonRig, ContactShadow,
    MotionTrailOrb, VfxParticle,
};
use game_tricking::environment::spawn_warehouse_environment;
use game_tricking::get_up::BonePose;
use game_tricking::shaders::{CharacterSmearMaterial, PainterlyMaterial};

use super::player_view::Eye;

/// Size of one picture. (A row must fill a multiple of 256 bytes.)
pub const W: usize = 640;
pub const H: usize = 360;
pub const FPS: f32 = 24.0;
const FIELD_OF_VIEW: f32 = 38.0;
const PLAYERS_FIELD_OF_VIEW: f32 = 62.0;
/// Pictures under way at the same time.
const AT_ONCE: usize = 3;
/// Frames to let materials and textures settle before the first picture.
const SETTLE: u32 = 12;

/// One scene to film: the poses, from where, and the file for the pictures (raw, one after the
/// other).
pub struct Shot {
    pub file: PathBuf,
    pub poses: Vec<BonePose>,
    /// The player's camera for each pose, or none to look from `toward`.
    pub eyes: Vec<Eye>,
    /// Direction from the character to the camera for each pose, and the height of the space it shows (m).
    pub toward: Vec<Vec3>,
    pub tall: f32,
    /// The warehouse's blocks and walls that matter to the scene.
    pub blocks: Vec<Block>,
}

/// A block of the warehouse: middle, half its size, and how it is turned.
#[derive(Clone, Copy)]
pub struct Block {
    pub at: Vec3,
    pub half: Vec3,
    pub turned: Quat,
}

#[derive(Resource)]
struct Film {
    shots: Vec<Shot>,
    shot: usize,
    frame: usize,
    settled: u32,
    target: Handle<Image>,
    /// Pictures asked for and received.
    asked: usize,
    received: Arc<Mutex<Received>>,
    showing: Option<(BonePose, Eye, f32)>,
    /// The shot whose blocks stand on the stage.
    stage_of: Option<usize>,
}

#[derive(Default)]
struct Received {
    count: usize,
    done: Vec<bool>,
    error: Option<String>,
}

#[derive(Component)]
struct Lens;

#[derive(Component)]
struct Floor;

/// A block of the shot with this number.
#[derive(Component)]
struct OnStage(usize);

/// Films every shot, half of them in a second renderer beside the first. Needs a graphics driver;
/// a software one will do.
pub fn film_all(mut shots: Vec<Shot>, repo: &Path) -> Result<(), String> {
    let total: usize = shots.iter().map(|s| s.poses.len()).sum();
    let mut half = Vec::new();
    if total > 200 {
        let mut n = 0;
        while n < total / 2 {
            let s = shots.pop().expect("shots left");
            n += s.poses.len();
            half.push(s);
        }
    }
    std::thread::scope(|scope| {
        let both = [shots, half].map(|s| scope.spawn(move || film(s, repo)));
        // (Without a driver the renderer panics.)
        both.map(|h| h.join().unwrap_or(Err("the renderer didn't start; is there a graphics driver?".into())))
            .into_iter()
            .collect()
    })
}

fn film(shots: Vec<Shot>, repo: &Path) -> Result<(), String> {
    let total: usize = shots.iter().map(|s| s.poses.len()).sum();
    if total == 0 {
        return Ok(());
    }
    for s in &shots {
        let file = std::fs::File::create(&s.file).map_err(|e| format!("{}: {e}", s.file.display()))?;
        file.set_len((s.poses.len() * 3 * W * H) as u64).map_err(|e| e.to_string())?;
    }
    let received = Arc::new(Mutex::new(Received { done: vec![false; total], ..Default::default() }));
    let mut app = App::new();
    app.insert_resource(ClearColor(Color::srgb(0.76, 0.85, 0.89)))
        .add_plugins((
            DefaultPlugins
                .set(AssetPlugin {
                    file_path: repo.join("assets").to_string_lossy().into_owned(),
                    meta_check: AssetMetaCheck::Never,
                    ..default()
                })
                .set(WindowPlugin {
                    primary_window: None,
                    exit_condition: bevy::window::ExitCondition::DontExit,
                    close_when_requested: false,
                })
                .set(RenderPlugin { synchronous_pipeline_compilation: true, ..default() })
                .disable::<bevy::log::LogPlugin>()
                .disable::<WinitPlugin>(),
            ScheduleRunnerPlugin::run_loop(Duration::ZERO),
            MaterialPlugin::<PainterlyMaterial>::default(),
            MaterialPlugin::<CharacterSmearMaterial>::default(),
        ))
        .insert_resource(Film {
            shots,
            shot: 0,
            frame: 0,
            settled: 0,
            target: Handle::default(),
            asked: 0,
            received: received.clone(),
            showing: None,
            stage_of: None,
        })
        .add_systems(Startup, (set_up, spawn_warehouse_environment, spawn_parkour_character))
        .add_systems(Update, (clear_warehouse, set_stage, setup_rigged_character_system, next_frame, pose_character, place_eye).chain());
    app.run();
    let r = received.lock().unwrap();
    match &r.error {
        Some(e) => Err(e.clone()),
        None if r.count < total => Err(format!("only {} of {total} pictures arrived", r.count)),
        None => Ok(()),
    }
}

fn set_up(
    mut commands: Commands,
    mut film: ResMut<Film>,
    mut images: ResMut<Assets<Image>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let size = Extent3d { width: W as u32, height: H as u32, depth_or_array_layers: 1 };
    let format = TextureFormat::Rgba8UnormSrgb;
    let mut target = Image::new_fill(size, TextureDimension::D2, &[0; 4], format, RenderAssetUsages::default());
    target.texture_descriptor.usage |= TextureUsages::COPY_SRC | TextureUsages::RENDER_ATTACHMENT;
    film.target = images.add(target);
    // The same camera as in the game, looking at the picture instead of a window.
    commands.spawn((
        Camera3d::default(),
        Camera { hdr: true, target: RenderTarget::Image(film.target.clone()), ..default() },
        Projection::Perspective(PerspectiveProjection { fov: FIELD_OF_VIEW.to_radians(), ..default() }),
        DistanceFog {
            color: Color::srgb(0.68, 0.76, 0.80),
            falloff: FogFalloff::Linear { start: 30.0, end: 105.0 },
            ..default()
        },
        Bloom { intensity: 0.14, ..default() },
        Transform::default(),
        // (Smoothing the finished picture takes half the time of drawing every edge four times.)
        Msaa::Off,
        Fxaa::default(),
        Lens,
    ));
    // A floor with squares of a metre, and the blocks.
    let mut plain = |r: f32, g: f32, b: f32| {
        materials.add(StandardMaterial { base_color: Color::srgb(r, g, b), perceptual_roughness: 0.95, ..default() })
    };
    let (floor, line, block) = (plain(0.62, 0.61, 0.58), plain(0.45, 0.45, 0.45), plain(0.50, 0.58, 0.62));
    commands.spawn((
        Mesh3d(meshes.add(Plane3d::default().mesh().size(200.0, 200.0))),
        MeshMaterial3d(floor),
        Transform::default(),
        Floor,
    ));
    let strip = meshes.add(Plane3d::default().mesh().size(0.03, 200.0));
    for k in -50..=50 {
        for turned in [false, true] {
            let at = if turned { Vec3::new(0.0, 0.004, k as f32) } else { Vec3::new(k as f32, 0.004, 0.0) };
            let turn = if turned { std::f32::consts::FRAC_PI_2 } else { 0.0 };
            commands.spawn((
                Mesh3d(strip.clone()),
                MeshMaterial3d(line.clone()),
                Transform::from_translation(at).with_rotation(Quat::from_rotation_y(turn)),
                Floor,
            ));
        }
    }
    for (i, shot) in film.shots.iter().enumerate() {
        for b in &shot.blocks {
            commands.spawn((
                Mesh3d(meshes.add(Cuboid::from_size(2.0 * b.half))),
                MeshMaterial3d(block.clone()),
                Transform::from_translation(b.at).with_rotation(b.turned),
                Visibility::Hidden,
                NotShadowCaster,
                OnStage(i),
            ));
        }
    }
}

type Scenery = (With<Mesh3d>, Without<Floor>, Without<OnStage>, Without<ContactShadow>);

/// Hides the warehouse in the first frame, before the character has loaded. Its lights stay.
fn clear_warehouse(
    mut done: Local<bool>,
    mut things: Query<&mut Visibility, Scenery>,
    mut sun: Query<&mut CascadeShadowConfig>,
) {
    if !std::mem::replace(&mut *done, true) {
        things.iter_mut().for_each(|mut v| *v = Visibility::Hidden);
        // One shadow map is enough for the few metres in view, and takes a quarter of the time.
        for mut c in &mut sun {
            *c = CascadeShadowConfigBuilder { num_cascades: 1, maximum_distance: 14.0, ..default() }.build();
        }
    }
}

fn set_stage(mut film: ResMut<Film>, mut blocks: Query<(&mut Visibility, &OnStage)>) {
    if film.stage_of != Some(film.shot) {
        film.stage_of = Some(film.shot);
        for (mut v, of) in &mut blocks {
            *v = if of.0 == film.shot { Visibility::Inherited } else { Visibility::Hidden };
        }
    }
}

fn next_frame(mut commands: Commands, mut film: ResMut<Film>, rig: Res<CharacterSkeletonRig>, mut exit: EventWriter<AppExit>) {
    let (count, failed) = {
        let r = film.received.lock().unwrap();
        (r.count, r.error.is_some())
    };
    if failed || (film.shot >= film.shots.len() && count >= film.asked) {
        exit.send(AppExit::Success);
        return;
    }
    if !rig.ready || !rig.materials_upgraded || film.shot >= film.shots.len() {
        return;
    }
    let shot = &film.shots[film.shot];
    let pose = shot.poses[film.frame];
    let hips = pose.pelvis;
    let toward = shot.toward[film.frame].normalize();
    let far = 0.5 * 1.12 * shot.tall / (0.5 * FIELD_OF_VIEW.to_radians()).tan();
    let look = Vec3::new(hips.x, 0.46 * shot.tall, hips.z);
    let mut eye = look + toward * far;
    if !shot.blocks.is_empty() {
        // Inside the walls.
        eye.x = eye.x.clamp(-9.3, 9.3);
        eye.z = eye.z.clamp(-20.0, 6.3);
    }
    eye.y = eye.y.max(0.25);
    let steps = shot.poses.len();
    let showing = match shot.eyes.get(film.frame) {
        Some(e) => (pose, *e, PLAYERS_FIELD_OF_VIEW),
        None => {
            let turned = Transform::from_translation(eye).looking_at(look, Vec3::Y).rotation;
            (pose, Eye { at: eye, turned }, FIELD_OF_VIEW)
        }
    };
    film.showing = Some(showing);
    if film.settled < SETTLE {
        film.settled += 1;
        return;
    }
    if film.asked - count >= AT_ONCE {
        // (Shows the last one asked for a little longer.)
        return;
    }
    let (index, frame, file) = (film.asked, film.frame, film.shots[film.shot].file.clone());
    let received = film.received.clone();
    commands.spawn(Readback::texture(film.target.clone())).observe(
        move |picture: Trigger<ReadbackComplete>, mut commands: Commands| {
            let mut r = received.lock().unwrap();
            if !std::mem::replace(&mut r.done[index], true) {
                r.count += 1;
                if let Err(e) = store(&file, frame, &picture.event().0) {
                    r.error = Some(format!("{}: {e}", file.display()));
                }
            }
            commands.entity(picture.entity()).despawn();
        },
    );
    film.asked += 1;
    film.frame += 1;
    if film.frame >= steps {
        film.frame = 0;
        film.shot += 1;
    }
}

fn store(file: &Path, frame: usize, rgba: &[u8]) -> std::io::Result<()> {
    let rgb: Vec<u8> = rgba.chunks_exact(4).flat_map(|p| [p[0], p[1], p[2]]).collect();
    let mut f = std::fs::OpenOptions::new().write(true).open(file)?;
    f.seek(SeekFrom::Start((frame * 3 * W * H) as u64))?;
    f.write_all(&rgb)
}

fn pose_character(
    film: Res<Film>,
    rig: Res<CharacterSkeletonRig>,
    mut bones: Query<&mut Transform, (Without<MotionTrailOrb>, Without<VfxParticle>, Without<ContactShadow>)>,
) {
    if let (true, Some((pose, ..))) = (rig.ready, &film.showing) {
        show_pose(pose, &rig, &mut bones);
    }
}

fn place_eye(
    film: Res<Film>,
    mut lens: Query<(&mut Transform, &mut Projection), (With<Lens>, Without<ContactShadow>)>,
    mut shadow: Query<&mut Transform, With<ContactShadow>>,
) {
    let Some((pose, eye, wide)) = &film.showing else { return };
    for (mut t, mut projection) in &mut lens {
        *t = Transform::from_translation(eye.at).with_rotation(eye.turned);
        if let Projection::Perspective(p) = &mut *projection {
            p.fov = wide.to_radians();
        }
    }
    for mut t in &mut shadow {
        t.translation = Vec3::new(pose.pelvis.x, 0.015, pose.pelvis.z);
    }
}
