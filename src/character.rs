use bevy::{
    prelude::*,
    render::{render_resource::Face, view::NoFrustumCulling},
};

use crate::{
    physics::{BodyPart, ParkourWorld, PhysicsTelemetry},
    shaders::{painterly_mat, PainterlyMaterial},
    tricks::TrickDetector,
};

#[derive(Component)]
pub struct RiggedCharacterRoot;

#[derive(Component)]
pub struct MotionTrailOrb {
    pub age: f32,
    pub max_age: f32,
}

#[derive(Resource)]
pub struct TrailAssets {
    pub mesh: Handle<Mesh>,
    pub warm_mat: Handle<PainterlyMaterial>,
    pub coral_mat: Handle<PainterlyMaterial>,
    pub timer: f32,
}

/// Runtime mapping from our 11 Rapier 3D rigid bodies to the spawned glTF armature bone entities.
#[derive(Resource)]
pub struct CharacterSkeletonRig {
    pub ready: bool,
    pub materials_upgraded: bool,
    pub bones: [Option<Entity>; 11],
    /// Each bone's world-space rotation in the glTF bind pose (standing upright facing -Z, A-pose arms).
    pub bind_world_rot: [Quat; 11],
    /// World-space rotation & translation of the Pelvis bone's parent node (the Armature node).
    pub root_parent_world_rot: Quat,
    pub root_parent_world_pos: Vec3,
    /// Height (Y) of the Pelvis bone head in bind pose (feet are at Y=0.0).
    pub pelvis_bind_y: f32,
}

impl Default for CharacterSkeletonRig {
    fn default() -> Self {
        Self {
            ready: false,
            materials_upgraded: false,
            bones: [None; 11],
            bind_world_rot: [Quat::IDENTITY; 11],
            root_parent_world_rot: Quat::IDENTITY,
            root_parent_world_pos: Vec3::ZERO,
            pelvis_bind_y: 0.95,
        }
    }
}

fn body_part_bone_name(part: BodyPart) -> &'static str {
    match part {
        BodyPart::Pelvis => "Pelvis",
        BodyPart::Torso => "Torso",
        BodyPart::Head => "Head",
        BodyPart::LeftUpperArm => "LeftUpperArm",
        BodyPart::LeftForearm => "LeftForearm",
        BodyPart::RightUpperArm => "RightUpperArm",
        BodyPart::RightForearm => "RightForearm",
        BodyPart::LeftThigh => "LeftThigh",
        BodyPart::LeftShin => "LeftShin",
        BodyPart::RightThigh => "RightThigh",
        BodyPart::RightShin => "RightShin",
    }
}

fn body_part_parent(part: BodyPart) -> Option<BodyPart> {
    match part {
        BodyPart::Pelvis => None,
        BodyPart::Torso => Some(BodyPart::Pelvis),
        BodyPart::Head => Some(BodyPart::Torso),
        BodyPart::LeftUpperArm => Some(BodyPart::Torso),
        BodyPart::LeftForearm => Some(BodyPart::LeftUpperArm),
        BodyPart::RightUpperArm => Some(BodyPart::Torso),
        BodyPart::RightForearm => Some(BodyPart::RightUpperArm),
        BodyPart::LeftThigh => Some(BodyPart::Pelvis),
        BodyPart::LeftShin => Some(BodyPart::LeftThigh),
        BodyPart::RightThigh => Some(BodyPart::Pelvis),
        BodyPart::RightShin => Some(BodyPart::RightThigh),
    }
}

/// Bind-pose arm offset: the TRELLIS mesh is modeled in a ~38 deg A-pose, while Rapier's neutral
/// arm orientation hangs vertically downward (0 deg). Applying a gentle inward offset brings the
/// arms to a relaxed, natural parkour ready stance (~10 deg outward) at idle without pinching the
/// puffy bomber sleeves into the torso.
fn apose_rest_offset(part: BodyPart) -> Quat {
    // In Bevy (+X right, +Y up, -Z forward): rotating a downward (-Y) limb by +theta around +Z
    // swings it toward +X (inward for Left arm at -X, outward for Right arm at +X).
    match part {
        BodyPart::LeftUpperArm => Quat::from_rotation_z(24.0_f32.to_radians()),
        BodyPart::LeftForearm => Quat::from_rotation_z(20.0_f32.to_radians()),
        BodyPart::RightUpperArm => Quat::from_rotation_z(-24.0_f32.to_radians()),
        BodyPart::RightForearm => Quat::from_rotation_z(-20.0_f32.to_radians()),
        _ => Quat::IDENTITY,
    }
}

pub fn spawn_parkour_character(
    mut commands: Commands,
    asset_server: Res<AssetServer>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<PainterlyMaterial>>,
) {
    let sun_rim = Vec4::new(1.0, 0.92, 0.72, 0.36);

    // Painterly sunlit dust/wind slow-motion trail accents
    let trail_warm = materials.add(painterly_mat(
        Color::srgb(1.0, 0.86, 0.48),
        0.4,
        0.0,
        LinearRgba::rgb(1.1, 0.82, 0.35),
        sun_rim,
        0.15,
        None,
    ));
    let trail_coral = materials.add(painterly_mat(
        Color::srgb(0.94, 0.36, 0.24),
        0.4,
        0.0,
        LinearRgba::rgb(1.2, 0.35, 0.22),
        sun_rim,
        0.15,
        None,
    ));

    commands.insert_resource(TrailAssets {
        mesh: meshes.add(Sphere::new(0.040)),
        warm_mat: trail_warm,
        coral_mat: trail_coral,
        timer: 0.0,
    });

    commands.insert_resource(CharacterSkeletonRig::default());

    // Spawn the high-detail AI-sculpted & Blender-rigged glTF character scene
    let scene_handle: Handle<Scene> = asset_server.load("models/character_rigged.glb#Scene0");
    commands.spawn((
        SceneRoot(scene_handle),
        Transform::IDENTITY,
        Visibility::default(),
        RiggedCharacterRoot,
    ));
}

/// Computes an entity's world-space (position, rotation) by walking up its Transform hierarchy.
fn compute_hierarchy_world_pose(
    mut entity: Entity,
    transforms: &Query<&Transform>,
    parents: &Query<&Parent>,
) -> (Vec3, Quat) {
    let mut chain = Vec::new();
    while let Ok(tf) = transforms.get(entity) {
        chain.push(*tf);
        if let Ok(parent) = parents.get(entity) {
            entity = parent.get();
        } else {
            break;
        }
    }
    let mut pos = Vec3::ZERO;
    let mut rot = Quat::IDENTITY;
    let mut scale = Vec3::ONE;
    for tf in chain.into_iter().rev() {
        pos += rot * (scale * tf.translation);
        rot = (rot * tf.rotation).normalize();
        scale *= tf.scale;
    }
    (pos, rot)
}

/// Discovers the spawned glTF armature bone entities once loaded, captures their exact bind-pose
/// rotations, disables frustum culling on skinned meshes, and upgrades materials to our sunlit
/// painterly cel-shader + unlit ink outline.
pub fn setup_rigged_character_system(
    mut commands: Commands,
    mut rig: ResMut<CharacterSkeletonRig>,
    mut painterly_materials: ResMut<Assets<PainterlyMaterial>>,
    mut std_materials: ResMut<Assets<StandardMaterial>>,
    named_q: Query<(Entity, &Name)>,
    transforms_q: Query<&Transform>,
    parents_q: Query<&Parent>,
    mesh_q: Query<(Entity, &MeshMaterial3d<StandardMaterial>, Option<&Name>), With<Mesh3d>>,
) {
    if !rig.ready {
        let mut found = [None; 11];
        let mut found_count = 0usize;

        for (entity, name) in &named_q {
            let n = name.as_str();
            for (idx, part) in BodyPart::ALL.iter().enumerate() {
                if n == body_part_bone_name(*part) {
                    found[idx] = Some(entity);
                    found_count += 1;
                }
            }
        }

        if found_count == 11 {
            for (idx, ent_opt) in found.iter().enumerate() {
                let ent = ent_opt.unwrap();
                let (wpos, wrot) = compute_hierarchy_world_pose(ent, &transforms_q, &parents_q);
                rig.bones[idx] = Some(ent);
                rig.bind_world_rot[idx] = wrot;
                if idx == BodyPart::Pelvis as usize {
                    rig.pelvis_bind_y = wpos.y;
                    if let Ok(parent) = parents_q.get(ent) {
                        let (ppos, prot) =
                            compute_hierarchy_world_pose(parent.get(), &transforms_q, &parents_q);
                        rig.root_parent_world_pos = ppos;
                        rig.root_parent_world_rot = prot;
                    }
                }
            }
            rig.ready = true;
            info!(
                "Rigged glTF character skeleton bound (11/11 bones, pelvis_bind_y={:.3})",
                rig.pelvis_bind_y
            );
        }
    }

    if rig.ready && !rig.materials_upgraded {
        let mut upgraded_any = false;
        let sun_rim = Vec4::new(1.0, 0.93, 0.76, 0.34);

        for (entity, mat_handle, name_opt) in &mesh_q {
            let Some(std_mat) = std_materials.get(&mat_handle.0).cloned() else {
                continue;
            };
            // Only process meshes belonging to our rigged character scene (check parent chain or name)
            let is_outline = name_opt
                .map(|n| n.as_str().contains("Outline"))
                .unwrap_or(false)
                || std_mat.base_color_texture.is_none();

            // Check if this mesh is under our rigged character hierarchy (has a texture or Outline name)
            let mut is_char_mesh = false;
            let mut cur = entity;
            while let Ok(p) = parents_q.get(cur) {
                cur = p.get();
                if let Ok((_, n)) = named_q.get(cur) {
                    if n.as_str().contains("ParkourCharacter") || n.as_str().contains("ParkourArmature") {
                        is_char_mesh = true;
                        break;
                    }
                }
            }
            if let Some(n) = name_opt {
                if n.as_str().contains("ParkourCharacter") || n.as_str().contains("geometry_0") {
                    is_char_mesh = true;
                }
            }
            if !is_char_mesh {
                continue;
            }

            // Prevent skinned mesh frustum culling when the character flips far from origin
            commands.entity(entity).insert(NoFrustumCulling);

            if is_outline {
                let ink_mat = std_materials.add(StandardMaterial {
                    base_color: Color::srgb(0.045, 0.038, 0.062),
                    unlit: true,
                    double_sided: false,
                    cull_mode: Some(Face::Back),
                    ..default()
                });
                commands.entity(entity).insert(MeshMaterial3d(ink_mat));
                upgraded_any = true;
            } else {
                // Swap to sunlit painterly PainterlyMaterial while preserving the 2048px painted glTF texture!
                let char_mat = painterly_materials.add(painterly_mat(
                    Color::WHITE,
                    0.84,
                    0.0,
                    LinearRgba::BLACK,
                    sun_rim,
                    0.08, // Subtle shader rim ink; main silhouette contour comes from inverted-hull outline
                    std_mat.base_color_texture.clone(),
                ));
                commands
                    .entity(entity)
                    .remove::<MeshMaterial3d<StandardMaterial>>()
                    .insert(MeshMaterial3d(char_mat));
                upgraded_any = true;
            }
        }

        if upgraded_any {
            rig.materials_upgraded = true;
            info!("Rigged glTF character materials upgraded to sunlit painterly cel-shader + ink outline");
        }
    }
}

/// Drives all 11 glTF armature bones every frame from the Rapier 3D articulated rigid bodies.
pub fn sync_character_visuals(
    world: &ParkourWorld,
    rig: &CharacterSkeletonRig,
    mut transform_q: Query<&mut Transform, Without<MotionTrailOrb>>,
) {
    if !rig.ready {
        return;
    }

    // Compute exact desired world-space rotation for every bone:
    //   R_target_world[p] = R_phys[p] * R_apose_offset[p] * R_bind_world[p]
    // This is 100% invariant to Blender bone roll and local axes!
    let mut target_world_rot = [Quat::IDENTITY; 11];
    let mut pelvis_phys_pos = Vec3::ZERO;
    let mut pelvis_phys_rot = Quat::IDENTITY;

    for (idx, part) in BodyPart::ALL.iter().enumerate() {
        let pose = world.part_pose(*part);
        let phys_rot = Quat::from_xyzw(
            pose.rotation[0],
            pose.rotation[1],
            pose.rotation[2],
            pose.rotation[3],
        )
        .normalize();

        if *part == BodyPart::Pelvis {
            pelvis_phys_pos = Vec3::from_array(pose.translation);
            pelvis_phys_rot = phys_rot;
        }

        let apose = apose_rest_offset(*part);
        target_world_rot[idx] = (phys_rot * apose * rig.bind_world_rot[idx]).normalize();
    }

    // Rapier spawns Pelvis at natural standing height y=0.94 with feet flush on y=0.0; our rigged
    // mesh has Pelvis at pelvis_bind_y (~0.95) with feet at y=0.0. Applying the rotated local delta
    // keeps sneakers planted cleanly on the warehouse floor!
    let pelvis_height_delta = rig.pelvis_bind_y - 0.94;
    let desired_pelvis_world_pos =
        pelvis_phys_pos + pelvis_phys_rot * Vec3::new(0.0, pelvis_height_delta, 0.0);

    for (idx, part) in BodyPart::ALL.iter().enumerate() {
        let Some(bone_entity) = rig.bones[idx] else {
            continue;
        };
        let Ok(mut tf) = transform_q.get_mut(bone_entity) else {
            continue;
        };

        if let Some(parent_part) = body_part_parent(*part) {
            let parent_world = target_world_rot[parent_part as usize];
            tf.rotation = (parent_world.inverse() * target_world_rot[idx]).normalize();
        } else {
            // Root Pelvis bone: transform from world space into Armature local space
            let parent_inv = rig.root_parent_world_rot.inverse();
            tf.rotation = (parent_inv * target_world_rot[idx]).normalize();
            tf.translation = parent_inv * (desired_pelvis_world_pos - rig.root_parent_world_pos);
        }
    }
}

pub fn update_motion_trails(
    mut commands: Commands,
    time: Res<Time>,
    mut assets: ResMut<TrailAssets>,
    detector: &TrickDetector,
    telem: &PhysicsTelemetry,
    mut orbs: Query<(Entity, &mut MotionTrailOrb, &mut Transform)>,
) {
    let dt = time.delta_secs();
    for (entity, mut orb, mut tf) in &mut orbs {
        orb.age += dt;
        if orb.age >= orb.max_age {
            commands.entity(entity).despawn();
        } else {
            let s = 1.0 - (orb.age / orb.max_age);
            tf.scale = Vec3::splat(s.max(0.05));
        }
    }

    if detector.is_mid_trick() {
        assets.timer += dt;
        if assets.timer >= 0.025 {
            assets.timer = 0.0;
            for pos in [telem.left_hand_pos, telem.right_hand_pos] {
                commands.spawn((
                    Mesh3d(assets.mesh.clone()),
                    MeshMaterial3d(assets.warm_mat.clone()),
                    Transform::from_translation(Vec3::from_array(pos)),
                    MotionTrailOrb {
                        age: 0.0,
                        max_age: 0.45,
                    },
                ));
            }
            for pos in [telem.left_foot_pos, telem.right_foot_pos] {
                commands.spawn((
                    Mesh3d(assets.mesh.clone()),
                    MeshMaterial3d(assets.coral_mat.clone()),
                    Transform::from_translation(Vec3::from_array(pos)),
                    MotionTrailOrb {
                        age: 0.0,
                        max_age: 0.40,
                    },
                ));
            }
        }
    }
}
