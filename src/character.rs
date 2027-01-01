use bevy::{
    pbr::NotShadowCaster,
    prelude::*,
    render::{
        mesh::{skinning::SkinnedMesh, Indices},
        render_asset::RenderAssetUsages,
        render_resource::PrimitiveTopology,
        view::{NoFrustumCulling, RenderLayers},
    },
};

use crate::{
    environment_smear::CHARACTER_RENDER_LAYER,
    falling::FallPhase,
    physics::{BodyPart, BodyPoseSnapshot, ParkourWorld, PhysicsTelemetry},
    shaders::{
        character_smear_pbr_mat, create_contact_shadow_texture, create_dry_brush_smear_texture,
        create_dust_flick_texture, CharacterSmearMaterial, CharacterSmearUniform,
    },
    tricks::TrickDetector,
};

#[derive(Component)]
pub struct RiggedCharacterRoot;

/// Soft ground contact shadow disc directly beneath the character (scales & softens with altitude).
#[derive(Component)]
pub struct ContactShadow;

/// Legacy velocity-aligned streak component kept for compatibility.
#[derive(Component)]
pub struct MotionTrailOrb {
    pub age: f32,
    pub max_age: f32,
    pub base_scale: Vec3,
}

/// Kinetic dust puffs (landing/hand-plant) and golden wall-kick impact sparks.
#[derive(Component)]
pub struct VfxParticle {
    pub vel: Vec3,
    pub age: f32,
    pub max_age: f32,
    pub start_scale: f32,
    pub end_scale: f32,
    pub gravity: f32,
}

#[derive(Resource)]
pub struct TrailAssets {
    pub streak_mesh: Handle<Mesh>,
    pub puff_mesh: Handle<Mesh>,
    pub warm_mat: Handle<StandardMaterial>,
    pub coral_mat: Handle<StandardMaterial>,
    pub cyan_mat: Handle<StandardMaterial>,
    pub dust_mat: Handle<StandardMaterial>,
    pub spark_mat: Handle<StandardMaterial>,
    pub timer: f32,
    pub prev_l_hand: Option<Vec3>,
    pub prev_r_hand: Option<Vec3>,
    pub prev_l_foot: Option<Vec3>,
    pub prev_r_foot: Option<Vec3>,
    pub prev_hands_grounded: bool,
    pub double_visible: bool,
}

/// All 21 articulated AAA skeleton bones in `assets/models/character_rigged.glb`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(usize)]
pub enum RigBone {
    Pelvis = 0,
    Spine = 1,
    Chest = 2,
    Neck = 3,
    Head = 4,
    LeftClavicle = 5,
    LeftUpperArm = 6,
    LeftForearm = 7,
    LeftHand = 8,
    RightClavicle = 9,
    RightUpperArm = 10,
    RightForearm = 11,
    RightHand = 12,
    LeftThigh = 13,
    LeftShin = 14,
    LeftFoot = 15,
    LeftToe = 16,
    RightThigh = 17,
    RightShin = 18,
    RightFoot = 19,
    RightToe = 20,
}

impl RigBone {
    pub const COUNT: usize = 21;
    pub const ALL: [RigBone; Self::COUNT] = [
        RigBone::Pelvis,
        RigBone::Spine,
        RigBone::Chest,
        RigBone::Neck,
        RigBone::Head,
        RigBone::LeftClavicle,
        RigBone::LeftUpperArm,
        RigBone::LeftForearm,
        RigBone::LeftHand,
        RigBone::RightClavicle,
        RigBone::RightUpperArm,
        RigBone::RightForearm,
        RigBone::RightHand,
        RigBone::LeftThigh,
        RigBone::LeftShin,
        RigBone::LeftFoot,
        RigBone::LeftToe,
        RigBone::RightThigh,
        RigBone::RightShin,
        RigBone::RightFoot,
        RigBone::RightToe,
    ];

    pub fn name(self) -> &'static str {
        match self {
            RigBone::Pelvis => "Pelvis",
            RigBone::Spine => "Spine",
            RigBone::Chest => "Chest",
            RigBone::Neck => "Neck",
            RigBone::Head => "Head",
            RigBone::LeftClavicle => "LeftClavicle",
            RigBone::LeftUpperArm => "LeftUpperArm",
            RigBone::LeftForearm => "LeftForearm",
            RigBone::LeftHand => "LeftHand",
            RigBone::RightClavicle => "RightClavicle",
            RigBone::RightUpperArm => "RightUpperArm",
            RigBone::RightForearm => "RightForearm",
            RigBone::RightHand => "RightHand",
            RigBone::LeftThigh => "LeftThigh",
            RigBone::LeftShin => "LeftShin",
            RigBone::LeftFoot => "LeftFoot",
            RigBone::LeftToe => "LeftToe",
            RigBone::RightThigh => "RightThigh",
            RigBone::RightShin => "RightShin",
            RigBone::RightFoot => "RightFoot",
            RigBone::RightToe => "RightToe",
        }
    }

    pub fn parent(self) -> Option<RigBone> {
        match self {
            RigBone::Pelvis => None,
            RigBone::Spine => Some(RigBone::Pelvis),
            RigBone::Chest => Some(RigBone::Spine),
            RigBone::Neck => Some(RigBone::Chest),
            RigBone::Head => Some(RigBone::Neck),
            RigBone::LeftClavicle => Some(RigBone::Chest),
            RigBone::LeftUpperArm => Some(RigBone::LeftClavicle),
            RigBone::LeftForearm => Some(RigBone::LeftUpperArm),
            RigBone::LeftHand => Some(RigBone::LeftForearm),
            RigBone::RightClavicle => Some(RigBone::Chest),
            RigBone::RightUpperArm => Some(RigBone::RightClavicle),
            RigBone::RightForearm => Some(RigBone::RightUpperArm),
            RigBone::RightHand => Some(RigBone::RightForearm),
            RigBone::LeftThigh => Some(RigBone::Pelvis),
            RigBone::LeftShin => Some(RigBone::LeftThigh),
            RigBone::LeftFoot => Some(RigBone::LeftShin),
            RigBone::LeftToe => Some(RigBone::LeftFoot),
            RigBone::RightThigh => Some(RigBone::Pelvis),
            RigBone::RightShin => Some(RigBone::RightThigh),
            RigBone::RightFoot => Some(RigBone::RightShin),
            RigBone::RightToe => Some(RigBone::RightFoot),
        }
    }
}

/// Runtime mapping from our Rapier 3D articulated physics rig + procedural secondary biomechanics
/// to the 21 spawned glTF armature bone entities.
#[derive(Resource)]
pub struct CharacterSkeletonRig {
    pub ready: bool,
    pub materials_upgraded: bool,
    pub bones: [Option<Entity>; RigBone::COUNT],
    /// Each bone's world-space rotation in the glTF bind pose (standing upright facing -Z, 20 deg A-pose).
    pub bind_world_rot: [Quat; RigBone::COUNT],
    /// World-space rotation & translation of the Pelvis bone's parent node (the Armature node).
    pub root_parent_world_rot: Quat,
    pub root_parent_world_pos: Vec3,
    /// Height (Y) of the Pelvis bone head in bind pose (feet flush at Y=0.0).
    pub pelvis_bind_y: f32,
    /// Live CharacterSmearMaterial handles attached to the character's skinned glTF mesh primitives.
    pub smear_materials: Vec<Handle<CharacterSmearMaterial>>,
    /// Paired 3D doubling ("multiples" / echo) material handles sharing the character's SkinnedMesh.
    pub double_materials: Vec<Handle<CharacterSmearMaterial>>,
    /// Paired `CharacterSmearDouble` entities toggled to `Visibility::Hidden` while stationary/idle.
    pub double_entities: Vec<Entity>,
    /// Exact glTF skin joint index (`vertex.joint_indices`) -> `RigBone` mapping.
    pub skin_joint_to_bone: [Option<RigBone>; 24],
}

impl Default for CharacterSkeletonRig {
    fn default() -> Self {
        Self {
            ready: false,
            materials_upgraded: false,
            bones: [None; RigBone::COUNT],
            bind_world_rot: [Quat::IDENTITY; RigBone::COUNT],
            root_parent_world_rot: Quat::IDENTITY,
            root_parent_world_pos: Vec3::ZERO,
            pelvis_bind_y: 0.92,
            smear_materials: Vec::new(),
            double_materials: Vec::new(),
            double_entities: Vec::new(),
            skin_joint_to_bone: [None; 24],
        }
    }
}

/// Gentle A-pose rest offset for the new 20 deg upper-arm / 8.5 deg forearm studio sculpt:
/// brings arms smoothly into a relaxed ~9 deg parkour ready stance without pinching bomber sleeves.
fn apose_rest_offset(bone: RigBone) -> Quat {
    match bone {
        RigBone::LeftUpperArm => Quat::from_rotation_z(11.0_f32.to_radians()),
        RigBone::LeftForearm => Quat::from_rotation_z(4.0_f32.to_radians()),
        RigBone::RightUpperArm => Quat::from_rotation_z(-11.0_f32.to_radians()),
        RigBone::RightForearm => Quat::from_rotation_z(-4.0_f32.to_radians()),
        _ => Quat::IDENTITY,
    }
}

/// Crossed double-sided ribbon mesh aligned along +Y so feathered dry-brush motion smears read
/// cleanly from every 3D camera angle (inspired by the dry-brush kick smear in the reference art).
fn build_crossed_brush_ribbon_mesh(width: f32, height: f32) -> Mesh {
    let hw = width * 0.5;
    let hh = height * 0.5;
    let positions: Vec<[f32; 3]> = vec![
        // Plane XY
        [-hw, -hh, 0.0],
        [hw, -hh, 0.0],
        [hw, hh, 0.0],
        [-hw, hh, 0.0],
        // Perpendicular Plane ZY
        [0.0, -hh, -hw],
        [0.0, -hh, hw],
        [0.0, hh, hw],
        [0.0, hh, -hw],
    ];
    let normals: Vec<[f32; 3]> = vec![
        [0.0, 0.0, 1.0],
        [0.0, 0.0, 1.0],
        [0.0, 0.0, 1.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
    ];
    let uvs: Vec<[f32; 2]> = vec![
        [0.0, 0.0],
        [1.0, 0.0],
        [1.0, 1.0],
        [0.0, 1.0],
        [0.0, 0.0],
        [1.0, 0.0],
        [1.0, 1.0],
        [0.0, 1.0],
    ];
    let indices = vec![
        0, 1, 2, 0, 2, 3, // XY front
        0, 2, 1, 0, 3, 2, // XY back
        4, 5, 6, 4, 6, 7, // ZY front
        4, 6, 5, 4, 7, 6, // ZY back
    ];
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
    mesh.insert_indices(Indices::U32(indices));
    mesh
}

pub fn spawn_parkour_character(
    mut commands: Commands,
    asset_server: Res<AssetServer>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut std_materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
) {
    let smear_tex = images.add(create_dry_brush_smear_texture());
    let dust_flick_tex = images.add(create_dust_flick_texture());

    // Legacy streak material handles kept for impact sparks/accents
    let warm_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgba(1.0, 0.94, 0.78, 0.34),
        base_color_texture: Some(smear_tex.clone()),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        cull_mode: None,
        ..default()
    });
    let coral_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgba(0.98, 0.88, 0.74, 0.38),
        base_color_texture: Some(smear_tex.clone()),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        cull_mode: None,
        ..default()
    });
    let cyan_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgba(0.68, 0.90, 0.98, 0.38),
        base_color_texture: Some(smear_tex.clone()),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        cull_mode: None,
        ..default()
    });
    // Soft low-opacity wispy radial chalk dust (zero vertical opaque worms or bubbles!)
    let dust_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgba(0.96, 0.90, 0.78, 0.28),
        base_color_texture: Some(dust_flick_tex),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        cull_mode: None,
        ..default()
    });
    // Sunlit honey-gold gouache impact fleck
    let spark_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgba(0.98, 0.86, 0.52, 0.68),
        base_color_texture: Some(smear_tex),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        cull_mode: None,
        ..default()
    });

    commands.insert_resource(TrailAssets {
        streak_mesh: meshes.add(build_crossed_brush_ribbon_mesh(0.11, 0.26)),
        puff_mesh: meshes.add(Rectangle::new(0.22, 0.22)),
        warm_mat,
        coral_mat,
        cyan_mat,
        dust_mat,
        spark_mat,
        timer: 0.0,
        prev_l_hand: None,
        prev_r_hand: None,
        prev_l_foot: None,
        prev_r_foot: None,
        prev_hands_grounded: false,
        double_visible: false,
    });

    // Dynamic soft ground contact shadow disc beneath character for crisp landing spatial cues
    let shadow_tex = images.add(create_contact_shadow_texture());
    let shadow_mat = std_materials.add(StandardMaterial {
        base_color: Color::WHITE,
        base_color_texture: Some(shadow_tex),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        ..default()
    });
    commands.spawn((
        Mesh3d(meshes.add(Rectangle::new(1.05, 1.05))),
        MeshMaterial3d(shadow_mat),
        Transform::from_xyz(0.0, 0.015, 0.0)
            .with_rotation(Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2)),
        ContactShadow,
        RenderLayers::layer(CHARACTER_RENDER_LAYER),
    ));

    commands.insert_resource(CharacterSkeletonRig::default());

    // Spawn the composite AAA sculpted & 21-bone rigged glTF character scene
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

/// Discovers all 21 glTF armature bones once the scene spawns and upgrades both Head & Body
/// glTF skinned meshes to our 21-bone opaque drybrush smear shader (preserving BaseColor, Normal,
/// Metallic/Roughness maps) while recording exact glTF skin joint -> RigBone indices.
pub fn setup_rigged_character_system(
    mut commands: Commands,
    mut rig: ResMut<CharacterSkeletonRig>,
    named_q: Query<(Entity, &Name)>,
    transforms_q: Query<&Transform>,
    parents_q: Query<&Parent>,
    mesh_q: Query<
        (
            Entity,
            &Mesh3d,
            &MeshMaterial3d<StandardMaterial>,
            Option<&Name>,
            Option<&SkinnedMesh>,
        ),
    >,
    mut std_materials: ResMut<Assets<StandardMaterial>>,
    mut smear_materials: ResMut<Assets<CharacterSmearMaterial>>,
) {
    // 1. Discover all 21 skeleton bone entities once spawned
    if !rig.ready {
        let mut found = [None; RigBone::COUNT];
        let mut count = 0usize;

        for (entity, name) in &named_q {
            let n = name.as_str();
            for bone in RigBone::ALL {
                let idx = bone as usize;
                if n == bone.name() && found[idx].is_none() {
                    found[idx] = Some(entity);
                    count += 1;
                }
            }
        }

        if count == RigBone::COUNT {
            for bone in RigBone::ALL {
                let idx = bone as usize;
                let entity = found[idx].unwrap();
                let (w_pos, w_rot) = compute_hierarchy_world_pose(entity, &transforms_q, &parents_q);
                rig.bones[idx] = Some(entity);
                rig.bind_world_rot[idx] = w_rot;
                if bone == RigBone::Pelvis {
                    rig.pelvis_bind_y = w_pos.y;
                    if let Ok(parent) = parents_q.get(entity) {
                        let (pp, pr) =
                            compute_hierarchy_world_pose(parent.get(), &transforms_q, &parents_q);
                        rig.root_parent_world_pos = pp;
                        rig.root_parent_world_rot = pr;
                    }
                }
            }
            rig.ready = true;
            info!(
                "Rigged 21-bone AAA glTF parkour character bound! pelvis_bind_y={:.3}",
                rig.pelvis_bind_y
            );
        }
    }

    // 2. Upgrade character mesh primitives to CharacterSmearMaterial + paired 3D doubling echo mesh!
    if rig.ready && !rig.materials_upgraded {
        let mut upgraded_count = 0usize;

        for (entity, mesh_handle, mat_handle, name_opt, skinned_opt) in &mesh_q {
            let Some(std_mat) = std_materials.get(&mat_handle.0).cloned() else {
                continue;
            };

            let mut is_char_mesh = false;
            let mut cur = entity;
            while let Ok(p) = parents_q.get(cur) {
                cur = p.get();
                if let Ok((_, n)) = named_q.get(cur) {
                    if n.as_str().contains("Parkour") {
                        is_char_mesh = true;
                        break;
                    }
                }
            }
            if let Some(n) = name_opt {
                if n.as_str().contains("Parkour") || n.as_str().contains("geometry_0") {
                    is_char_mesh = true;
                }
            }
            if !is_char_mesh {
                continue;
            }

            commands.entity(entity).insert(NoFrustumCulling);

            // Capture exact glTF skin joint index -> RigBone mapping from SkinnedMesh::joints
            if let Some(skinned) = skinned_opt {
                for (skin_idx, &joint_ent) in skinned.joints.iter().enumerate().take(24) {
                    if rig.skin_joint_to_bone[skin_idx].is_none() {
                        for bone in RigBone::ALL {
                            if rig.bones[bone as usize] == Some(joint_ent) {
                                rig.skin_joint_to_bone[skin_idx] = Some(bone);
                                break;
                            }
                        }
                    }
                }
            }

            let is_outline = name_opt
                .map(|n| n.as_str().contains("Outline"))
                .unwrap_or(false)
                || std_mat.base_color_texture.is_none();

            if is_outline {
                // Outline-free gouache painting style: hide black ink hull meshes
                let _ = &mut std_materials;
                commands.entity(entity).insert(Visibility::Hidden);
            } else {
                let char_mat = smear_materials.add(character_smear_pbr_mat(std_mat.clone()));
                rig.smear_materials.push(char_mat.clone());
                commands
                    .entity(entity)
                    .remove::<MeshMaterial3d<StandardMaterial>>()
                    .insert((
                        MeshMaterial3d(char_mat),
                        RenderLayers::layer(CHARACTER_RENDER_LAYER),
                    ));

                // Spawn paired 3D doubling ("multiples" / echo) mesh sharing the exact live 21-bone SkinnedMesh!
                // Uses negative smear_params.w to activate opaque drybrush-carved echo mode in character_smear.wgsl.
                if let Some(skinned) = skinned_opt {
                    // Doubled echo always uses the lightweight pastel fast path, so strip unused
                    // normal/MR/AO textures to eliminate 3 texture fetches + TBN math per echo pixel!
                    let mut double_std = std_mat;
                    double_std.normal_map_texture = None;
                    double_std.metallic_roughness_texture = None;
                    double_std.occlusion_texture = None;
                    let mut double_mat_val = character_smear_pbr_mat(double_std);
                    double_mat_val.extension.smear.smear_params = Vec4::new(0.0, 0.17, 0.30, -1.0);
                    let double_mat = smear_materials.add(double_mat_val);
                    rig.double_materials.push(double_mat.clone());
                    let local_tf = transforms_q.get(entity).copied().unwrap_or_default();
                    let double_ent = commands
                        .spawn((
                            Name::new("CharacterSmearDouble"),
                            Mesh3d(mesh_handle.0.clone()),
                            MeshMaterial3d(double_mat),
                            skinned.clone(),
                            local_tf,
                            Visibility::Hidden,
                            NoFrustumCulling,
                            NotShadowCaster,
                            RenderLayers::layer(CHARACTER_RENDER_LAYER),
                        ))
                        .id();
                    rig.double_entities.push(double_ent);
                    if let Ok(parent) = parents_q.get(entity) {
                        commands.entity(parent.get()).add_child(double_ent);
                    }
                }
            }
            upgraded_count += 1;
        }

        if upgraded_count > 0 {
            rig.materials_upgraded = true;
            let mapped = rig.skin_joint_to_bone.iter().filter(|b| b.is_some()).count();
            info!(
                "Upgraded {} AAA character mesh primitive(s) with 21-bone opaque drybrush smear + doubling shader ({} skin joints mapped)",
                upgraded_count, mapped
            );
        }
    }
}

#[inline]
fn phys_quat(world: &ParkourWorld, part: BodyPart) -> Quat {
    let p = world.part_pose(part);
    Quat::from_xyzw(p.rotation[0], p.rotation[1], p.rotation[2], p.rotation[3]).normalize()
}

/// World-space orientation of every bone for the current state of the simulation, before the glTF
/// bind pose is applied (identity = standing upright facing -Z with the arms hanging).
pub fn bone_rotations(world: &ParkourWorld) -> [Quat; RigBone::COUNT] {
    // A get up shows its recording as it is, then fades into normal control.
    match &world.get_up {
        Some(g) if g.weight >= 1.0 => g.pose.rot,
        Some(g) => {
            let bones = simulated_bone_rotations(world);
            let u = crate::get_up::smootherstep(g.weight);
            std::array::from_fn(|i| bones[i].slerp(g.pose.rot[i], u))
        }
        None => simulated_bone_rotations(world),
    }
}

/// Share of the lumbar forward bend the visible pelvis takes while running.
const PELVIS_LEAN_SHARE: f32 = 0.6;

/// World orientation of a hand bone (`side`: 0 = left, 1 = right) whose palm faces `palm_normal`
/// and whose fingers point along `fingers` (projected perpendicular to `palm_normal`).
/// Matches the character rig bind pose where local `+X` (left) / `-X` (right) is the palm normal
/// and local `-Y` is the wrist-to-fingertip axis.
pub(crate) fn palm_orientation(side: usize, palm_normal: Vec3, fingers: Vec3) -> Quat {
    let palm = palm_normal.normalize_or(Vec3::NEG_Y);
    let y = -fingers.reject_from_normalized(palm).normalize_or(palm.any_orthonormal_vector());
    let x = palm * if side == 0 { 1.0 } else { -1.0 };
    Quat::from_mat3(&Mat3::from_cols(x, y, x.cross(y))).normalize()
}

/// Twists a forearm bone about its own elbow-to-wrist axis so its thumb/pinky plane aligns
/// smoothly with `q_hand` (natural human forearm pronation/supination without wrist twist).
/// Uses a smooth periodic `sin` response faded near the axial pole so the forearm has zero
/// +/-180 deg branch cut and can never flip discontinuously in a single frame.
pub(crate) fn pronate_forearm(q_farm: Quat, q_hand: Quat, share: f32) -> Quat {
    if share <= 1e-4 {
        return q_farm;
    }
    let axis = (q_farm * Vec3::NEG_Y).normalize_or(Vec3::NEG_Y);
    let z_cur_raw = (q_farm * Vec3::Z).reject_from_normalized(axis);
    let z_des_raw = (q_hand * Vec3::Z).reject_from_normalized(axis);
    let cur_len = z_cur_raw.length();
    let des_len = z_des_raw.length();
    if cur_len < 1e-3 || des_len < 1e-3 {
        return q_farm;
    }
    let z_cur = z_cur_raw / cur_len;
    let z_des = z_des_raw / des_len;
    let sin_t = z_cur.cross(z_des).dot(axis).clamp(-1.0, 1.0);
    // Smoothly fade near the axis pole (des_len -> 0); `1.25 * sin_t` gives up to ~72 deg of
    // anatomical pronation with bounded derivative (<= 1.25) and zero discontinuity at +/-180 deg.
    let pole_fade = crate::get_up::smootherstep((des_len - 0.20) / 0.40);
    let twist = 1.25 * sin_t * pole_fade;
    (Quat::from_axis_angle(axis, twist * share.clamp(0.0, 1.0)) * q_farm).normalize()
}

/// Natural horizontal finger direction on the ground for a planting hand (`side`: 0 = left, 1 = right).
/// During cartwheels, fingers point away from the forward-bending elbow (`-chest_fwd`) while the
/// palm stays flat on the floor (anatomical dorsal wrist extension). During speed vaults, fingers
/// point forward along `+chest_fwd` / `fallback_dir`.
pub(crate) fn ground_hand_fingers(
    side: usize,
    _q_farm: Quat,
    q_torso: Quat,
    fallback_dir: Vec3,
    cartwheel_fingers: Option<Vec3>,
) -> Vec3 {
    let dir = if let Some(cw_back) = cartwheel_fingers {
        let fb = Vec3::new(cw_back.x, 0.0, cw_back.z).normalize_or(Vec3::X);
        // Back of chest (`+Z` in torso local space) points opposite to `+chest_fwd` (the elbow bend direction).
        let cb = q_torso * Vec3::Z;
        let back_h = Vec3::new(cb.x, 0.0, cb.z);
        let len = back_h.length();
        // When torso hasn't turned sideways yet (e.g. bend cartwheel before 2nd hand plants),
        // `back_h` is roughly orthogonal to `fb`; favor `fb` so planted palms don't twist once torso turns.
        let align = if len > 1e-4 { (back_h / len).dot(fb).clamp(0.0, 1.0) } else { 0.0 };
        let w_back = crate::get_up::smootherstep((len - 0.15) / 0.45) * align;
        if len > 1e-4 {
            let bh = back_h / len;
            let blended = bh * w_back + fb * (1.0 - w_back);
            blended.try_normalize().unwrap_or(fb)
        } else {
            fb
        }
    } else {
        let fb = Vec3::new(fallback_dir.x, 0.0, fallback_dir.z).normalize_or(Vec3::NEG_Z);
        let cf = q_torso * Vec3::NEG_Z;
        let chest_h = Vec3::new(cf.x, 0.0, cf.z);
        let len = chest_h.length();
        let w_chest = crate::get_up::smootherstep((len - 0.15) / 0.45);
        if len > 1e-4 {
            let ch = chest_h / len;
            let blended = ch * w_chest + fb * (1.0 - w_chest);
            blended.try_normalize().unwrap_or(ch)
        } else {
            fb
        }
    };
    // Subtle natural outward finger splay (~14 deg toward each hand's pinky side)
    let splay = if side == 0 { 0.24_f32 } else { -0.24_f32 };
    (Quat::from_rotation_y(splay) * dir).normalize()
}

fn simulated_bone_rotations(world: &ParkourWorld) -> [Quat; RigBone::COUNT] {
    let telem = world.compute_telemetry();

    let q_pelvis = phys_quat(world, BodyPart::Pelvis);
    let p_torso = phys_quat(world, BodyPart::Torso);
    let p_head = phys_quat(world, BodyPart::Head);
    let p_luarm = phys_quat(world, BodyPart::LeftUpperArm);
    let p_lfarm = phys_quat(world, BodyPart::LeftForearm);
    let p_ruarm = phys_quat(world, BodyPart::RightUpperArm);
    let p_rfarm = phys_quat(world, BodyPart::RightForearm);
    let p_lthigh = phys_quat(world, BodyPart::LeftThigh);
    let p_lshin = phys_quat(world, BodyPart::LeftShin);
    let p_rthigh = phys_quat(world, BodyPart::RightThigh);
    let p_rshin = phys_quat(world, BodyPart::RightShin);

    // Subconscious posture authority (`crate::posture`): during familiar motion each bone moves
    // from its simulated orientation toward its pose target relative to its (already blended)
    // parent, so the subconscious places the limbs instead of physics swinging them.
    let auth = world.posture_authority;
    let (
        q_torso,
        q_head,
        q_luarm,
        mut q_lfarm,
        q_ruarm,
        mut q_rfarm,
        mut q_lthigh,
        mut q_lshin,
        mut q_rthigh,
        mut q_rshin,
    ) =
        match world.prev_pose {
            Some(pose) => {
                let jq = |e: [f32; 3]| {
                    let r = crate::posture::joint_rotation(e);
                    Quat::from_xyzw(r[0], r[1], r[2], r[3])
                };
                let follow = |parent_phys: Quat, parent: Quat, child_phys: Quat, target: Quat, a: f32| {
                    let rel = (parent_phys.inverse() * child_phys).normalize();
                    (parent * rel.slerp(target, a.clamp(0.0, 1.0))).normalize()
                };
                let torso = follow(q_pelvis, q_pelvis, p_torso, jq(pose.spine), auth.torso);
                let head = follow(p_torso, torso, p_head, jq(pose.neck), auth.head);
                let luarm = follow(p_torso, torso, p_luarm, jq(pose.l_shoulder), auth.arms[0]);
                let lfarm =
                    follow(p_luarm, luarm, p_lfarm, Quat::from_rotation_x(pose.l_elbow_x), auth.arms[0]);
                let ruarm = follow(p_torso, torso, p_ruarm, jq(pose.r_shoulder), auth.arms[1]);
                let rfarm =
                    follow(p_ruarm, ruarm, p_rfarm, Quat::from_rotation_x(pose.r_elbow_x), auth.arms[1]);
                let lthigh = follow(q_pelvis, q_pelvis, p_lthigh, jq(pose.l_hip), auth.legs[0]);
                let lshin =
                    follow(p_lthigh, lthigh, p_lshin, Quat::from_rotation_x(pose.l_knee_x), auth.legs[0]);
                let rthigh = follow(q_pelvis, q_pelvis, p_rthigh, jq(pose.r_hip), auth.legs[1]);
                let rshin =
                    follow(p_rthigh, rthigh, p_rshin, Quat::from_rotation_x(pose.r_knee_x), auth.legs[1]);
                (torso, head, luarm, lfarm, ruarm, rfarm, lthigh, lshin, rthigh, rshin)
            }
            None => (
                p_torso, p_head, p_luarm, p_lfarm, p_ruarm, p_rfarm, p_lthigh, p_lshin, p_rthigh, p_rshin,
            ),
        };

    // Visual foot planting (issue #1): bend the rendered legs so planted feet stay put on the
    // floor while running, from the plan the simulation step computed. Rotate each leg bone by
    // the swing between its physics direction and its solved direction.
    let leg_solves = world.visual.foot_lock.solves;
    let arc = |from: [f32; 3], to: [f32; 3]| {
        let (a, b) = (Vec3::from_array(from), Vec3::from_array(to));
        match (a.try_normalize(), b.try_normalize()) {
            (Some(a), Some(b)) => Quat::from_rotation_arc(a, b),
            _ => Quat::IDENTITY,
        }
    };
    let sub3 = |a: [f32; 3], b: [f32; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    for (k, solve) in leg_solves.iter().enumerate() {
        let Some(sv) = solve else { continue };
        if sv.weight <= 0.0 && world.visual.foot_lock.pelvis_drop <= 0.0 {
            continue;
        }
        // Bone directions as rendered so far: the simulated directions carried through the
        // posture blend above.
        let (pt, ps, rt, rs) = if k == 0 {
            (p_lthigh, p_lshin, q_lthigh, q_lshin)
        } else {
            (p_rthigh, p_rshin, q_rthigh, q_rshin)
        };
        let carry = |phys: Quat, rendered: Quat, d: [f32; 3]| {
            (rendered * (phys.inverse() * Vec3::from_array(d))).to_array()
        };
        let thigh_dir = carry(pt, rt, sub3(sv.phys_knee, sv.phys_hip));
        let shin_dir = carry(ps, rs, sub3(sv.phys_ankle, sv.phys_knee));
        let thigh_fix = arc(thigh_dir, sub3(sv.knee, sv.hip));
        let shin_fix = arc(shin_dir, sub3(sv.ankle, sv.knee));
        // After a collision the stride comes back from whatever pose the legs are in.
        let on = if world.collisions.since_hit < 3.0 { (3.0 * sv.weight).min(1.0) } else { 1.0 };
        let (thigh_fix, shin_fix) =
            (Quat::IDENTITY.slerp(thigh_fix, on), Quat::IDENTITY.slerp(shin_fix, on));
        if k == 0 {
            q_lthigh = (thigh_fix * q_lthigh).normalize();
            q_lshin = (shin_fix * q_lshin).normalize();
        } else {
            q_rthigh = (thigh_fix * q_rthigh).normalize();
            q_rshin = (shin_fix * q_rshin).normalize();
        }
    }

    // While running the visible pelvis takes part of the lumbar bend (forward pitch only), so the
    // hips and thighs lean with the trunk instead of staying upright under it. The torso and legs
    // keep their world orientation; only the bend between them moves down into the pelvis.
    let run_w = leg_solves.iter().flatten().map(|s| s.weight).fold(0.0f32, f32::max);
    let q_pelvis = if run_w > 0.0 {
        let rel = (q_pelvis.inverse() * q_torso).normalize();
        let pitch = Quat::from_xyzw(rel.x, 0.0, 0.0, rel.w).normalize();
        (q_pelvis * Quat::IDENTITY.slerp(pitch, PELVIS_LEAN_SHARE * run_w)).normalize()
    } else {
        q_pelvis
    };
    // Leaning into a turn, the hips lean with the rest of the body (the inner hip drops), as
    // the foot planner assumed when it placed the legs.
    let hips_share = crate::gait_profile::turn_lean_shares(
        world.visual.foot_lock.speed,
        world.visual.foot_lock.leg_len,
    )
    .0;
    let q_pelvis = (bank_rotation(world, run_w * hips_share) * q_pelvis).normalize();

    let rb = world.run_blend.clamp(0.0, 1.0);
    let walk_f = rb.sqrt();
    let sprint_f = ((rb - 0.40) / 0.60).clamp(0.0, 1.0);
    let crouch = world.landing_crouch.clamp(0.0, 1.0);
    let breath = (world.sim_time * 1.9).sin() * (1.0 - rb) * (1.0 - crouch);
    let gp = world.gait_phase;

    // -------------------------------------------------------------------------
    // 1. SPINE -> CHEST -> NECK -> HEAD S-Curve & Overlapping Follow-Through
    // -------------------------------------------------------------------------
    // Split Pelvis->Torso bend/twist smoothly: 45% Spine, 55% Chest + living breath & stride counter-wave!
    let torso_rel = (q_pelvis.inverse() * q_torso).normalize();
    let q_spine_phys = (q_pelvis * Quat::IDENTITY.slerp(torso_rel, 0.45)).normalize();
    let (roll_tuck_w, roll_straight_w) =
        if world.safety_roll.is_active() && telem.fall_phase == FallPhase::None {
            let u = world.safety_roll.progress();
            let entry = crate::get_up::smootherstep(u / 0.12);
            let tuck_exit = 1.0 - crate::get_up::smootherstep((u - 0.68) / 0.24);
            let yaw_exit = 1.0 - crate::get_up::smootherstep((u - 0.88) / 0.12);
            (entry * tuck_exit, entry * yaw_exit)
        } else {
            (0.0, 0.0)
        };
    let chest_extra = Quat::from_euler(
        EulerRot::XYZ,
        0.025 * breath - 0.04 * sprint_f - 0.28 * roll_tuck_w,
        (-gp.sin() * (0.06 * walk_f + 0.07 * sprint_f)) * (1.0 - roll_straight_w),
        (gp.sin() * 0.03 * walk_f) * (1.0 - roll_straight_w),
    );
    let q_chest_phys = (q_torso * chest_extra).normalize();

    // Split Torso->Head smoothly: 40% cervical Neck curvature, 60% Head!
    // During cartwheel handstand and snap-down, orient neck & head smoothly toward the ground
    // (world -Y) within anatomical limits so the athlete spots the floor between the hands at
    // mid-cartwheel and keeps watching the ground as the torso bends into snap-down; during a
    // safety roll, tuck chin deeply onto the chest.
    let cart_look_w = if (world.cartwheel.active || world.cartwheel.snapdown_timer > 0.0)
        && telem.fall_phase == FallPhase::None
    {
        if world.cartwheel.keys.0.abs() > 0.1 {
            crate::get_up::smootherstep((0.35 - telem.torso_up_dot) / 0.35)
        } else {
            crate::get_up::smootherstep((0.75 - telem.torso_up_dot) / 0.50)
        }
    } else {
        0.0
    };
    let head_rel = (q_torso.inverse() * q_head).normalize();
    let base_neck = (q_chest_phys
        * Quat::IDENTITY.slerp(head_rel, 0.40)
        * Quat::from_rotation_x(-0.34 * roll_tuck_w))
    .normalize();
    let base_head = (q_head * Quat::from_rotation_x(-0.62 * roll_tuck_w)).normalize();
    let (q_neck_phys, q_head_phys) = if cart_look_w > 0.001 {
        let down_local = (q_chest_phys.inverse() * Vec3::NEG_Y).normalize_or(Vec3::NEG_Z);
        let fwd = (-down_local.z).max(0.28);
        let want_pitch = down_local.y.atan2(fwd).clamp(-0.68, 0.98);
        let want_yaw = (-down_local.x).atan2(fwd).clamp(-0.92, 0.92);
        let target_neck = (q_chest_phys
            * Quat::from_euler(EulerRot::YXZ, want_yaw * 0.40, want_pitch * 0.40, 0.0))
        .normalize();
        let target_head =
            (q_chest_phys * Quat::from_euler(EulerRot::YXZ, want_yaw, want_pitch, 0.0)).normalize();
        (
            base_neck.slerp(target_neck, cart_look_w).normalize(),
            base_head.slerp(target_head, cart_look_w).normalize(),
        )
    } else {
        (base_neck, base_head)
    };

    // -------------------------------------------------------------------------
    // 2. CLAVICLES (Dynamic shoulder elevation on jumps/overhead + protraction on wraps/sprints!)
    // -------------------------------------------------------------------------
    let l_arm_rel = (q_torso.inverse() * q_luarm).normalize();
    let r_arm_rel = (q_torso.inverse() * q_ruarm).normalize();
    let (l_ax, _, l_az) = l_arm_rel.to_euler(EulerRot::XYZ);
    let (r_ax, _, r_az) = r_arm_rel.to_euler(EulerRot::XYZ);

    // Raise clavicle smoothly as arm lifts overhead (l_ax > 0.6) & roll forward during arm swing/wrap
    let l_elev = ((l_ax - 0.55).max(0.0) * 0.14 + (-l_az - 0.4).max(0.0) * 0.10).clamp(-0.08, 0.24);
    let r_elev = ((r_ax - 0.55).max(0.0) * 0.14 + (r_az - 0.4).max(0.0) * 0.10).clamp(-0.08, 0.24);
    let l_protract = (l_ax * 0.10).clamp(-0.14, 0.18);
    let r_protract = (r_ax * 0.10).clamp(-0.14, 0.18);

    let q_lclav_phys =
        (q_chest_phys * Quat::from_euler(EulerRot::XYZ, 0.0, -l_protract, -l_elev)).normalize();
    let q_rclav_phys =
        (q_chest_phys * Quat::from_euler(EulerRot::XYZ, 0.0, r_protract, r_elev)).normalize();

    // Keep unplanted cartwheel arms reaching straight toward the floor before touchdown
    // (dampening high-speed inertial whip lag without restricting natural bend once planted).
    if world.cartwheel.active && telem.fall_phase == FallPhase::None && !telem.wall_contact {
        let inv_reach = crate::get_up::smootherstep((0.55 - telem.torso_up_dot) / 0.55);
        for (side, pos, uarm, farm) in [
            (0usize, telem.left_hand_pos, q_luarm, &mut q_lfarm),
            (1usize, telem.right_hand_pos, q_ruarm, &mut q_rfarm),
        ] {
            let planted = world.visual.ground_hands[side].is_some_and(|h| h.planted);
            if !world.visual.ground_hand_released[side] && !planted {
                let gy = world.sample_surface_y(pos[0], pos[1] + 0.35, pos[2], 2.0);
                let hy = pos[1] - gy;
                let air_w = crate::get_up::smootherstep((hy - 0.14) / 0.14);
                let straight_w = inv_reach * air_w * 0.85;
                if straight_w > 0.01 {
                    *farm = farm.slerp(uarm, straight_w).normalize();
                }
            }
        }
    }

    // -------------------------------------------------------------------------
    // 3. WRISTS & HANDS (Flat palm contact on floor/crates/walls + sprint trailing follow-through!)
    // -------------------------------------------------------------------------
    let hand_plant_pose = telem.hands_grounded && !telem.wall_contact;
    let (l_wrist_x, r_wrist_x) = if telem.fall_phase == FallPhase::Limp {
        // Loose wrists while lying on the floor
        (0.12, 0.12)
    } else if telem.fall_phase == FallPhase::Recovering {
        // Hands spread and cocked, like anyone wheeling their arms
        (-0.35, -0.35)
    } else if telem.fall_phase == FallPhase::Bracing {
        // Palms out toward the ground
        (-0.95, -0.95)
    } else if hand_plant_pose {
        (0.0, 0.0)
    } else if telem.wall_contact && telem.feet_grounded {
        // Brace palms flat against brick wall (~54 deg extension) when standing/bracing
        (-0.92, -0.92)
    } else if !telem.feet_grounded {
        // Sleek aerodynamic athletic hands in mid-air tricks
        (0.18, 0.18)
    } else {
        // Natural trailing wrist overlap synced to opposite-arm sprint pump
        let lw = (gp + std::f32::consts::PI).cos() * (0.14 * walk_f + 0.10 * sprint_f);
        let rw = gp.cos() * (0.14 * walk_f + 0.10 * sprint_f);
        (lw + 0.06, rw + 0.06)
    };
    let mut q_lhand_phys = (q_lfarm * Quat::from_rotation_x(l_wrist_x)).normalize();
    let mut q_rhand_phys = (q_rfarm * Quat::from_rotation_x(r_wrist_x)).normalize();

    let planting_ground = telem.fall_phase == FallPhase::None
        && !telem.wall_contact
        && (hand_plant_pose
            || world.cartwheel.active
            || world.visual.ground_hands.iter().any(Option::is_some)
            || world.cartwheel.snapdown_timer > 0.0
            || telem.in_speed_vault);
    if planting_ground {
        let fallback = Vec3::from_array(world.cartwheel.travel_dir);
        let cw_fingers = (!telem.in_speed_vault).then(|| {
            Vec3::new(
                world.cartwheel.chest_yaw.sin(),
                0.0,
                world.cartwheel.chest_yaw.cos(),
            )
        });
        let snap_fade = if world.cartwheel.snapdown_timer > 0.0 {
            crate::get_up::smootherstep((0.30 - telem.torso_up_dot) / 0.55)
        } else {
            1.0
        };
        for (side, pos, farm, hand, wrist_x) in [
            (0usize, telem.left_hand_pos, &mut q_lfarm, &mut q_lhand_phys, l_wrist_x),
            (1usize, telem.right_hand_pos, &mut q_rfarm, &mut q_rhand_phys, r_wrist_x),
        ] {
            let gy = world.sample_surface_y(pos[0], pos[1] + 0.35, pos[2], 2.0);
            let hy = pos[1] - gy;
            let release_fade = if let Some(h) = world.visual.ground_hands[side] {
                if h.lifting {
                    crate::get_up::smootherstep(h.weight)
                } else {
                    1.0
                }
            } else if world.visual.ground_hand_released[side] {
                0.0
            } else {
                1.0
            };
            let plant_w = crate::get_up::smootherstep((0.92 - hy) / 0.72) * snap_fade * release_fade;
            if plant_w > 0.01 {
                let fingers = ground_hand_fingers(side, *farm, q_torso, fallback, cw_fingers);
                let flat_hand = palm_orientation(side, Vec3::NEG_Y, fingers);
                *farm = pronate_forearm(*farm, flat_hand, plant_w * 0.85);
                let base_hand = (*farm * Quat::from_rotation_x(wrist_x)).normalize();
                *hand = base_hand.slerp(flat_hand, plant_w).normalize();
            }
        }
    }

    // -------------------------------------------------------------------------
    // 4. ANKLES, FEET & TOES (3-Phase Heel-Strike/Toe-Off Gait + Pointed Mid-Air Trick Feet!)
    // -------------------------------------------------------------------------
    let foot_articulation = |phase: f32, shin_q: Quat, sole_y: f32| -> (Quat, Quat) {
        // Soles turn flat to the ground they reach for or land on, as far as ankles go.
        // Guard against atan2 pole flips whenever the shin is horizontal or inverted!
        let shin_up_y = (shin_q * Vec3::Y).y;
        let flat = || {
            let ankle = (shin_q * Vec3::Z).y.atan2(shin_up_y.max(0.05)).clamp(-0.75, 0.60);
            (shin_q * Quat::from_rotation_x(ankle)).normalize()
        };
        let shin_upright_w = crate::get_up::smootherstep((shin_up_y - 0.05) / 0.75);
        let landing = world.sole_flatness(sole_y - telem.ground_y) * shin_upright_w;
        let settle = |(fq, tq): (Quat, Quat)| {
            if landing <= 0.0 {
                return (fq, tq);
            }
            let sole = flat();
            (fq.slerp(sole, landing).normalize(), tq.slerp(sole, landing).normalize())
        };
        if telem.fall_phase == FallPhase::Limp {
            // Loose ankles while lying on the floor
            let fq = (shin_q * Quat::from_rotation_x(-0.42)).normalize();
            return (fq, fq);
        }
        if matches!(telem.fall_phase, FallPhase::Recovering | FallPhase::Bracing) {
            let fq = flat();
            return (fq, fq);
        }

        // Smooth per-foot airborne vs grounded blend: each foot transitions seamlessly between
        // grounded 4-phase gait and sleek pointed mid-air trick toes based on its own floor
        // clearance and body orientation, with zero single-frame snaps on takeoff or landing!
        let air_clear = crate::get_up::smootherstep((sole_y - telem.ground_y - 0.04) / 0.30);
        let trick_w = crate::get_up::smootherstep((telem.angular_speed - 1.8) / 1.4)
            .max(crate::get_up::smootherstep((0.78 - telem.torso_up_dot) / 0.30));
        let air_ankle = (-0.26 - 0.32 * trick_w) * air_clear;
        let air_toe = (-0.08 - 0.16 * trick_w) * air_clear;

        // Grounded: true 4-phase human gait (Swing recovery -> Heel-strike -> Flat mid-stance -> Toe-off!)
        let s = phase.sin(); // +1 = front foot strike, -1 = trailing toe-off
        let c = phase.cos(); // +1 = forward swing recovery (heel high), -1 = mid-stance weight bearing
        let gait_ankle = if c > 0.25 {
            // Forward swing recovery: relaxed athletic ankle clearing floor cleanly
            -0.14 * walk_f * c
        } else if s >= 0.0 {
            // Approaching heel/midfoot strike: crisp dorsiflexion (+0.20 rad)
            s * (0.20 * walk_f + 0.08 * sprint_f)
        } else {
            // Stance push-off into explosive toe-off plantarflexion (-0.44 rad)
            s * (0.34 * walk_f + 0.16 * sprint_f)
        };
        // Toe peels cleanly against concrete during trailing push-off (counter-bends upward +0.46 rad!)
        let gait_toe = (-s).max(0.0) * (0.30 * walk_f + 0.18 * sprint_f);

        // Landing shock absorption, counter-movement & grounded tuck: dorsiflex ankles so sneakers stay flat!
        let crouch_eff = crouch.max(world.ground_tuck.clamp(0.0, 1.0));
        let crouch_dorsi = 0.34 * crouch_eff;
        let upright_g = crate::get_up::smootherstep((telem.torso_up_dot - 0.45) / 0.35);
        let grounded_ankle = ((gait_ankle * (1.0 - crouch_eff) + crouch_dorsi) * upright_g).clamp(-0.55, 0.46);
        let grounded_toe = (gait_toe * (1.0 - crouch_eff) * upright_g).clamp(-0.20, 0.52);

        let ankle_x = grounded_ankle * (1.0 - air_clear) + air_ankle * air_clear;
        let toe_x = grounded_toe * (1.0 - air_clear) + air_toe * air_clear;

        let fq = (shin_q * Quat::from_rotation_x(ankle_x)).normalize();
        let tq = (fq * Quat::from_rotation_x(toe_x)).normalize();
        settle((fq, tq))
    };

    let (mut q_lfoot_phys, mut q_ltoe_phys) = foot_articulation(gp, q_lshin, telem.left_foot_pos[1]);
    let (mut q_rfoot_phys, mut q_rtoe_phys) = foot_articulation(gp + std::f32::consts::PI, q_rshin, telem.right_foot_pos[1]);
    if world.visual.trick_wrist_pitch[0].abs() > 1e-5
        && !world.visual.ground_hands[0].is_some_and(|h| h.planted)
    {
        q_lhand_phys =
            (q_lhand_phys * Quat::from_rotation_x(world.visual.trick_wrist_pitch[0])).normalize();
    }
    if world.visual.trick_wrist_pitch[1].abs() > 1e-5
        && !world.visual.ground_hands[1].is_some_and(|h| h.planted)
    {
        q_rhand_phys =
            (q_rhand_phys * Quat::from_rotation_x(world.visual.trick_wrist_pitch[1])).normalize();
    }
    for (k, solve) in leg_solves.iter().enumerate() {
        let Some(sv) = solve else { continue };
        if !sv.planted {
            continue;
        }
        let (fq, tq) = if k == 0 {
            (&mut q_lfoot_phys, &mut q_ltoe_phys)
        } else {
            (&mut q_rfoot_phys, &mut q_rtoe_phys)
        };
        let flat_foot = Quat::from_rotation_y((-sv.foot_fwd[0]).atan2(-sv.foot_fwd[2]));
        // Heel lifts about the ball of the foot late in stance; the toes stay flat on the floor.
        let rolled = (flat_foot * Quat::from_rotation_x(-sv.heel_lift)).normalize();
        *fq = fq.slerp(rolled, sv.weight).normalize();
        *tq = tq.slerp(flat_foot, sv.weight).normalize();
    }
    for (k, (fq, tq)) in [
        (&mut q_lfoot_phys, &mut q_ltoe_phys),
        (&mut q_rfoot_phys, &mut q_rtoe_phys),
    ]
    .into_iter()
    .enumerate()
    {
        let off = world.visual.trick_ankle_pitch[k];
        let planted = leg_solves[k].is_some_and(|sv| sv.planted);
        if off.abs() > 1e-5 && !planted {
            *fq = (*fq * Quat::from_rotation_x(off)).normalize();
            *tq = (*tq * Quat::from_rotation_x(off)).normalize();
        }
    }

    // Assemble world-space physics orientation per bone
    let bones = [
        q_pelvis,
        q_spine_phys,
        q_chest_phys,
        q_neck_phys,
        q_head_phys,
        q_lclav_phys,
        q_luarm,
        q_lfarm,
        q_lhand_phys,
        q_rclav_phys,
        q_ruarm,
        q_rfarm,
        q_rhand_phys,
        q_lthigh,
        q_lshin,
        q_lfoot_phys,
        q_ltoe_phys,
        q_rthigh,
        q_rshin,
        q_rfoot_phys,
        q_rtoe_phys,
    ];
    apply_gait_profile(world, bones)
}

/// While running, the visible trunk, head, arms and swinging feet take the gait profile's
/// side-view angles at the visible legs' phase (`crate::gait_profile`). Sideways lean and twist
/// stay as simulated; only the angle in the side view of the direction of travel changes.
/// World rotation that leans the visible body into the current turn about its facing
/// direction, scaled by `share`.
fn bank_rotation(world: &ParkourWorld, share: f32) -> Quat {
    let f = Vec3::new(-world.facing_yaw.sin(), 0.0, -world.facing_yaw.cos());
    Quat::from_axis_angle(f, -world.visual.visible_bank * share)
}

/// Lean (deg) of the lowest, middle and top thirds of the line from the point between the hip
/// joints along the spine joints to the neck, measured by `lean`.
pub fn spine_thirds(j: &[Vec3; RigBone::COUNT], lean: impl Fn(Vec3) -> f32) -> [f32; 3] {
    let pts = [0.5 * (j[13] + j[17]), j[1], j[2], j[3]];
    let seg: [f32; 3] = std::array::from_fn(|i| (pts[i + 1] - pts[i]).length());
    let total: f32 = seg.iter().sum();
    let at = |t: f32| {
        let mut x = t * total;
        for i in 0..3 {
            if x <= seg[i] || i == 2 {
                return pts[i].lerp(pts[i + 1], (x / seg[i].max(1e-6)).clamp(0.0, 1.0));
            }
            x -= seg[i];
        }
        pts[3]
    };
    let q = [at(0.0), at(1.0 / 3.0), at(2.0 / 3.0), at(1.0)];
    std::array::from_fn(|k| lean(q[k + 1] - q[k]))
}

fn apply_gait_profile(world: &ParkourWorld, bones: [Quat; RigBone::COUNT]) -> [Quat; RigBone::COUNT] {
    use crate::gait_profile::{pose, Channel};
    let fl = &world.visual.foot_lock;
    let w = fl.solves.iter().flatten().map(|s| s.weight).fold(1.0f32, f32::min);
    let w = if fl.solves.iter().all(|s| s.is_some()) { w } else { 0.0 };
    if w <= 0.0 {
        return bones;
    }
    let f = Vec3::new(-world.facing_yaw.sin(), 0.0, -world.facing_yaw.cos());
    let up = Vec3::Y;
    let right = Vec3::new(-f.z, 0.0, f.x);
    let lean = |d: Vec3| d.dot(f).atan2(d.y).to_degrees();
    let turn_of = |d: Vec3| d.dot(f).atan2(d.dot(right)).to_degrees();
    let wrap = |a: f32| (a + 180.0).rem_euclid(360.0) - 180.0;
    let pl = pose(fl.speed, fl.leg_len, fl.cycle_phase);
    let pr = pose(fl.speed, fl.leg_len, fl.cycle_phase + 0.5);
    let mut rot = bones;
    let joints = |rot: &[Quat; RigBone::COUNT]| crate::get_up::BonePose { pelvis: Vec3::ZERO, rot: *rot }.joints();
    // Turn bone `b` so the line from its joint to `child`'s points along `dir` (scaled to the
    // line's length); `follow` bones turn with it.
    let aim = |rot: &mut [Quat; RigBone::COUNT], b: usize, child: usize, dir: Vec3, follow: &[usize]| {
        let j = joints(rot);
        if let (Some(d0), Some(d1)) = ((j[child] - j[b]).try_normalize(), dir.try_normalize()) {
            let q = Quat::from_rotation_arc(d0, d1);
            rot[b] = (q * rot[b]).normalize();
            for &c in follow {
                rot[c] = (q * rot[c]).normalize();
            }
        }
    };
    // Leaning into a turn, the legs lean as far as balances the turn (the planner places the
    // feet out from under the hips) and the hips and back a share of that, as runners' do
    // (`turn_lean_shares`); the back's lean replaces the simulation's own sideways bend, and the
    // head leans a little less than the back (it stays nearer level).
    let (hips_share, back_share) = crate::gait_profile::turn_lean_shares(fl.speed, fl.leg_len);
    // The back's share is its lean seen along the path. In a curve the body faces a little into
    // the turn, which already shows some of its forward lean as a lean into the turn; the lean
    // about the body's own facing is what is left.
    let back_fwd = (pl.get(Channel::SpineLow) + pl.get(Channel::SpineMid) + pl.get(Channel::SpineUp)) / 3.0;
    let along_path = (world.visual.visible_bank * back_share).tan();
    let lead = world.visual.travel_lead;
    let bank = ((along_path - back_fwd.to_radians().tan() * lead.sin()) / lead.cos()).atan().to_degrees();
    // The lowest third of the back is the pelvis, which leans as the hips do; the two thirds
    // above lean further, so the back as a whole leans its share.
    let low_bank = world.visual.visible_bank.to_degrees() * hips_share;
    let high_bank = 0.5 * (3.0 * bank - low_bank);
    let bank_w = (world.visual.visible_bank.to_degrees().abs() / 3.0).clamp(0.0, 1.0);
    let bank_q = Quat::from_axis_angle(f, -bank.to_radians());
    // Side-view angle `a` (deg from vertical, + = forward), keeping the line's sideways part
    // (or, in a turn, leaning it `-side` degrees into the turn).
    let set_leaning = |rot: &mut [Quat; RigBone::COUNT], b: usize, child: usize, a: f32, side: f32, follow: &[usize]| {
        let bank_w = if side.is_nan() { 0.0 } else { bank_w };
        let j = joints(rot);
        let d = j[child] - j[b];
        let (x, y, z) = (d.dot(f), d.y, d.dot(right));
        let m = (x * x + y * y).sqrt();
        let (sa, ca) = a.to_radians().sin_cos();
        let kept = (f * (m * sa) + up * (m * ca) + right * z).normalize_or_zero();
        let banked = (f * a.to_radians().tan() + up + right * side.to_radians().tan()).normalize_or_zero();
        aim(rot, b, child, kept.lerp(banked, bank_w) * d.length(), follow);
    };
    // Turn bones about the vertical through their own joints.
    let spin = |rot: &mut [Quat; RigBone::COUNT], bs: &[usize], deg: f32| {
        let q = Quat::from_rotation_y(deg.to_radians());
        for &b in bs {
            rot[b] = (q * rot[b]).normalize();
        }
    };
    let hipmid = |j: &[Vec3; RigBone::COUNT]| 0.5 * (j[13] + j[17]);
    // Hips and shoulders turn about the vertical as the profile has them (+ = right side forward).
    // A turn of the hip line is applied to the pelvis bone (the thighs are placed in the world
    // by the foot planner and stay put).
    {
        let j = joints(&rot);
        let err = pl.get(Channel::PelvisTurn) - turn_of(j[17] - j[13]);
        spin(&mut rot, &[0], err);
    }
    // The back rounds as the recording's does: the lowest, middle and top thirds of the line
    // from the hips along the spine joints to the neck each take the profile's lean (in the
    // world, not relative to the skeleton's standing pose), through the pelvis, spine and chest
    // bones. The head takes the profile's neck-to-head lean.
    let target = [pl.get(Channel::SpineLow), pl.get(Channel::SpineMid), pl.get(Channel::SpineUp)];
    // In a turn the upper two thirds take what keeps the line from the hips to the neck at the
    // back's lean (the pelvis's own lean also carries the hips out a little).
    let side_of = |d: Vec3| d.dot(right).atan2(d.y).to_degrees();
    let mut high_side = -high_bank;
    for _ in 0..5 {
        let j = joints(&rot);
        let got = spine_thirds(&j, lean);
        let e: [f32; 3] = std::array::from_fn(|k| target[k] - got[k]);
        set_leaning(&mut rot, 0, 1, lean(j[1] - j[0]) + e[0], -low_bank, &[]);
        set_leaning(&mut rot, 1, 2, lean(j[2] - j[1]) + e[1], high_side, &[]);
        set_leaning(&mut rot, 2, 3, lean(j[3] - j[2]) + e[2], high_side, &[5, 9]);
        let j = joints(&rot);
        high_side += 1.5 * (-bank - side_of(j[3] - hipmid(&j)));
    }
    set_leaning(&mut rot, 3, 4, pl.get(Channel::Head), -0.6 * bank, &[4]);
    for _ in 0..2 {
        let j = joints(&rot);
        let err = pl.get(Channel::ChestTurn) - turn_of(j[10] - j[6]);
        spin(&mut rot, &[2, 5, 9], err);
    }
    // Arms point where the recording's do in the world: the upper arm's side-view angle is the
    // profile's angle from the recording's own upper trunk line, and both arm bones take their
    // angle out to the side.
    let trunk_down = pl.get(Channel::SpineUp) + 180.0;
    for (g, side, (sh, el, hand)) in [(pl, -1.0f32, (6usize, 7usize, 8usize)), (pr, 1.0, (10, 11, 12))] {
        let dir = |sag: f32, out: f32| {
            let (sa, ca) = sag.to_radians().sin_cos();
            let (so, co) = out.to_radians().sin_cos();
            f * (sa * co) + up * (ca * co) + right * (side * so)
        };
        let ua = wrap(g.get(Channel::UpperArm) + trunk_down);
        aim(&mut rot, sh, el, bank_q * dir(ua, g.get(Channel::ArmOut)), &[]);
        let fa = wrap(ua - g.get(Channel::Elbow));
        aim(&mut rot, el, hand, bank_q * dir(fa, g.get(Channel::ForearmOut)), &[hand]);
    }
    // A swinging foot takes the profile's pitch above flat (a planted one is already set by the
    // planner). This skeleton's ankle-to-toe line slopes down by `flat` with the foot flat.
    let flat = {
        let j = crate::get_up::BonePose { pelvis: Vec3::ZERO, rot: [Quat::IDENTITY; RigBone::COUNT] }.joints();
        let d = j[16] - j[15];
        -(d.y.atan2(-d.z)).to_degrees()
    };
    for (k, phase, (foot, toe)) in [(0usize, fl.cycle_phase, (15usize, 16usize)), (1, fl.cycle_phase + 0.5, (19, 20))] {
        let planted = fl.solves[k].map_or(false, |s| s.planted);
        if !planted {
            let lift = crate::gait_profile::foot_lift(fl.speed, fl.leg_len, phase);
            set_leaning(&mut rot, foot, toe, 90.0 + flat + lift, f32::NAN, &[toe]);
        }
    }
    // Hands that come up to meet an obstacle leave the arm swing.
    let arms = w * (1.0 - world.collisions.brace);
    std::array::from_fn(|i| {
        let w = if matches!(i, 6..=8 | 10..=12) { arms } else { w };
        bones[i].slerp(rot[i], w).normalize()
    })
}

/// Drives all 21 glTF armature bones every frame from the Rapier 3D articulated rigid bodies PLUS
/// biomechanical secondary articulation (Spine/Chest S-curve, Neck/Head curvature, Clavicle shrug
/// & protraction, 3-phase Foot/Toe gait roll, pointed airborne feet, and flat palm contact!).
/// Returns the rendered `BonePose` when the rig is ready so visual effects (such as painterly
/// drybrush limb smears) lock cleanly onto the exact rendered joints.
pub fn sync_character_visuals(
    world: &ParkourWorld,
    rig: &CharacterSkeletonRig,
    mut transform_q: Query<
        &mut Transform,
        (Without<MotionTrailOrb>, Without<VfxParticle>, Without<ContactShadow>),
    >,
) -> Option<crate::get_up::BonePose> {
    if rig.ready {
        let pose = world.rendered_bones();
        show_pose(&pose, rig, &mut transform_q);
        Some(pose)
    } else {
        None
    }
}

/// Puts the character's bones into `pose`: the simulation's current one in the game, a stored one
/// in the motion guard.
pub fn show_pose(
    pose: &crate::get_up::BonePose,
    rig: &CharacterSkeletonRig,
    transform_q: &mut Query<
        &mut Transform,
        (Without<MotionTrailOrb>, Without<VfxParticle>, Without<ContactShadow>),
    >,
) {
    let phys_rots = pose.rot;

    let mut target_world_rot = [Quat::IDENTITY; RigBone::COUNT];
    for bone in RigBone::ALL {
        let idx = bone as usize;
        let apose = apose_rest_offset(bone);
        target_world_rot[idx] = (phys_rots[idx] * apose * rig.bind_world_rot[idx]).normalize();
    }

    let bind_offset = rig.pelvis_bind_y - 0.92;
    let desired_pelvis_world_pos = pose.pelvis + pose.rot[0] * Vec3::new(0.0, bind_offset, 0.0);

    for bone in RigBone::ALL {
        let idx = bone as usize;
        let Some(bone_entity) = rig.bones[idx] else {
            continue;
        };
        let Ok(mut tf) = transform_q.get_mut(bone_entity) else {
            continue;
        };

        if let Some(parent_bone) = bone.parent() {
            let parent_world = target_world_rot[parent_bone as usize];
            tf.rotation = (parent_world.inverse() * target_world_rot[idx]).normalize();
        } else {
            let parent_inv = rig.root_parent_world_rot.inverse();
            tf.rotation = (parent_inv * target_world_rot[idx]).normalize();
            tf.translation = parent_inv * (desired_pelvis_world_pos - rig.root_parent_world_pos);
        }
    }
}

#[inline]
fn snap_part_mat(snap: &BodyPoseSnapshot, part: BodyPart) -> (Vec3, Quat) {
    let p = snap.parts[part as usize];
    (
        Vec3::from_array(p.translation),
        Quat::from_xyzw(p.rotation[0], p.rotation[1], p.rotation[2], p.rotation[3]).normalize(),
    )
}

/// Computes an approximate world-space rigid transform `(R, T)` for any of the 21 `RigBone`s
/// from a `BodyPoseSnapshot`. Because the smear shader uses relative deltas `W_past * W_now^-1`,
/// any constant local offset between a glTF bone origin and its parent rigid body cancels out
/// identically!
fn snapshot_bone_world_mat(snap: &BodyPoseSnapshot, bone: RigBone) -> Mat4 {
    let leg_mat = |side: usize, is_shin: bool, part: BodyPart| -> Mat4 {
        let (mut pos, mut rot) = snap_part_mat(snap, part);
        let (hip, knee, ankle, w) = snap.leg_override[side];
        if w > 0.01 {
            let v_hip = Vec3::from_array(hip);
            let v_knee = Vec3::from_array(knee);
            let v_ankle = Vec3::from_array(ankle);
            let (seg_mid, seg_dir) = if is_shin {
                (v_knee.lerp(v_ankle, 0.5), (v_ankle - v_knee).normalize_or(Vec3::NEG_Y))
            } else {
                (v_hip.lerp(v_knee, 0.5), (v_knee - v_hip).normalize_or(Vec3::NEG_Y))
            };
            let phys_dir = (rot * Vec3::NEG_Y).normalize_or(Vec3::NEG_Y);
            let dq = Quat::from_rotation_arc(phys_dir, seg_dir);
            let target_rot = (dq * rot).normalize();
            pos = pos.lerp(seg_mid, w);
            rot = rot.slerp(target_rot, w).normalize();
        }
        Mat4::from_rotation_translation(rot, pos)
    };

    let blend_parts = |a: BodyPart, b: BodyPart, t: f32| -> Mat4 {
        let (pa, qa) = snap_part_mat(snap, a);
        let (pb, qb) = snap_part_mat(snap, b);
        Mat4::from_rotation_translation(qa.slerp(qb, t).normalize(), pa.lerp(pb, t))
    };

    match bone {
        RigBone::Pelvis => {
            let (p, q) = snap_part_mat(snap, BodyPart::Pelvis);
            Mat4::from_rotation_translation(q, p)
        }
        RigBone::Spine => blend_parts(BodyPart::Pelvis, BodyPart::Torso, 0.5),
        RigBone::Chest => {
            let (p, q) = snap_part_mat(snap, BodyPart::Torso);
            Mat4::from_rotation_translation(q, p)
        }
        RigBone::Neck => blend_parts(BodyPart::Torso, BodyPart::Head, 0.55),
        RigBone::Head => {
            let (p, q) = snap_part_mat(snap, BodyPart::Head);
            Mat4::from_rotation_translation(q, p)
        }
        RigBone::LeftClavicle => blend_parts(BodyPart::Torso, BodyPart::LeftUpperArm, 0.45),
        RigBone::LeftUpperArm => {
            let (p, q) = snap_part_mat(snap, BodyPart::LeftUpperArm);
            Mat4::from_rotation_translation(q, p)
        }
        RigBone::LeftForearm | RigBone::LeftHand => {
            let (p, q) = snap_part_mat(snap, BodyPart::LeftForearm);
            Mat4::from_rotation_translation(q, p)
        }
        RigBone::RightClavicle => blend_parts(BodyPart::Torso, BodyPart::RightUpperArm, 0.45),
        RigBone::RightUpperArm => {
            let (p, q) = snap_part_mat(snap, BodyPart::RightUpperArm);
            Mat4::from_rotation_translation(q, p)
        }
        RigBone::RightForearm | RigBone::RightHand => {
            let (p, q) = snap_part_mat(snap, BodyPart::RightForearm);
            Mat4::from_rotation_translation(q, p)
        }
        RigBone::LeftThigh => leg_mat(0, false, BodyPart::LeftThigh),
        RigBone::LeftShin | RigBone::LeftFoot | RigBone::LeftToe => {
            leg_mat(0, true, BodyPart::LeftShin)
        }
        RigBone::RightThigh => leg_mat(1, false, BodyPart::RightThigh),
        RigBone::RightShin | RigBone::RightFoot | RigBone::RightToe => {
            leg_mat(1, true, BodyPart::RightShin)
        }
    }
}

/// Computes per-bone curved quadratic Bezier motion deltas for BOTH the recorded past
/// (`delta_mid`, `delta_old`) and shorter velocity-predicted future (`delta_fut_mid`, `delta_fut`),
/// plus offset kinetic echo uniforms for the paired `CharacterSmearDouble` mesh.
/// Returns `(primary_uniform, double_uniform, double_active)`.
pub fn compute_character_smear_uniforms(
    skin_joint_to_bone: &[Option<RigBone>; 24],
    world: &ParkourWorld,
    detector: &TrickDetector,
    telem: &PhysicsTelemetry,
) -> Option<(CharacterSmearUniform, CharacterSmearUniform, bool)> {
    let history = &world.visual.smear_history;
    let now_snap = history.latest().copied()?;

    let expressive = detector.is_mid_trick() || !telem.feet_grounded;
    let in_roll = world.safety_roll.is_active();
    // Future direction is intentionally much shorter (~34-36% of past) so motion momentum reads
    // forward with a bold crown-shaped past wake and a taut, short leading stroke.
    let (age_mid, age_old, age_fut_mid, age_fut_far, min_dist, max_dist, global_strength, bristle_scale) =
        if now_snap.is_down {
            (0.020_f32, 0.044_f32, 0.0_f32, 0.0_f32, 0.35_f32, 0.25_f32, 0.0_f32, 1.0_f32)
        } else if in_roll {
            (0.024_f32, 0.052_f32, 0.009_f32, 0.019_f32, 0.075_f32, 0.26_f32, 0.88_f32, 1.0_f32)
        } else if expressive {
            // Disciplined base reach (0.33 m) with 1D limb-axis crown spires (0.06x..1.56x):
            // valleys hug the sleek anatomical limb (~2 cm) while 3-5 bold spires shoot ~51 cm!
            (0.028_f32, 0.064_f32, 0.010_f32, 0.022_f32, 0.062_f32, 0.33_f32, 1.0_f32, 1.0_f32)
        } else {
            // Plain grounded locomotion: keep solid clothes clean during walks/jogs and reserve
            // crisp kinetic wakes/echoes for fast-whipping distal shins, feet, and forearms.
            (0.022_f32, 0.048_f32, 0.008_f32, 0.018_f32, 0.18_f32, 0.24_f32, 0.80_f32, 1.0_f32)
        };

    // 3D Doubling ("multiples" / echo) timing & gating: activates ONLY on high-velocity
    // extremities & flying hair so stationary poses, planted limbs, and central torso stay clean
    // while fast whips, kicks, hands, and sneakers cast an unmistakable Arcane second silhouette!
    let (age_dmid, age_double, double_min_d, double_max_d, double_base_strength) =
        if now_snap.is_down {
            (0.028_f32, 0.052_f32, 0.35_f32, 0.22_f32, 0.0_f32)
        } else if in_roll {
            (0.028_f32, 0.050_f32, 0.18_f32, 0.24_f32, 0.80_f32)
        } else if expressive {
            (0.034_f32, 0.060_f32, 0.16_f32, 0.32_f32, 1.0_f32)
        } else {
            (0.028_f32, 0.048_f32, 0.26_f32, 0.26_f32, 0.78_f32)
        };

    // Sample a short lookback (~16 ms, ~2 Rapier 120 Hz steps) to infer clean instantaneous velocity
    let vel_snap = history.sample_at_age(0.016_f32).unwrap_or(now_snap);
    let actual_dt = (now_snap.sim_time - vel_snap.sim_time).max(0.0);
    let mid_snap = history.sample_at_age(age_mid).unwrap_or(now_snap);
    let old_snap = history.sample_at_age(age_old).unwrap_or(mid_snap);
    let dmid_snap = history.sample_at_age(age_dmid).unwrap_or(mid_snap);
    let double_snap = history.sample_at_age(age_double).unwrap_or(dmid_snap);

    let mut delta_mid = [Mat4::IDENTITY; 24];
    let mut delta_old = [Mat4::IDENTITY; 24];
    let mut delta_fut_mid = [Mat4::IDENTITY; 24];
    let mut delta_fut = [Mat4::IDENTITY; 24];
    let mut weights_flat = [0.0_f32; 24];

    let mut delta_dmid = [Mat4::IDENTITY; 24];
    let mut delta_double = [Mat4::IDENTITY; 24];
    let mut double_weights_flat = [0.0_f32; 24];
    let mut max_smear_disp = 0.0_f32;
    let mut max_double_disp = 0.0_f32;

    for skin_idx in 0..24 {
        let Some(bone) = skin_joint_to_bone[skin_idx] else {
            continue;
        };
        let w_now = snapshot_bone_world_mat(&now_snap, bone);
        let w_mid = snapshot_bone_world_mat(&mid_snap, bone);
        let w_old = snapshot_bone_world_mat(&old_snap, bone);
        let w_dmid = snapshot_bone_world_mat(&dmid_snap, bone);
        let w_double = snapshot_bone_world_mat(&double_snap, bone);
        let inv_now = w_now.inverse();
        delta_mid[skin_idx] = w_mid * inv_now;
        delta_old[skin_idx] = w_old * inv_now;
        delta_dmid[skin_idx] = w_dmid * inv_now;
        delta_double[skin_idx] = w_double * inv_now;

        let (_, rot_now_b, pos_now_b) = w_now.to_scale_rotation_translation();
        let (_, rot_old_b, pos_old_b) = w_old.to_scale_rotation_translation();
        let (_, _, pos_dbl_b) = w_double.to_scale_rotation_translation();
        let bone_smear_disp =
            pos_now_b.distance(pos_old_b) + rot_now_b.angle_between(rot_old_b) * 0.65;
        if bone_smear_disp > max_smear_disp {
            max_smear_disp = bone_smear_disp;
        }
        let bone_dbl_disp = pos_now_b.distance(pos_dbl_b);
        if bone_dbl_disp > max_double_disp {
            max_double_disp = bone_dbl_disp;
        }

        if actual_dt > 1e-4 && age_fut_far > 1e-4 {
            let w_vel = snapshot_bone_world_mat(&vel_snap, bone);
            let (_, rot_now, pos_now) = (Vec3::ONE, rot_now_b, pos_now_b);
            let (_, rot_vel, pos_vel) = w_vel.to_scale_rotation_translation();

            // Instantaneous linear velocity + shortest-arc angular velocity of this bone
            let lin_vel = (pos_now - pos_vel) / actual_dt;
            let mut q_step = (rot_now * rot_vel.inverse()).normalize();
            if q_step.w < 0.0 {
                q_step = -q_step;
            }
            let (axis, angle) = q_step.to_axis_angle();
            let ang_speed = (angle / actual_dt).min(24.0);
            let fut_disp = (lin_vel.length() + ang_speed * 0.65) * age_fut_far;
            if fut_disp > max_smear_disp {
                max_smear_disp = fut_disp;
            }
            let min_y = (telem.ground_y + 0.02).min(pos_now.y);

            let predict_mat = |tau: f32| -> Mat4 {
                let mut pos_f = pos_now + lin_vel * tau;
                pos_f.y = pos_f.y.max(min_y);
                let ang_f = (ang_speed * tau).min(0.45);
                let rot_f = if ang_f > 1e-4 {
                    (Quat::from_axis_angle(axis, ang_f) * rot_now).normalize()
                } else {
                    rot_now
                };
                Mat4::from_rotation_translation(rot_f, pos_f)
            };

            delta_fut_mid[skin_idx] = predict_mat(age_fut_mid) * inv_now;
            delta_fut[skin_idx] = predict_mat(age_fut_far) * inv_now;
        }

        let [l_hand_p, r_hand_p, l_foot_p, r_foot_p] = now_snap.planted;
        let grounded_run = !expressive && !in_roll;
        // Dramatic yet anatomically crisp full-body crown-smear hierarchy:
        // - During aerial tricks/jumps/rolls, full body (jacket, thighs, arms, shins, head) smears
        // - During plain grounded running, torso/jacket/upper sleeves/thighs stay 100% solid clothes
        //   so running strides never paint alternating smear colors across the jacket or cargo pants
        // - Planted hands & feet always remain rock-solid on the ground
        let hand_cap = if in_roll { 0.30 } else if grounded_run { 0.32 } else { 0.38 };
        let arm_cap = if in_roll { 0.52 } else if grounded_run { 0.62 } else { 0.80 };
        let foot_cap = if in_roll { 0.46 } else if grounded_run { 0.60 } else { 0.64 };
        let toe_cap = if in_roll { 0.18 } else if grounded_run { 0.22 } else { 0.24 };
        let shin_cap = if grounded_run { 0.85 } else { 0.92 };
        let w = match bone {
            RigBone::Pelvis => if grounded_run { 0.0 } else if in_roll { 0.28 } else { 0.40 },
            RigBone::Spine => if grounded_run { 0.0 } else if in_roll { 0.30 } else { 0.48 },
            RigBone::Chest => if grounded_run { 0.0 } else if in_roll { 0.34 } else { 0.56 },
            RigBone::Neck => if grounded_run { 0.0 } else { 0.34 },
            RigBone::Head => if grounded_run { 0.0 } else { 0.38 },
            RigBone::LeftClavicle => if grounded_run { 0.0 } else if in_roll { 0.38 } else { 0.56 },
            RigBone::LeftUpperArm => if l_hand_p || grounded_run { 0.0 } else { arm_cap * 0.82 },
            RigBone::LeftForearm => if l_hand_p { 0.0 } else { arm_cap },
            RigBone::LeftHand => if l_hand_p { 0.0 } else { hand_cap },
            RigBone::RightClavicle => if grounded_run { 0.0 } else if in_roll { 0.38 } else { 0.56 },
            RigBone::RightUpperArm => if r_hand_p || grounded_run { 0.0 } else { arm_cap * 0.82 },
            RigBone::RightForearm => if r_hand_p { 0.0 } else { arm_cap },
            RigBone::RightHand => if r_hand_p { 0.0 } else { hand_cap },
            RigBone::LeftThigh => if l_foot_p || grounded_run { 0.0 } else { 0.64 },
            RigBone::LeftShin => if l_foot_p { 0.0 } else { shin_cap },
            RigBone::LeftFoot => if l_foot_p { 0.0 } else { foot_cap },
            RigBone::LeftToe => if l_foot_p { 0.0 } else { toe_cap },
            RigBone::RightThigh => if r_foot_p || grounded_run { 0.0 } else { 0.64 },
            RigBone::RightShin => if r_foot_p { 0.0 } else { shin_cap },
            RigBone::RightFoot => if r_foot_p { 0.0 } else { foot_cap },
            RigBone::RightToe => if r_foot_p { 0.0 } else { toe_cap },
        };
        weights_flat[skin_idx] = w;

        // Per-bone 3D doubling weights: strong on fast-separating extremities (hands, forearms,
        // shins, sneakers, and during tricks/rolls: upper arms, thighs, flying hair), clean zero on
        // central torso, planted limbs, and grounded-run thighs/sleeves so clothes stay uncluttered!
        let dw = match bone {
            RigBone::Pelvis => 0.0,
            RigBone::Spine => 0.0,
            RigBone::Chest => 0.0,
            RigBone::Neck => 0.0,
            RigBone::Head => if grounded_run { 0.0 } else { 0.68 }, // front face suppressed 99% in WGSL
            RigBone::LeftClavicle => 0.0,
            RigBone::LeftUpperArm => if l_hand_p || grounded_run { 0.0 } else { 0.70 },
            RigBone::LeftForearm => if l_hand_p { 0.0 } else if grounded_run { 0.72 } else { 0.90 },
            RigBone::LeftHand => if l_hand_p { 0.0 } else if grounded_run { 0.68 } else { 0.84 },
            RigBone::RightClavicle => 0.0,
            RigBone::RightUpperArm => if r_hand_p || grounded_run { 0.0 } else { 0.70 },
            RigBone::RightForearm => if r_hand_p { 0.0 } else if grounded_run { 0.72 } else { 0.90 },
            RigBone::RightHand => if r_hand_p { 0.0 } else if grounded_run { 0.68 } else { 0.84 },
            RigBone::LeftThigh => if l_foot_p || grounded_run { 0.0 } else { 0.52 },
            RigBone::LeftShin => if l_foot_p { 0.0 } else if grounded_run { 0.88 } else { 0.96 },
            RigBone::LeftFoot => if l_foot_p { 0.0 } else if grounded_run { 0.90 } else { 0.96 },
            RigBone::LeftToe => if l_foot_p { 0.0 } else if grounded_run { 0.82 } else { 0.88 },
            RigBone::RightThigh => if r_foot_p || grounded_run { 0.0 } else { 0.52 },
            RigBone::RightShin => if r_foot_p { 0.0 } else if grounded_run { 0.88 } else { 0.96 },
            RigBone::RightFoot => if r_foot_p { 0.0 } else if grounded_run { 0.90 } else { 0.96 },
            RigBone::RightToe => if r_foot_p { 0.0 } else if grounded_run { 0.82 } else { 0.88 },
        };
        double_weights_flat[skin_idx] = dw;
    }

    let joint_weights: [Vec4; 6] = std::array::from_fn(|g| {
        Vec4::new(
            weights_flat[g * 4],
            weights_flat[g * 4 + 1],
            weights_flat[g * 4 + 2],
            weights_flat[g * 4 + 3],
        )
    });
    let double_joint_weights: [Vec4; 6] = std::array::from_fn(|g| {
        Vec4::new(
            double_weights_flat[g * 4],
            double_weights_flat[g * 4 + 1],
            double_weights_flat[g * 4 + 2],
            double_weights_flat[g * 4 + 3],
        )
    });

    // Gate primary smear to 0.0 while completely stationary/idle so character_smear.wgsl
    // skips 4-matrix Bezier & crown-spire vertex work with zero visual change.
    let eff_global_strength = if max_smear_disp < min_dist * 0.55 {
        0.0
    } else {
        global_strength
    };
    let primary_uniform = CharacterSmearUniform {
        delta_mid,
        delta_old,
        delta_fut_mid,
        delta_fut,
        smear_params: Vec4::new(eff_global_strength, min_dist, max_dist, bristle_scale),
        joint_weights,
    };

    // Uniform fast-path clip when idle/stationary so idle frames incur zero double-pass raster cost
    let double_strength = if max_double_disp < double_min_d * 0.65 {
        0.0
    } else {
        double_base_strength
    };
    let double_uniform = CharacterSmearUniform {
        delta_mid: delta_dmid,
        delta_old: delta_double,
        delta_fut_mid,
        delta_fut,
        // Negative smear_params.w signals Double-Echo mode in character_smear.wgsl
        smear_params: Vec4::new(double_strength, double_min_d, double_max_d, -1.0),
        joint_weights: double_joint_weights,
    };

    Some((primary_uniform, double_uniform, double_strength > 0.001))
}

/// Uploads per-bone curved quadratic Bezier motion deltas for BOTH the recorded past
/// (`delta_mid`, `delta_old`) and shorter velocity-predicted future (`delta_fut_mid`, `delta_fut`)
/// directly to the live skinned character's `CharacterSmearMaterial`, plus offset kinetic echo
/// matrices to the paired `CharacterSmearDouble` mesh for Arcane-style 3D doubling ("multiples").
fn update_character_smear_uniforms(
    rig: &CharacterSkeletonRig,
    smear_materials: &mut Assets<CharacterSmearMaterial>,
    world: &ParkourWorld,
    detector: &TrickDetector,
    telem: &PhysicsTelemetry,
) -> bool {
    if rig.smear_materials.is_empty() {
        return false;
    }

    let Some((primary_uniform, double_uniform, double_active)) =
        compute_character_smear_uniforms(&rig.skin_joint_to_bone, world, detector, telem)
    else {
        return false;
    };

    let primary_active = primary_uniform.smear_params.x > 0.001;
    for handle in &rig.smear_materials {
        if !primary_active
            && smear_materials
                .get(handle)
                .is_some_and(|m| m.extension.smear.smear_params.x <= 0.001)
        {
            continue;
        }
        if let Some(mat) = smear_materials.get_mut(handle) {
            mat.extension.smear = primary_uniform;
        }
    }
    for handle in &rig.double_materials {
        if !double_active
            && smear_materials
                .get(handle)
                .is_some_and(|m| m.extension.smear.smear_params.x <= 0.001)
        {
            continue;
        }
        if let Some(mat) = smear_materials.get_mut(handle) {
            mat.extension.smear = double_uniform;
        }
    }
    double_active
}

/// Updates dynamic ground contact shadow, full-body 21-bone opaque skinned-mesh drybrush smears,
/// landing dust bursts, hand-plant chalk puffs, and wall-kick sparks!
pub fn update_motion_trails(
    mut commands: Commands,
    time: Res<Time>,
    mut assets: ResMut<TrailAssets>,
    rig: &CharacterSkeletonRig,
    mut smear_materials: ResMut<Assets<CharacterSmearMaterial>>,
    world: &ParkourWorld,
    detector: &TrickDetector,
    telem: &PhysicsTelemetry,
    mut orbs: Query<
        (Entity, &mut MotionTrailOrb, &mut Transform),
        (Without<VfxParticle>, Without<ContactShadow>),
    >,
    mut particles: Query<
        (Entity, &mut VfxParticle, &mut Transform),
        (Without<MotionTrailOrb>, Without<ContactShadow>),
    >,
    mut shadow_q: Query<
        &mut Transform,
        (With<ContactShadow>, Without<MotionTrailOrb>, Without<VfxParticle>),
    >,
) {
    let dt = time.delta_secs().clamp(0.001, 0.05);

    // 1. Update dynamic ground contact shadow directly beneath pelvis (fades cleanly when airborne
    //    so it strengthens grounded foot contact without contradicting directional sun shadows mid-air)
    if let Ok(mut stf) = shadow_q.get_single_mut() {
        let h_above = (telem.pelvis_pos[1] - telem.ground_y - 0.90).max(0.0);
        let fade = (1.0 - (h_above / 0.58)).clamp(0.0, 1.0);
        let scale = fade * (1.0 / (1.0 + h_above * 0.65)).clamp(0.0, 1.02);
        stf.translation = Vec3::new(telem.pelvis_pos[0], telem.ground_y + 0.015, telem.pelvis_pos[2]);
        stf.scale = Vec3::new(scale, scale, 1.0);
    }

    // 2. Age & despawn any legacy motion streak orbs
    for (entity, mut orb, mut tf) in &mut orbs {
        orb.age += dt;
        if orb.age >= orb.max_age {
            commands.entity(entity).despawn();
        } else {
            let t = 1.0 - (orb.age / orb.max_age);
            tf.scale = Vec3::new(
                orb.base_scale.x * (t * t).max(0.03),
                orb.base_scale.y * (0.28 + 0.72 * t),
                orb.base_scale.z * (t * t).max(0.03),
            );
        }
    }

    // 3. Age & animate dust/spark particles
    for (entity, mut p, mut tf) in &mut particles {
        p.age += dt;
        if p.age >= p.max_age {
            commands.entity(entity).despawn();
        } else {
            p.vel.y += p.gravity * dt;
            p.vel *= (-dt * 4.2).exp();
            tf.translation += p.vel * dt;
            let frac = p.age / p.max_age;
            let s = p.start_scale + (p.end_scale - p.start_scale) * frac;
            tf.scale = Vec3::splat(s.max(0.02));
        }
    }

    // 4. Spawn low wispy sandstone chalk dust burst on touchdown (oriented flat along floor!)
    if telem.just_landed_speed > 2.2 {
        let intensity = ((telem.just_landed_speed - 2.0) / 5.0).clamp(0.4, 1.3);
        let center = Vec3::new(
            (telem.left_foot_pos[0] + telem.right_foot_pos[0]) * 0.5,
            telem.ground_y + 0.04,
            (telem.left_foot_pos[2] + telem.right_foot_pos[2]) * 0.5,
        );
        let count = if intensity > 0.9 { 8 } else { 5 };
        for i in 0..count {
            let a = (i as f32 / count as f32) * std::f32::consts::TAU + time.elapsed_secs();
            let spd = (0.95 + (i % 3) as f32 * 0.35) * intensity;
            commands.spawn((
                Mesh3d(assets.puff_mesh.clone()),
                MeshMaterial3d(assets.dust_mat.clone()),
                Transform::from_translation(center + Vec3::new(a.cos() * 0.14, 0.02, a.sin() * 0.14))
                    .with_rotation(Quat::from_rotation_x(-1.35) * Quat::from_rotation_z(a))
                    .with_scale(Vec3::splat(0.65)),
                NotShadowCaster,
                RenderLayers::layer(CHARACTER_RENDER_LAYER),
                VfxParticle {
                    vel: Vec3::new(a.cos() * spd, 0.32 * intensity, a.sin() * spd),
                    age: 0.0,
                    max_age: 0.34,
                    start_scale: 0.65 * intensity,
                    end_scale: 1.55 * intensity,
                    gravity: -0.9,
                },
            ));
        }
    }

    // 5. Spawn low flat ground chalk wisps on hand-plant (zero vertical standing blobs!)
    if (telem.hands_grounded
        && !assets.prev_hands_grounded
        && !telem.wall_contact
        && !telem.fall_phase.is_down())
        || telem.just_vaulted
    {
        let mid = (Vec3::from_array(telem.left_hand_pos) + Vec3::from_array(telem.right_hand_pos)) * 0.5;
        for i in 0..5 {
            let a = (i as f32 / 5.0) * std::f32::consts::TAU;
            commands.spawn((
                Mesh3d(assets.puff_mesh.clone()),
                MeshMaterial3d(assets.dust_mat.clone()),
                Transform::from_translation(Vec3::new(mid.x, telem.ground_y + 0.035, mid.z))
                    .with_rotation(Quat::from_rotation_x(-1.38) * Quat::from_rotation_z(a))
                    .with_scale(Vec3::splat(0.55)),
                NotShadowCaster,
                RenderLayers::layer(CHARACTER_RENDER_LAYER),
                VfxParticle {
                    vel: Vec3::new(a.cos() * 0.95, 0.18, a.sin() * 0.95),
                    age: 0.0,
                    max_age: 0.28,
                    start_scale: 0.55,
                    end_scale: 1.35,
                    gravity: -0.6,
                },
            ));
        }
    }
    assets.prev_hands_grounded = telem.hands_grounded;

    // 6. Spawn golden kinetic sparks at the kicking foot on airborne wall-kick!
    if telem.just_wall_kicked {
        let wn = Vec3::from_array(telem.wall_normal);
        let origin = Vec3::from_array(telem.right_foot_pos);
        for i in 0..10 {
            let fi = i as f32;
            let spread = Vec3::new(
                (fi * 2.3).sin() * 1.6,
                0.8 + (fi * 1.7).cos().abs() * 1.8,
                (fi * 3.1).cos() * 1.6,
            );
            commands.spawn((
                Mesh3d(assets.streak_mesh.clone()),
                MeshMaterial3d(assets.spark_mat.clone()),
                Transform::from_translation(origin).with_scale(Vec3::splat(0.45)),
                NotShadowCaster,
                RenderLayers::layer(CHARACTER_RENDER_LAYER),
                VfxParticle {
                    vel: wn * 2.8 + spread,
                    age: 0.0,
                    max_age: 0.30,
                    start_scale: 0.60,
                    end_scale: 0.08,
                    gravity: -6.5,
                },
            ));
        }
    }

    // 7. Upload 21-bone curved-trajectory smear uniforms & toggle idle CharacterSmearDouble visibility!
    let want_double_visible =
        update_character_smear_uniforms(rig, &mut smear_materials, world, detector, telem);
    if !rig.double_entities.is_empty() && want_double_visible != assets.double_visible {
        let vis = if want_double_visible {
            Visibility::Inherited
        } else {
            Visibility::Hidden
        };
        for &ent in &rig.double_entities {
            commands.entity(ent).insert(vis);
        }
        assets.double_visible = want_double_visible;
    }

    assets.prev_l_hand = Some(Vec3::from_array(telem.left_hand_pos));
    assets.prev_r_hand = Some(Vec3::from_array(telem.right_hand_pos));
    assets.prev_l_foot = Some(Vec3::from_array(telem.left_foot_pos));
    assets.prev_r_foot = Some(Vec3::from_array(telem.right_foot_pos));
}
