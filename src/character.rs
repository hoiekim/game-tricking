use bevy::{
    prelude::*,
    render::{render_resource::Face, view::NoFrustumCulling},
};

use crate::{
    physics::{BodyPart, ParkourWorld, PhysicsTelemetry},
    shaders::{create_contact_shadow_texture, painterly_mat, PainterlyMaterial},
    tricks::TrickDetector,
};

#[derive(Component)]
pub struct RiggedCharacterRoot;

/// Soft ground contact shadow disc directly beneath the character (scales & softens with altitude).
#[derive(Component)]
pub struct ContactShadow;

/// Velocity-aligned aerodynamic motion streak emitted from hands & feet during mid-trick slow-mo.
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
    mut std_materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
) {
    let warm_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgba(1.0, 0.84, 0.36, 0.85),
        emissive: LinearRgba::rgb(2.2, 1.55, 0.45),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        ..default()
    });
    let coral_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgba(0.98, 0.38, 0.24, 0.85),
        emissive: LinearRgba::rgb(2.2, 0.60, 0.32),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        ..default()
    });
    let cyan_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgba(0.32, 0.92, 1.0, 0.88),
        emissive: LinearRgba::rgb(0.55, 1.95, 2.3),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        ..default()
    });
    let dust_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgba(0.86, 0.82, 0.72, 0.42),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        ..default()
    });
    let spark_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgba(1.0, 0.90, 0.55, 0.92),
        emissive: LinearRgba::rgb(2.8, 2.0, 0.6),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        ..default()
    });

    commands.insert_resource(TrailAssets {
        streak_mesh: meshes.add(Capsule3d::new(0.013, 0.105)),
        puff_mesh: meshes.add(Sphere::new(0.065)),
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
    ));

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

/// Discovers the glTF armature bones once the scene spawns and upgrades character materials
/// to our sunlit painterly cel-shader + crisp comic ink outline.
pub fn setup_rigged_character_system(
    mut commands: Commands,
    mut rig: ResMut<CharacterSkeletonRig>,
    named_q: Query<(Entity, &Name)>,
    transforms_q: Query<&Transform>,
    parents_q: Query<&Parent>,
    mesh_q: Query<(Entity, &MeshMaterial3d<StandardMaterial>, Option<&Name>), With<Mesh3d>>,
    mut std_materials: ResMut<Assets<StandardMaterial>>,
    mut painterly_materials: ResMut<Assets<PainterlyMaterial>>,
) {
    // 1. Discover all 11 skeleton bone entities once spawned
    if !rig.ready {
        let mut found = [None; 11];
        let mut count = 0usize;

        for (entity, name) in &named_q {
            let n = name.as_str();
            for (idx, part) in BodyPart::ALL.iter().enumerate() {
                if n == body_part_bone_name(*part) && found[idx].is_none() {
                    found[idx] = Some(entity);
                    count += 1;
                }
            }
        }

        if count == 11 {
            for idx in 0..11 {
                let entity = found[idx].unwrap();
                let (w_pos, w_rot) = compute_hierarchy_world_pose(entity, &transforms_q, &parents_q);
                rig.bones[idx] = Some(entity);
                rig.bind_world_rot[idx] = w_rot;
                if idx == BodyPart::Pelvis as usize {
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
                "Rigged glTF parkour character bound! pelvis_bind_y={:.3}",
                rig.pelvis_bind_y
            );
        }
    }

    // 2. Upgrade the glTF mesh material to sunlit painterly cel-shading & unlit comic ink outline
    if rig.ready && !rig.materials_upgraded {
        let mut upgraded_any = false;
        let sun_rim = Vec4::new(1.0, 0.93, 0.76, 0.36);

        for (entity, mat_handle, name_opt) in &mesh_q {
            let Some(std_mat) = std_materials.get(&mat_handle.0).cloned() else {
                continue;
            };
            let is_outline = name_opt
                .map(|n| n.as_str().contains("Outline"))
                .unwrap_or(false)
                || std_mat.base_color_texture.is_none();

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
                let char_mat = painterly_materials.add(painterly_mat(
                    Color::WHITE,
                    0.82,
                    0.0,
                    LinearRgba::BLACK,
                    sun_rim,
                    0.06, // Clean skin/face highlights; main crisp silhouette comes from inverted-hull ink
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
    mut transform_q: Query<
        &mut Transform,
        (Without<MotionTrailOrb>, Without<VfxParticle>, Without<ContactShadow>),
    >,
) {
    if !rig.ready {
        return;
    }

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
            let parent_inv = rig.root_parent_world_rot.inverse();
            tf.rotation = (parent_inv * target_world_rot[idx]).normalize();
            tf.translation = parent_inv * (desired_pelvis_world_pos - rig.root_parent_world_pos);
        }
    }
}

/// Updates dynamic ground contact shadow, velocity-aligned kinetic trick streaks, landing dust bursts,
/// hand-plant chalk puffs, and wall-kick sparks!
pub fn update_motion_trails(
    mut commands: Commands,
    time: Res<Time>,
    mut assets: ResMut<TrailAssets>,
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

    // 1. Update dynamic ground contact shadow directly beneath pelvis
    if let Ok(mut stf) = shadow_q.get_single_mut() {
        let h_above = (telem.pelvis_pos[1] - telem.ground_y - 0.90).max(0.0);
        let scale = (1.0 / (1.0 + h_above * 0.42)).clamp(0.32, 1.05);
        stf.translation = Vec3::new(telem.pelvis_pos[0], telem.ground_y + 0.015, telem.pelvis_pos[2]);
        stf.scale = Vec3::new(scale, scale, 1.0);
    }

    // 2. Age & taper kinetic motion streaks
    for (entity, mut orb, mut tf) in &mut orbs {
        orb.age += dt;
        if orb.age >= orb.max_age {
            commands.entity(entity).despawn();
        } else {
            let t = 1.0 - (orb.age / orb.max_age);
            tf.scale = Vec3::new(
                orb.base_scale.x * t.max(0.04),
                orb.base_scale.y * (0.35 + 0.65 * t),
                orb.base_scale.z * t.max(0.04),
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
            p.vel *= (-dt * 3.8).exp();
            tf.translation += p.vel * dt;
            let frac = p.age / p.max_age;
            let s = p.start_scale + (p.end_scale - p.start_scale) * frac;
            tf.scale = Vec3::splat(s.max(0.02));
        }
    }

    // 4. Spawn landing concrete dust burst on touchdown
    if telem.just_landed_speed > 2.2 {
        let intensity = ((telem.just_landed_speed - 2.0) / 5.0).clamp(0.4, 1.4);
        let center = Vec3::new(
            (telem.left_foot_pos[0] + telem.right_foot_pos[0]) * 0.5,
            telem.ground_y + 0.05,
            (telem.left_foot_pos[2] + telem.right_foot_pos[2]) * 0.5,
        );
        let count = if intensity > 0.9 { 10 } else { 6 };
        for i in 0..count {
            let a = (i as f32 / count as f32) * std::f32::consts::TAU + time.elapsed_secs();
            let spd = (1.1 + (i % 3) as f32 * 0.45) * intensity;
            commands.spawn((
                Mesh3d(assets.puff_mesh.clone()),
                MeshMaterial3d(assets.dust_mat.clone()),
                Transform::from_translation(center + Vec3::new(a.cos() * 0.14, 0.02, a.sin() * 0.14))
                    .with_scale(Vec3::splat(0.55)),
                VfxParticle {
                    vel: Vec3::new(a.cos() * spd, 0.65 * intensity, a.sin() * spd),
                    age: 0.0,
                    max_age: 0.42,
                    start_scale: 0.55 * intensity,
                    end_scale: 1.65 * intensity,
                    gravity: -1.4,
                },
            ));
        }
    }

    // 5. Spawn hand-plant chalk/dust burst when hands touch concrete (Cart-Full / Cartwheel / Vault)
    if (telem.hands_grounded && !assets.prev_hands_grounded && !telem.wall_contact) || telem.just_vaulted {
        let mid = (Vec3::from_array(telem.left_hand_pos) + Vec3::from_array(telem.right_hand_pos)) * 0.5;
        for i in 0..6 {
            let a = (i as f32 / 6.0) * std::f32::consts::TAU;
            commands.spawn((
                Mesh3d(assets.puff_mesh.clone()),
                MeshMaterial3d(assets.dust_mat.clone()),
                Transform::from_translation(mid).with_scale(Vec3::splat(0.45)),
                VfxParticle {
                    vel: Vec3::new(a.cos() * 1.15, 0.55, a.sin() * 1.15),
                    age: 0.0,
                    max_age: 0.34,
                    start_scale: 0.45,
                    end_scale: 1.25,
                    gravity: -1.0,
                },
            ));
        }
    }
    assets.prev_hands_grounded = telem.hands_grounded;

    // 6. Spawn golden kinetic sparks on airborne wall-kick!
    if telem.just_wall_kicked {
        let wn = Vec3::from_array(telem.wall_normal);
        let origin = Vec3::from_array(telem.pelvis_pos) - wn * 0.25;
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
                VfxParticle {
                    vel: wn * 2.8 + spread,
                    age: 0.0,
                    max_age: 0.32,
                    start_scale: 0.65,
                    end_scale: 0.08,
                    gravity: -6.5,
                },
            ));
        }
    }

    // 7. Spawn sleek velocity-aligned aerodynamic ribbon streaks from hands & feet during mid-trick slow-mo!
    let lh = Vec3::from_array(telem.left_hand_pos);
    let rh = Vec3::from_array(telem.right_hand_pos);
    let lf = Vec3::from_array(telem.left_foot_pos);
    let rf = Vec3::from_array(telem.right_foot_pos);

    if detector.is_mid_trick() {
        assets.timer += dt;
        if assets.timer >= 0.012 {
            assets.timer = 0.0;
            let hand_mat = if detector.combo_count >= 2 {
                assets.cyan_mat.clone()
            } else {
                assets.warm_mat.clone()
            };
            let pairs = [
                (lh, assets.prev_l_hand, hand_mat.clone(), 0.42_f32),
                (rh, assets.prev_r_hand, hand_mat, 0.42_f32),
                (lf, assets.prev_l_foot, assets.coral_mat.clone(), 0.36_f32),
                (rf, assets.prev_r_foot, assets.coral_mat.clone(), 0.36_f32),
            ];
            for (cur, prev_opt, mat, max_age) in pairs {
                let delta = prev_opt.map(|p| cur - p).unwrap_or(Vec3::Y * 0.06);
                let len = delta.length();
                let dir = if len > 0.008 { delta / len } else { Vec3::Y };
                let rot = Quat::from_rotation_arc(Vec3::Y, dir);
                let stretch = (len * 5.2).clamp(0.75, 2.8);
                let base_scale = Vec3::new(0.85, stretch, 0.85);
                let mid = prev_opt.map(|p| (p + cur) * 0.5).unwrap_or(cur);
                commands.spawn((
                    Mesh3d(assets.streak_mesh.clone()),
                    MeshMaterial3d(mat),
                    Transform::from_translation(mid)
                        .with_rotation(rot)
                        .with_scale(base_scale),
                    MotionTrailOrb {
                        age: 0.0,
                        max_age,
                        base_scale,
                    },
                ));
            }
        }
    }

    assets.prev_l_hand = Some(lh);
    assets.prev_r_hand = Some(rh);
    assets.prev_l_foot = Some(lf);
    assets.prev_r_foot = Some(rf);
}
