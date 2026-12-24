use bevy::{
    prelude::*,
    render::{mesh::Indices, render_asset::RenderAssetUsages, render_resource::PrimitiveTopology},
};

use crate::shaders::{
    create_caution_ramp_texture, create_corrugated_container_texture, create_graffiti_wall_texture,
    create_soft_sunbeam_texture, create_warehouse_floor_texture,
    create_weathered_brick_wall_texture, create_wood_pallet_texture, painterly_mat,
    PainterlyMaterial,
};

/// Barrels standing on the floor (x, z, teal instead of ochre), 0.92 m tall and 0.60 m wide. The
/// collision shapes in `physics.rs` stand in the same places.
pub const BARREL_SPOTS: [(f32, f32, bool); 5] = [
    (-8.6, -18.8, true),
    (-7.9, -19.2, false),
    (8.6, -18.5, false),
    (8.7, -10.8, true),
    (-8.8, 4.6, false),
];

/// Every wooden pallet (1.25 x 0.14 x 1.05 m), as (x, y, z, turn about the vertical).
pub fn pallets() -> impl Iterator<Item = (f32, f32, f32, f32)> {
    [(-8.2_f32, -16.8, 2), (8.2, -16.2, 3), (-8.4, -6.4, 1)].into_iter().flat_map(|(x, z, stack)| {
        (0..stack).map(move |s| (x, 0.07 + s as f32 * 0.15, z, 0.18 * (s as f32 + x)))
    })
}

/// Floating golden sunlit dust mote drifting gently through the warehouse light shafts.
#[derive(Component)]
pub struct DustMote {
    pub base_pos: Vec3,
    pub phase: f32,
    pub speed: f32,
    pub amp: Vec3,
}

/// Builds a tapered, gently curving multi-segment grass blade (no blocky rectangles!).
fn build_tapered_grass_blade_mesh() -> Mesh {
    let positions: Vec<[f32; 3]> = vec![
        [-0.036, 0.00, 0.00], // 0: base left
        [0.036, 0.00, 0.00],  // 1: base right
        [-0.028, 0.22, 0.02], // 2: mid-low left
        [0.028, 0.22, 0.02],  // 3: mid-low right
        [-0.014, 0.44, 0.07], // 4: mid-high left
        [0.014, 0.44, 0.07],  // 5: mid-high right
        [0.000, 0.62, 0.14],  // 6: pointed curving tip
    ];
    let normals: Vec<[f32; 3]> = vec![
        [0.0, 0.25, 0.97],
        [0.0, 0.25, 0.97],
        [0.0, 0.30, 0.95],
        [0.0, 0.30, 0.95],
        [0.0, 0.42, 0.91],
        [0.0, 0.42, 0.91],
        [0.0, 0.55, 0.84],
    ];
    let uvs: Vec<[f32; 2]> = vec![
        [0.0, 1.0],
        [1.0, 1.0],
        [0.1, 0.65],
        [0.9, 0.65],
        [0.25, 0.30],
        [0.75, 0.30],
        [0.5, 0.0],
    ];
    // Double-sided indices so grass blades never vanish from opposite camera angles
    let indices = vec![
        0, 1, 3, 0, 3, 2, 2, 3, 5, 2, 5, 4, 4, 5, 6,
        0, 3, 1, 0, 2, 3, 2, 5, 3, 2, 4, 5, 4, 6, 5,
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

/// Builds a crisp diamond/pointed ivy leaf frond mesh.
fn build_pointed_leaf_mesh() -> Mesh {
    let positions: Vec<[f32; 3]> = vec![
        [0.0, 0.0, 0.0],     // 0: stem base
        [-0.12, 0.10, 0.02], // 1: left lobe
        [0.12, 0.10, 0.02],  // 2: right lobe
        [0.0, 0.28, 0.06],   // 3: pointed tip
    ];
    let normals: Vec<[f32; 3]> = vec![[0.0, 0.3, 0.95]; 4];
    let uvs: Vec<[f32; 2]> = vec![[0.5, 1.0], [0.0, 0.5], [1.0, 0.5], [0.5, 0.0]];
    let indices = vec![0, 2, 3, 0, 3, 1, 0, 3, 2, 0, 1, 3];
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

pub fn animate_dust_motes_system(time: Res<Time>, mut query: Query<(&DustMote, &mut Transform)>) {
    let t = time.elapsed_secs();
    for (mote, mut tf) in &mut query {
        let a = t * mote.speed + mote.phase;
        tf.translation = mote.base_pos
            + Vec3::new(
                a.sin() * mote.amp.x,
                (a * 0.7).cos() * mote.amp.y,
                (a * 0.55 + 1.2).sin() * mote.amp.z,
            );
    }
}

pub fn spawn_warehouse_environment(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<PainterlyMaterial>>,
    mut std_materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
) {
    let floor_tex = images.add(create_warehouse_floor_texture());
    let brick_tex = images.add(create_weathered_brick_wall_texture(71));
    let graffiti_left_tex = images.add(create_graffiti_wall_texture(17));
    let graffiti_right_tex = images.add(create_graffiti_wall_texture(93));
    let graffiti_back_tex = images.add(create_graffiti_wall_texture(211));
    let container_red_tex = images.add(create_corrugated_container_texture([0.64, 0.22, 0.16]));
    let container_teal_tex = images.add(create_corrugated_container_texture([0.21, 0.38, 0.42]));
    let ramp_tex = images.add(create_caution_ramp_texture());
    let pallet_tex = images.add(create_wood_pallet_texture());
    let sunbeam_tex = images.add(create_soft_sunbeam_texture());

    let warm_rim = Vec4::new(1.0, 0.90, 0.68, 0.26);

    // 1. Painterly Warehouse Materials
    let floor_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.88,
        0.04,
        LinearRgba::BLACK,
        Vec4::new(1.0, 0.92, 0.76, 0.12),
        0.08,
        Some(floor_tex),
    ));
    let brick_wall_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.86,
        0.03,
        LinearRgba::BLACK,
        warm_rim,
        0.30,
        Some(brick_tex),
    ));
    let graffiti_left_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.82,
        0.03,
        LinearRgba::BLACK,
        warm_rim,
        0.32,
        Some(graffiti_left_tex),
    ));
    let graffiti_right_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.82,
        0.03,
        LinearRgba::BLACK,
        warm_rim,
        0.32,
        Some(graffiti_right_tex),
    ));
    let graffiti_back_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.84,
        0.03,
        LinearRgba::BLACK,
        warm_rim,
        0.30,
        Some(graffiti_back_tex),
    ));
    let rust_steel = materials.add(painterly_mat(
        Color::srgb(0.22, 0.18, 0.17),
        0.72,
        0.55,
        LinearRgba::BLACK,
        warm_rim,
        0.42,
        None,
    ));
    let rail_gold = materials.add(painterly_mat(
        Color::srgb(0.92, 0.67, 0.18),
        0.38,
        0.35,
        LinearRgba::BLACK,
        Vec4::new(1.0, 0.95, 0.76, 0.42),
        0.38,
        None,
    ));
    let concrete_plinth = materials.add(painterly_mat(
        Color::srgb(0.56, 0.55, 0.50),
        0.88,
        0.04,
        LinearRgba::BLACK,
        warm_rim,
        0.40,
        None,
    ));
    let container_red_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.72,
        0.35,
        LinearRgba::BLACK,
        warm_rim,
        0.46,
        Some(container_red_tex),
    ));
    let container_teal_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.74,
        0.35,
        LinearRgba::BLACK,
        warm_rim,
        0.46,
        Some(container_teal_tex),
    ));
    let ramp_deck_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.78,
        0.08,
        LinearRgba::BLACK,
        warm_rim,
        0.38,
        Some(ramp_tex),
    ));
    let pallet_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.88,
        0.02,
        LinearRgba::BLACK,
        warm_rim,
        0.38,
        Some(pallet_tex),
    ));
    let barrel_teal = materials.add(painterly_mat(
        Color::srgb(0.18, 0.42, 0.48),
        0.55,
        0.45,
        LinearRgba::BLACK,
        warm_rim,
        0.42,
        None,
    ));
    let barrel_ochre = materials.add(painterly_mat(
        Color::srgb(0.84, 0.54, 0.16),
        0.55,
        0.42,
        LinearRgba::BLACK,
        warm_rim,
        0.42,
        None,
    ));
    let moss_dark = materials.add(painterly_mat(
        Color::srgb(0.20, 0.37, 0.15),
        0.92,
        0.0,
        LinearRgba::BLACK,
        Vec4::new(0.75, 0.95, 0.45, 0.35),
        0.32,
        None,
    ));
    let moss_bright = materials.add(painterly_mat(
        Color::srgb(0.39, 0.56, 0.19),
        0.90,
        0.0,
        LinearRgba::BLACK,
        Vec4::new(0.88, 0.98, 0.52, 0.40),
        0.30,
        None,
    ));
    let court_paint_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgba(0.92, 0.66, 0.20, 0.42),
        alpha_mode: AlphaMode::Blend,
        perceptual_roughness: 0.92,
        ..default()
    });
    // Bright sunlit sky panes behind tall industrial factory windows
    let window_sky_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgb(0.88, 0.95, 0.98),
        emissive: LinearRgba::rgb(1.48, 1.64, 1.62),
        unlit: true,
        ..default()
    });
    let lamp_glow_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.93, 0.75),
        emissive: LinearRgba::rgb(2.2, 1.85, 1.25),
        unlit: true,
        ..default()
    });
    // Feathered soft-alpha volumetric sunbeam shafts (ZERO hard box edges!)
    let sunbeam_mat = std_materials.add(StandardMaterial {
        base_color: Color::WHITE,
        base_color_texture: Some(sunbeam_tex),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        cull_mode: None,
        ..default()
    });
    let dust_mote_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgba(1.0, 0.93, 0.74, 0.72),
        emissive: LinearRgba::rgb(1.2, 1.05, 0.65),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        ..default()
    });

    // 2. Main Warehouse Floor (top surface at y = 0.0)
    let tile_mesh = meshes.add(Cuboid::new(10.0, 1.0, 10.0));
    for ix in -2..=2 {
        for iz in -3..=1 {
            commands.spawn((
                Mesh3d(tile_mesh.clone()),
                MeshMaterial3d(floor_mat.clone()),
                Transform::from_xyz(ix as f32 * 10.0, -0.5, iz as f32 * 10.0),
            ));
        }
    }

    // Subtle painted street-parkour tricking court ring & runway cues on central open floor
    let court_ring = meshes.add(Annulus::new(2.75, 2.92));
    commands.spawn((
        Mesh3d(court_ring),
        MeshMaterial3d(court_paint_mat.clone()),
        Transform::from_xyz(0.0, 0.012, -5.0)
            .with_rotation(Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2)),
    ));
    let lane_dash = meshes.add(Cuboid::new(0.16, 0.006, 1.1));
    for lz in [-1.8_f32, -8.2] {
        commands.spawn((
            Mesh3d(lane_dash.clone()),
            MeshMaterial3d(court_paint_mat.clone()),
            Transform::from_xyz(0.0, 0.010, lz),
        ));
    }

    // 3. Parkour Flow Obstacles (exact match with Rapier colliders in physics.rs!)
    // 3a. Left Vault Crate (-5.5, 0.55, -2.0): weathered teal crate with rusted steel edge frame
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(2.8, 1.1, 1.8))),
        MeshMaterial3d(container_teal_mat),
        Transform::from_xyz(-5.5, 0.55, -2.0),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(2.86, 0.08, 1.86))),
        MeshMaterial3d(rust_steel.clone()),
        Transform::from_xyz(-5.5, 1.08, -2.0),
    ));

    // 3b. Angled Launch Kicker Ramp (-5.6, 0.42, -10.45): hazard-striped deck + steel side rails
    let ramp_pitch = 18.5_f32.to_radians();
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(2.8, 0.24, 3.44))),
        MeshMaterial3d(ramp_deck_mat),
        Transform::from_xyz(-5.6, 0.42, -10.45).with_rotation(Quat::from_rotation_x(ramp_pitch)),
    ));
    // Side coping steel rails & solid under-lip backing block
    for sx in [-1.42_f32, 1.42] {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(0.09, 0.28, 3.48))),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(-5.6 + sx, 0.44, -10.45)
                .with_rotation(Quat::from_rotation_x(ramp_pitch)),
        ));
    }
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(2.8, 0.92, 0.50))),
        MeshMaterial3d(rust_steel.clone()),
        Transform::from_xyz(-5.6, 0.46, -12.02),
    ));

    // 3c. Right Shipping Container (6.0, 0.75, -3.5): weathered rusted red container + steel rim
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(4.4, 1.5, 4.4))),
        MeshMaterial3d(container_red_mat.clone()),
        Transform::from_xyz(6.0, 0.75, -3.5),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(4.52, 0.12, 4.52))),
        MeshMaterial3d(rust_steel.clone()),
        Transform::from_xyz(6.0, 1.48, -3.5),
    ));

    // 3d. Container Step-Up Concrete Block (6.0, 0.36, -6.25): lets players climb cleanly onto container
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(2.2, 0.72, 1.1))),
        MeshMaterial3d(concrete_plinth.clone()),
        Transform::from_xyz(6.0, 0.36, -6.25),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(2.26, 0.06, 1.16))),
        MeshMaterial3d(rust_steel.clone()),
        Transform::from_xyz(6.0, 0.71, -6.25),
    ));

    // 3e. Low Steel Parkour Speed-Vault Rail (5.4, 0.48, 2.6): yellow safety top bar + steel legs
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.055, 2.8))),
        MeshMaterial3d(rail_gold.clone()),
        Transform::from_xyz(5.4, 0.91, 2.6)
            .with_rotation(Quat::from_rotation_z(std::f32::consts::FRAC_PI_2)),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(2.65, 0.06, 0.06))),
        MeshMaterial3d(rust_steel.clone()),
        Transform::from_xyz(5.4, 0.45, 2.6),
    ));
    for lx in [-1.25_f32, 1.25] {
        commands.spawn((
            Mesh3d(meshes.add(Cylinder::new(0.048, 0.92))),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(5.4 + lx, 0.46, 2.6),
        ));
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(0.28, 0.05, 0.28))),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(5.4 + lx, 0.025, 2.6),
        ));
    }

    // 3f. Back Center Balance Ledge (0.0, 0.35, -13.0): concrete machinery plinth
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(7.0, 0.7, 1.4))),
        MeshMaterial3d(concrete_plinth.clone()),
        Transform::from_xyz(0.0, 0.35, -13.0),
    ));
    for px in [-2.2_f32, 0.0, 2.2] {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(1.1, 0.06, 0.9))),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(px, 0.72, -13.0),
        ));
    }

    // 4. Cathedral-like Warehouse Walls with Graffiti Murals + Tall Factory Windows
    //    All wall bays, piers, and mullions are cleanly non-overlapping and depth-staggered (ZERO z-fighting!).
    let lower_wall_mesh = meshes.add(Cuboid::new(0.60, 4.60, 6.80));
    let upper_pier_mesh = meshes.add(Cuboid::new(0.68, 7.00, 1.28));
    let window_pane_mesh = meshes.add(Cuboid::new(0.08, 6.20, 5.50));
    let mullion_v_mesh = meshes.add(Cuboid::new(0.16, 6.38, 0.10));
    let mullion_h_mesh = meshes.add(Cuboid::new(0.12, 0.10, 5.54));

    for seg in 0..4 {
        // 4 segments spanning z in [-20.62, +6.62], cleanly inside back (-20.65) and front (+6.65) wall faces!
        let z = 3.21 - seg as f32 * 6.81;

        // Left wall (x = -10.5)
        commands.spawn((
            Mesh3d(lower_wall_mesh.clone()),
            MeshMaterial3d(graffiti_left_mat.clone()),
            Transform::from_xyz(-10.5, 2.30, z),
        ));
        if seg < 3 {
            commands.spawn((
                Mesh3d(upper_pier_mesh.clone()),
                MeshMaterial3d(brick_wall_mat.clone()),
                Transform::from_xyz(-10.5, 8.12, z - 3.405),
            ));
        }
        commands.spawn((
            Mesh3d(window_pane_mesh.clone()),
            MeshMaterial3d(window_sky_mat.clone()),
            Transform::from_xyz(-10.78, 7.80, z),
        ));
        for mv in -2..=2 {
            commands.spawn((
                Mesh3d(mullion_v_mesh.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(-10.54, 7.80, z + mv as f32 * 1.15),
            ));
        }
        for mh in 0..4 {
            commands.spawn((
                Mesh3d(mullion_h_mesh.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(-10.54, 5.20 + mh as f32 * 1.65, z),
            ));
        }

        // Right wall (x = +10.5) — open upper windows let real directional sun cast crisp grid shadows!
        commands.spawn((
            Mesh3d(lower_wall_mesh.clone()),
            MeshMaterial3d(graffiti_right_mat.clone()),
            Transform::from_xyz(10.5, 2.30, z),
        ));
        if seg < 3 {
            commands.spawn((
                Mesh3d(upper_pier_mesh.clone()),
                MeshMaterial3d(brick_wall_mat.clone()),
                Transform::from_xyz(10.5, 8.12, z - 3.405),
            ));
        }
        for mv in -2..=2 {
            commands.spawn((
                Mesh3d(mullion_v_mesh.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(10.50, 7.80, z + mv as f32 * 1.15),
            ));
        }
        for mh in 0..4 {
            commands.spawn((
                Mesh3d(mullion_h_mesh.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(10.50, 5.20 + mh as f32 * 1.65, z),
            ));
        }
    }

    // 5. Back Facade Wall (z = -21.0) with Massive Iconic Industrial Factory Window
    //    Side brick piers span x=[-10.8,-4.4] and [+4.4,+10.8]; center graffiti bay fits cleanly in [-4.39,+4.39]
    //    with recessed depth (0.64 vs 0.70) so zero coplanar faces ever z-fight!
    for x in [-7.6_f32, 7.6] {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(6.40, 12.0, 0.70))),
            MeshMaterial3d(brick_wall_mat.clone()),
            Transform::from_xyz(x, 6.0, -21.0),
        ));
    }
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(8.78, 3.80, 0.64))),
        MeshMaterial3d(graffiti_back_mat.clone()),
        Transform::from_xyz(0.0, 1.90, -21.0),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(8.78, 1.80, 0.74))),
        MeshMaterial3d(rust_steel.clone()),
        Transform::from_xyz(0.0, 11.10, -21.0),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(8.76, 6.50, 0.10))),
        MeshMaterial3d(window_sky_mat.clone()),
        Transform::from_xyz(0.0, 7.05, -21.38),
    ));
    for gx in -3..=3 {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(0.14, 6.50, 0.22))),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(gx as f32 * 1.38, 7.05, -21.10),
        ));
    }
    for gy in 0..4 {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(8.76, 0.14, 0.16))),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(0.0, 4.40 + gy as f32 * 1.65, -21.10),
        ));
    }

    // Front Enclosing End-Wall (z = +7.0) — identically non-overlapping brick piers + recessed graffiti bay
    for x in [-7.6_f32, 7.6] {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(6.40, 12.0, 0.70))),
            MeshMaterial3d(brick_wall_mat.clone()),
            Transform::from_xyz(x, 6.0, 7.0),
        ));
    }
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(8.78, 4.20, 0.64))),
        MeshMaterial3d(graffiti_left_mat.clone()),
        Transform::from_xyz(0.0, 2.10, 7.0),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(8.78, 1.80, 0.74))),
        MeshMaterial3d(rust_steel.clone()),
        Transform::from_xyz(0.0, 11.10, 7.0),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(8.76, 6.20, 0.10))),
        MeshMaterial3d(window_sky_mat.clone()),
        Transform::from_xyz(0.0, 7.20, 7.38),
    ));
    for gx in -3..=3 {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(0.14, 6.20, 0.22))),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(gx as f32 * 1.38, 7.20, 7.10),
        ));
    }

    // 6. Rusty Steel I-Beam Columns, Side Catwalks, Roof Trusses & Hanging Industrial Dome Lamps
    let col_mesh = meshes.add(Cuboid::new(0.42, 11.6, 0.42));
    let truss_bottom_mesh = meshes.add(Cuboid::new(20.6, 0.34, 0.34));
    let truss_rafter_mesh = meshes.add(Cuboid::new(11.4, 0.26, 0.26));
    let lamp_cord = meshes.add(Cylinder::new(0.025, 2.4));
    let lamp_shade = meshes.add(Cone::new(0.55, 0.42));
    let lamp_bulb = meshes.add(Sphere::new(0.14));

    for i in 0..6 {
        let z = 3.0 - i as f32 * 4.6;
        for x in [-9.6_f32, 9.6] {
            commands.spawn((
                Mesh3d(col_mesh.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(x, 5.8, z),
            ));
        }
        commands.spawn((
            Mesh3d(truss_bottom_mesh.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(0.0, 11.1, z),
        ));
        commands.spawn((
            Mesh3d(truss_rafter_mesh.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(-5.0, 12.6, z).with_rotation(Quat::from_rotation_z(0.28)),
        ));
        commands.spawn((
            Mesh3d(truss_rafter_mesh.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(5.0, 12.6, z).with_rotation(Quat::from_rotation_z(-0.28)),
        ));
        // Hanging industrial warehouse lamps on alternating trusses
        if i % 2 == 1 {
            for lx in [-3.4_f32, 3.4] {
                commands.spawn((
                    Mesh3d(lamp_cord.clone()),
                    MeshMaterial3d(rust_steel.clone()),
                    Transform::from_xyz(lx, 9.9, z),
                ));
                commands.spawn((
                    Mesh3d(lamp_shade.clone()),
                    MeshMaterial3d(rust_steel.clone()),
                    Transform::from_xyz(lx, 8.65, z),
                ));
                commands.spawn((
                    Mesh3d(lamp_bulb.clone()),
                    MeshMaterial3d(lamp_glow_mat.clone()),
                    Transform::from_xyz(lx, 8.46, z),
                ));
            }
        }
    }

    let purlin_mesh = meshes.add(Cuboid::new(0.20, 0.20, 28.0));
    for px in [-7.2_f32, -3.6, 0.0, 3.6, 7.2] {
        let py = 13.8 - px.abs() * 0.28;
        commands.spawn((
            Mesh3d(purlin_mesh.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(px, py, -8.5),
        ));
    }
    for cx in [-9.1_f32, 9.1] {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(1.1, 0.28, 28.0))),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(cx, 5.8, -8.5),
        ));
    }

    // 7. Environmental Storytelling Props (safely tucked along perimeter corners, clear of play lanes)
    let barrel_mesh = meshes.add(Cylinder::new(0.30, 0.92));
    let pallet_mesh = meshes.add(Cuboid::new(1.25, 0.14, 1.05));
    for (bx, bz, is_teal) in BARREL_SPOTS {
        commands.spawn((
            Mesh3d(barrel_mesh.clone()),
            MeshMaterial3d(if is_teal {
                barrel_teal.clone()
            } else {
                barrel_ochre.clone()
            }),
            Transform::from_xyz(bx, 0.46, bz),
        ));
    }
    // Stacked weathered wooden pallets tucked near back corners
    for (x, y, z, yaw) in pallets() {
        commands.spawn((
            Mesh3d(pallet_mesh.clone()),
            MeshMaterial3d(pallet_mat.clone()),
            Transform::from_xyz(x, y, z).with_rotation(Quat::from_rotation_y(yaw)),
        ));
    }

    // 8. Tapered Curved Grass Tufts & Pointed Ivy Fronds (ZERO blocky rectangles!)
    let blade_mesh = meshes.add(build_tapered_grass_blade_mesh());
    let leaf_mesh = meshes.add(build_pointed_leaf_mesh());

    let grass_clusters: [(f32, f32, f32); 18] = [
        (-9.2, -1.0, 1.15),
        (-8.6, -3.8, 1.00),
        (-9.4, -7.0, 1.25),
        (-8.9, -11.2, 1.10),
        (-9.3, -15.8, 1.25),
        (-6.9, -1.0, 0.85),
        (-4.1, -2.9, 0.78),
        (9.2, -0.8, 1.15),
        (9.0, -7.2, 1.25),
        (9.3, -12.2, 1.20),
        (8.9, -17.0, 1.15),
        (3.8, -5.8, 0.82),
        (-3.9, -12.7, 0.90),
        (4.0, -13.3, 0.90),
        (-2.8, -14.2, 0.72),
        (3.2, -14.5, 0.75),
        (-5.8, -19.8, 1.25),
        (5.4, -19.8, 1.20),
    ];

    for (ci, &(cx, cz, scale)) in grass_clusters.iter().enumerate() {
        for b in 0..13 {
            let angle = (b as f32) * 0.51 + (ci as f32) * 1.13;
            let rad = (b % 4) as f32 * 0.15 * scale;
            let ox = cx + angle.cos() * rad;
            let oz = cz + angle.sin() * rad;
            let tilt_x = 0.12 + (b % 3) as f32 * 0.16;
            let h_scale = (0.62 + (b % 4) as f32 * 0.22) * scale;
            let mat = if (b + ci) % 3 == 0 {
                moss_bright.clone()
            } else {
                moss_dark.clone()
            };
            commands.spawn((
                Mesh3d(blade_mesh.clone()),
                MeshMaterial3d(mat),
                Transform::from_xyz(ox, 0.0, oz)
                    .with_rotation(Quat::from_euler(EulerRot::YXZ, angle, tilt_x, 0.0))
                    .with_scale(Vec3::new(scale, h_scale, scale)),
            ));
        }
    }

    let ivy_columns: [(f32, f32); 4] = [(-9.5, -1.6), (-9.5, -10.8), (9.5, -6.2), (9.5, -15.4)];
    for (ci, &(ix, iz)) in ivy_columns.iter().enumerate() {
        for step in 0..18 {
            let h = 0.35 + step as f32 * 0.28;
            let theta = step as f32 * 0.88 + ci as f32;
            let ox = ix + theta.cos() * 0.25;
            let oz = iz + theta.sin() * 0.25;
            let mat = if step % 3 == 0 {
                moss_bright.clone()
            } else {
                moss_dark.clone()
            };
            commands.spawn((
                Mesh3d(leaf_mesh.clone()),
                MeshMaterial3d(mat),
                Transform::from_xyz(ox, h, oz).with_rotation(Quat::from_euler(
                    EulerRot::YXZ,
                    theta,
                    0.55,
                    0.25,
                )),
            ));
        }
    }

    // 9. Soft Feathered Volumetric Sunbeam Shafts + 54 Drifting Golden Sunlit Dust Motes!
    let shaft_mesh = meshes.add(Rectangle::new(4.2, 16.5));
    for i in 0..4 {
        let z = -1.2 - i as f32 * 4.6;
        commands.spawn((
            Mesh3d(shaft_mesh.clone()),
            MeshMaterial3d(sunbeam_mat.clone()),
            Transform::from_xyz(2.6, 6.4, z)
                .with_rotation(Quat::from_rotation_z(0.46) * Quat::from_rotation_y(0.14)),
        ));
    }

    let mote_mesh = meshes.add(Sphere::new(0.024));
    for i in 0..54 {
        let fi = i as f32;
        let sx = -5.5 + ((fi * 3.71).sin() * 0.5 + 0.5) * 12.5;
        let sy = 1.1 + ((fi * 2.13).cos() * 0.5 + 0.5) * 6.4;
        let sz = -17.5 + ((fi * 1.47).sin() * 0.5 + 0.5) * 19.5;
        commands.spawn((
            Mesh3d(mote_mesh.clone()),
            MeshMaterial3d(dust_mote_mat.clone()),
            Transform::from_xyz(sx, sy, sz),
            DustMote {
                base_pos: Vec3::new(sx, sy, sz),
                phase: fi * 0.9,
                speed: 0.45 + (i % 5) as f32 * 0.14,
                amp: Vec3::new(0.32, 0.24, 0.28),
            },
        ));
    }

    // 10. Rich Sunlit Daylight Lighting (Dramatic Warm Afternoon Sun vs. Cool Atmospheric Sky)
    commands.insert_resource(AmbientLight {
        color: Color::srgb(0.55, 0.68, 0.80),
        brightness: 430.0,
    });

    commands.spawn((
        DirectionalLight {
            color: Color::srgb(1.0, 0.90, 0.70),
            illuminance: 28_500.0,
            shadows_enabled: true,
            ..default()
        },
        Transform::from_xyz(14.0, 18.0, 6.0).looking_at(Vec3::new(-1.0, 0.0, -5.0), Vec3::Y),
    ));

    // Cool sky bounce from the huge back factory window
    commands.spawn((
        PointLight {
            color: Color::srgb(0.70, 0.88, 0.99),
            intensity: 560_000.0,
            range: 30.0,
            shadows_enabled: false,
            ..default()
        },
        Transform::from_xyz(0.0, 6.5, -17.5),
    ));

    // Warm sunlit bounce light over central tricking court
    commands.spawn((
        PointLight {
            color: Color::srgb(1.0, 0.89, 0.70),
            intensity: 360_000.0,
            range: 20.0,
            shadows_enabled: false,
            ..default()
        },
        Transform::from_xyz(2.2, 4.4, -1.8),
    ));

    // Warm floor-bounce fill for clean portrait & face cel-shading
    commands.spawn((
        PointLight {
            color: Color::srgb(1.0, 0.92, 0.78),
            intensity: 390_000.0,
            range: 15.0,
            shadows_enabled: false,
            ..default()
        },
        Transform::from_xyz(1.2, 2.2, -2.8),
    ));
}
