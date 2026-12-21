use bevy::prelude::*;

use crate::shaders::{
    create_corrugated_container_texture, create_graffiti_wall_texture,
    create_warehouse_floor_texture, create_weathered_brick_wall_texture, painterly_mat,
    PainterlyMaterial,
};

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
    let container_red_tex = images.add(create_corrugated_container_texture([0.62, 0.22, 0.17]));
    let container_teal_tex = images.add(create_corrugated_container_texture([0.22, 0.36, 0.40]));

    let warm_rim = Vec4::new(1.0, 0.90, 0.68, 0.25);

    // 1. Painterly Warehouse Materials
    let floor_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.88,
        0.04,
        LinearRgba::BLACK,
        Vec4::new(1.0, 0.92, 0.76, 0.12),
        0.10,
        Some(floor_tex),
    ));
    let brick_wall_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.86,
        0.03,
        LinearRgba::BLACK,
        warm_rim,
        0.35,
        Some(brick_tex),
    ));
    let graffiti_left_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.82,
        0.03,
        LinearRgba::BLACK,
        warm_rim,
        0.38,
        Some(graffiti_left_tex),
    ));
    let graffiti_right_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.82,
        0.03,
        LinearRgba::BLACK,
        warm_rim,
        0.38,
        Some(graffiti_right_tex),
    ));
    let graffiti_back_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.84,
        0.03,
        LinearRgba::BLACK,
        warm_rim,
        0.35,
        Some(graffiti_back_tex),
    ));
    let rust_steel = materials.add(painterly_mat(
        Color::srgb(0.24, 0.19, 0.17),
        0.74,
        0.55,
        LinearRgba::BLACK,
        warm_rim,
        0.48,
        None,
    ));
    let concrete_plinth = materials.add(painterly_mat(
        Color::srgb(0.56, 0.55, 0.50),
        0.88,
        0.04,
        LinearRgba::BLACK,
        warm_rim,
        0.45,
        None,
    ));
    let container_red_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.72,
        0.35,
        LinearRgba::BLACK,
        warm_rim,
        0.52,
        Some(container_red_tex),
    ));
    let container_teal_mat = materials.add(painterly_mat(
        Color::WHITE,
        0.74,
        0.35,
        LinearRgba::BLACK,
        warm_rim,
        0.52,
        Some(container_teal_tex),
    ));
    let moss_dark = materials.add(painterly_mat(
        Color::srgb(0.22, 0.38, 0.16),
        0.92,
        0.0,
        LinearRgba::BLACK,
        Vec4::new(0.75, 0.95, 0.45, 0.35),
        0.42,
        None,
    ));
    let moss_bright = materials.add(painterly_mat(
        Color::srgb(0.42, 0.58, 0.20),
        0.90,
        0.0,
        LinearRgba::BLACK,
        Vec4::new(0.88, 0.98, 0.52, 0.40),
        0.40,
        None,
    ));
    // Bright sunlit sky panes behind tall industrial factory windows
    let window_sky_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgb(0.86, 0.94, 0.96),
        emissive: LinearRgba::rgb(1.45, 1.62, 1.58),
        unlit: true,
        ..default()
    });
    // Translucent golden-dust volumetric sunbeam shafts
    let sunbeam_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgba(1.0, 0.95, 0.80, 0.085),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        cull_mode: None,
        ..default()
    });

    // 2. Main Warehouse Floor (top surface at y = 0.0, tiled with UV repeat via multiple slabs)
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

    // 3. Parkour Obstacles (exact match with Rapier colliders in physics.rs)
    // Left Vault Block (-5.5, 0.55, -2.0): weathered teal industrial cargo crate
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(2.8, 1.1, 1.8))),
        MeshMaterial3d(container_teal_mat),
        Transform::from_xyz(-5.5, 0.55, -2.0),
    ));

    // Right Platform (6.0, 0.75, -3.5): weathered rusted red shipping container (Board 2 Image 3!)
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(4.4, 1.5, 4.4))),
        MeshMaterial3d(container_red_mat.clone()),
        Transform::from_xyz(6.0, 0.75, -3.5),
    ));
    // Upper visual container cap/ribs accent (non-colliding decorative rusted steel frame)
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(4.52, 0.12, 4.52))),
        MeshMaterial3d(rust_steel.clone()),
        Transform::from_xyz(6.0, 1.48, -3.5),
    ));

    // Back Center Balance Ledge (0.0, 0.35, -13.0): abandoned concrete machinery plinth (Board 2 Image 2!)
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(7.0, 0.7, 1.4))),
        MeshMaterial3d(concrete_plinth.clone()),
        Transform::from_xyz(0.0, 0.35, -13.0),
    ));
    // Industrial rusted steel anchor plates on the plinth
    for px in [-2.2_f32, 0.0, 2.2] {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(1.1, 0.06, 0.9))),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(px, 0.72, -13.0),
        ));
    }

    // 4. Left & Right Cathedral-like Warehouse Walls with Graffiti Murals + Tall Factory Windows
    let lower_wall_mesh = meshes.add(Cuboid::new(0.6, 4.6, 8.0));
    let upper_pier_mesh = meshes.add(Cuboid::new(0.65, 7.0, 1.3));
    let window_pane_mesh = meshes.add(Cuboid::new(0.08, 6.2, 6.6));
    let mullion_v_mesh = meshes.add(Cuboid::new(0.16, 6.4, 0.10));
    let mullion_h_mesh = meshes.add(Cuboid::new(0.16, 0.10, 6.7));

    for seg in 0..4 {
        let z = 3.0 - seg as f32 * 8.0;

        // Left wall (x = -10.5)
        commands.spawn((
            Mesh3d(lower_wall_mesh.clone()),
            MeshMaterial3d(graffiti_left_mat.clone()),
            Transform::from_xyz(-10.5, 2.3, z),
        ));
        commands.spawn((
            Mesh3d(upper_pier_mesh.clone()),
            MeshMaterial3d(brick_wall_mat.clone()),
            Transform::from_xyz(-10.5, 8.1, z - 4.0),
        ));
        // Tall left industrial window glowing with soft daylight
        commands.spawn((
            Mesh3d(window_pane_mesh.clone()),
            MeshMaterial3d(window_sky_mat.clone()),
            Transform::from_xyz(-10.75, 7.8, z),
        ));
        for mv in -2..=2 {
            commands.spawn((
                Mesh3d(mullion_v_mesh.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(-10.55, 7.8, z + mv as f32 * 1.35),
            ));
        }
        for mh in 0..4 {
            commands.spawn((
                Mesh3d(mullion_h_mesh.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(-10.55, 5.2 + mh as f32 * 1.65, z),
            ));
        }

        // Right wall (x = +10.5) — leave upper window open to let directional sunlight stream through mullions!
        commands.spawn((
            Mesh3d(lower_wall_mesh.clone()),
            MeshMaterial3d(graffiti_right_mat.clone()),
            Transform::from_xyz(10.5, 2.3, z),
        ));
        commands.spawn((
            Mesh3d(upper_pier_mesh.clone()),
            MeshMaterial3d(brick_wall_mat.clone()),
            Transform::from_xyz(10.5, 8.1, z - 4.0),
        ));
        // Right window steel mullions (open sky behind them so real directional sun casts grid shadows!)
        for mv in -2..=2 {
            commands.spawn((
                Mesh3d(mullion_v_mesh.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(10.5, 7.8, z + mv as f32 * 1.35),
            ));
        }
        for mh in 0..4 {
            commands.spawn((
                Mesh3d(mullion_h_mesh.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(10.5, 5.2 + mh as f32 * 1.65, z),
            ));
        }
    }

    // 5. Back Facade Wall (z = -21.0) with Massive Iconic Industrial Factory Window (Board 2 Image 2 & 4!)
    // Left & right weathered brick piers framing the big back window
    for x in [-7.6_f32, 7.6] {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(6.4, 12.0, 0.7))),
            MeshMaterial3d(brick_wall_mat.clone()),
            Transform::from_xyz(x, 6.0, -21.0),
        ));
    }
    // Lower back graffiti wall below the big window
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(9.2, 3.8, 0.7))),
        MeshMaterial3d(graffiti_back_mat.clone()),
        Transform::from_xyz(0.0, 1.9, -21.0),
    ));
    // Upper lintel above the big window
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(9.2, 1.8, 0.7))),
        MeshMaterial3d(rust_steel.clone()),
        Transform::from_xyz(0.0, 11.1, -21.0),
    ));
    // Massive glowing daylight back window + steel grid mullions
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(8.8, 6.6, 0.1))),
        MeshMaterial3d(window_sky_mat.clone()),
        Transform::from_xyz(0.0, 7.0, -21.35),
    ));
    for gx in -3..=3 {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(0.14, 6.6, 0.22))),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(gx as f32 * 1.4, 7.0, -21.1),
        ));
    }
    for gy in 0..4 {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(8.8, 0.14, 0.22))),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(0.0, 4.4 + gy as f32 * 1.65, -21.1),
        ));
    }

    // Front Enclosing End-Wall (z = +7.0) meeting side walls cleanly so 360° camera shots stay inside
    for x in [-7.6_f32, 7.6] {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(6.8, 12.0, 0.7))),
            MeshMaterial3d(brick_wall_mat.clone()),
            Transform::from_xyz(x, 6.0, 7.0),
        ));
    }
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(9.2, 4.2, 0.7))),
        MeshMaterial3d(graffiti_left_mat.clone()),
        Transform::from_xyz(0.0, 2.1, 7.0),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(8.8, 6.4, 0.1))),
        MeshMaterial3d(window_sky_mat.clone()),
        Transform::from_xyz(0.0, 7.2, 7.35),
    ));
    for gx in -3..=3 {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(0.14, 6.4, 0.22))),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(gx as f32 * 1.4, 7.2, 7.1),
        ));
    }

    // 6. Rusty Steel I-Beam Columns, Side Catwalk Beams & Overhead Skylight Roof Trusses
    let col_mesh = meshes.add(Cuboid::new(0.42, 11.6, 0.42));
    let truss_bottom_mesh = meshes.add(Cuboid::new(20.6, 0.34, 0.34));
    let truss_rafter_mesh = meshes.add(Cuboid::new(11.4, 0.26, 0.26));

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

    // 7. Overgrown Nature: Jagged Multi-Blade Grass Tufts & Climbing Leafy Ivy (Board 2 Images 1, 2, 4)
    let blade_mesh = meshes.add(Cuboid::new(0.07, 0.55, 0.02));
    let leaf_card_mesh = meshes.add(Cuboid::new(0.26, 0.22, 0.03));

    let grass_clusters: [(f32, f32, f32); 18] = [
        (-9.2, -1.0, 1.3),
        (-8.6, -3.8, 1.1),
        (-9.4, -7.0, 1.5),
        (-8.9, -11.2, 1.2),
        (-9.3, -15.8, 1.4),
        (-6.8, -1.1, 0.9),
        (-4.2, -2.9, 0.8),
        (9.2, -0.8, 1.3),
        (9.0, -7.2, 1.4),
        (9.3, -12.2, 1.4),
        (8.9, -17.0, 1.2),
        (3.8, -5.6, 0.9),
        (-4.0, -12.6, 1.0),
        (4.1, -13.3, 1.0),
        (-2.6, -7.8, 0.75),
        (3.2, -9.4, 0.8),
        (-5.8, -19.8, 1.4),
        (5.4, -19.8, 1.3),
    ];

    for (ci, &(cx, cz, scale)) in grass_clusters.iter().enumerate() {
        for b in 0..11 {
            let angle = (b as f32) * 0.58 + (ci as f32) * 1.1;
            let rad = (b % 4) as f32 * 0.16 * scale;
            let ox = cx + angle.cos() * rad;
            let oz = cz + angle.sin() * rad;
            let tilt_x = ((b % 3) as f32 - 1.0) * 0.34;
            let tilt_z = ((b % 5) as f32 - 2.0) * 0.16;
            let h_scale = (0.65 + (b % 4) as f32 * 0.22) * scale;
            let mat = if (b + ci) % 3 == 0 {
                moss_bright.clone()
            } else {
                moss_dark.clone()
            };
            commands.spawn((
                Mesh3d(blade_mesh.clone()),
                MeshMaterial3d(mat),
                Transform::from_xyz(ox, 0.22 * h_scale, oz)
                    .with_rotation(Quat::from_euler(EulerRot::YXZ, angle, tilt_x, tilt_z))
                    .with_scale(Vec3::new(scale, h_scale, scale)),
            ));
        }
    }

    // Climbing leafy ivy vines wrapping up rusty left & right steel columns
    let ivy_columns: [(f32, f32); 4] = [(-9.5, -1.6), (-9.5, -10.8), (9.5, -6.2), (9.5, -15.4)];
    for (ci, &(ix, iz)) in ivy_columns.iter().enumerate() {
        for step in 0..14 {
            let h = 0.4 + step as f32 * 0.32;
            let theta = step as f32 * 0.85 + ci as f32;
            let ox = ix + theta.cos() * 0.28;
            let oz = iz + theta.sin() * 0.28;
            let mat = if step % 3 == 0 {
                moss_bright.clone()
            } else {
                moss_dark.clone()
            };
            commands.spawn((
                Mesh3d(leaf_card_mesh.clone()),
                MeshMaterial3d(mat),
                Transform::from_xyz(ox, h, oz).with_rotation(Quat::from_euler(
                    EulerRot::YXZ,
                    theta,
                    0.45,
                    0.35,
                )),
            ));
        }
    }

    // 8. Volumetric-style Diagonal Daylight Sunbeam Shafts (Board 2 Image 3 & 4)
    let shaft_mesh = meshes.add(Cuboid::new(2.6, 15.0, 0.08));
    for i in 0..4 {
        let z = -1.5 - i as f32 * 4.5;
        commands.spawn((
            Mesh3d(shaft_mesh.clone()),
            MeshMaterial3d(sunbeam_mat.clone()),
            Transform::from_xyz(2.8, 6.2, z)
                .with_rotation(Quat::from_rotation_z(0.46) * Quat::from_rotation_y(0.15)),
        ));
    }

    // 9. Rich Sunlit Daylight Lighting (Dramatic Warm Sun Patches vs Cool Atmospheric Shadows)
    commands.insert_resource(AmbientLight {
        color: Color::srgb(0.56, 0.68, 0.78),
        brightness: 440.0,
    });

    // Strong warm afternoon sun streaming diagonally through the right skylights & roof trusses!
    commands.spawn((
        DirectionalLight {
            color: Color::srgb(1.0, 0.90, 0.70),
            illuminance: 27_000.0,
            shadows_enabled: true,
            ..default()
        },
        Transform::from_xyz(14.0, 18.0, 6.0).looking_at(Vec3::new(-1.0, 0.0, -5.0), Vec3::Y),
    ));

    // Soft cool skylight bounce from the huge back factory window
    commands.spawn((
        PointLight {
            color: Color::srgb(0.72, 0.88, 0.98),
            intensity: 540_000.0,
            range: 28.0,
            shadows_enabled: false,
            ..default()
        },
        Transform::from_xyz(0.0, 6.5, -17.5),
    ));

    // Warm sunlit bounce light near the center parkour runway so the character pops cleanly
    commands.spawn((
        PointLight {
            color: Color::srgb(1.0, 0.88, 0.68),
            intensity: 340_000.0,
            range: 18.0,
            shadows_enabled: false,
            ..default()
        },
        Transform::from_xyz(2.2, 4.2, -1.5),
    ));

    // Warm sunlit front-right floor-bounce fill so character portrait & face cel-shading glow warmly
    commands.spawn((
        PointLight {
            color: Color::srgb(1.0, 0.92, 0.78),
            intensity: 380_000.0,
            range: 14.0,
            shadows_enabled: false,
            ..default()
        },
        Transform::from_xyz(1.2, 2.2, -2.8),
    ));
}
