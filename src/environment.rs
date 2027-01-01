use bevy::{
    pbr::{CascadeShadowConfigBuilder, NotShadowCaster},
    prelude::*,
    render::{
        mesh::Indices, render_asset::RenderAssetUsages, render_resource::PrimitiveTopology,
        view::RenderLayers,
    },
};

use crate::{
    environment_smear::{CHARACTER_RENDER_LAYER, ENV_RENDER_LAYER},
    shaders::{
        create_caution_ramp_texture, create_corrugated_container_texture,
        create_graffiti_wall_texture, create_industrial_concrete_texture,
        create_painterly_sky_texture, create_soft_sunbeam_texture,
        create_warehouse_floor_texture, create_weathered_brick_wall_texture,
        create_wood_pallet_texture, painterly_mat, painterly_mat_tinted, PainterlyMaterial,
    },
};

/// Outer playable bounds of the 9-zone warehouse complex (78 m x 82 m = 6,396 m², ~10.9x original).
pub const WORLD_MIN_X: f32 = -39.0;
pub const WORLD_MAX_X: f32 = 39.0;
pub const WORLD_MIN_Z: f32 = -56.0;
pub const WORLD_MAX_Z: f32 = 26.0;

/// Barrels standing on the floor of the Central Main Hall (x, z, teal instead of ochre),
/// 0.92 m tall and 0.60 m wide. Exact 1:1 match with collision shapes in `physics.rs`.
pub const BARREL_SPOTS: [(f32, f32, bool); 5] = [
    (-8.6, -18.8, true),
    (-7.9, -19.2, false),
    (8.6, -18.5, false),
    (8.7, -10.8, true),
    (-8.8, 4.6, false),
];

/// Wooden pallets in the Central Main Hall (1.25 x 0.14 x 1.05 m), as (x, y, z, yaw).
pub fn pallets() -> impl Iterator<Item = (f32, f32, f32, f32)> {
    [(-8.2_f32, -16.8, 2), (8.2, -16.2, 3), (-8.4, -6.4, 1)]
        .into_iter()
        .flat_map(|(x, z, stack)| {
            (0..stack).map(move |s| (x, 0.07 + s as f32 * 0.15, z, 0.18 * (s as f32 + x)))
        })
}

/// Visual finish for shared static box geometry so physics colliders and rendered meshes stay 1:1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolidStyle {
    BrickWall,
    GraffitiLeft,
    GraffitiRight,
    GraffitiBack,
    Concrete,
    ContainerRed,
    ContainerTeal,
    ContainerOchre,
    RampDeck,
    WoodDeck,
    SteelColumn,
    SteelRail,
}

/// Single-source-of-truth static box specification shared by `physics.rs` and `environment.rs`.
#[derive(Clone, Copy, Debug)]
pub struct SolidBox {
    pub center: [f32; 3],
    pub size: [f32; 3],
    /// Rotation around world Y (rad), applied before local X pitch.
    pub yaw: f32,
    /// Rotation around local X (rad) for sloped ramps.
    pub pitch: f32,
    pub friction: f32,
    pub style: SolidStyle,
}

impl SolidBox {
    pub const fn axis(
        cx: f32,
        cy: f32,
        cz: f32,
        sx: f32,
        sy: f32,
        sz: f32,
        friction: f32,
        style: SolidStyle,
    ) -> Self {
        Self {
            center: [cx, cy, cz],
            size: [sx, sy, sz],
            yaw: 0.0,
            pitch: 0.0,
            friction,
            style,
        }
    }

    pub const fn sloped(
        cx: f32,
        cy: f32,
        cz: f32,
        sx: f32,
        sy: f32,
        sz: f32,
        yaw: f32,
        pitch: f32,
        friction: f32,
        style: SolidStyle,
    ) -> Self {
        Self {
            center: [cx, cy, cz],
            size: [sx, sy, sz],
            yaw,
            pitch,
            friction,
            style,
        }
    }
}

/// Visual finish for shared static cylinder colliders (barrels, bollards, boiler silos).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CylinderStyle {
    BarrelTeal,
    BarrelOchre,
    YellowBollard,
    BoilerSilo,
}

/// Single-source-of-truth static cylinder specification shared by `physics.rs` and `environment.rs`.
#[derive(Clone, Copy, Debug)]
pub struct SolidCylinder {
    pub center: [f32; 3],
    pub radius: f32,
    pub height: f32,
    pub friction: f32,
    pub style: CylinderStyle,
}

/// Partition walls of the Central Main Hall (`x = ±10.5`, `z = -21.0`, `z = +7.0`), carved with
/// massive open industrial freight portals linking into all 8 surrounding wings while keeping
/// every test wall face at its exact original coordinate (`x = ±10.2`, `z = -20.65`, `z = +6.65`).
pub fn core_partition_walls() -> Vec<SolidBox> {
    vec![
        // West partition (x = -10.5, inner face -10.2): open 7.2m freight portal at z in [-14.6, -7.4]
        SolidBox::axis(-10.5, 2.30, -0.20, 0.60, 4.60, 14.40, 0.35, SolidStyle::GraffitiLeft),
        SolidBox::axis(-10.5, 2.30, -17.80, 0.60, 4.60, 6.40, 0.35, SolidStyle::GraffitiLeft),
        // East partition (x = +10.5, inner face +10.2): open 9.2m workshop portal at z in [-17.4, -8.2]
        SolidBox::axis(10.5, 2.30, -0.60, 0.60, 4.60, 15.20, 0.35, SolidStyle::GraffitiRight),
        SolidBox::axis(10.5, 2.30, -19.20, 0.60, 4.60, 3.60, 0.35, SolidStyle::BrickWall),
        // North partition (z = -21.0, inner face -20.65): twin 5.4m portals at x in [-8.6,-3.2] & [+3.2,+8.6]
        SolidBox::axis(0.0, 2.30, -21.0, 6.40, 4.60, 0.70, 0.35, SolidStyle::GraffitiBack),
        SolidBox::axis(-9.70, 6.00, -21.0, 2.20, 12.00, 0.70, 0.35, SolidStyle::BrickWall),
        SolidBox::axis(9.70, 6.00, -21.0, 2.20, 12.00, 0.70, 0.35, SolidStyle::BrickWall),
        // South partition (z = +7.0, inner face +6.65): full-height 22m wall + clerestory window transom
        // collider (matches exact original (11.0, 6.0, 0.35) at (0, 6.0, 7.0) for Rapier determinism!)
        SolidBox::axis(0.0, 6.00, 7.0, 22.00, 12.00, 0.70, 0.35, SolidStyle::GraffitiBack),
    ]
}

/// Outer perimeter boundary walls enclosing the entire 78 m x 82 m industrial complex.
pub fn outer_perimeter_walls() -> Vec<SolidBox> {
    vec![
        // West outer brick facade (x = -39.0, inner face -38.6)
        SolidBox::axis(-39.0, 6.0, -15.0, 0.80, 12.0, 82.8, 0.35, SolidStyle::BrickWall),
        // East outer brick facade (x = +39.0, inner face +38.6)
        SolidBox::axis(39.0, 6.0, -15.0, 0.80, 12.0, 82.8, 0.35, SolidStyle::BrickWall),
        // North outer gable wall (z = -56.0, inner face -55.6)
        SolidBox::axis(0.0, 6.0, -56.0, 78.8, 12.0, 0.80, 0.35, SolidStyle::BrickWall),
        // South outer facade wall (z = +26.0, inner face +25.6)
        SolidBox::axis(0.0, 6.0, 26.0, 78.8, 12.0, 0.80, 0.35, SolidStyle::BrickWall),
    ]
}

/// Structural steel I-beam columns across the 8 surrounding warehouse wings (exact 1:1 colliders).
pub fn wing_columns() -> Vec<SolidBox> {
    let mut cols = Vec::new();
    // North High-Bay Crane Nave heavy steel columns (x = ±13.6, tall 15.8m nave)
    for &z in &[-26.0_f32, -33.0, -40.0, -47.0, -54.0] {
        for &x in &[-13.6_f32, 13.6] {
            cols.push(SolidBox::axis(x, 7.9, z, 0.56, 15.8, 0.56, 0.35, SolidStyle::SteelColumn));
        }
    }
    // West Container Canyon & NW Foundry structural columns (x = -25.0 & -37.8)
    for &z in &[-48.0_f32, -36.0, -24.0, -12.0, 0.0, 12.0, 24.0] {
        cols.push(SolidBox::axis(-37.8, 5.6, z, 0.46, 11.2, 0.46, 0.35, SolidStyle::SteelColumn));
    }
    for &z in &[-48.0_f32, -24.0, 12.0] {
        cols.push(SolidBox::axis(-25.0, 5.6, z, 0.46, 11.2, 0.46, 0.35, SolidStyle::SteelColumn));
    }
    // East Machine Shop Mezzanine & NE Mill structural columns (x = +21.0, +27.0, +37.8)
    for &z in &[-48.0_f32, -36.0, -24.0, -12.0, 0.0, 12.0, 24.0] {
        cols.push(SolidBox::axis(37.8, 5.8, z, 0.46, 11.6, 0.46, 0.35, SolidStyle::SteelColumn));
    }
    for &z in &[-19.5_f32, -11.5, -2.5, 5.5] {
        cols.push(SolidBox::axis(27.0, 5.8, z, 0.42, 11.6, 0.42, 0.35, SolidStyle::SteelColumn));
    }
    for &z in &[-10.8_f32, -3.2] {
        cols.push(SolidBox::axis(20.6, 1.35, z, 0.34, 2.70, 0.34, 0.35, SolidStyle::SteelColumn));
    }
    // South Loading Dock Plaza structural piers (x = ±13.6)
    for &z in &[13.5_f32, 23.5] {
        for &x in &[-13.6_f32, 13.6] {
            cols.push(SolidBox::axis(x, 5.1, z, 0.48, 10.2, 0.48, 0.35, SolidStyle::SteelColumn));
        }
    }
    cols
}

/// Designed 1:1 human-scale parkour obstacles, ramps, containers, mezzanines, wall-kick monoliths,
/// and loading docks across the 8 surrounding zones of the 10x warehouse complex.
pub fn complex_parkour_solids() -> Vec<SolidBox> {
    let mut s = Vec::new();
    let half_pi = std::f32::consts::FRAC_PI_2;
    let pi = std::f32::consts::PI;

    // -------------------------------------------------------------------------
    // ZONE 2: North High-Bay Turbine & Crane Nave (X: [-14,+14], Z: [-56,-21])
    // -------------------------------------------------------------------------
    // Central Raised Concrete Tricking Stage (11m x 12m, top y = 0.65m)
    s.push(SolidBox::axis(0.0, 0.325, -37.0, 11.0, 0.65, 12.0, 1.05, SolidStyle::Concrete));
    // Smooth wide South & North Access Ramps onto Tricking Stage (run 2.8m, rise 0.65m -> 13.1 deg)
    let stage_pitch = (0.65_f32 / 2.80).atan();
    let stage_len = (2.80_f32.hypot(0.65)) + 0.16;
    s.push(SolidBox::sloped(0.0, 0.25, -29.65, 4.8, 0.16, stage_len, 0.0, stage_pitch, 0.98, SolidStyle::RampDeck));
    s.push(SolidBox::sloped(0.0, 0.25, -44.35, 4.8, 0.16, stage_len, pi, stage_pitch, 0.98, SolidStyle::RampDeck));
    // Side step blocks flanking the central stage
    s.push(SolidBox::axis(-6.2, 0.17, -37.0, 1.4, 0.34, 3.8, 1.05, SolidStyle::Concrete));
    s.push(SolidBox::axis(6.2, 0.17, -37.0, 1.4, 0.34, 3.8, 1.05, SolidStyle::Concrete));
    // Long Nave Speed-Vault Steel Rails along East & West aprons
    s.push(SolidBox::axis(-9.6, 0.48, -37.0, 0.28, 0.96, 4.2, 0.95, SolidStyle::SteelRail));
    s.push(SolidBox::axis(9.6, 0.48, -37.0, 0.28, 0.96, 4.2, 0.95, SolidStyle::SteelRail));
    // Launch Kicker lined right off the Northwest Portal (-5.6, -26.2)
    let kick_pitch = 18.0_f32.to_radians();
    s.push(SolidBox::sloped(-5.6, 0.42, -25.8, 3.0, 0.22, 3.4, 0.0, kick_pitch, 0.95, SolidStyle::RampDeck));
    s.push(SolidBox::axis(-5.6, 0.46, -27.45, 3.0, 0.92, 0.48, 1.0, SolidStyle::Concrete));
    // North Gable Return Launch Kicker (+5.4, -49.5) facing South back toward Stage
    s.push(SolidBox::sloped(5.4, 0.42, -49.5, 3.0, 0.22, 3.4, pi, kick_pitch, 0.95, SolidStyle::RampDeck));
    s.push(SolidBox::axis(5.4, 0.46, -47.85, 3.0, 0.92, 0.48, 1.0, SolidStyle::Concrete));
    // Nave North-West Container Platform + Step-Up Block
    s.push(SolidBox::axis(-9.4, 0.75, -49.0, 4.2, 1.50, 6.4, 1.05, SolidStyle::ContainerTeal));
    s.push(SolidBox::axis(-9.4, 0.36, -45.1, 2.4, 0.72, 1.3, 1.05, SolidStyle::Concrete));

    // -------------------------------------------------------------------------
    // ZONE 3: West Freight & Container Canyon (X: [-39,-10.5], Z: [-21,+7])
    // -------------------------------------------------------------------------
    // Container W1 (Rust Red, top 1.5m) + gentle walkable South Ramp onto its roof!
    s.push(SolidBox::axis(-19.5, 0.75, -11.5, 3.2, 1.50, 8.4, 1.05, SolidStyle::ContainerRed));
    let w1_pitch = (1.50_f32 / 5.0).atan();
    let w1_len = 5.0_f32.hypot(1.50) + 0.16;
    s.push(SolidBox::sloped(-19.5, 0.66, -4.85, 3.0, 0.20, w1_len, 0.0, w1_pitch, 0.98, SolidStyle::RampDeck));
    // Stepped Mid-Crate (top 1.95m) & Timber Skybridge connecting W1 to taller W2 (top 2.4m)!
    s.push(SolidBox::axis(-23.5, 0.95, -10.5, 2.6, 1.90, 2.6, 1.05, SolidStyle::WoodDeck));
    s.push(SolidBox::axis(-23.5, 2.28, -14.2, 5.2, 0.24, 1.9, 1.02, SolidStyle::WoodDeck));
    // Container W2 (Tall Weathered Teal, top 2.4m)
    s.push(SolidBox::axis(-27.8, 1.20, -13.5, 3.4, 2.40, 8.8, 1.05, SolidStyle::ContainerTeal));
    // Container W3 (Ochre-Mustard, top 1.5m) framing the South Canyon Alley
    s.push(SolidBox::axis(-27.5, 0.75, 0.8, 8.2, 1.50, 3.2, 1.05, SolidStyle::ContainerOchre));
    s.push(SolidBox::axis(-22.7, 0.38, 0.8, 1.4, 0.76, 2.4, 1.05, SolidStyle::Concrete));
    // Canyon Floor Speed-Vault Rails & West Wall-Run Launch Bank
    s.push(SolidBox::axis(-15.2, 0.48, -1.8, 3.2, 0.96, 0.28, 0.95, SolidStyle::SteelRail));
    s.push(SolidBox::axis(-33.0, 0.48, -6.5, 0.28, 0.96, 3.6, 0.95, SolidStyle::SteelRail));
    s.push(SolidBox::axis(-35.6, 0.35, -13.5, 2.6, 0.70, 5.6, 1.05, SolidStyle::Concrete));

    // -------------------------------------------------------------------------
    // ZONE 4: East Machine Shop & Two-Level Mezzanine (X: [+10.5,+39], Z: [-21,+7])
    // -------------------------------------------------------------------------
    // Main Second-Story Mezzanine Gallery Deck (top y = 2.80m, clear 2.50m headroom below!)
    s.push(SolidBox::axis(32.5, 2.65, -7.0, 11.6, 0.30, 26.0, 1.02, SolidStyle::WoodDeck));
    // Cantilevered Overlook Balcony projecting West toward Central Hall (top y = 2.80m)
    s.push(SolidBox::axis(23.5, 2.65, -7.0, 6.4, 0.30, 8.4, 1.02, SolidStyle::WoodDeck));
    // South & North Wide Walkable Mezzanine Ramps (run 10.0m, rise 2.80m -> 15.6 deg!)
    let mez_pitch = (2.80_f32 / 10.0).atan();
    let mez_len = 10.0_f32.hypot(2.80) + 0.22;
    s.push(SolidBox::sloped(29.5, 1.28, 11.0, 3.8, 0.24, mez_len, 0.0, mez_pitch, 1.0, SolidStyle::RampDeck));
    s.push(SolidBox::sloped(29.5, 1.28, -25.0, 3.8, 0.24, mez_len, pi, mez_pitch, 1.0, SolidStyle::RampDeck));
    // Mezzanine upper deck tricking box & balance rail
    s.push(SolidBox::axis(34.5, 3.15, -7.0, 2.4, 0.70, 4.4, 1.05, SolidStyle::Concrete));
    // Ground-floor Machine Shop Turbine Pedestals & Vault Rail
    s.push(SolidBox::axis(17.2, 0.425, -13.8, 3.4, 0.85, 2.4, 1.05, SolidStyle::Concrete));
    s.push(SolidBox::axis(17.2, 0.425, -0.6, 3.4, 0.85, 2.4, 1.05, SolidStyle::Concrete));
    s.push(SolidBox::axis(16.0, 0.48, -7.2, 0.28, 0.96, 3.4, 0.95, SolidStyle::SteelRail));
    // Under-mezzanine industrial workbench plinth
    s.push(SolidBox::axis(34.2, 0.45, -12.0, 2.2, 0.90, 5.2, 1.05, SolidStyle::Concrete));

    // -------------------------------------------------------------------------
    // ZONE 5: Northwest Foundry Annex & Wall-Kick Alley (X: [-39,-14], Z: [-56,-21])
    // -------------------------------------------------------------------------
    // Twin Brick Wall-Kick / Tic-Tac Monoliths (5.8m clear alley between them!)
    s.push(SolidBox::axis(-21.5, 2.30, -34.0, 1.20, 4.60, 6.80, 0.45, SolidStyle::BrickWall));
    s.push(SolidBox::axis(-28.5, 2.30, -34.0, 1.20, 4.60, 6.80, 0.45, SolidStyle::BrickWall));
    // Stepped Concrete Foundry Terraces (0.7m -> 1.4m -> 2.1m cascading ledges!)
    s.push(SolidBox::axis(-32.0, 0.35, -45.0, 8.0, 0.70, 5.0, 1.05, SolidStyle::Concrete));
    s.push(SolidBox::axis(-32.0, 0.70, -49.5, 8.0, 1.40, 4.2, 1.05, SolidStyle::Concrete));
    s.push(SolidBox::axis(-32.0, 1.05, -53.2, 8.0, 2.10, 3.4, 1.05, SolidStyle::Concrete));
    // Ramp descending East from the 1.4m Foundry Terrace toward the North Nave
    let f_pitch = (1.40_f32 / 4.8).atan();
    let f_len = 4.8_f32.hypot(1.40) + 0.16;
    s.push(SolidBox::sloped(-25.6, 0.62, -49.5, 3.2, 0.20, f_len, -half_pi, f_pitch, 0.98, SolidStyle::RampDeck));
    // Foundry Container Bridge Box
    s.push(SolidBox::axis(-19.5, 0.75, -46.5, 3.2, 1.50, 6.6, 1.05, SolidStyle::ContainerRed));

    // -------------------------------------------------------------------------
    // ZONE 6: Northeast Timber Mill & Rail Garden (X: [+14,+39], Z: [-56,-21])
    // -------------------------------------------------------------------------
    // Parallel Speed-Vault Rail Lane
    s.push(SolidBox::axis(18.0, 0.48, -32.0, 4.2, 0.96, 0.28, 0.95, SolidStyle::SteelRail));
    s.push(SolidBox::axis(18.0, 0.48, -37.5, 4.2, 0.96, 0.28, 0.95, SolidStyle::SteelRail));
    // Precision Concrete Plinth Stepping-Stone Circuit (0.55m -> 0.85m -> 1.15m -> 0.85m -> 0.55m)
    s.push(SolidBox::axis(23.2, 0.275, -33.5, 2.4, 0.55, 2.2, 1.05, SolidStyle::Concrete));
    s.push(SolidBox::axis(23.2, 0.425, -37.5, 2.4, 0.85, 2.2, 1.05, SolidStyle::Concrete));
    s.push(SolidBox::axis(23.2, 0.575, -41.5, 2.4, 1.15, 2.2, 1.05, SolidStyle::Concrete));
    s.push(SolidBox::axis(23.2, 0.425, -45.5, 2.4, 0.85, 2.2, 1.05, SolidStyle::Concrete));
    s.push(SolidBox::axis(23.2, 0.275, -49.5, 2.4, 0.55, 2.2, 1.05, SolidStyle::Concrete));
    // Double-sided A-Frame Launch Spine in NE open floor
    let af_pitch = 17.0_f32.to_radians();
    s.push(SolidBox::sloped(31.5, 0.45, -42.5, 3.6, 0.20, 3.4, 0.0, af_pitch, 0.96, SolidStyle::RampDeck));
    s.push(SolidBox::sloped(31.5, 0.45, -45.8, 3.6, 0.20, 3.4, pi, af_pitch, 0.96, SolidStyle::RampDeck));
    s.push(SolidBox::axis(31.5, 0.49, -44.15, 3.6, 0.98, 0.90, 1.02, SolidStyle::Concrete));
    // Lumber Storage Stack & Container along NE outer wall
    s.push(SolidBox::axis(35.0, 0.75, -35.5, 3.2, 1.50, 7.2, 1.05, SolidStyle::ContainerOchre));

    // -------------------------------------------------------------------------
    // ZONE 7: South Covered Loading Dock & Ramp Plaza (X: [-14,+14], Z: [+7,+26])
    // -------------------------------------------------------------------------
    // West & East Elevated Concrete Truck-Loading Docks (top y = 1.15m)
    s.push(SolidBox::axis(-8.6, 0.575, 20.5, 9.6, 1.15, 8.6, 1.05, SolidStyle::Concrete));
    s.push(SolidBox::axis(8.6, 0.575, 20.5, 9.6, 1.15, 8.6, 1.05, SolidStyle::Concrete));
    // Smooth wide concrete freight ramps facing North toward Central Hall Portals (14.3 deg)
    let dock_pitch = (1.15_f32 / 4.5).atan();
    let dock_len = 4.5_f32.hypot(1.15) + 0.16;
    s.push(SolidBox::sloped(-7.4, 0.50, 14.0, 3.8, 0.20, dock_len, pi, dock_pitch, 1.0, SolidStyle::RampDeck));
    s.push(SolidBox::sloped(7.4, 0.50, 14.0, 3.8, 0.20, dock_len, pi, dock_pitch, 1.0, SolidStyle::RampDeck));
    // Central Plaza Concrete Tricking Box & Dock Speed-Vault Rail
    s.push(SolidBox::axis(0.0, 0.36, 13.0, 3.8, 0.72, 1.5, 1.05, SolidStyle::Concrete));
    s.push(SolidBox::axis(0.0, 0.48, 21.0, 3.6, 0.96, 0.28, 0.95, SolidStyle::SteelRail));

    // -------------------------------------------------------------------------
    // ZONE 8: Southwest Storage & Crate Labyrinth (X: [-39,-14], Z: [+7,+26])
    // -------------------------------------------------------------------------
    // Cascading Cargo Crate Ascent (0.65m -> 1.30m -> 1.95m -> 2.55m)
    s.push(SolidBox::axis(-23.5, 0.325, 13.5, 3.0, 0.65, 2.8, 1.05, SolidStyle::WoodDeck));
    s.push(SolidBox::axis(-27.0, 0.65, 14.2, 3.2, 1.30, 3.0, 1.05, SolidStyle::ContainerTeal));
    s.push(SolidBox::axis(-30.8, 0.975, 15.0, 3.2, 1.95, 3.2, 1.05, SolidStyle::WoodDeck));
    s.push(SolidBox::axis(-34.6, 1.275, 15.8, 3.4, 2.55, 3.8, 1.05, SolidStyle::ContainerRed));
    // Launch Ramp shooting straight North into the West Container Canyon
    s.push(SolidBox::sloped(-19.5, 0.42, 16.5, 3.0, 0.22, 3.4, 0.0, kick_pitch, 0.96, SolidStyle::RampDeck));
    s.push(SolidBox::axis(-19.5, 0.46, 14.85, 3.0, 0.92, 0.48, 1.0, SolidStyle::Concrete));
    // Low SW concrete vault block
    s.push(SolidBox::axis(-26.5, 0.38, 21.5, 5.2, 0.76, 1.8, 1.05, SolidStyle::Concrete));

    // -------------------------------------------------------------------------
    // ZONE 9: Southeast Boiler Room & Ramp Flow Bay (X: [+14,+39], Z: [+7,+26])
    // -------------------------------------------------------------------------
    // Low machinery pads & concrete vault flow boxes leading onto the East Mezzanine South Ramp
    s.push(SolidBox::axis(20.5, 0.40, 14.0, 3.6, 0.80, 2.2, 1.05, SolidStyle::Concrete));
    s.push(SolidBox::axis(20.5, 0.48, 20.5, 3.4, 0.96, 0.28, 0.95, SolidStyle::SteelRail));
    s.push(SolidBox::axis(24.5, 0.36, 22.0, 3.2, 0.72, 2.4, 1.05, SolidStyle::Concrete));

    s
}

/// Static cylindrical props across the surrounding 8 wings (industrial boiler silos, safety bollards, barrels).
pub fn complex_cylinders() -> Vec<SolidCylinder> {
    vec![
        // Southeast Boiler Room tall riveted steel silos (Zone 9)
        SolidCylinder { center: [34.4, 3.2, 19.6], radius: 1.55, height: 6.4, friction: 0.5, style: CylinderStyle::BoilerSilo },
        SolidCylinder { center: [34.4, 3.2, 14.4], radius: 1.55, height: 6.4, friction: 0.5, style: CylinderStyle::BoilerSilo },
        SolidCylinder { center: [29.4, 2.8, 21.2], radius: 1.35, height: 5.6, friction: 0.5, style: CylinderStyle::BoilerSilo },
        // South Loading Dock Plaza yellow steel safety bollards (Zone 7)
        SolidCylinder { center: [-3.4, 0.46, 16.4], radius: 0.16, height: 0.92, friction: 0.6, style: CylinderStyle::YellowBollard },
        SolidCylinder { center: [3.4, 0.46, 16.4], radius: 0.16, height: 0.92, friction: 0.6, style: CylinderStyle::YellowBollard },
        SolidCylinder { center: [-3.4, 0.46, 23.6], radius: 0.16, height: 0.92, friction: 0.6, style: CylinderStyle::YellowBollard },
        SolidCylinder { center: [3.4, 0.46, 23.6], radius: 0.16, height: 0.92, friction: 0.6, style: CylinderStyle::YellowBollard },
        // Industrial oil drums tucked into outer wing corners
        SolidCylinder { center: [-36.2, 0.46, 22.8], radius: 0.30, height: 0.92, friction: 0.6, style: CylinderStyle::BarrelTeal },
        SolidCylinder { center: [-35.5, 0.46, 23.2], radius: 0.30, height: 0.92, friction: 0.6, style: CylinderStyle::BarrelOchre },
        SolidCylinder { center: [-36.0, 0.46, -24.5], radius: 0.30, height: 0.92, friction: 0.6, style: CylinderStyle::BarrelOchre },
        SolidCylinder { center: [12.2, 0.46, -53.2], radius: 0.30, height: 0.92, friction: 0.6, style: CylinderStyle::BarrelTeal },
        SolidCylinder { center: [11.5, 0.46, -53.6], radius: 0.30, height: 0.92, friction: 0.6, style: CylinderStyle::BarrelOchre },
        SolidCylinder { center: [36.2, 0.46, -25.2], radius: 0.30, height: 0.92, friction: 0.6, style: CylinderStyle::BarrelTeal },
    ]
}

/// Floating golden sunlit dust mote drifting gently through the warehouse light shafts.
#[derive(Component)]
pub struct DustMote {
    pub base_pos: Vec3,
    pub phase: f32,
    pub speed: f32,
    pub amp: Vec3,
}

/// Builds a box with true proportional world-space UVs (`1.0 UV = tile_m` meters) on all 6 faces
/// so bricks, concrete slabs, and murals never stretch on long 20–80 m warehouse walls.
fn build_world_uv_box_mesh(sx: f32, sy: f32, sz: f32, tile_m: f32) -> Mesh {
    let hx = sx * 0.5;
    let hy = sy * 0.5;
    let hz = sz * 0.5;
    let inv = 1.0 / tile_m.max(0.05);

    let mut positions: Vec<[f32; 3]> = Vec::with_capacity(24);
    let mut normals: Vec<[f32; 3]> = Vec::with_capacity(24);
    let mut uvs: Vec<[f32; 2]> = Vec::with_capacity(24);
    let mut indices: Vec<u32> = Vec::with_capacity(36);

    let mut face = |verts: [[f32; 3]; 4], n: [f32; 3], u_len: f32, v_len: f32, flip_v: bool| {
        let base = positions.len() as u32;
        positions.extend_from_slice(&verts);
        normals.extend_from_slice(&[n, n, n, n]);
        let (v_bot, v_top) = if flip_v { (v_len * inv, 0.0) } else { (0.0, v_len * inv) };
        uvs.extend_from_slice(&[
            [0.0, v_bot],
            [u_len * inv, v_bot],
            [u_len * inv, v_top],
            [0.0, v_top],
        ]);
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    };

    face([[-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz]], [0.0, 0.0, 1.0], sx, sy, true);
    face([[hx, -hy, -hz], [-hx, -hy, -hz], [-hx, hy, -hz], [hx, hy, -hz]], [0.0, 0.0, -1.0], sx, sy, true);
    face([[hx, -hy, hz], [hx, -hy, -hz], [hx, hy, -hz], [hx, hy, hz]], [1.0, 0.0, 0.0], sz, sy, true);
    face([[-hx, -hy, -hz], [-hx, -hy, hz], [-hx, hy, hz], [-hx, hy, -hz]], [-1.0, 0.0, 0.0], sz, sy, true);
    face([[-hx, hy, hz], [hx, hy, hz], [hx, hy, -hz], [-hx, hy, -hz]], [0.0, 1.0, 0.0], sx, sz, false);
    face([[-hx, -hy, -hz], [hx, -hy, -hz], [hx, -hy, hz], [-hx, -hy, hz]], [0.0, -1.0, 0.0], sx, sz, false);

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

/// Builds a thin 1:1 non-repeating right-side-up UV panel box for bespoke street-art murals.
fn build_mural_panel_mesh(sx: f32, sy: f32, sz: f32) -> Mesh {
    let hx = sx * 0.5;
    let hy = sy * 0.5;
    let hz = sz * 0.5;
    let mut positions: Vec<[f32; 3]> = Vec::with_capacity(24);
    let mut normals: Vec<[f32; 3]> = Vec::with_capacity(24);
    let mut uvs: Vec<[f32; 2]> = Vec::with_capacity(24);
    let mut indices: Vec<u32> = Vec::with_capacity(36);
    let mut face = |verts: [[f32; 3]; 4], n: [f32; 3]| {
        let base = positions.len() as u32;
        positions.extend_from_slice(&verts);
        normals.extend_from_slice(&[n, n, n, n]);
        uvs.extend_from_slice(&[[0.0, 1.0], [1.0, 1.0], [1.0, 0.0], [0.0, 0.0]]);
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    };
    face([[-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz]], [0.0, 0.0, 1.0]);
    face([[hx, -hy, -hz], [-hx, -hy, -hz], [-hx, hy, -hz], [hx, hy, -hz]], [0.0, 0.0, -1.0]);
    face([[hx, -hy, hz], [hx, -hy, -hz], [hx, hy, -hz], [hx, hy, hz]], [1.0, 0.0, 0.0]);
    face([[-hx, -hy, -hz], [-hx, -hy, hz], [-hx, hy, hz], [-hx, hy, -hz]], [-1.0, 0.0, 0.0]);
    face([[-hx, hy, hz], [hx, hy, hz], [hx, hy, -hz], [-hx, hy, -hz]], [0.0, 1.0, 0.0]);
    face([[-hx, -hy, -hz], [hx, -hy, -hz], [hx, -hy, hz], [-hx, -hy, hz]], [0.0, -1.0, 0.0]);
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

/// Builds a solid concrete trapezoidal/triangular under-ramp wedge directly beneath a sloped ramp
/// deck (in the ramp's yaw-rotated ground-level frame, spanning local Z from `-half_run` high end
/// to `+half_run` low end, down to `y = 0.0`).
fn build_ramp_wedge_mesh(width: f32, half_run: f32, y_high: f32, y_low: f32) -> Mesh {
    let hw = width * 0.5;
    let yh = y_high.max(0.06);
    let yl = y_low.max(0.02);
    let inv = 1.0 / 3.0;

    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut normals: Vec<[f32; 3]> = Vec::new();
    let mut uvs: Vec<[f32; 2]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();

    let mut quad = |p0: [f32; 3], p1: [f32; 3], p2: [f32; 3], p3: [f32; 3], n: [f32; 3], u: f32, v: f32| {
        let base = positions.len() as u32;
        positions.extend_from_slice(&[p0, p1, p2, p3]);
        normals.extend_from_slice(&[n, n, n, n]);
        uvs.extend_from_slice(&[[0.0, v * inv], [u * inv, v * inv], [u * inv, 0.0], [0.0, 0.0]]);
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    };

    quad([hw, 0.0, -half_run], [-hw, 0.0, -half_run], [-hw, yh, -half_run], [hw, yh, -half_run], [0.0, 0.0, -1.0], width, yh);
    quad([-hw, 0.0, half_run], [hw, 0.0, half_run], [hw, yl, half_run], [-hw, yl, half_run], [0.0, 0.0, 1.0], width, yl);
    quad([hw, 0.0, half_run], [hw, 0.0, -half_run], [hw, yh, -half_run], [hw, yl, half_run], [1.0, 0.0, 0.0], half_run * 2.0, yh);
    quad([-hw, 0.0, -half_run], [-hw, 0.0, half_run], [-hw, yl, half_run], [-hw, yh, -half_run], [-1.0, 0.0, 0.0], half_run * 2.0, yh);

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

/// Tapered, gently curving multi-segment reclaimed warehouse grass blade.
fn build_tapered_grass_blade_mesh() -> Mesh {
    let positions: Vec<[f32; 3]> = vec![
        [-0.036, 0.00, 0.00],
        [0.036, 0.00, 0.00],
        [-0.028, 0.22, 0.02],
        [0.028, 0.22, 0.02],
        [-0.014, 0.44, 0.07],
        [0.014, 0.44, 0.07],
        [0.000, 0.62, 0.14],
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

/// Crisp pointed ivy leaf frond mesh for creeping warehouse column vines.
fn build_pointed_leaf_mesh() -> Mesh {
    let positions: Vec<[f32; 3]> = vec![
        [0.0, 0.0, 0.0],
        [-0.12, 0.10, 0.02],
        [0.12, 0.10, 0.02],
        [0.0, 0.28, 0.06],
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
    // -------------------------------------------------------------------------
    // 1. Hand-Painted Broad-Brush Gouache Industrial Warehouse Textures
    // -------------------------------------------------------------------------
    let floor_tex = images.add(create_warehouse_floor_texture());
    let brick_tex = images.add(create_weathered_brick_wall_texture(71));
    let brick_warm_tex = images.add(create_weathered_brick_wall_texture(149));
    let concrete_tex = images.add(create_industrial_concrete_texture(31));
    let graffiti_left_tex = images.add(create_graffiti_wall_texture(17));
    let graffiti_right_tex = images.add(create_graffiti_wall_texture(93));
    let graffiti_back_tex = images.add(create_graffiti_wall_texture(211));
    let container_red_tex = images.add(create_corrugated_container_texture([0.66, 0.27, 0.21]));
    let container_teal_tex = images.add(create_corrugated_container_texture([0.24, 0.44, 0.48]));
    let container_ochre_tex = images.add(create_corrugated_container_texture([0.74, 0.56, 0.26]));
    let ramp_tex = images.add(create_caution_ramp_texture());
    let pallet_tex = images.add(create_wood_pallet_texture());
    let sunbeam_tex = images.add(create_soft_sunbeam_texture());
    let sky_tex = images.add(create_painterly_sky_texture());

    // Cool luminous atmospheric slate-periwinkle warehouse shadows + warm sunlit golden rim
    let wh_shadow = Vec4::new(0.36, 0.43, 0.66, 0.26);
    let steel_shadow = Vec4::new(0.28, 0.34, 0.52, 0.18);
    let warm_rim = Vec4::new(1.0, 0.91, 0.72, 0.26);

    // -------------------------------------------------------------------------
    // 2. Cohesive Painterly Gouache Warehouse Materials (Zero Black Ink Outlines!)
    // -------------------------------------------------------------------------
    let floor_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.92, 0.90, 0.87),
        0.92,
        0.02,
        LinearRgba::BLACK,
        Vec4::new(1.0, 0.93, 0.76, 0.10),
        wh_shadow,
        0.20,
        0.20,
        Some(floor_tex),
    ));
    let brick_wall_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.94, 0.90, 0.86),
        0.92,
        0.02,
        LinearRgba::BLACK,
        warm_rim,
        wh_shadow,
        0.24,
        0.22,
        Some(brick_tex),
    ));
    let brick_warm_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.92, 0.86, 0.80),
        0.92,
        0.02,
        LinearRgba::BLACK,
        warm_rim,
        wh_shadow,
        0.24,
        0.22,
        Some(brick_warm_tex),
    ));
    let concrete_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.88, 0.86, 0.83),
        0.92,
        0.02,
        LinearRgba::BLACK,
        warm_rim,
        wh_shadow,
        0.22,
        0.20,
        Some(concrete_tex),
    ));
    let graffiti_left_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.94, 0.92, 0.88),
        0.90,
        0.02,
        LinearRgba::BLACK,
        warm_rim,
        wh_shadow,
        0.22,
        0.22,
        Some(graffiti_left_tex),
    ));
    let graffiti_right_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.94, 0.92, 0.88),
        0.90,
        0.02,
        LinearRgba::BLACK,
        warm_rim,
        wh_shadow,
        0.22,
        0.22,
        Some(graffiti_right_tex),
    ));
    let graffiti_back_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.94, 0.92, 0.88),
        0.90,
        0.02,
        LinearRgba::BLACK,
        warm_rim,
        wh_shadow,
        0.22,
        0.22,
        Some(graffiti_back_tex),
    ));
    let rust_steel = materials.add(painterly_mat_tinted(
        Color::srgb(0.28, 0.26, 0.27),
        0.84,
        0.28,
        LinearRgba::BLACK,
        warm_rim,
        steel_shadow,
        0.22,
        0.18,
        None,
    ));
    let oxide_red_steel = materials.add(painterly_mat_tinted(
        Color::srgb(0.46, 0.25, 0.21),
        0.86,
        0.24,
        LinearRgba::BLACK,
        warm_rim,
        steel_shadow,
        0.24,
        0.20,
        None,
    ));
    let roof_slate_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.32, 0.36, 0.43),
        0.92,
        0.12,
        LinearRgba::BLACK,
        Vec4::new(0.84, 0.90, 1.0, 0.14),
        steel_shadow,
        0.22,
        0.14,
        None,
    ));
    let crane_yellow = materials.add(painterly_mat_tinted(
        Color::srgb(0.88, 0.66, 0.22),
        0.82,
        0.20,
        LinearRgba::BLACK,
        Vec4::new(1.0, 0.95, 0.76, 0.34),
        wh_shadow,
        0.22,
        0.22,
        None,
    ));
    let rail_gold = materials.add(painterly_mat_tinted(
        Color::srgb(0.92, 0.69, 0.22),
        0.74,
        0.24,
        LinearRgba::BLACK,
        Vec4::new(1.0, 0.95, 0.78, 0.36),
        wh_shadow,
        0.18,
        0.22,
        None,
    ));
    let container_red_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.94, 0.90, 0.88),
        0.88,
        0.16,
        LinearRgba::BLACK,
        warm_rim,
        wh_shadow,
        0.22,
        0.22,
        Some(container_red_tex),
    ));
    let container_teal_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.92, 0.94, 0.94),
        0.88,
        0.16,
        LinearRgba::BLACK,
        warm_rim,
        wh_shadow,
        0.22,
        0.22,
        Some(container_teal_tex),
    ));
    let container_ochre_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.94, 0.92, 0.88),
        0.88,
        0.16,
        LinearRgba::BLACK,
        warm_rim,
        wh_shadow,
        0.22,
        0.22,
        Some(container_ochre_tex),
    ));
    let ramp_deck_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.94, 0.92, 0.90),
        0.88,
        0.08,
        LinearRgba::BLACK,
        warm_rim,
        wh_shadow,
        0.20,
        0.20,
        Some(ramp_tex),
    ));
    let pallet_mat = materials.add(painterly_mat(
        Color::srgb(0.90, 0.84, 0.76),
        0.92,
        0.02,
        LinearRgba::BLACK,
        warm_rim,
        0.0,
        Some(pallet_tex),
    ));
    let barrel_teal = materials.add(painterly_mat_tinted(
        Color::srgb(0.24, 0.48, 0.54),
        0.82,
        0.20,
        LinearRgba::BLACK,
        warm_rim,
        wh_shadow,
        0.20,
        0.20,
        None,
    ));
    let barrel_ochre = materials.add(painterly_mat_tinted(
        Color::srgb(0.76, 0.48, 0.22),
        0.84,
        0.16,
        LinearRgba::BLACK,
        warm_rim,
        wh_shadow,
        0.20,
        0.20,
        None,
    ));
    let silo_steel_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.46, 0.50, 0.54),
        0.84,
        0.26,
        LinearRgba::BLACK,
        warm_rim,
        steel_shadow,
        0.24,
        0.18,
        None,
    ));
    let court_line_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.86, 0.78, 0.56),
        0.94,
        0.0,
        LinearRgba::BLACK,
        Vec4::ZERO,
        wh_shadow,
        0.16,
        0.10,
        None,
    ));
    let safety_line_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.88, 0.66, 0.24),
        0.92,
        0.0,
        LinearRgba::BLACK,
        Vec4::ZERO,
        wh_shadow,
        0.16,
        0.12,
        None,
    ));
    let moss_bright = materials.add(painterly_mat_tinted(
        Color::srgb(0.42, 0.64, 0.34),
        0.94,
        0.0,
        LinearRgba::BLACK,
        Vec4::new(0.88, 0.94, 0.52, 0.22),
        Vec4::new(0.24, 0.40, 0.46, 0.16),
        0.20,
        0.16,
        None,
    ));
    let moss_dark = materials.add(painterly_mat_tinted(
        Color::srgb(0.26, 0.45, 0.28),
        0.95,
        0.0,
        LinearRgba::BLACK,
        Vec4::new(0.76, 0.88, 0.50, 0.16),
        Vec4::new(0.20, 0.34, 0.44, 0.16),
        0.20,
        0.14,
        None,
    ));
    let lamp_glow_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.94, 0.78),
        emissive: LinearRgba::rgb(4.2, 3.0, 1.5),
        unlit: true,
        ..default()
    });
    let sunbeam_mat = std_materials.add(StandardMaterial {
        base_color: Color::WHITE,
        base_color_texture: Some(sunbeam_tex),
        emissive: LinearRgba::rgb(1.15, 0.92, 0.55),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        double_sided: true,
        cull_mode: None,
        ..default()
    });
    let dust_mote_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgba(1.0, 0.94, 0.76, 0.65),
        emissive: LinearRgba::rgb(1.8, 1.45, 0.85),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        ..default()
    });
    let sky_dome_mat = std_materials.add(StandardMaterial {
        base_color: Color::WHITE,
        base_color_texture: Some(sky_tex),
        unlit: true,
        cull_mode: None,
        double_sided: true,
        ..default()
    });
    let distant_factory_mat = materials.add(painterly_mat_tinted(
        Color::srgb(0.62, 0.67, 0.76),
        0.95,
        0.0,
        LinearRgba::BLACK,
        Vec4::new(0.95, 0.92, 0.80, 0.14),
        Vec4::new(0.46, 0.54, 0.72, 0.18),
        0.22,
        0.10,
        None,
    ));

    // -------------------------------------------------------------------------
    // 3. Painterly Sky Dome & Distant Industrial Waterfront Skyline (Outside Windows!)
    // -------------------------------------------------------------------------
    commands.spawn((
        Mesh3d(meshes.add(Sphere::new(190.0).mesh().uv(36, 20))),
        MeshMaterial3d(sky_dome_mat),
        Transform::from_xyz(0.0, -4.0, -15.0),
        NotShadowCaster,
    ));
    // Distant silhouetted brick mills, water towers & smokestacks beyond the huge factory windows
    let skyline_blocks: [(f32, f32, f32, f32, f32); 12] = [
        (-62.0, -28.0, 14.0, 18.0, 26.0),
        (-58.0, 6.0, 12.0, 14.0, 20.0),
        (-64.0, -56.0, 16.0, 22.0, 18.0),
        (62.0, -34.0, 14.0, 16.0, 24.0),
        (60.0, 4.0, 12.0, 13.0, 22.0),
        (64.0, -58.0, 18.0, 20.0, 16.0),
        (-24.0, -82.0, 22.0, 19.0, 14.0),
        (6.0, -86.0, 26.0, 24.0, 16.0),
        (32.0, -80.0, 18.0, 17.0, 14.0),
        (-20.0, 52.0, 20.0, 15.0, 14.0),
        (16.0, 54.0, 24.0, 18.0, 14.0),
        (46.0, 48.0, 14.0, 13.0, 14.0),
    ];
    for &(sx, sz, w, h, d) in &skyline_blocks {
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(w, h, d))),
            MeshMaterial3d(distant_factory_mat.clone()),
            Transform::from_xyz(sx, h * 0.5 - 0.5, sz),
            NotShadowCaster,
        ));
    }
    let stack_mesh = meshes.add(Cylinder::new(1.3, 34.0));
    for &(sx, sz) in &[(-58.0_f32, -42.0), (-12.0, -84.0), (24.0, -82.0), (58.0, -18.0)] {
        commands.spawn((
            Mesh3d(stack_mesh.clone()),
            MeshMaterial3d(distant_factory_mat.clone()),
            Transform::from_xyz(sx, 16.5, sz),
            NotShadowCaster,
        ));
    }

    // Shared reusable primitive handles (eliminates ~220 duplicate GPU mesh buffers!)
    let unit_cube = meshes.add(Cuboid::new(1.0, 1.0, 1.0));
    let rail_meshes = RailMeshes {
        top_unit: meshes.add(Cylinder::new(0.055, 1.0)),
        mid_unit: meshes.add(Cuboid::new(1.0, 0.06, 0.06)),
        leg: meshes.add(Cylinder::new(0.048, 0.92)),
        foot: meshes.add(Cuboid::new(0.28, 0.05, 0.28)),
    };

    // -------------------------------------------------------------------------
    // 4. Vast 78 m x 82 m Sunlit Concrete Warehouse Floor + Zone Lane Markings
    // -------------------------------------------------------------------------
    // World-space proportional UVs (1 tile = 6.0 m) across the entire 78 m x 82 m complex!
    commands.spawn((
        Mesh3d(meshes.add(build_world_uv_box_mesh(80.0, 0.40, 84.0, 6.0))),
        MeshMaterial3d(floor_mat),
        Transform::from_xyz(0.0, -0.20, -15.0),
        NotShadowCaster,
    ));

    // Painted warehouse floor markings (raised +0.012m to eliminate WebGL2 z-fighting!)
    // Central Main Hall tricking court lines
    for &lx in &[-8.6_f32, 8.6] {
        commands.spawn((
            Mesh3d(unit_cube.clone()),
            MeshMaterial3d(court_line_mat.clone()),
            Transform::from_xyz(lx, 0.012, -7.0).with_scale(Vec3::new(0.14, 0.008, 25.0)),
            NotShadowCaster,
        ));
    }
    for &lz in &[-19.2_f32, 5.2] {
        commands.spawn((
            Mesh3d(unit_cube.clone()),
            MeshMaterial3d(court_line_mat.clone()),
            Transform::from_xyz(0.0, 0.012, lz).with_scale(Vec3::new(17.2, 0.008, 0.14)),
            NotShadowCaster,
        ));
    }
    // Safety yellow aisle guidance stripes running out through all 4 cardinal portals into the wings!
    for &ax in &[-5.9_f32, 5.9] {
        commands.spawn((
            Mesh3d(unit_cube.clone()),
            MeshMaterial3d(safety_line_mat.clone()),
            Transform::from_xyz(ax, 0.012, -37.0).with_scale(Vec3::new(0.16, 0.008, 30.0)),
            NotShadowCaster,
        ));
    }
    for &az in &[-12.6_f32, -4.2] {
        commands.spawn((
            Mesh3d(unit_cube.clone()),
            MeshMaterial3d(safety_line_mat.clone()),
            Transform::from_xyz(-23.0, 0.012, az).with_scale(Vec3::new(24.0, 0.008, 0.14)),
            NotShadowCaster,
        ));
    }
    for &az in &[-16.4_f32, -9.2] {
        commands.spawn((
            Mesh3d(unit_cube.clone()),
            MeshMaterial3d(safety_line_mat.clone()),
            Transform::from_xyz(19.0, 0.012, az).with_scale(Vec3::new(16.0, 0.008, 0.14)),
            NotShadowCaster,
        ));
    }
    for &ax in &[-3.0_f32, 3.0] {
        commands.spawn((
            Mesh3d(unit_cube.clone()),
            MeshMaterial3d(safety_line_mat.clone()),
            Transform::from_xyz(ax, 0.012, 16.0).with_scale(Vec3::new(0.16, 0.008, 17.5)),
            NotShadowCaster,
        ));
    }

    // -------------------------------------------------------------------------
    // 5. Central Main Hall Core Parkour Obstacles (Exact 1:1 with physics.rs!)
    // -------------------------------------------------------------------------
    // 5a. Left Vault Crate (-5.5, 0.55, -2.0)
    commands.spawn((
        Mesh3d(meshes.add(build_world_uv_box_mesh(2.8, 1.1, 1.8, 2.2))),
        MeshMaterial3d(container_teal_mat.clone()),
        Transform::from_xyz(-5.5, 0.55, -2.0),
    ));
    commands.spawn((
        Mesh3d(unit_cube.clone()),
        MeshMaterial3d(rust_steel.clone()),
        Transform::from_xyz(-5.5, 1.08, -2.0).with_scale(Vec3::new(2.86, 0.08, 1.86)),
        NotShadowCaster,
    ));

    // 5b. Angled Launch Kicker Ramp (-5.6, 0.42, -10.45)
    let ramp_pitch = 18.5_f32.to_radians();
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(2.8, 0.24, 3.44))),
        MeshMaterial3d(ramp_deck_mat.clone()),
        Transform::from_xyz(-5.6, 0.42, -10.45).with_rotation(Quat::from_rotation_x(ramp_pitch)),
    ));
    for sx in [-1.42_f32, 1.42] {
        commands.spawn((
            Mesh3d(unit_cube.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(-5.6 + sx, 0.44, -10.45)
                .with_rotation(Quat::from_rotation_x(ramp_pitch))
                .with_scale(Vec3::new(0.09, 0.28, 3.48)),
            NotShadowCaster,
        ));
    }
    commands.spawn((
        Mesh3d(unit_cube.clone()),
        MeshMaterial3d(rust_steel.clone()),
        Transform::from_xyz(-5.6, 0.46, -12.02).with_scale(Vec3::new(2.8, 0.92, 0.50)),
    ));

    // 5c. Right Shipping Container (6.0, 0.75, -3.5)
    commands.spawn((
        Mesh3d(meshes.add(build_world_uv_box_mesh(4.4, 1.5, 4.4, 2.4))),
        MeshMaterial3d(container_red_mat.clone()),
        Transform::from_xyz(6.0, 0.75, -3.5),
    ));
    commands.spawn((
        Mesh3d(unit_cube.clone()),
        MeshMaterial3d(rust_steel.clone()),
        Transform::from_xyz(6.0, 1.48, -3.5).with_scale(Vec3::new(4.52, 0.12, 4.52)),
        NotShadowCaster,
    ));

    // 5d. Container Step-Up Concrete Block (6.0, 0.36, -6.25)
    commands.spawn((
        Mesh3d(meshes.add(build_world_uv_box_mesh(2.2, 0.72, 1.1, 2.2))),
        MeshMaterial3d(concrete_mat.clone()),
        Transform::from_xyz(6.0, 0.36, -6.25),
    ));
    commands.spawn((
        Mesh3d(unit_cube.clone()),
        MeshMaterial3d(rust_steel.clone()),
        Transform::from_xyz(6.0, 0.71, -6.25).with_scale(Vec3::new(2.26, 0.06, 1.16)),
        NotShadowCaster,
    ));

    // 5e. Low Steel Parkour Speed-Vault Rail (5.4, 0.48, 2.6)
    spawn_speed_vault_rail(&mut commands, &rail_meshes, &rail_gold, &rust_steel, Vec3::new(5.4, 0.0, 2.6), 2.8, false, true);

    // 5f. Back Center Balance Ledge (0.0, 0.35, -13.0)
    commands.spawn((
        Mesh3d(meshes.add(build_world_uv_box_mesh(7.0, 0.7, 1.4, 2.5))),
        MeshMaterial3d(concrete_mat.clone()),
        Transform::from_xyz(0.0, 0.35, -13.0),
    ));
    for px in [-2.2_f32, 0.0, 2.2] {
        commands.spawn((
            Mesh3d(unit_cube.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(px, 0.72, -13.0).with_scale(Vec3::new(1.1, 0.06, 0.9)),
            NotShadowCaster,
        ));
    }

    // 5g. Central Hall Barrels & Stacked Pallets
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
    for (x, y, z, yaw) in pallets() {
        commands.spawn((
            Mesh3d(pallet_mesh.clone()),
            MeshMaterial3d(pallet_mat.clone()),
            Transform::from_xyz(x, y, z).with_rotation(Quat::from_rotation_y(yaw)),
            NotShadowCaster,
        ));
    }

    // 5h. Central Main Hall Structural Steel I-Beam Columns (exact match with physics.rs!)
    let core_col_mesh = meshes.add(Cuboid::new(0.42, 11.6, 0.42));
    let core_col_foot = meshes.add(Cuboid::new(0.68, 0.24, 0.68));
    for i in 0..6 {
        let z = 3.0 - i as f32 * 4.6;
        for cx in [-9.6_f32, 9.6] {
            commands.spawn((
                Mesh3d(core_col_mesh.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(cx, 5.8, z),
            ));
            commands.spawn((
                Mesh3d(core_col_foot.clone()),
                MeshMaterial3d(concrete_mat.clone()),
                Transform::from_xyz(cx, 0.12, z),
                NotShadowCaster,
            ));
        }
    }

    // -------------------------------------------------------------------------
    // 6. Central Hall Partition Walls with Wide Freight Portals & Open Clerestories
    // -------------------------------------------------------------------------
    let resolve_mat = |style: SolidStyle| -> Handle<PainterlyMaterial> {
        match style {
            SolidStyle::BrickWall => brick_wall_mat.clone(),
            SolidStyle::GraffitiLeft => graffiti_left_mat.clone(),
            SolidStyle::GraffitiRight => graffiti_right_mat.clone(),
            SolidStyle::GraffitiBack => graffiti_back_mat.clone(),
            SolidStyle::Concrete => concrete_mat.clone(),
            SolidStyle::ContainerRed => container_red_mat.clone(),
            SolidStyle::ContainerTeal => container_teal_mat.clone(),
            SolidStyle::ContainerOchre => container_ochre_mat.clone(),
            SolidStyle::RampDeck => ramp_deck_mat.clone(),
            SolidStyle::WoodDeck => pallet_mat.clone(),
            SolidStyle::SteelColumn => rust_steel.clone(),
            SolidStyle::SteelRail => rail_gold.clone(),
        }
    };

    // Partition brick dado walls rendered in natural weathered brick (never repeating graffiti wallpaper!),
    // topped with crisp concrete coping caps and bespoke 1:1 non-repeating street-art mural panels.
    for wall in core_partition_walls() {
        let (vis_y, vis_h) = if (wall.center[2] - 7.0).abs() < 0.01 && wall.size[1] > 10.0 {
            (2.30, 4.60)
        } else {
            (wall.center[1], wall.size[1])
        };
        commands.spawn((
            Mesh3d(meshes.add(build_world_uv_box_mesh(wall.size[0], vis_h, wall.size[2], 3.4))),
            MeshMaterial3d(brick_wall_mat.clone()),
            Transform::from_xyz(wall.center[0], vis_y, wall.center[2]),
        ));
        // Concrete coping cap along the top of every 4.6m masonry dado wall
        if vis_h < 5.0 {
            commands.spawn((
                Mesh3d(unit_cube.clone()),
                MeshMaterial3d(concrete_mat.clone()),
                Transform::from_xyz(wall.center[0], 4.68, wall.center[2])
                    .with_scale(Vec3::new(wall.size[0] + 0.08, 0.16, wall.size[2] + 0.08)),
                NotShadowCaster,
            ));
        }
    }

    // Bespoke 1:1 non-repeating right-side-up gouache street-art mural panels cleanly offset from brick faces!
    let mural_x_mesh = meshes.add(build_mural_panel_mesh(0.04, 3.90, 6.20));
    let mural_z_mesh = meshes.add(build_mural_panel_mesh(6.10, 3.90, 0.04));
    // Central Hall West mural (facing +X into the hall)
    commands.spawn((
        Mesh3d(mural_x_mesh.clone()),
        MeshMaterial3d(graffiti_left_mat.clone()),
        Transform::from_xyz(-10.17, 2.25, -0.8),
        NotShadowCaster,
    ));
    // Central Hall East mural (facing -X into the hall)
    commands.spawn((
        Mesh3d(mural_x_mesh.clone()),
        MeshMaterial3d(graffiti_right_mat.clone()),
        Transform::from_xyz(10.17, 2.25, -1.6),
        NotShadowCaster,
    ));
    // Central Hall North iconic center mural pier (facing +Z toward spawn!)
    commands.spawn((
        Mesh3d(mural_z_mesh.clone()),
        MeshMaterial3d(graffiti_back_mat.clone()),
        Transform::from_xyz(0.0, 2.25, -20.62),
        NotShadowCaster,
    ));
    // Central Hall South single centered mural behind character (visible in close-up — zero wallpaper repeat!)
    commands.spawn((
        Mesh3d(mural_z_mesh.clone()),
        MeshMaterial3d(graffiti_left_mat.clone()),
        Transform::from_xyz(0.0, 2.25, 6.62),
        NotShadowCaster,
    ));

    // Twin monumental full-height brick pilasters framing the Central North mural bay up to the 11.4m girder!
    let bay_pilaster = meshes.add(build_world_uv_box_mesh(0.95, 11.4, 0.92, 3.2));
    for &px in &[-3.25_f32, 3.25] {
        commands.spawn((
            Mesh3d(bay_pilaster.clone()),
            MeshMaterial3d(brick_warm_mat.clone()),
            Transform::from_xyz(px, 5.7, -21.0),
        ));
    }
    // Brick jamb pilasters anchoring the West & East freight portals cleanly up to the 11.4m girder!
    let jamb_pilaster = meshes.add(build_world_uv_box_mesh(0.86, 11.4, 0.92, 3.2));
    for &(px, pz) in &[
        (-10.5_f32, -14.65_f32),
        (-10.5, -7.35),
        (10.5, -17.45),
        (10.5, -8.15),
    ] {
        commands.spawn((
            Mesh3d(jamb_pilaster.clone()),
            MeshMaterial3d(brick_warm_mat.clone()),
            Transform::from_xyz(px, 5.7, pz),
        ));
    }

    // Solidly anchored steel freight-portal lintels resting directly on the 4.6m dado & brick pilasters
    // (ZERO floating beams!), with continuous steel transom frames rising straight to y=11.4m!
    let portal_headers: [([f32; 3], [f32; 3], bool); 4] = [
        // West 7.2m freight portal lintel resting at y = 4.92m
        ([-10.5, 4.92, -11.0], [0.76, 0.64, 7.6], true),
        // East 9.2m workshop portal lintel resting at y = 4.92m
        ([10.5, 4.92, -12.8], [0.76, 0.64, 9.6], true),
        // NW 5.4m nave portal lintel resting at y = 4.92m
        ([-5.9, 4.92, -21.0], [5.8, 0.64, 0.84], false),
        // NE 5.4m nave portal lintel resting at y = 4.92m
        ([5.9, 4.92, -21.0], [5.8, 0.64, 0.84], false),
    ];
    for &(pos, sz, along_z) in &portal_headers {
        commands.spawn((
            Mesh3d(unit_cube.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(pos[0], pos[1], pos[2]).with_scale(Vec3::from_array(sz)),
        ));
        // Yellow safety clearance trim along the underside of the lintel
        let stripe_sz = if along_z {
            [sz[0] + 0.06, 0.14, sz[2] - 0.12]
        } else {
            [sz[0] - 0.12, 0.14, sz[2] + 0.06]
        };
        commands.spawn((
            Mesh3d(unit_cube.clone()),
            MeshMaterial3d(crane_yellow.clone()),
            Transform::from_xyz(pos[0], pos[1] - 0.32, pos[2])
                .with_scale(Vec3::from_array(stripe_sz)),
            NotShadowCaster,
        ));
    }

    // Continuous industrial steel clerestory mullions connecting y=4.7m dado/lintels cleanly up to y=11.4m girders!
    let core_side_girder = meshes.add(Cuboid::new(0.68, 0.72, 28.2));
    let core_end_girder = meshes.add(Cuboid::new(21.6, 0.80, 0.76));
    let transom_v = meshes.add(Cuboid::new(0.14, 6.4, 0.14));
    let transom_h_side = meshes.add(Cuboid::new(0.14, 0.14, 28.0));
    let transom_h_end = meshes.add(Cuboid::new(21.4, 0.14, 0.14));
    for &x in &[-10.5_f32, 10.5] {
        commands.spawn((
            Mesh3d(core_side_girder.clone()),
            MeshMaterial3d(oxide_red_steel.clone()),
            Transform::from_xyz(x, 11.35, -7.0),
        ));
        for &mh in &[6.9_f32, 9.1] {
            commands.spawn((
                Mesh3d(transom_h_side.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(x, mh, -7.0),
                NotShadowCaster,
            ));
        }
        for z_idx in 0..10 {
            let z = 5.6 - z_idx as f32 * 2.8;
            commands.spawn((
                Mesh3d(transom_v.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(x, 8.0, z),
                NotShadowCaster,
            ));
        }
    }
    for &z in &[-21.0_f32, 7.0] {
        commands.spawn((
            Mesh3d(core_end_girder.clone()),
            MeshMaterial3d(oxide_red_steel.clone()),
            Transform::from_xyz(0.0, 11.35, z),
        ));
        for &mh in &[6.9_f32, 9.1] {
            commands.spawn((
                Mesh3d(transom_h_end.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(0.0, mh, z),
                NotShadowCaster,
            ));
        }
        for gx in -4..=4 {
            commands.spawn((
                Mesh3d(transom_v.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(gx as f32 * 2.1, 8.0, z),
                NotShadowCaster,
            ));
        }
    }

    // -------------------------------------------------------------------------
    // 7. Outer Perimeter Brick Warehouse Facades with Towering Gridded Factory Windows!
    //    (Visual windows open directly to sunlit sky & distant waterfront mills so real
    //     afternoon sunlight pours into ALL 9 zones while lower brick walls match colliders!)
    // -------------------------------------------------------------------------
    // West & East Outer Facades (x = ±39.0, z in [-56, +26] = 82m long, 8 architectural bays!)
    let outer_lower_side = meshes.add(build_world_uv_box_mesh(0.80, 4.40, 82.8, 3.6));
    let outer_upper_beam_side = meshes.add(build_world_uv_box_mesh(0.84, 1.40, 82.8, 3.6));
    let outer_pier_side = meshes.add(build_world_uv_box_mesh(0.92, 11.6, 2.20, 3.4));
    let win_mullion_v = meshes.add(Cuboid::new(0.14, 6.2, 0.12));
    let win_mullion_h_side = meshes.add(Cuboid::new(0.12, 0.12, 7.8));

    for &wx in &[WORLD_MIN_X, WORLD_MAX_X] {
        // Sun shines along (-30, -34, -28): West outer wall (wx < 0) casts shadows off-world!
        let down_sun = wx < 0.0;
        // Continuous weathered brick dado wall (0..4.4m) + upper cornice band (10.4..11.8m)
        let mut e_low = commands.spawn((
            Mesh3d(outer_lower_side.clone()),
            MeshMaterial3d(brick_wall_mat.clone()),
            Transform::from_xyz(wx, 2.20, -15.0),
        ));
        if down_sun {
            e_low.insert(NotShadowCaster);
        }
        let mut e_up = commands.spawn((
            Mesh3d(outer_upper_beam_side.clone()),
            MeshMaterial3d(brick_warm_mat.clone()),
            Transform::from_xyz(wx, 11.1, -15.0),
        ));
        if down_sun {
            e_up.insert(NotShadowCaster);
        }
        // 8 tall industrial window bays separated by monumental brick pilasters
        for bay in 0..=8 {
            let pz = -55.0 + bay as f32 * 10.0;
            let mut e_pier = commands.spawn((
                Mesh3d(outer_pier_side.clone()),
                MeshMaterial3d(brick_warm_mat.clone()),
                Transform::from_xyz(wx, 5.8, pz),
            ));
            if down_sun {
                e_pier.insert(NotShadowCaster);
            }
            if bay < 8 {
                let wz = pz + 5.0;
                for mv in [-2.6_f32, 0.0, 2.6] {
                    commands.spawn((
                        Mesh3d(win_mullion_v.clone()),
                        MeshMaterial3d(rust_steel.clone()),
                        Transform::from_xyz(wx, 7.4, wz + mv),
                        NotShadowCaster,
                    ));
                }
                for mh in [5.8_f32, 7.4, 9.0] {
                    commands.spawn((
                        Mesh3d(win_mullion_h_side.clone()),
                        MeshMaterial3d(rust_steel.clone()),
                        Transform::from_xyz(wx, mh, wz),
                        NotShadowCaster,
                    ));
                }
            }
        }
    }

    // North Outer Gable Wall (z = -56.0) & South Outer Facade (z = +26.0), 78m wide!
    let outer_lower_end = meshes.add(build_world_uv_box_mesh(78.8, 4.40, 0.80, 3.6));
    let outer_upper_beam_end = meshes.add(build_world_uv_box_mesh(78.8, 1.40, 0.84, 3.6));
    let outer_pier_end = meshes.add(build_world_uv_box_mesh(2.20, 11.6, 0.92, 3.4));
    let win_mullion_h_end = meshes.add(Cuboid::new(8.2, 0.12, 0.12));

    for &wz in &[WORLD_MIN_Z, WORLD_MAX_Z] {
        // Sun shines along (-30, -34, -28): North outer wall (wz < 0) casts shadows off-world!
        let down_sun = wz < 0.0;
        let mut e_low = commands.spawn((
            Mesh3d(outer_lower_end.clone()),
            MeshMaterial3d(brick_wall_mat.clone()),
            Transform::from_xyz(0.0, 2.20, wz),
        ));
        if down_sun {
            e_low.insert(NotShadowCaster);
        }
        let mut e_up = commands.spawn((
            Mesh3d(outer_upper_beam_end.clone()),
            MeshMaterial3d(brick_warm_mat.clone()),
            Transform::from_xyz(0.0, 11.1, wz),
        ));
        if down_sun {
            e_up.insert(NotShadowCaster);
        }
        for bay in 0..=7 {
            let px = -37.0 + bay as f32 * 10.57;
            let mut e_pier = commands.spawn((
                Mesh3d(outer_pier_end.clone()),
                MeshMaterial3d(brick_warm_mat.clone()),
                Transform::from_xyz(px, 5.8, wz),
            ));
            if down_sun {
                e_pier.insert(NotShadowCaster);
            }
            if bay < 7 {
                let cx = px + 5.285;
                for mv in [-2.6_f32, 0.0, 2.6] {
                    commands.spawn((
                        Mesh3d(win_mullion_v.clone()),
                        MeshMaterial3d(rust_steel.clone()),
                        Transform::from_xyz(cx + mv, 7.4, wz),
                        NotShadowCaster,
                    ));
                }
                for mh in [5.8_f32, 7.4, 9.0] {
                    commands.spawn((
                        Mesh3d(win_mullion_h_end.clone()),
                        MeshMaterial3d(rust_steel.clone()),
                        Transform::from_xyz(cx, mh, wz),
                        NotShadowCaster,
                    ));
                }
            }
        }
    }

    // Monumental Soaring North High-Bay Gable Clerestory (z = -56.0, down-sun outer perimeter)
    let gable_pier = meshes.add(build_world_uv_box_mesh(1.2, 5.4, 0.96, 3.2));
    for &gx in &[-13.8_f32, 13.8] {
        commands.spawn((
            Mesh3d(gable_pier.clone()),
            MeshMaterial3d(brick_warm_mat.clone()),
            Transform::from_xyz(gx, 14.1, WORLD_MIN_Z),
            NotShadowCaster,
        ));
    }
    commands.spawn((
        Mesh3d(unit_cube.clone()),
        MeshMaterial3d(oxide_red_steel.clone()),
        Transform::from_xyz(0.0, 16.4, WORLD_MIN_Z).with_scale(Vec3::new(28.4, 0.85, 0.92)),
        NotShadowCaster,
    ));
    let tall_gable_mullion = meshes.add(Cuboid::new(0.16, 4.6, 0.16));
    for mx in -4..=4 {
        commands.spawn((
            Mesh3d(tall_gable_mullion.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(mx as f32 * 2.9, 14.0, WORLD_MIN_Z),
            NotShadowCaster,
        ));
    }

    // Bespoke 1:1 non-repeating street-art mural panels inside West Canyon, East Mezzanine & North Nave
    let wing_mural_x = meshes.add(build_mural_panel_mesh(0.06, 3.9, 6.6));
    commands.spawn((
        Mesh3d(wing_mural_x.clone()),
        MeshMaterial3d(graffiti_left_mat.clone()),
        Transform::from_xyz(-38.55, 2.25, -10.0),
        NotShadowCaster,
    ));
    commands.spawn((
        Mesh3d(meshes.add(build_mural_panel_mesh(0.06, 1.48, 5.8))),
        MeshMaterial3d(graffiti_right_mat.clone()),
        Transform::from_xyz(38.55, 3.58, -7.0),
        NotShadowCaster,
    ));
    commands.spawn((
        Mesh3d(meshes.add(build_mural_panel_mesh(7.2, 3.9, 0.06))),
        MeshMaterial3d(graffiti_back_mat.clone()),
        Transform::from_xyz(0.0, 2.25, -55.55),
        NotShadowCaster,
    ));

    // -------------------------------------------------------------------------
    // 8. All 8 Surrounding Wing Structural Columns, Parkour Solids & Cylinders (1:1 Physics!)
    // -------------------------------------------------------------------------
    for col in wing_columns() {
        commands.spawn((
            Mesh3d(unit_cube.clone()),
            MeshMaterial3d(if col.size[1] > 14.0 {
                oxide_red_steel.clone()
            } else {
                rust_steel.clone()
            }),
            Transform::from_xyz(col.center[0], col.center[1], col.center[2])
                .with_scale(Vec3::from_array(col.size)),
        ));
        commands.spawn((
            Mesh3d(unit_cube.clone()),
            MeshMaterial3d(concrete_mat.clone()),
            Transform::from_xyz(col.center[0], 0.13, col.center[2])
                .with_scale(Vec3::new(col.size[0] + 0.28, 0.26, col.size[2] + 0.28)),
            NotShadowCaster,
        ));
    }

    for solid in complex_parkour_solids() {
        if solid.style == SolidStyle::SteelRail {
            let along_z = solid.size[2] > solid.size[0];
            let len = if along_z { solid.size[2] } else { solid.size[0] };
            spawn_speed_vault_rail(
                &mut commands,
                &rail_meshes,
                &rail_gold,
                &rust_steel,
                Vec3::new(solid.center[0], solid.center[1] - solid.size[1] * 0.5, solid.center[2]),
                len,
                along_z,
                true,
            );
            continue;
        }
        let rot = Quat::from_rotation_y(solid.yaw) * Quat::from_rotation_x(solid.pitch);
        if solid.style == SolidStyle::RampDeck {
            // 1:1 UV Cuboid keeps hazard stripes strictly on bottom entry & top launch lips!
            commands.spawn((
                Mesh3d(meshes.add(Cuboid::new(solid.size[0], solid.size[1], solid.size[2]))),
                MeshMaterial3d(ramp_deck_mat.clone()),
                Transform::from_xyz(solid.center[0], solid.center[1], solid.center[2])
                    .with_rotation(rot),
            ));
            // Solid architectural concrete under-ramp wedge + steel side coping rails (zero floating planks!)
            let half_run = (solid.size[2] * 0.5) * solid.pitch.cos();
            let half_rise = (solid.size[2] * 0.5) * solid.pitch.sin();
            let y_high = (solid.center[1] + half_rise - solid.size[1] * 0.45).max(0.08);
            let y_low = (solid.center[1] - half_rise - solid.size[1] * 0.45).max(0.02);
            commands.spawn((
                Mesh3d(meshes.add(build_ramp_wedge_mesh(
                    solid.size[0] - 0.08,
                    (half_run - 0.08).max(0.25),
                    y_high,
                    y_low,
                ))),
                MeshMaterial3d(concrete_mat.clone()),
                Transform::from_xyz(solid.center[0], 0.0, solid.center[2])
                    .with_rotation(Quat::from_rotation_y(solid.yaw)),
            ));
            for sign in [-1.0_f32, 1.0] {
                let side_off = Quat::from_rotation_y(solid.yaw)
                    * Vec3::new(sign * (solid.size[0] * 0.5 + 0.02), 0.02, 0.0);
                commands.spawn((
                    Mesh3d(unit_cube.clone()),
                    MeshMaterial3d(rust_steel.clone()),
                    Transform::from_translation(
                        Vec3::new(solid.center[0], solid.center[1], solid.center[2]) + side_off,
                    )
                    .with_rotation(rot)
                    .with_scale(Vec3::new(0.09, solid.size[1] + 0.05, solid.size[2] + 0.04)),
                    NotShadowCaster,
                ));
            }
            continue;
        }
        let tile = match solid.style {
            SolidStyle::BrickWall => 3.2,
            SolidStyle::ContainerRed | SolidStyle::ContainerTeal | SolidStyle::ContainerOchre => 2.5,
            SolidStyle::WoodDeck => 2.0,
            _ => 3.2,
        };
        commands.spawn((
            Mesh3d(meshes.add(build_world_uv_box_mesh(
                solid.size[0],
                solid.size[1],
                solid.size[2],
                tile,
            ))),
            MeshMaterial3d(resolve_mat(solid.style)),
            Transform::from_xyz(solid.center[0], solid.center[1], solid.center[2])
                .with_rotation(rot),
        ));
        // Add crisp steel coping rim on shipping containers & mezzanine edges
        if matches!(
            solid.style,
            SolidStyle::ContainerRed | SolidStyle::ContainerTeal | SolidStyle::ContainerOchre
        ) {
            commands.spawn((
                Mesh3d(unit_cube.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(
                    solid.center[0],
                    solid.center[1] + solid.size[1] * 0.5 - 0.04,
                    solid.center[2],
                )
                .with_rotation(rot)
                .with_scale(Vec3::new(solid.size[0] + 0.08, 0.10, solid.size[2] + 0.08)),
                NotShadowCaster,
            ));
        }
    }

    // East Mezzanine decorative steel handrails (with wide open 3.6m parkour drop gaps!)
    let mez_rail_segments: [(Vec3, f32, bool); 4] = [
        (Vec3::new(26.8, 2.80, -16.2), 5.0, true),
        (Vec3::new(26.8, 2.80, 2.2), 5.0, true),
        (Vec3::new(20.4, 2.80, -9.6), 2.8, true),
        (Vec3::new(20.4, 2.80, -4.4), 2.8, true),
    ];
    for &(base, len, along_z) in &mez_rail_segments {
        spawn_speed_vault_rail(&mut commands, &rail_meshes, &rail_gold, &rust_steel, base, len, along_z, false);
    }

    // Overhead industrial steel pipe bridge spanning from SE Boiler Silos into the East Mezzanine
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.26, 16.0))),
        MeshMaterial3d(silo_steel_mat.clone()),
        Transform::from_xyz(34.4, 6.2, 12.0).with_rotation(Quat::from_rotation_x(std::f32::consts::FRAC_PI_2)),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(0.22, 11.0))),
        MeshMaterial3d(oxide_red_steel.clone()),
        Transform::from_xyz(31.8, 5.5, 19.6).with_rotation(Quat::from_rotation_z(std::f32::consts::FRAC_PI_2)),
    ));

    // Static Cylinders (SE Boiler Silos, South Plaza Yellow Bollards, Wing Barrels)
    let bollard_mesh = meshes.add(Cylinder::new(0.16, 0.92));
    let silo_155_mesh = meshes.add(Cylinder::new(1.55, 6.4));
    let silo_135_mesh = meshes.add(Cylinder::new(1.35, 5.6));
    let silo_ring_155 = meshes.add(Cylinder::new(1.63, 0.16));
    let silo_ring_135 = meshes.add(Cylinder::new(1.43, 0.16));
    let unit_sphere = meshes.add(Sphere::new(1.0));
    for cyl in complex_cylinders() {
        let (mat, mesh_handle, is_silo) = match cyl.style {
            CylinderStyle::BarrelTeal => (barrel_teal.clone(), barrel_mesh.clone(), false),
            CylinderStyle::BarrelOchre => (barrel_ochre.clone(), barrel_mesh.clone(), false),
            CylinderStyle::YellowBollard => (crane_yellow.clone(), bollard_mesh.clone(), false),
            CylinderStyle::BoilerSilo => {
                let m = if cyl.radius > 1.45 {
                    silo_155_mesh.clone()
                } else {
                    silo_135_mesh.clone()
                };
                (silo_steel_mat.clone(), m, true)
            }
        };
        let mut e_cyl = commands.spawn((
            Mesh3d(mesh_handle),
            MeshMaterial3d(mat),
            Transform::from_xyz(cyl.center[0], cyl.center[1], cyl.center[2]),
        ));
        if !is_silo {
            e_cyl.insert(NotShadowCaster);
        }
        if is_silo {
            // Riveted steel band rings & top dome cap on each boiler silo
            let ring_mesh = if cyl.radius > 1.45 {
                silo_ring_155.clone()
            } else {
                silo_ring_135.clone()
            };
            for ry in [1.4_f32, 3.4, 5.4] {
                commands.spawn((
                    Mesh3d(ring_mesh.clone()),
                    MeshMaterial3d(rust_steel.clone()),
                    Transform::from_xyz(cyl.center[0], ry, cyl.center[2]),
                    NotShadowCaster,
                ));
            }
            commands.spawn((
                Mesh3d(unit_sphere.clone()),
                MeshMaterial3d(silo_steel_mat.clone()),
                Transform::from_xyz(cyl.center[0], cyl.height, cyl.center[2])
                    .with_scale(Vec3::new(cyl.radius, cyl.radius * 0.42, cyl.radius)),
                NotShadowCaster,
            ));
        }
    }

    // -------------------------------------------------------------------------
    // 9. Monumental Industrial Roof Trusses, Skylight Sawtooth Bays, Overhead Bridge Crane & Lamps!
    // -------------------------------------------------------------------------
    // 9a. Central Main Hall Gabled Steel Trusses & Hanging Industrial Pendant Lamps
    let core_truss_bottom = meshes.add(Cuboid::new(20.6, 0.28, 0.28));
    let core_truss_rafter = meshes.add(Cuboid::new(10.8, 0.28, 0.28));
    let lamp_cord = meshes.add(Cylinder::new(0.025, 2.3));
    let lamp_shade = meshes.add(Cone { radius: 0.44, height: 0.34 });
    let lamp_bulb = meshes.add(Sphere::new(0.16));

    for i in 0..6 {
        let z = 3.0 - i as f32 * 4.6;
        commands.spawn((
            Mesh3d(core_truss_bottom.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(0.0, 11.2, z),
        ));
        commands.spawn((
            Mesh3d(core_truss_rafter.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(-5.0, 12.6, z).with_rotation(Quat::from_rotation_z(0.28)),
        ));
        commands.spawn((
            Mesh3d(core_truss_rafter.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(5.0, 12.6, z).with_rotation(Quat::from_rotation_z(-0.28)),
        ));
        if i % 2 == 1 {
            for lx in [-3.6_f32, 3.6] {
                commands.spawn((
                    Mesh3d(lamp_cord.clone()),
                    MeshMaterial3d(rust_steel.clone()),
                    Transform::from_xyz(lx, 10.0, z),
                    NotShadowCaster,
                ));
                commands.spawn((
                    Mesh3d(lamp_shade.clone()),
                    MeshMaterial3d(rust_steel.clone()),
                    Transform::from_xyz(lx, 8.75, z),
                    NotShadowCaster,
                ));
                commands.spawn((
                    Mesh3d(lamp_bulb.clone()),
                    MeshMaterial3d(lamp_glow_mat.clone()),
                    Transform::from_xyz(lx, 8.56, z),
                    NotShadowCaster,
                ));
            }
        }
    }
    // Frosted warm sunlit skylight glass material (NotShadowCaster so golden sunbeams & truss shadows pour right through!)
    let skylight_glass_mat = std_materials.add(StandardMaterial {
        base_color: Color::srgba(0.95, 0.94, 0.88, 0.24),
        emissive: LinearRgba::rgb(0.42, 0.44, 0.42),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        double_sided: true,
        cull_mode: None,
        ..default()
    });

    // Central Hall corrugated roof eaves + longitudinal steel purlins + central frosted ridge skylight!
    let core_roof_panel = meshes.add(Cuboid::new(7.4, 0.18, 28.8));
    commands.spawn((
        Mesh3d(core_roof_panel.clone()),
        MeshMaterial3d(roof_slate_mat.clone()),
        Transform::from_xyz(-7.1, 12.25, -7.0).with_rotation(Quat::from_rotation_z(0.28)),
    ));
    commands.spawn((
        Mesh3d(core_roof_panel),
        MeshMaterial3d(roof_slate_mat.clone()),
        Transform::from_xyz(7.1, 12.25, -7.0).with_rotation(Quat::from_rotation_z(-0.28)),
    ));
    let core_skylight = meshes.add(Cuboid::new(3.8, 0.06, 28.4));
    commands.spawn((
        Mesh3d(core_skylight.clone()),
        MeshMaterial3d(skylight_glass_mat.clone()),
        Transform::from_xyz(-1.85, 13.7, -7.0).with_rotation(Quat::from_rotation_z(0.28)),
        NotShadowCaster,
    ));
    commands.spawn((
        Mesh3d(core_skylight),
        MeshMaterial3d(skylight_glass_mat.clone()),
        Transform::from_xyz(1.85, 13.7, -7.0).with_rotation(Quat::from_rotation_z(-0.28)),
        NotShadowCaster,
    ));
    let core_purlin = meshes.add(Cuboid::new(0.20, 0.22, 28.4));
    for &px in &[-7.2_f32, -3.6, 0.0, 3.6, 7.2] {
        let py = 14.0 - px.abs() * 0.28;
        commands.spawn((
            Mesh3d(core_purlin.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(px, py, -7.0),
            NotShadowCaster,
        ));
    }
    // Central Hall high crane runway girders
    let core_crane_girder = meshes.add(Cuboid::new(0.85, 0.34, 28.0));
    for &cx in &[-9.1_f32, 9.1] {
        commands.spawn((
            Mesh3d(core_crane_girder.clone()),
            MeshMaterial3d(oxide_red_steel.clone()),
            Transform::from_xyz(cx, 6.4, -7.0),
        ));
    }

    // 9b. North High-Bay Crane Nave Soaring 16.2m Roof Trusses & Giant Yellow Overhead Bridge Crane!
    let nave_truss_chord = meshes.add(Cuboid::new(27.6, 0.44, 0.38));
    let nave_rafter = meshes.add(Cuboid::new(14.4, 0.38, 0.34));
    for &z in &[-26.0_f32, -33.0, -40.0, -47.0, -54.0] {
        commands.spawn((
            Mesh3d(nave_truss_chord.clone()),
            MeshMaterial3d(oxide_red_steel.clone()),
            Transform::from_xyz(0.0, 15.6, z),
        ));
        commands.spawn((
            Mesh3d(nave_rafter.clone()),
            MeshMaterial3d(oxide_red_steel.clone()),
            Transform::from_xyz(-6.8, 17.2, z).with_rotation(Quat::from_rotation_z(0.22)),
            NotShadowCaster,
        ));
        commands.spawn((
            Mesh3d(nave_rafter.clone()),
            MeshMaterial3d(oxide_red_steel.clone()),
            Transform::from_xyz(6.8, 17.2, z).with_rotation(Quat::from_rotation_z(-0.22)),
            NotShadowCaster,
        ));
        // Tall hanging industrial lamps in the North High-Bay Nave
        for lx in [-5.8_f32, 5.8] {
            commands.spawn((
                Mesh3d(lamp_shade.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(lx, 12.2, z),
                NotShadowCaster,
            ));
            commands.spawn((
                Mesh3d(lamp_bulb.clone()),
                MeshMaterial3d(lamp_glow_mat.clone()),
                Transform::from_xyz(lx, 12.0, z),
                NotShadowCaster,
            ));
        }
    }
    // North Nave enclosing corrugated eaves + longitudinal purlins + grand central clerestory skylight!
    let nave_roof_eave = meshes.add(Cuboid::new(9.6, 0.20, 35.4));
    commands.spawn((
        Mesh3d(nave_roof_eave.clone()),
        MeshMaterial3d(roof_slate_mat.clone()),
        Transform::from_xyz(-9.6, 16.6, -38.5).with_rotation(Quat::from_rotation_z(0.22)),
    ));
    commands.spawn((
        Mesh3d(nave_roof_eave),
        MeshMaterial3d(roof_slate_mat.clone()),
        Transform::from_xyz(9.6, 16.6, -38.5).with_rotation(Quat::from_rotation_z(-0.22)),
    ));
    let nave_purlin = meshes.add(Cuboid::new(0.24, 0.26, 35.2));
    for &px in &[-9.6_f32, -4.8, 0.0, 4.8, 9.6] {
        let py = 18.6 - px.abs() * 0.22;
        commands.spawn((
            Mesh3d(nave_purlin.clone()),
            MeshMaterial3d(oxide_red_steel.clone()),
            Transform::from_xyz(px, py, -38.5),
            NotShadowCaster,
        ));
    }
    // Crane runway rails running full length of North High-Bay Nave
    let nave_crane_rail = meshes.add(Cuboid::new(0.70, 0.72, 34.5));
    for &rx in &[-13.0_f32, 13.0] {
        commands.spawn((
            Mesh3d(nave_crane_rail.clone()),
            MeshMaterial3d(oxide_red_steel.clone()),
            Transform::from_xyz(rx, 11.8, -38.5),
        ));
    }
    // GIANT YELLOW OVERHEAD BRIDGE CRANE spanning the North High-Bay Nave at z = -35.5!
    let bridge_crane_girder = meshes.add(Cuboid::new(26.2, 1.05, 0.56));
    for &dz in &[-0.95_f32, 0.95] {
        commands.spawn((
            Mesh3d(bridge_crane_girder.clone()),
            MeshMaterial3d(crane_yellow.clone()),
            Transform::from_xyz(0.0, 12.6, -35.5 + dz),
        ));
    }
    // Crane winch trolley & hanging heavy steel cables + yellow hook block
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(2.4, 0.95, 2.3))),
        MeshMaterial3d(rust_steel.clone()),
        Transform::from_xyz(2.8, 13.2, -35.5),
    ));
    let crane_cable = meshes.add(Cylinder::new(0.04, 4.4));
    for &ox in &[-0.35_f32, 0.35] {
        commands.spawn((
            Mesh3d(crane_cable.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(2.8 + ox, 10.6, -35.5),
            NotShadowCaster,
        ));
    }
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(1.0, 0.75, 0.52))),
        MeshMaterial3d(crane_yellow.clone()),
        Transform::from_xyz(2.8, 8.2, -35.5),
    ));

    // 9c. West & East Wing Sawtooth Roof Trusses, Enclosing Slate Decks, Purlins & Frosted Skylights!
    let wing_truss = meshes.add(Cuboid::new(28.6, 0.34, 0.32));
    let wing_sawtooth_roof = meshes.add(Cuboid::new(28.4, 0.18, 8.6));
    let wing_skylight = meshes.add(Cuboid::new(28.2, 0.06, 3.8));
    for &z in &[-48.0_f32, -36.0, -24.0, -12.0, 0.0, 12.0, 22.0] {
        for &wx in &[-24.8_f32, 24.8] {
            commands.spawn((
                Mesh3d(wing_truss.clone()),
                MeshMaterial3d(rust_steel.clone()),
                Transform::from_xyz(wx, 11.1, z),
                NotShadowCaster,
            ));
        }
    }
    // Enclosing sawtooth roof bays (8.6m corrugated slate + 3.8m sunlit skylight strip = 100% enclosed!)
    for &z in &[-51.0_f32, -39.0, -27.0, -15.0, -3.0, 9.0, 21.0] {
        for &wx in &[-24.8_f32, 24.8] {
            commands.spawn((
                Mesh3d(wing_sawtooth_roof.clone()),
                MeshMaterial3d(roof_slate_mat.clone()),
                Transform::from_xyz(wx, 11.85, z).with_rotation(Quat::from_rotation_x(0.22)),
            ));
            if z < 16.0 {
                commands.spawn((
                    Mesh3d(wing_skylight.clone()),
                    MeshMaterial3d(skylight_glass_mat.clone()),
                    Transform::from_xyz(wx, 12.15, z + 5.9).with_rotation(Quat::from_rotation_x(-0.48)),
                    NotShadowCaster,
                ));
            }
        }
    }
    // Longitudinal steel roof purlins tying East & West wings cleanly together
    let wing_purlin = meshes.add(Cuboid::new(0.22, 0.24, 82.0));
    for &px in &[-32.0_f32, -25.0, -18.0, 18.0, 25.0, 32.0] {
        commands.spawn((
            Mesh3d(wing_purlin.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(px, 11.45, -15.0),
            NotShadowCaster,
        ));
    }
    // South Loading Dock Plaza Roof Trusses & Canopy
    let south_dock_truss = meshes.add(Cuboid::new(27.6, 0.34, 0.32));
    for &z in &[13.5_f32, 23.5] {
        commands.spawn((
            Mesh3d(south_dock_truss.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_xyz(0.0, 10.1, z),
        ));
    }
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(27.4, 0.18, 8.5))),
        MeshMaterial3d(roof_slate_mat),
        Transform::from_xyz(0.0, 10.6, 21.5).with_rotation(Quat::from_rotation_x(-0.12)),
    ));

    // -------------------------------------------------------------------------
    // 10. Reclaimed Overgrown Warehouse Grass Tufts & Creeping Column Ivy
    // -------------------------------------------------------------------------
    let blade_mesh = meshes.add(build_tapered_grass_blade_mesh());
    let leaf_mesh = meshes.add(build_pointed_leaf_mesh());

    let grass_clusters: [(f32, f32, f32); 24] = [
        // Central Main Hall wall & column seams
        (-9.2, -1.0, 1.10),
        (-9.2, -15.8, 1.20),
        (9.2, -0.8, 1.10),
        (9.2, -17.0, 1.15),
        (-6.9, -1.0, 0.82),
        (3.8, -5.8, 0.80),
        (-3.9, -12.7, 0.88),
        (4.0, -13.3, 0.88),
        // North High-Bay Nave column bases
        (-13.0, -26.5, 1.25),
        (13.0, -33.5, 1.20),
        (-13.0, -47.5, 1.25),
        (12.8, -53.8, 1.20),
        // West Container Canyon & Foundry
        (-37.6, -12.2, 1.25),
        (-37.6, 0.5, 1.20),
        (-21.0, -30.5, 1.10),
        (-29.0, -37.5, 1.15),
        // East Mezzanine & NE Mill
        (37.4, -36.0, 1.20),
        (37.4, -48.0, 1.25),
        (16.0, -13.8, 0.90),
        (26.6, -19.2, 1.00),
        // South Loading Dock & Corners
        (-13.2, 13.8, 1.15),
        (13.2, 13.8, 1.15),
        (-36.5, 22.0, 1.20),
        (36.5, 22.0, 1.20),
    ];

    for (ci, &(cx, cz, scale)) in grass_clusters.iter().enumerate() {
        for b in 0..9 {
            let angle = (b as f32) * 0.72 + (ci as f32) * 1.13;
            let rad = (b % 3) as f32 * 0.16 * scale;
            let ox = cx + angle.cos() * rad;
            let oz = cz + angle.sin() * rad;
            let tilt_x = 0.14 + (b % 3) as f32 * 0.16;
            let h_scale = (0.64 + (b % 4) as f32 * 0.20) * scale;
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
                NotShadowCaster,
            ));
        }
    }

    let ivy_columns: [(f32, f32); 8] = [
        (-9.5, -1.6),
        (-9.5, -15.4),
        (9.5, -6.2),
        (9.5, -15.4),
        (-13.5, -33.0),
        (13.5, -40.0),
        (-37.6, -12.0),
        (37.6, -24.0),
    ];
    for (ci, &(ix, iz)) in ivy_columns.iter().enumerate() {
        for step in 0..14 {
            let h = 0.35 + step as f32 * 0.32;
            let theta = step as f32 * 0.92 + ci as f32;
            let ox = ix + theta.cos() * 0.28;
            let oz = iz + theta.sin() * 0.28;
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
                NotShadowCaster,
            ));
        }
    }

    // -------------------------------------------------------------------------
    // 11. Diagonal Golden Volumetric Sunbeam Shafts & Drifting Dust Motes Across Zones!
    // -------------------------------------------------------------------------
    let shaft_mesh = meshes.add(Rectangle::new(4.8, 18.0));
    let sunbeam_spots: [Vec3; 10] = [
        // Central Main Hall sunlit shafts
        Vec3::new(2.2, 6.8, -2.0),
        Vec3::new(1.8, 6.8, -8.5),
        Vec3::new(2.4, 6.8, -15.5),
        // North High-Bay Crane Nave cathedral light shafts
        Vec3::new(1.0, 9.2, -29.0),
        Vec3::new(0.5, 9.2, -39.0),
        Vec3::new(1.5, 9.2, -49.0),
        // West Container Canyon & East Mezzanine shafts
        Vec3::new(-22.0, 6.8, -8.0),
        Vec3::new(-26.0, 6.8, -36.0),
        Vec3::new(24.0, 7.2, -8.0),
        // South Loading Dock Plaza shaft
        Vec3::new(2.5, 6.2, 16.0),
    ];
    for pos in sunbeam_spots {
        commands.spawn((
            Mesh3d(shaft_mesh.clone()),
            MeshMaterial3d(sunbeam_mat.clone()),
            Transform::from_translation(pos)
                .with_rotation(Quat::from_rotation_z(0.46) * Quat::from_rotation_y(0.14)),
            NotShadowCaster,
        ));
    }

    let mote_mesh = meshes.add(Sphere::new(0.026));
    for i in 0..84 {
        let fi = i as f32;
        let sx = if i < 36 {
            // Denser golden motes in the Central Main Hall where the player spawns
            -7.5 + ((fi * 3.71).sin() * 0.5 + 0.5) * 15.0
        } else {
            -32.0 + ((fi * 2.93).sin() * 0.5 + 0.5) * 64.0
        };
        let sy = 1.2 + ((fi * 2.13).cos() * 0.5 + 0.5) * 7.2;
        let sz = if i < 36 {
            -19.0 + ((fi * 1.47).sin() * 0.5 + 0.5) * 24.0
        } else {
            -50.0 + ((fi * 1.83).sin() * 0.5 + 0.5) * 70.0
        };
        commands.spawn((
            Mesh3d(mote_mesh.clone()),
            MeshMaterial3d(dust_mote_mat.clone()),
            Transform::from_xyz(sx, sy, sz),
            DustMote {
                base_pos: Vec3::new(sx, sy, sz),
                phase: fi * 0.9,
                speed: 0.42 + (i % 5) as f32 * 0.14,
                amp: Vec3::new(0.32, 0.24, 0.28),
            },
            NotShadowCaster,
            RenderLayers::layer(CHARACTER_RENDER_LAYER),
        ));
    }

    // -------------------------------------------------------------------------
    // 12. Sunlit Industrial Warehouse Lighting (Golden Afternoon Sun + Cool Sky Bounce)
    // -------------------------------------------------------------------------
    commands.insert_resource(AmbientLight {
        color: Color::srgb(0.62, 0.72, 0.86),
        brightness: 440.0,
    });

    let both_layers = RenderLayers::from_layers(&[ENV_RENDER_LAYER, CHARACTER_RENDER_LAYER]);

    // Dramatic angled golden afternoon sun streaming through tall factory windows & skylights!
    commands.spawn((
        DirectionalLight {
            color: Color::srgb(1.0, 0.91, 0.74),
            illuminance: 24_500.0,
            shadows_enabled: true,
            shadow_depth_bias: 0.03,
            shadow_normal_bias: 1.0,
            ..default()
        },
        CascadeShadowConfigBuilder {
            // Bevy 0.15 WebGL2 caps directional lights at MAX_CASCADES_PER_LIGHT = 1;
            // configuring >1 cascades causes Bevy to drop cascades 1..N and cut off all
            // shadows at first_cascade_far_bound (14m). On WebGL2 use 1 crisp dynamic near
            // cascade here, seamlessly handed off to the baked coarse static warehouse
            // shadow map (src/far_shadow.rs) beyond 28m so shadows never pop in while moving.
            #[cfg(target_arch = "wasm32")]
            num_cascades: 1,
            #[cfg(not(target_arch = "wasm32"))]
            num_cascades: 4,
            minimum_distance: 0.1,
            #[cfg(target_arch = "wasm32")]
            maximum_distance: 28.0,
            #[cfg(not(target_arch = "wasm32"))]
            maximum_distance: 150.0,
            first_cascade_far_bound: 14.0,
            overlap_proportion: 0.25,
        }
        .build(),
        Transform::from_xyz(26.0, 34.0, 14.0).looking_at(Vec3::new(-4.0, 0.0, -14.0), Vec3::Y),
        both_layers.clone(),
    ));

    // Subtle regional fill lights giving each architectural wing warm industrial lamp / sky atmosphere
    // (tightened per-wing ranges so Central Hall pixels evaluate 2 clustered lights instead of 5-6)
    let fills: [(Vec3, Color, f32, f32); 7] = [
        // Central Main Hall warm floor-bounce & cool clerestory balance
        (Vec3::new(1.2, 3.8, -4.0), Color::srgb(1.0, 0.91, 0.74), 380_000.0, 18.0),
        (Vec3::new(0.0, 7.5, -18.5), Color::srgb(0.72, 0.86, 0.98), 520_000.0, 20.0),
        // North High-Bay Crane Nave backlit north gable sky glow & warm stage bounce
        (Vec3::new(0.0, 9.0, -49.0), Color::srgb(0.76, 0.88, 1.0), 950_000.0, 28.0),
        (Vec3::new(0.0, 6.5, -36.5), Color::srgb(1.0, 0.89, 0.70), 620_000.0, 22.0),
        // West Container Canyon warm afternoon bounce
        (Vec3::new(-24.0, 6.5, -8.0), Color::srgb(1.0, 0.88, 0.68), 680_000.0, 24.0),
        // East Machine Shop warm pendant glow under & over the Mezzanine
        (Vec3::new(26.0, 6.5, -7.0), Color::srgb(1.0, 0.86, 0.64), 680_000.0, 24.0),
        // South Covered Loading Dock cool daylight plaza fill
        (Vec3::new(0.0, 6.0, 17.0), Color::srgb(0.84, 0.91, 0.98), 580_000.0, 22.0),
    ];
    for (pos, color, intensity, range) in fills {
        commands.spawn((
            PointLight {
                color,
                intensity,
                range,
                shadows_enabled: false,
                ..default()
            },
            Transform::from_translation(pos),
            both_layers.clone(),
        ));
    }
}

/// Shared primitive mesh handles reused across all 14 parkour speed-vault & mezzanine rails.
struct RailMeshes {
    top_unit: Handle<Mesh>,
    mid_unit: Handle<Mesh>,
    leg: Handle<Mesh>,
    foot: Handle<Mesh>,
}

/// Spawns a human-scale yellow-topped steel parkour speed-vault rail (0.96m tall) matching its collider.
fn spawn_speed_vault_rail(
    commands: &mut Commands,
    rail_meshes: &RailMeshes,
    rail_gold: &Handle<PainterlyMaterial>,
    rust_steel: &Handle<PainterlyMaterial>,
    base_center: Vec3,
    length: f32,
    along_z: bool,
    cast_top_shadow: bool,
) {
    let yaw = if along_z { std::f32::consts::FRAC_PI_2 } else { 0.0 };
    let rot_y = Quat::from_rotation_y(yaw);
    let top_bar_rot = rot_y * Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);

    let mut top_ent = commands.spawn((
        Mesh3d(rail_meshes.top_unit.clone()),
        MeshMaterial3d(rail_gold.clone()),
        Transform::from_translation(base_center + Vec3::new(0.0, 0.91, 0.0))
            .with_rotation(top_bar_rot)
            .with_scale(Vec3::new(1.0, length, 1.0)),
    ));
    if !cast_top_shadow {
        top_ent.insert(NotShadowCaster);
    }
    commands.spawn((
        Mesh3d(rail_meshes.mid_unit.clone()),
        MeshMaterial3d(rust_steel.clone()),
        Transform::from_translation(base_center + Vec3::new(0.0, 0.45, 0.0))
            .with_rotation(rot_y)
            .with_scale(Vec3::new((length - 0.14).max(0.1), 1.0, 1.0)),
        NotShadowCaster,
    ));
    let leg_half = (length * 0.5 - 0.16).max(0.25);
    for sign in [-1.0_f32, 1.0] {
        let local_off = rot_y * Vec3::new(sign * leg_half, 0.0, 0.0);
        commands.spawn((
            Mesh3d(rail_meshes.leg.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_translation(base_center + local_off + Vec3::new(0.0, 0.46, 0.0)),
            NotShadowCaster,
        ));
        commands.spawn((
            Mesh3d(rail_meshes.foot.clone()),
            MeshMaterial3d(rust_steel.clone()),
            Transform::from_translation(base_center + local_off + Vec3::new(0.0, 0.025, 0.0)),
            NotShadowCaster,
        ));
    }
}
