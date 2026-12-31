use bevy::{pbr::NotShadowCaster, prelude::*};
use game_tricking::{
    environment::spawn_warehouse_environment,
    shaders::PainterlyMaterial,
};

#[test]
fn warehouse_environment_respects_shadow_mesh_and_point_light_budgets() {
    let mut app = App::new();
    app.init_resource::<Assets<Mesh>>();
    app.init_resource::<Assets<PainterlyMaterial>>();
    app.init_resource::<Assets<StandardMaterial>>();
    app.init_resource::<Assets<Image>>();
    app.add_systems(Startup, spawn_warehouse_environment);
    app.update();

    let world = app.world_mut();

    let mut total_meshes = 0usize;
    let mut shadow_casters = 0usize;
    {
        let mut q = world.query::<(&Mesh3d, Option<&NotShadowCaster>)>();
        for (_, not_caster) in q.iter(world) {
            total_meshes += 1;
            if not_caster.is_none() {
                shadow_casters += 1;
            }
        }
    }

    let unique_mesh_assets = world.resource::<Assets<Mesh>>().len();

    let spawn_pos = Vec3::new(0.0, 1.0, 0.0);
    let mut total_point_lights = 0usize;
    let mut spawn_overlapping_lights = 0usize;
    {
        let mut q = world.query::<(&PointLight, &Transform)>();
        for (light, tf) in q.iter(world) {
            total_point_lights += 1;
            if tf.translation.distance(spawn_pos) <= light.range {
                spawn_overlapping_lights += 1;
            }
        }
    }

    assert!(total_meshes > 500, "Warehouse should spawn full 9-zone complex, got {total_meshes}");
    assert!(
        shadow_casters <= 260,
        "Shadow-casting warehouse meshes exceeded budget (<=260): got {shadow_casters} (mark thin mullions/trims/down-sun facades NotShadowCaster)"
    );
    assert!(
        unique_mesh_assets <= 260,
        "Unique allocated Mesh GPU buffers exceeded budget (<=260): got {unique_mesh_assets} (reuse shared Handle<Mesh> outside loops)"
    );
    assert!(
        total_point_lights <= 8 && spawn_overlapping_lights <= 3,
        "Too many overlapping PointLights at Central Main Hall spawn: {spawn_overlapping_lights}/{total_point_lights} (budget <=3)"
    );
}
