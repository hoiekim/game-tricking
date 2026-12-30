//! Real-time Anisotropic Kuwahara & warm gouache post-processing pass for Bevy 0.15.
//!
//! Runs on `Core3d` between `Node3d::Tonemapping` and `Node3d::EndMainPassPostProcessing`
//! so the entire 3D world + character becomes a unified hand-painted gouache frame while
//! 2D UI / HUD text remains razor-sharp. Compatible with both native Vulkan HDR and WebGL2 WASM.

use bevy::{
    core_pipeline::{
        core_3d::graph::{Core3d, Node3d},
        fullscreen_vertex_shader::fullscreen_shader_vertex_state,
    },
    ecs::query::QueryItem,
    prelude::*,
    render::{
        extract_component::{
            ComponentUniforms, DynamicUniformIndex, ExtractComponent, ExtractComponentPlugin,
            UniformComponentPlugin,
        },
        render_graph::{
            NodeRunError, RenderGraphApp, RenderGraphContext, RenderLabel, ViewNode, ViewNodeRunner,
        },
        render_resource::{
            binding_types::{sampler, texture_2d, uniform_buffer},
            BindGroupEntries, BindGroupLayout, BindGroupLayoutEntries, CachedRenderPipelineId,
            ColorTargetState, ColorWrites, FilterMode, FragmentState, Operations, PipelineCache,
            RenderPassColorAttachment, RenderPassDescriptor, RenderPipelineDescriptor, Sampler,
            SamplerBindingType, SamplerDescriptor, ShaderStages, ShaderType,
            SpecializedRenderPipeline, SpecializedRenderPipelines, TextureFormat,
            TextureSampleType,
        },
        renderer::{RenderContext, RenderDevice},
        view::{ExtractedView, ViewTarget},
        Render, RenderApp, RenderSet,
    },
};

/// Camera component enabling and tuning the painterly gouache post-processing pass.
#[derive(Component, Clone, Copy, Debug, ExtractComponent, ShaderType)]
#[allow(dead_code)]
pub struct PainterlyPostSettings {
    /// x: brush_radius_px, y: blend, z: edge_crispness, w: anisotropy_alpha
    pub params0: Vec4,
    /// x: saturation, y: split_tone_strength, z: canvas_tooth, w: shadow_lift
    pub params1: Vec4,
}

impl Default for PainterlyPostSettings {
    fn default() -> Self {
        Self {
            // Crisp restrained anisotropic gouache brushwork (keeps stonework & eyes sharp while unifying CG planes)
            params0: Vec4::new(3.1, 0.72, 0.44, 0.88),
            // Rich sunlit pigment saturation, warm gold / cool periwinkle split-tone, true deep dark anchors
            params1: Vec4::new(1.16, 0.24, 0.022, 0.004),
        }
    }
}

/// Render-graph label for the painterly post-processing node.
#[derive(Debug, Hash, PartialEq, Eq, Clone, RenderLabel)]
pub struct PainterlyPostLabel;

pub struct PainterlyPostPlugin;

impl Plugin for PainterlyPostPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins((
            ExtractComponentPlugin::<PainterlyPostSettings>::default(),
            UniformComponentPlugin::<PainterlyPostSettings>::default(),
        ));

        let Some(render_app) = app.get_sub_app_mut(RenderApp) else {
            return;
        };

        render_app
            .init_resource::<SpecializedRenderPipelines<PainterlyPostPipeline>>()
            .add_systems(
                Render,
                prepare_painterly_post_pipelines.in_set(RenderSet::Prepare),
            )
            .add_render_graph_node::<ViewNodeRunner<PainterlyPostNode>>(Core3d, PainterlyPostLabel)
            .add_render_graph_edges(
                Core3d,
                (
                    Node3d::Tonemapping,
                    PainterlyPostLabel,
                    Node3d::EndMainPassPostProcessing,
                ),
            );
    }

    fn finish(&self, app: &mut App) {
        let Some(render_app) = app.get_sub_app_mut(RenderApp) else {
            return;
        };
        render_app.init_resource::<PainterlyPostPipeline>();
    }
}

#[derive(Resource)]
struct PainterlyPostPipeline {
    layout: BindGroupLayout,
    sampler: Sampler,
    shader: Handle<Shader>,
}

impl FromWorld for PainterlyPostPipeline {
    fn from_world(world: &mut World) -> Self {
        let render_device = world.resource::<RenderDevice>();
        let layout = render_device.create_bind_group_layout(
            "painterly_post_bind_group_layout",
            &BindGroupLayoutEntries::sequential(
                ShaderStages::FRAGMENT,
                (
                    texture_2d(TextureSampleType::Float { filterable: true }),
                    sampler(SamplerBindingType::Filtering),
                    uniform_buffer::<PainterlyPostSettings>(true),
                ),
            ),
        );
        let sampler = render_device.create_sampler(&SamplerDescriptor {
            mag_filter: FilterMode::Linear,
            min_filter: FilterMode::Linear,
            mipmap_filter: FilterMode::Linear,
            ..default()
        });
        let shader = world
            .resource::<AssetServer>()
            .load("shaders/painterly_post.wgsl");

        Self {
            layout,
            sampler,
            shader,
        }
    }
}

#[derive(PartialEq, Eq, Hash, Clone, Copy)]
struct PainterlyPostPipelineKey {
    texture_format: TextureFormat,
}

impl SpecializedRenderPipeline for PainterlyPostPipeline {
    type Key = PainterlyPostPipelineKey;

    fn specialize(&self, key: Self::Key) -> RenderPipelineDescriptor {
        RenderPipelineDescriptor {
            label: Some("painterly_post_pipeline".into()),
            layout: vec![self.layout.clone()],
            vertex: fullscreen_shader_vertex_state(),
            fragment: Some(FragmentState {
                shader: self.shader.clone(),
                shader_defs: vec![],
                entry_point: "fragment".into(),
                targets: vec![Some(ColorTargetState {
                    format: key.texture_format,
                    blend: None,
                    write_mask: ColorWrites::ALL,
                })],
            }),
            primitive: default(),
            depth_stencil: None,
            multisample: default(),
            push_constant_ranges: vec![],
            zero_initialize_workgroup_memory: false,
        }
    }
}

#[derive(Component)]
struct PainterlyPostPipelineId(CachedRenderPipelineId);

fn prepare_painterly_post_pipelines(
    mut commands: Commands,
    pipeline_cache: Res<PipelineCache>,
    mut pipelines: ResMut<SpecializedRenderPipelines<PainterlyPostPipeline>>,
    post_pipeline: Res<PainterlyPostPipeline>,
    views: Query<(Entity, &ExtractedView), With<PainterlyPostSettings>>,
) {
    for (entity, view) in &views {
        let texture_format = if view.hdr {
            ViewTarget::TEXTURE_FORMAT_HDR
        } else {
            TextureFormat::bevy_default()
        };
        let id = pipelines.specialize(
            &pipeline_cache,
            &post_pipeline,
            PainterlyPostPipelineKey { texture_format },
        );
        commands.entity(entity).insert(PainterlyPostPipelineId(id));
    }
}

#[derive(Default)]
struct PainterlyPostNode;

impl ViewNode for PainterlyPostNode {
    type ViewQuery = (
        &'static ViewTarget,
        &'static PainterlyPostPipelineId,
        &'static DynamicUniformIndex<PainterlyPostSettings>,
    );

    fn run<'w>(
        &self,
        _graph: &mut RenderGraphContext,
        render_context: &mut RenderContext<'w>,
        (view_target, pipeline_id, settings_index): QueryItem<'w, Self::ViewQuery>,
        world: &'w World,
    ) -> Result<(), NodeRunError> {
        let pipeline_cache = world.resource::<PipelineCache>();
        let post_pipeline = world.resource::<PainterlyPostPipeline>();
        let settings_uniforms = world.resource::<ComponentUniforms<PainterlyPostSettings>>();

        let Some(pipeline) = pipeline_cache.get_render_pipeline(pipeline_id.0) else {
            return Ok(());
        };
        let Some(settings_binding) = settings_uniforms.uniforms().binding() else {
            return Ok(());
        };

        let post_process = view_target.post_process_write();

        let bind_group = render_context.render_device().create_bind_group(
            "painterly_post_bind_group",
            &post_pipeline.layout,
            &BindGroupEntries::sequential((
                post_process.source,
                &post_pipeline.sampler,
                settings_binding,
            )),
        );

        let mut render_pass = render_context.begin_tracked_render_pass(RenderPassDescriptor {
            label: Some("painterly_post_pass"),
            color_attachments: &[Some(RenderPassColorAttachment {
                view: post_process.destination,
                resolve_target: None,
                ops: Operations::default(),
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
        });

        render_pass.set_render_pipeline(pipeline);
        render_pass.set_bind_group(0, &bind_group, &[settings_index.index()]);
        render_pass.draw(0..3, 0..1);

        Ok(())
    }
}
