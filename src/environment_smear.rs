//! O(N) Screen-Space Temporal Environment Smear for STRIDE (Bevy 0.15 + WebGL2-safe).
//!
//! Architecture:
//! - `EnvCamera` (`order: 0`, `RenderLayers::layer(ENV_RENDER_LAYER)`) renders ONLY the
//!   environment (warehouse architecture, sky, lighting, shadows) into the shared `ViewTarget`
//!   and `ViewDepthTexture`.
//! - `EnvTemporalSmearNode` runs on `EnvCamera` right after `Node3d::EndMainPass` (before
//!   `Tonemapping`), maintaining a single persistent O(N) ping-pong GPU history texture pair
//!   (`2 x W x H`) and writing BOTH the displayed smeared environment (`@location(0)`) and
//!   the updated history (`@location(1)`) in ONE fullscreen draw call (2 texture taps/px!).
//! - `CharacterCamera` (`order: 1`, `RenderLayers::layer(CHARACTER_RENDER_LAYER)`) shares the
//!   exact same `ViewTarget` (`ClearColorConfig::None`) and `ViewDepthTexture`
//!   (`Camera3dDepthLoadOp::Load`), drawing the character + 21-bone 3D wax-crayon smear +
//!   3D doubling ON TOP of the smeared environment with full 3D depth occlusion, followed by
//!   Bloom, Tonemapping, Anisotropic Kuwahara (`PainterlyPostNode`), and crisp 2D HUD.

use std::sync::Mutex;

use bevy::{
    core_pipeline::{
        core_3d::{
            graph::{Core3d, Node3d},
            DEPTH_TEXTURE_SAMPLING_SUPPORTED,
        },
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
            binding_types::{sampler, texture_2d, texture_depth_2d, uniform_buffer},
            BindGroupEntries, BindGroupLayout, BindGroupLayoutEntries, CachedRenderPipelineId,
            ColorTargetState, ColorWrites, Extent3d, FilterMode, FragmentState, Operations,
            PipelineCache, RenderPassColorAttachment, RenderPassDescriptor,
            RenderPipelineDescriptor, Sampler, SamplerBindingType, SamplerDescriptor, ShaderDefVal,
            ShaderStages, ShaderType, SpecializedRenderPipeline, SpecializedRenderPipelines,
            Texture, TextureDescriptor, TextureDimension, TextureFormat, TextureSampleType,
            TextureUsages, TextureView, TextureViewDescriptor,
        },
        renderer::{RenderContext, RenderDevice},
        view::{ExtractedView, ViewDepthTexture, ViewTarget},
        Render, RenderApp, RenderSet,
    },
};

/// Render layer containing all warehouse environment geometry (smeared in screen space).
pub const ENV_RENDER_LAYER: usize = 0;

/// Render layer containing the character, her 3D wax-crayon smear, 3D doubling, contact shadow,
/// and character VFX particles (drawn cleanly ON TOP of the smeared environment).
pub const CHARACTER_RENDER_LAYER: usize = 1;

/// Researched temporal averaging modes supported by `assets/shaders/env_temporal_smear.wgsl`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnvSmearMode {
    /// Mode 0: Classic Linear-RGB Exponential Moving Average (optical shutter / N64 persistence).
    LinearEma = 0,
    /// Mode 1: Perceptual OKLab Exponential Moving Average (uniform lightness, zero sRGB dip).
    OkLabEma = 1,
    /// Mode 2: Chroma-Preserving OKLab Weighted Mean (vibrant gouache, avoids muddy gray).
    ChromaOkLab = 2,
    /// Mode 3: Painterly Dry-Brush Chroma-Preserving OKLab (coarse paper tooth + contrast persistence).
    PainterlyDryBrushOkLab = 3,
}

impl EnvSmearMode {
    /// Default mode, optionally overridden at runtime via `STRIDE_ENV_SMEAR_MODE=0|1|2|3`
    /// for zero-recompile empirical visual comparison of all 4 averaging functions.
    pub fn from_env_or_default() -> Self {
        #[cfg(not(target_arch = "wasm32"))]
        if let Ok(val) = std::env::var("STRIDE_ENV_SMEAR_MODE") {
            return match val.trim() {
                "0" | "linear" => Self::LinearEma,
                "1" | "oklab" => Self::OkLabEma,
                "2" | "chroma" => Self::ChromaOkLab,
                "3" | "painterly" | "drybrush" => Self::PainterlyDryBrushOkLab,
                _ => Self::ChromaOkLab,
            };
        }
        Self::ChromaOkLab
    }

    pub fn as_f32(self) -> f32 {
        (self as u32) as f32
    }
}

/// Minimum combined effective camera speed (m/s) before screen-space environment smear triggers.
/// Keeps idle standing, slow walking (~1.4 m/s), and gentle camera drift 100% crisp & un-smeared!
pub const ENV_SMEAR_SPEED_MIN: f32 = 2.2;

/// Effective camera speed (m/s) reaching full environment smear intensity.
pub const ENV_SMEAR_SPEED_MAX: f32 = 5.8;

/// Maximum exponential decay time constant (seconds) for the persistent O(N) history buffer.
/// Using continuous-time `a(dt) = exp(-dt / tau)` guarantees identical trail length across
/// 24 fps captures, 60 fps WebGL2, and 120 fps desktop monitors.
pub const ENV_SMEAR_MAX_TAU_SECS: f32 = 0.050;

/// Single-frame camera translation jump (m) treated as a camera cut / teleport (flushes history).
const TELEPORT_POS_THRESHOLD: f32 = 1.8;

/// Single-frame camera rotation jump (rad) treated as a camera cut / teleport (flushes history).
const TELEPORT_ANG_THRESHOLD: f32 = 0.65;

/// Camera component enabling and driving the O(N) screen-space temporal environment smear pass.
/// Attached ONLY to `EnvCamera` (`order: 0`).
#[derive(Component, Clone, Copy, Debug, ExtractComponent, ShaderType, PartialEq)]
pub struct EnvTemporalSmearSettings {
    /// x: history_retention a_store in [0, 0.90] (0 = idle / below threshold / reset)
    /// y: display_mix weight in [0, 0.85]
    /// z: pixel_vel_threshold (minimum per-pixel screen speed in UV units before streaking)
    /// w: averaging_mode (0..3)
    pub params0: Vec4,
    /// x: chroma_preserve in [0, 1]
    /// y: viewport aspect ratio (width / height)
    /// z: reset_flag (>0.5 flushes history+depth to current frame)
    /// w: motion_strength in [0, 1]
    pub params1: Vec4,
    /// Exact reversed-Z reprojection matrix: `prev_clip_from_world * curr_clip_from_world.inverse()`
    /// mapping current-frame clip `(ndc.x, ndc.y, depth_z, 1.0)` to previous-frame clip space.
    pub prev_clip_from_curr_clip: Mat4,
}

impl Default for EnvTemporalSmearSettings {
    fn default() -> Self {
        Self {
            params0: Vec4::new(0.0, 0.0, 0.0022, EnvSmearMode::from_env_or_default().as_f32()),
            params1: Vec4::new(0.84, 16.0 / 9.0, 1.0, 0.0),
            prev_clip_from_curr_clip: Mat4::IDENTITY,
        }
    }
}

/// Per-frame camera/scene motion input for [`EnvSmearTracker::step`].
#[derive(Debug, Clone, Copy)]
pub struct EnvSmearInput {
    pub cam_pos: Vec3,
    pub cam_rot: Quat,
    /// Exact camera `clip_from_world = projection.get_clip_from_view() * view_from_world`.
    pub clip_from_world: Mat4,
    /// Viewport width / height aspect ratio.
    pub aspect_ratio: f32,
    pub real_dt: f32,
    pub sim_time_scale: f32,
    pub is_mid_trick: bool,
    pub is_airborne: bool,
    pub is_manual_orbit: bool,
    /// True on clip cuts, resets, or frozen-pose still captures to flush history cleanly.
    pub force_reset: bool,
    pub mode: EnvSmearMode,
}

/// Tracks camera motion, enforces slow-change thresholds & cut resets, and produces
/// framerate-independent `EnvTemporalSmearSettings` + exact `prev_clip_from_curr_clip`
/// reprojection matrices for the O(N) GPU pass.
#[derive(Resource, Debug, Clone)]
pub struct EnvSmearTracker {
    prev_pos: Option<Vec3>,
    prev_rot: Option<Quat>,
    prev_clip_from_world: Option<Mat4>,
    smoothed_lin_vel: Vec3,
    smoothed_ang_vel: Vec3,
    smoothed_strength: f32,
    mode: EnvSmearMode,
}

impl Default for EnvSmearTracker {
    fn default() -> Self {
        Self {
            prev_pos: None,
            prev_rot: None,
            prev_clip_from_world: None,
            smoothed_lin_vel: Vec3::ZERO,
            smoothed_ang_vel: Vec3::ZERO,
            smoothed_strength: 0.0,
            mode: EnvSmearMode::from_env_or_default(),
        }
    }
}

#[inline]
fn smoothstep(edge0: f32, edge1: f32, x: f32) -> f32 {
    let t = ((x - edge0) / (edge1 - edge0).max(1e-5)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

impl EnvSmearTracker {
    pub fn mode(&self) -> EnvSmearMode {
        self.mode
    }

    pub fn set_mode(&mut self, mode: EnvSmearMode) {
        self.mode = mode;
    }

    pub fn reset(&mut self) {
        self.prev_pos = None;
        self.prev_rot = None;
        self.prev_clip_from_world = None;
        self.smoothed_lin_vel = Vec3::ZERO;
        self.smoothed_ang_vel = Vec3::ZERO;
        self.smoothed_strength = 0.0;
    }

    pub fn step(&mut self, input: EnvSmearInput) -> EnvTemporalSmearSettings {
        let mode_f = input.mode.as_f32();
        let aspect = input.aspect_ratio.clamp(0.4, 4.0);
        let make_reset = || EnvTemporalSmearSettings {
            params0: Vec4::new(0.0, 0.0, 0.0022, mode_f),
            params1: Vec4::new(0.84, aspect, 1.0, 0.0),
            prev_clip_from_curr_clip: Mat4::IDENTITY,
        };

        if input.force_reset {
            self.smoothed_lin_vel = Vec3::ZERO;
            self.smoothed_ang_vel = Vec3::ZERO;
            self.smoothed_strength = 0.0;
            self.prev_pos = Some(input.cam_pos);
            self.prev_rot = Some(input.cam_rot);
            self.prev_clip_from_world = Some(input.clip_from_world);
            return make_reset();
        }

        let (Some(prev_pos), Some(prev_rot), Some(prev_vp)) =
            (self.prev_pos, self.prev_rot, self.prev_clip_from_world)
        else {
            self.prev_pos = Some(input.cam_pos);
            self.prev_rot = Some(input.cam_rot);
            self.prev_clip_from_world = Some(input.clip_from_world);
            return make_reset();
        };

        let dp = input.cam_pos - prev_pos;
        let mut dq = (input.cam_rot * prev_rot.inverse()).normalize();
        if dq.w < 0.0 {
            dq = -dq;
        }
        let (axis, angle) = dq.to_axis_angle();

        self.prev_pos = Some(input.cam_pos);
        self.prev_rot = Some(input.cam_rot);
        self.prev_clip_from_world = Some(input.clip_from_world);

        // Camera cut / teleport guard: flush history cleanly on sudden discontinuities
        if dp.length() > TELEPORT_POS_THRESHOLD || angle > TELEPORT_ANG_THRESHOLD {
            self.smoothed_lin_vel = Vec3::ZERO;
            self.smoothed_ang_vel = Vec3::ZERO;
            self.smoothed_strength = 0.0;
            return make_reset();
        }

        let dt_wall = input.real_dt.clamp(0.001, 1.0 / 15.0);
        // Slow-motion invariance: during mid-trick slow-mo, camera tracking follows sim time,
        // so both velocity estimation and exponential decay use effective sim_dt to preserve
        // cohesive trails during dramatic aerial tricks.
        let slowmo_active =
            input.is_mid_trick && !input.is_manual_orbit && input.sim_time_scale < 0.95;
        let dt_eff = if slowmo_active {
            dt_wall * input.sim_time_scale.clamp(0.22, 1.0)
        } else {
            dt_wall
        };

        let raw_lin = (dp / dt_eff).clamp_length_max(16.0);
        // Angular velocity stays in wall-clock time with a small deadzone so tiny idle/roll
        // micro-drift never triggers smear, while real turns/whip-pans/orbits trigger cleanly!
        let raw_ang_mag = angle / dt_wall;
        let raw_ang = if raw_ang_mag > 0.30 {
            axis * ((raw_ang_mag - 0.30) * 0.85).min(4.5)
        } else {
            Vec3::ZERO
        };

        let grounded_settle = !input.is_airborne && !input.is_mid_trick;
        let lin_decay_tau = if grounded_settle { 0.028 } else { 0.062 };
        let alpha_lin = if raw_lin.length_squared() > self.smoothed_lin_vel.length_squared() {
            1.0 - (-dt_wall / 0.028).exp()
        } else {
            1.0 - (-dt_wall / lin_decay_tau).exp()
        };
        let alpha_ang = if raw_ang.length_squared() > self.smoothed_ang_vel.length_squared() {
            1.0 - (-dt_wall / 0.025).exp()
        } else {
            1.0 - (-dt_wall / 0.036).exp()
        };

        self.smoothed_lin_vel = self.smoothed_lin_vel.lerp(raw_lin, alpha_lin.clamp(0.05, 1.0));
        self.smoothed_ang_vel = self.smoothed_ang_vel.lerp(raw_ang, alpha_ang.clamp(0.05, 1.0));

        if self.smoothed_lin_vel.length_squared() < 0.0004 {
            self.smoothed_lin_vel = Vec3::ZERO;
        }
        if self.smoothed_ang_vel.length_squared() < 0.0001 {
            self.smoothed_ang_vel = Vec3::ZERO;
        }

        // Combined effective scene-change speed (m/s equivalent)
        let eff_speed =
            self.smoothed_lin_vel.length() + self.smoothed_ang_vel.length() * 3.8;
        let trick_boost = if input.is_mid_trick {
            1.20
        } else if input.is_airborne {
            1.08
        } else {
            1.0
        };
        let raw_t = smoothstep(ENV_SMEAR_SPEED_MIN, ENV_SMEAR_SPEED_MAX, eff_speed);
        let target_strength = (raw_t * trick_boost).clamp(0.0, 1.0);
        let str_decay_tau = if grounded_settle { 0.024 } else { 0.062 };
        let alpha_s = if target_strength > self.smoothed_strength {
            1.0 - (-dt_wall / 0.030).exp()
        } else {
            1.0 - (-dt_wall / str_decay_tau).exp()
        };
        self.smoothed_strength +=
            (target_strength - self.smoothed_strength) * alpha_s.clamp(0.05, 1.0);

        // Strict slow-scene threshold cutoff: below 0.01 -> exact zero smear & fresh history!
        if self.smoothed_strength < 0.01 {
            self.smoothed_strength = 0.0;
            return make_reset();
        }

        let s = self.smoothed_strength.clamp(0.0, 1.0);
        // Continuous-time framerate-independent exponential retention: a = exp(-dt_eff / tau)
        let tau = ENV_SMEAR_MAX_TAU_SECS * (0.20 + 0.80 * s);
        let history_retention = (-dt_eff / tau.max(1e-4)).exp().clamp(0.0, 0.82);
        let display_mix = (0.26 + 0.24 * s) * smoothstep(0.01, 0.25, s);

        let curr_inv = input.clip_from_world.inverse();
        let prev_clip_from_curr_clip = if curr_inv.is_finite() {
            prev_vp * curr_inv
        } else {
            Mat4::IDENTITY
        };

        EnvTemporalSmearSettings {
            params0: Vec4::new(history_retention, display_mix, 0.0022, mode_f),
            params1: Vec4::new(0.84, aspect, 0.0, s),
            prev_clip_from_curr_clip,
        }
    }
}

/// Render-graph label for the O(N) screen-space temporal environment smear pass.
#[derive(Debug, Hash, PartialEq, Eq, Clone, RenderLabel)]
pub struct EnvTemporalSmearLabel;

/// Bevy plugin wiring the O(N) screen-space temporal environment smear node on `Core3d`.
pub struct EnvTemporalSmearPlugin;

impl Plugin for EnvTemporalSmearPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins((
            ExtractComponentPlugin::<EnvTemporalSmearSettings>::default(),
            UniformComponentPlugin::<EnvTemporalSmearSettings>::default(),
        ));

        let Some(render_app) = app.get_sub_app_mut(RenderApp) else {
            return;
        };

        render_app
            .init_resource::<SpecializedRenderPipelines<EnvTemporalSmearPipeline>>()
            .init_resource::<EnvTemporalHistoryState>()
            .add_systems(
                Render,
                prepare_env_temporal_smear_pipelines.in_set(RenderSet::Prepare),
            )
            .add_render_graph_node::<ViewNodeRunner<EnvTemporalSmearNode>>(
                Core3d,
                EnvTemporalSmearLabel,
            )
            .add_render_graph_edges(
                Core3d,
                (
                    Node3d::EndMainPass,
                    EnvTemporalSmearLabel,
                    Node3d::Tonemapping,
                ),
            );
    }

    fn finish(&self, app: &mut App) {
        let Some(render_app) = app.get_sub_app_mut(RenderApp) else {
            return;
        };
        render_app.init_resource::<EnvTemporalSmearPipeline>();
    }
}

#[derive(Resource)]
struct EnvTemporalSmearPipeline {
    layout: BindGroupLayout,
    sampler: Sampler,
    shader: Handle<Shader>,
}

impl FromWorld for EnvTemporalSmearPipeline {
    fn from_world(world: &mut World) -> Self {
        let render_device = world.resource::<RenderDevice>();
        let layout = if DEPTH_TEXTURE_SAMPLING_SUPPORTED {
            render_device.create_bind_group_layout(
                "env_temporal_smear_bind_group_layout",
                &BindGroupLayoutEntries::sequential(
                    ShaderStages::FRAGMENT,
                    (
                        texture_2d(TextureSampleType::Float { filterable: true }),
                        texture_2d(TextureSampleType::Float { filterable: true }),
                        sampler(SamplerBindingType::Filtering),
                        uniform_buffer::<EnvTemporalSmearSettings>(true),
                        texture_depth_2d(),
                    ),
                ),
            )
        } else {
            render_device.create_bind_group_layout(
                "env_temporal_smear_bind_group_layout_webgl2",
                &BindGroupLayoutEntries::sequential(
                    ShaderStages::FRAGMENT,
                    (
                        texture_2d(TextureSampleType::Float { filterable: true }),
                        texture_2d(TextureSampleType::Float { filterable: true }),
                        sampler(SamplerBindingType::Filtering),
                        uniform_buffer::<EnvTemporalSmearSettings>(true),
                    ),
                ),
            )
        };
        let sampler = render_device.create_sampler(&SamplerDescriptor {
            mag_filter: FilterMode::Linear,
            min_filter: FilterMode::Linear,
            mipmap_filter: FilterMode::Nearest,
            ..default()
        });
        let shader = world
            .resource::<AssetServer>()
            .load("shaders/env_temporal_smear.wgsl");

        Self {
            layout,
            sampler,
            shader,
        }
    }
}

#[derive(PartialEq, Eq, Hash, Clone, Copy)]
struct EnvTemporalSmearPipelineKey {
    texture_format: TextureFormat,
}

impl SpecializedRenderPipeline for EnvTemporalSmearPipeline {
    type Key = EnvTemporalSmearPipelineKey;

    fn specialize(&self, key: Self::Key) -> RenderPipelineDescriptor {
        let target = Some(ColorTargetState {
            format: key.texture_format,
            blend: None,
            write_mask: ColorWrites::ALL,
        });
        let mut shader_defs = Vec::new();
        if !DEPTH_TEXTURE_SAMPLING_SUPPORTED {
            shader_defs.push(ShaderDefVal::from("NO_DEPTH_TEXTURE_SUPPORT"));
        }
        RenderPipelineDescriptor {
            label: Some("env_temporal_smear_pipeline".into()),
            layout: vec![self.layout.clone()],
            vertex: fullscreen_shader_vertex_state(),
            fragment: Some(FragmentState {
                shader: self.shader.clone(),
                shader_defs,
                entry_point: "fragment".into(),
                // Dual MRT output: @location(0) -> display ViewTarget, @location(1) -> O(N) history
                targets: vec![target.clone(), target],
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
struct EnvTemporalSmearPipelineId(CachedRenderPipelineId);

fn prepare_env_temporal_smear_pipelines(
    mut commands: Commands,
    pipeline_cache: Res<PipelineCache>,
    mut pipelines: ResMut<SpecializedRenderPipelines<EnvTemporalSmearPipeline>>,
    smear_pipeline: Res<EnvTemporalSmearPipeline>,
    views: Query<(Entity, &ExtractedView), With<EnvTemporalSmearSettings>>,
) {
    for (entity, view) in &views {
        let texture_format = if view.hdr {
            ViewTarget::TEXTURE_FORMAT_HDR
        } else {
            TextureFormat::bevy_default()
        };
        let id = pipelines.specialize(
            &pipeline_cache,
            &smear_pipeline,
            EnvTemporalSmearPipelineKey { texture_format },
        );
        commands
            .entity(entity)
            .insert(EnvTemporalSmearPipelineId(id));
    }
}

struct PingPongHistory {
    width: u32,
    height: u32,
    format: TextureFormat,
    _textures: [Texture; 2],
    views: [TextureView; 2],
    read_idx: usize,
    initialized: bool,
}

#[derive(Resource, Default)]
struct EnvTemporalHistoryState(Mutex<Option<PingPongHistory>>);

impl PingPongHistory {
    fn new(device: &RenderDevice, width: u32, height: u32, format: TextureFormat) -> Self {
        let make_tex = |label: &'static str| {
            let tex = device.create_texture(&TextureDescriptor {
                label: Some(label),
                size: Extent3d {
                    width,
                    height,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: TextureDimension::D2,
                format,
                usage: TextureUsages::RENDER_ATTACHMENT | TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            });
            let view = tex.create_view(&TextureViewDescriptor::default());
            (tex, view)
        };
        let (t0, v0) = make_tex("env_temporal_smear_history_a");
        let (t1, v1) = make_tex("env_temporal_smear_history_b");
        Self {
            width,
            height,
            format,
            _textures: [t0, t1],
            views: [v0, v1],
            read_idx: 0,
            initialized: false,
        }
    }
}

#[derive(Default)]
struct EnvTemporalSmearNode;

impl ViewNode for EnvTemporalSmearNode {
    type ViewQuery = (
        &'static ViewTarget,
        &'static ViewDepthTexture,
        &'static EnvTemporalSmearPipelineId,
        &'static DynamicUniformIndex<EnvTemporalSmearSettings>,
    );

    fn run<'w>(
        &self,
        _graph: &mut RenderGraphContext,
        render_context: &mut RenderContext<'w>,
        (view_target, view_depth, pipeline_id, settings_index): QueryItem<'w, Self::ViewQuery>,
        world: &'w World,
    ) -> Result<(), NodeRunError> {
        let pipeline_cache = world.resource::<PipelineCache>();
        let smear_pipeline = world.resource::<EnvTemporalSmearPipeline>();
        let settings_uniforms = world.resource::<ComponentUniforms<EnvTemporalSmearSettings>>();
        let history_state = world.resource::<EnvTemporalHistoryState>();

        let Some(pipeline) = pipeline_cache.get_render_pipeline(pipeline_id.0) else {
            return Ok(());
        };
        let Some(settings_binding) = settings_uniforms.uniforms().binding() else {
            return Ok(());
        };

        let tex_size = view_target.main_texture().size();
        let format = view_target.main_texture_format();

        let mut guard = history_state.0.lock().unwrap();
        let needs_alloc = match guard.as_ref() {
            Some(h) => h.width != tex_size.width || h.height != tex_size.height || h.format != format,
            None => true,
        };
        if needs_alloc {
            *guard = Some(PingPongHistory::new(
                render_context.render_device(),
                tex_size.width,
                tex_size.height,
                format,
            ));
        }
        let history = guard.as_mut().unwrap();
        let read_idx = history.read_idx;
        let write_idx = 1 - read_idx;

        let post_process = view_target.post_process_write();

        // On the very first frame after allocation/resize, bind `post_process.source` as both
        // current and history so uninitialized GPU memory is never sampled!
        let history_read_view: &TextureView = if history.initialized {
            &history.views[read_idx]
        } else {
            post_process.source
        };
        let history_write_view: &TextureView = &history.views[write_idx];

        let bind_group = if DEPTH_TEXTURE_SAMPLING_SUPPORTED {
            render_context.render_device().create_bind_group(
                "env_temporal_smear_bind_group",
                &smear_pipeline.layout,
                &BindGroupEntries::sequential((
                    post_process.source,
                    history_read_view,
                    &smear_pipeline.sampler,
                    settings_binding,
                    view_depth.view(),
                )),
            )
        } else {
            render_context.render_device().create_bind_group(
                "env_temporal_smear_bind_group_webgl2",
                &smear_pipeline.layout,
                &BindGroupEntries::sequential((
                    post_process.source,
                    history_read_view,
                    &smear_pipeline.sampler,
                    settings_binding,
                )),
            )
        };

        {
            let mut render_pass = render_context.begin_tracked_render_pass(RenderPassDescriptor {
                label: Some("env_temporal_smear_pass"),
                color_attachments: &[
                    Some(RenderPassColorAttachment {
                        view: post_process.destination,
                        resolve_target: None,
                        ops: Operations::default(),
                    }),
                    Some(RenderPassColorAttachment {
                        view: history_write_view,
                        resolve_target: None,
                        ops: Operations::default(),
                    }),
                ],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
            });

            render_pass.set_render_pipeline(pipeline);
            render_pass.set_bind_group(0, &bind_group, &[settings_index.index()]);
            render_pass.draw(0..3, 0..1);
        }

        history.read_idx = write_idx;
        history.initialized = true;
        Ok(())
    }
}
