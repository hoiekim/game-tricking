use std::fs;
use std::path::Path;

fn read_repo_file(rel: &str) -> String {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(rel);
    fs::read_to_string(&path).unwrap_or_else(|e| panic!("failed to read {}: {e}", path.display()))
}

fn strip_line_comments(src: &str) -> String {
    src.lines()
        .map(|line| line.split("//").next().unwrap_or(""))
        .collect::<Vec<_>>()
        .join("\n")
}

#[test]
fn painterly_post_wgsl_keeps_zero_transcendentals_and_tap_budget() {
    let src = strip_line_comments(&read_repo_file("assets/shaders/painterly_post.wgsl"));

    assert!(
        !src.contains("pow("),
        "painterly_post.wgsl must stay pow()-free (use sqrt / c*c / x^4.5) for WebGL2 fillrate"
    );
    assert!(
        !src.contains("exp("),
        "painterly_post.wgsl must stay exp()-free (use precomputed ring radial weights)"
    );

    let texture_sample_calls = src.matches("textureSample(").count();
    assert!(
        texture_sample_calls <= 12,
        "painterly_post.wgsl source should keep compact loop/tap structure (<=12 textureSample sites), found {texture_sample_calls}"
    );
}

#[test]
fn painterly_toon_wgsl_preserves_triplanar_zero_weight_axis_skip() {
    let src = read_repo_file("assets/shaders/painterly_toon.wgsl");
    assert!(
        src.contains("w.x >= 0.05") && src.contains("w.y >= 0.05") && src.contains("w.z >= 0.05"),
        "painterly_toon.wgsl must skip <0.05 triplanar axes so flat walls/floors run 9 Voronoi cells instead of 27"
    );
}

#[test]
fn character_smear_wgsl_preserves_pre_skinning_clip_crown_and_pinhole_guards() {
    let src = read_repo_file("assets/shaders/character_smear.wgsl");

    let early_clip = src
        .find("is_double_pass && global_strength <= 0.001")
        .expect("character_smear.wgsl must include uniform idle double-pass fast-path clip");
    let skin_call = src
        .find("skinning::skin_model")
        .expect("character_smear.wgsl must skin vertices");
    assert!(
        early_clip < skin_call,
        "Uniform idle double-pass fast-path clip must execute BEFORE 4-bone skinning::skin_model"
    );

    assert!(
        src.contains("w.x > 0.05") && src.contains("w.y > 0.05") && src.contains("w.z > 0.05"),
        "character_smear.wgsl triplanar_brush_field must skip <0.05 weight axes"
    );
    assert!(
        src.contains("let limb_axis"),
        "character_smear.wgsl must use front/back-invariant 1D limb_axis crown spire profile"
    );
    assert!(
        src.contains("fwidth(u_screen)"),
        "character_smear.wgsl must compute Nyquist-safe fwidth(u_screen) in uniform control flow"
    );
    assert!(
        src.contains("select(0.50, 0.56, is_body_or_head)"),
        "character_smear.wgsl must keep inner 50..56% core solid to prevent interior pant pinholes"
    );
    assert!(
        src.contains("!is_front") && src.contains("is_face_bind") && src.contains("is_front_torso_bind"),
        "character_smear.wgsl must discard interior back-faces on face & front torso so facing away never reveals the face or front T-shirt"
    );
    assert!(
        src.contains("shadow_honest_pastel") && src.contains("shadow_factor"),
        "character_smear.wgsl must scale pastel wakes by real PBR shadow_factor so shadowed smears never glow neon"
    );
    assert!(
        src.contains("fn cold_press_paper_tooth") && src.contains("fn smudged_pastel_albedo"),
        "character_smear.wgsl must preserve ultra-coarse cold-press paper tooth and 3D smudged color mixing"
    );

    let code_only = strip_line_comments(&src);
    assert!(
        !code_only.contains("pow("),
        "character_smear.wgsl must stay pow()-free (use sqrt/squaring) for WebGL2 fillrate"
    );
    assert!(
        code_only.contains("fn transform_delta_old") && code_only.contains("full_pastel_fast"),
        "character_smear.wgsl must keep zero-mat4-spill vertex delta helpers and fast-path Voronoi/gouache skip on full smear/double pixels"
    );
    assert!(
        code_only.contains("var best_cell = n;"),
        "character_smear.wgsl voronoi_brush_plane must hoist best_id hash outside the 3x3 loop"
    );
    assert!(
        code_only.contains("view_pull") && code_only.contains("view_smear") && code_only.contains("is_warm_yellow"),
        "character_smear.wgsl must gate vertex pull and active_smear on side_view and guard warm yellow against lime-green hue rotation"
    );
    assert!(
        code_only.contains("clip_world_pos")
            && code_only.contains("let in_front = dot(world_pos - live_pos, cam_back);")
            && code_only.contains("position_world_to_clip(clip_world_pos)")
            && !code_only.contains("is_double_pass && in.smear_bind.y < 1.38")
            && code_only.contains("silhouette_pull")
            && code_only.contains("dbl_cam_keep"),
        "character_smear.wgsl must push doubled-limb clip depth strictly along the camera ray behind live_pos without culling double-sided limb silhouettes, and anchor camera-facing limb cores against see-through cutout holes"
    );
}

#[test]
fn web_canvas_auto_fit_is_never_broken_by_scale_factor_override() {
    let main_rs = read_repo_file("src/main.rs");
    assert!(
        main_rs.contains("fit_canvas_to_parent: true"),
        "src/main.rs must keep fit_canvas_to_parent: true for automatic browser viewport sizing"
    );
    assert!(
        !main_rs.contains("set_scale_factor_override"),
        "src/main.rs must NEVER call set_scale_factor_override on WASM (it triggers winit request_inner_size and breaks fit_canvas_to_parent)"
    );

    let index_html = read_repo_file("index.html");
    assert!(
        index_html.contains("width: 100% !important;")
            && index_html.contains("height: 100% !important;"),
        "index.html #game-canvas must lock width/height to 100% !important"
    );
}
