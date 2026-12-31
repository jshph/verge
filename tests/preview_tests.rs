#![cfg(feature = "preview")]

use std::fs;
use std::process::Command;

use verge::geometry::rect_xy;
use verge::ir::{
    ExtrudePath, IRNode, ProcessRecipe, Program, Provenance, Role, SegmentValue, TravelMove, Vec3,
};
use verge::machine::MachineProfile;
use verge::preview::render_preview_html;
use verge::verifier::{Issue, Severity, verify_program};

fn build_multilayer_program() -> Program {
    let machine = MachineProfile::bambu_a1_mini();
    let mut nodes = Vec::new();

    for layer in 0..4 {
        let z = 0.2 + layer as f64 * 0.2;
        let mut recipe = ProcessRecipe::for_material(&machine.material);
        recipe.print_speed = SegmentValue::Scalar(80.0);
        recipe.line_width = SegmentValue::PerSegment(vec![0.42, 0.48, 0.54, 0.42]);

        let outer_pts: Vec<Vec3> = rect_xy(20.0, 60.0, 20.0, 60.0)
            .into_iter()
            .map(|[x, y]| [x, y, z])
            .collect();
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            outer_pts,
            Role::OuterWall,
            recipe.clone(),
            Provenance::new("wall_outer", Some(layer)),
            true,
        )));

        nodes.push(IRNode::Travel(TravelMove {
            points: vec![[20.0, 20.0, z], [25.0, 25.0, z]],
            role: Role::Travel,
            speed: 180.0,
            retract: true,
            retract_distance: 0.8,
            retract_speed: 35.0,
            unretract_speed: 35.0,
            unretract_extra: 0.0,
            wipe_points: None,
            wipe_while_retracting: false,
            provenance: Provenance::new("travel_hop", Some(layer)),
        }));

        let overhang_pts: Vec<Vec3> = vec![[25.0, 25.0, z], [55.0, 25.0, z], [55.0, 35.0, z]];
        let mut ov_recipe = recipe;
        ov_recipe.line_width = SegmentValue::Scalar(0.38);
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            overhang_pts,
            Role::Overhang,
            ov_recipe,
            Provenance::new("overhang_lip</script>", Some(layer)),
            false,
        )));
    }

    Program::new(nodes, machine)
}

#[test]
fn click_to_patch_html_contains_ui_presets_and_command_templates() {
    let program = build_multilayer_program();
    let mut report = verify_program(&program, None, None);
    report.warnings.push(Issue {
        severity: Severity::Warning,
        code: "OVERHANG_CURL".to_string(),
        message: "Steep overhang near front lip".to_string(),
        node_index: Some(2),
        feature_id: Some("overhang_lip".to_string()),
        location_xyz: Some([40.0, 25.0, 0.6]),
        metric: None,
    });

    let html = render_preview_html(
        &program,
        Some(&report),
        "Bracket <test> & \"demo\"",
    );

    // Offline, zero-CDN guarantee
    assert!(!html.contains("http://"), "preview HTML must not reference http://");
    assert!(!html.contains("https://"), "preview HTML must not reference https://");

    // Proper HTML escaping of title and safe JSON embedding of </script>
    assert!(html.contains("Bracket &lt;test&gt; &amp; &quot;demo&quot;"));
    assert!(html.contains(r#""feature_id":"wall_outer""#));
    assert!(html.contains(r#""feature_id":"overhang_lip<\/script>""#));

    // Click-to-Patch inspector UI elements
    for expected in [
        r#"id="patch-panel""#,
        "Patch This Spot",
        r#"id="patch-xyz""#,
        r#"id="patch-layer""#,
        r#"id="patch-role""#,
        r#"id="patch-fid""#,
        r#"id="patch-width""#,
        r#"id="sel-patch-fix""#,
        r#"id="rng-patch-radius""#,
        r#"min="2" max="25" step="1" value="8""#,
        r#"id="btn-copy-cli""#,
        r#"id="btn-copy-py""#,
        r#"id="btn-patch-close""#,
        "pickAtScreen",
        "drawPatchOverlay",
        "selectPatchFromIssue",
        "document.execCommand('copy')",
        "e.key === 'Escape'",
    ] {
        assert!(html.contains(expected), "missing expected preview token: {expected}");
    }

    // All 8 defect presets in dropdown
    for preset in [
        "overhang",
        "stringing",
        "seam",
        "bridge",
        "ringing",
        "weak-layer",
        "under-extrusion",
        "over-extrusion",
    ] {
        let opt = format!(r#"<option value="{preset}">{preset}</option>"#);
        assert!(html.contains(&opt), "missing defect preset option: {preset}");
    }

    // CLI and Python command templates
    assert!(html.contains(
        "verge patch plate.gcode.3mf --at ${x},${y},${z} --radius ${r} --fix ${fix} -o fixed.gcode.3mf"
    ));
    assert!(html.contains(
        r#"patched, _ = prog.patch_at(${x}, ${y}, ${z}, radius=${r}, fix="${fix}")"#
    ));
}

#[test]
fn inline_script_passes_node_syntax_check() {
    let program = build_multilayer_program();
    let report = verify_program(&program, None, None);
    let html = render_preview_html(&program, Some(&report), "Syntax Check");

    let start = html.find("<script>").expect("missing <script> tag") + "<script>".len();
    let end = html[start..]
        .find("</script>")
        .expect("missing closing </script> tag")
        + start;
    let script = &html[start..end];
    assert!(
        !script.contains("</script>"),
        "inline script must not contain unescaped </script>"
    );

    let node_ok = Command::new("node")
        .arg("--version")
        .output()
        .map(|o| o.status.success())
        .unwrap_or(false);
    if !node_ok {
        return;
    }

    let tmp_path = std::env::temp_dir().join(format!(
        "verge_preview_check_{}.js",
        std::process::id()
    ));
    fs::write(&tmp_path, script).expect("write temp preview script");

    let out = Command::new("node")
        .arg("--check")
        .arg(&tmp_path)
        .output()
        .expect("run node --check");

    let _ = fs::remove_file(&tmp_path);

    assert!(
        out.status.success(),
        "node --check failed:\nstdout: {}\nstderr: {}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
}
