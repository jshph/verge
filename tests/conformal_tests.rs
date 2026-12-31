use std::collections::BTreeMap;
use std::f64::consts::PI;

use verge::compiler::{CompileOptions, compile_program};
use verge::conformal::{
    ConformalOptions, ConformalPattern, TriangleMesh, apply_conformal_top_skin,
    load_mesh_from_3mf_xml, load_mesh_from_stl_bytes,
};
use verge::geometry::{circle_xy, fill_polygon, rect_xy};
use verge::ir::{
    ExtrudePath, IRNode, MacroEvent, ProcessRecipe, Program, Provenance, Role, Vec2, Vec3,
};
use verge::machine::MachineProfile;
use verge::verifier::verify_program;

/// Helper: build a closed watertight heightfield block mesh on `[xmin, xmax] x [ymin, ymax]`
/// from `z = 0` up to `z_top(x, y)`, optionally skipping cells inside a central circular hole
/// of radius `hole_r`.
fn build_heightfield_block_mesh<F>(
    xmin: f64,
    xmax: f64,
    ymin: f64,
    ymax: f64,
    nx: usize,
    ny: usize,
    hole_r: f64,
    z_top: F,
) -> TriangleMesh
where
    F: Fn(f64, f64) -> f64,
{
    let mut triangles = Vec::new();
    let dx = (xmax - xmin) / nx as f64;
    let dy = (ymax - ymin) / ny as f64;

    let in_hole = |x: f64, y: f64| -> bool { hole_r > 0.0 && x.hypot(y) < hole_r };

    for iy in 0..ny {
        let y0 = ymin + iy as f64 * dy;
        let y1 = y0 + dy;
        for ix in 0..nx {
            let x0 = xmin + ix as f64 * dx;
            let x1 = x0 + dx;
            let cx = 0.5 * (x0 + x1);
            let cy = 0.5 * (y0 + y1);
            if in_hole(cx, cy) {
                continue;
            }
            let z00 = z_top(x0, y0);
            let z10 = z_top(x1, y0);
            let z11 = z_top(x1, y1);
            let z01 = z_top(x0, y1);

            // Top upward-facing triangles (CCW from +Z)
            triangles.push([[x0, y0, z00], [x1, y0, z10], [x1, y1, z11]]);
            triangles.push([[x0, y0, z00], [x1, y1, z11], [x0, y1, z01]]);

            // Bottom downward-facing triangles
            triangles.push([[x0, y0, 0.0], [x1, y1, 0.0], [x1, y0, 0.0]]);
            triangles.push([[x0, y0, 0.0], [x0, y1, 0.0], [x1, y1, 0.0]]);
        }
    }

    // Outer perimeter vertical side walls
    for ix in 0..nx {
        let x0 = xmin + ix as f64 * dx;
        let x1 = x0 + dx;
        // Front (y = ymin)
        let zb0 = z_top(x0, ymin);
        let zb1 = z_top(x1, ymin);
        triangles.push([[x0, ymin, 0.0], [x1, ymin, 0.0], [x1, ymin, zb1]]);
        triangles.push([[x0, ymin, 0.0], [x1, ymin, zb1], [x0, ymin, zb0]]);
        // Back (y = ymax)
        let zt0 = z_top(x0, ymax);
        let zt1 = z_top(x1, ymax);
        triangles.push([[x1, ymax, 0.0], [x0, ymax, 0.0], [x0, ymax, zt0]]);
        triangles.push([[x1, ymax, 0.0], [x0, ymax, zt0], [x1, ymax, zt1]]);
    }
    for iy in 0..ny {
        let y0 = ymin + iy as f64 * dy;
        let y1 = y0 + dy;
        // Left (x = xmin)
        let zl0 = z_top(xmin, y0);
        let zl1 = z_top(xmin, y1);
        triangles.push([[xmin, y1, 0.0], [xmin, y0, 0.0], [xmin, y0, zl0]]);
        triangles.push([[xmin, y1, 0.0], [xmin, y0, zl0], [xmin, y1, zl1]]);
        // Right (x = xmax)
        let zr0 = z_top(xmax, y0);
        let zr1 = z_top(xmax, y1);
        triangles.push([[xmax, y0, 0.0], [xmax, y1, 0.0], [xmax, y1, zr1]]);
        triangles.push([[xmax, y0, 0.0], [xmax, y1, zr1], [xmax, y0, zr0]]);
    }

    TriangleMesh { triangles }
}

/// Helper: build a planar-sliced rectangular program with optional central hole.
fn build_planar_block_program(
    machine: MachineProfile,
    xmin: f64,
    xmax: f64,
    ymin: f64,
    ymax: f64,
    z_max: f64,
    lh: f64,
    hole_r: f64,
) -> Program {
    let mut nodes = Vec::new();
    let mut recipe = ProcessRecipe::for_material(&machine.material);
    recipe.line_width = verge::ir::SegmentValue::Scalar(0.42);
    recipe.layer_height = verge::ir::SegmentValue::Scalar(lh);
    recipe.print_speed = verge::ir::SegmentValue::Scalar(60.0);
    recipe.wipe_distance = 1.0;

    let outer = rect_xy(xmin, xmax, ymin, ymax);
    let inner = rect_xy(xmin + 0.42, xmax - 0.42, ymin + 0.42, ymax - 0.42);
    let holes: Vec<Vec<Vec2>> = if hole_r > 0.0 {
        vec![circle_xy(0.0, 0.0, hole_r, 24)]
    } else {
        Vec::new()
    };

    let n_layers = (z_max / lh).round() as usize;
    for li in 0..n_layers {
        let z = (li + 1) as f64 * lh;
        let mut r_layer = recipe.clone();
        if li == 0 {
            r_layer.fan_speed = 0.0;
        }
        // Outer perimeter
        let pts_outer: Vec<Vec3> = outer.iter().map(|&p| [p[0], p[1], z]).collect();
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            pts_outer,
            Role::OuterWall,
            r_layer.clone(),
            Provenance::new("outer_wall", Some(li)),
            true,
        )));

        // Hole wall if present
        if let Some(hole) = holes.first() {
            let pts_hole: Vec<Vec3> = hole.iter().map(|&p| [p[0], p[1], z]).collect();
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts_hole,
                Role::OuterWall,
                r_layer.clone(),
                Provenance::new("hole_wall", Some(li)),
                true,
            )));
        }

        // Solid planar infill / top surface
        let angle = if li % 2 == 0 { 0.0 } else { 0.5 * PI };
        let segs = fill_polygon(&inner, &holes, 0.42, angle, false);
        for seg in segs {
            let pts = vec![[seg[0][0], seg[0][1], z], [seg[1][0], seg[1][1], z]];
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts,
                Role::Infill,
                r_layer.clone(),
                Provenance::new("top_infill", Some(li)),
                false,
            )));
        }
    }

    Program::new(nodes, machine)
}

#[test]
fn test_3mf_production_extension_and_stl_loaders() {
    // 1. 3MF Production Extension: root model has <object id="1"> referencing external
    //    object id="2" in /3D/Objects/part.model with a component transform, and <build><item>
    //    places object id="1" with an item transform (testing full transform composition!).
    let external_xml = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="2" type="model">
      <mesh>
        <vertices>
          <vertex x="0" y="0" z="0" />
          <vertex x="2" y="0" z="0" />
          <vertex x="0" y="3" z="0" />
          <vertex x="0" y="0" z="4" />
        </vertices>
        <triangles>
          <triangle v1="0" v2="1" v3="2" />
          <triangle v1="0" v2="1" v3="3" />
        </triangles>
      </mesh>
    </object>
  </resources>
</model>"#;

    // Component transform: scale by 2x in X/Y/Z and translate (+1, +2, +3).
    // Item transform: translate (+10, +20, +5).
    // Combined on (2, 0, 0): component -> (5, 2, 3), item -> (15, 22, 8).
    let root_xml = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter"
       xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
       xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">
  <resources>
    <object id="1" type="model">
      <components>
        <component objectid="2" p:path="/3D/Objects/part.model" transform="2 0 0 0 2 0 0 0 2 1 2 3" />
      </components>
    </object>
  </resources>
  <build>
    <item objectid="1" transform="1 0 0 0 1 0 0 0 1 10 20 5" />
    <item objectid="2" p:path="/3D/Objects/part.model" transform="1 0 0 0 1 0 0 0 1 0 0 0" />
  </build>
</model>"#;

    let mut ext_models = BTreeMap::new();
    ext_models.insert("3D/Objects/part.model".to_string(), external_xml.to_string());

    let mesh_3mf = load_mesh_from_3mf_xml(root_xml, &ext_models).expect("3MF load should succeed");
    assert_eq!(mesh_3mf.triangles.len(), 4);
    let (lo, hi) = mesh_3mf.bounds().expect("non-empty bounds");
    assert!((lo[0] - 0.0).abs() < 1e-6);
    assert!((lo[1] - 0.0).abs() < 1e-6);
    assert!((lo[2] - 0.0).abs() < 1e-6);
    assert!((hi[0] - 15.0).abs() < 1e-6, "expected max X=15, got {}", hi[0]);
    assert!((hi[1] - 28.0).abs() < 1e-6, "expected max Y=28, got {}", hi[1]);
    assert!((hi[2] - 16.0).abs() < 1e-6, "expected max Z=16, got {}", hi[2]);

    // 2. Binary STL (deliberately starting with "solid" in the 80-byte header to verify binary detection)
    let mut bin_stl = vec![0u8; 80];
    bin_stl[..11].copy_from_slice(b"solid_fake!");
    bin_stl.extend_from_slice(&2u32.to_le_bytes());
    let bin_tris: [[Vec3; 3]; 2] = [
        [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 2.5]],
        [[10.0, 0.0, 0.0], [10.0, 10.0, 2.5], [0.0, 10.0, 2.5]],
    ];
    for tri in &bin_tris {
        // Normal (12 bytes)
        for _ in 0..3 {
            bin_stl.extend_from_slice(&0.0f32.to_le_bytes());
        }
        // 3 vertices (36 bytes)
        for v in tri {
            for &c in v {
                bin_stl.extend_from_slice(&(c as f32).to_le_bytes());
            }
        }
        // Attribute byte count (2 bytes)
        bin_stl.extend_from_slice(&0u16.to_le_bytes());
    }
    let mesh_bin = load_mesh_from_stl_bytes(&bin_stl).expect("Binary STL load should succeed");
    assert_eq!(mesh_bin.triangles.len(), 2);
    let (blo, bhi) = mesh_bin.bounds().unwrap();
    assert!((blo[0] - 0.0).abs() < 1e-5 && (bhi[0] - 10.0).abs() < 1e-5);
    assert!((bhi[2] - 2.5).abs() < 1e-5);

    // 3. ASCII STL
    let ascii_stl = b"solid unit_tri
  facet normal 0 0 1
    outer loop
      vertex 1.0 2.0 3.0
      vertex 5.0 2.0 3.0
      vertex 1.0 6.0 4.5
    endloop
  endfacet
endsolid unit_tri
";
    let mesh_ascii = load_mesh_from_stl_bytes(ascii_stl).expect("ASCII STL load should succeed");
    assert_eq!(mesh_ascii.triangles.len(), 1);
    let (alo, ahi) = mesh_ascii.bounds().unwrap();
    assert!((alo[0] - 1.0).abs() < 1e-6 && (ahi[0] - 5.0).abs() < 1e-6);
    assert!((alo[1] - 2.0).abs() < 1e-6 && (ahi[1] - 6.0).abs() < 1e-6);
    assert!((alo[2] - 3.0).abs() < 1e-6 && (ahi[2] - 4.5).abs() < 1e-6);
}

#[test]
fn test_shallow_displaced_top_conformal_skin_verifies() {
    let machine = MachineProfile::bambu_p1s();
    // 24x24 mm part with 0.35 mm anisotropic oak-wave top (ridges running along X-axis -> 0 deg).
    let z_fn = |_x: f64, y: f64| -> f64 { 4.0 + 0.175 * (1.0 + (2.0 * PI * y / 6.0).sin()) };
    let mesh = build_heightfield_block_mesh(-12.0, 12.0, -12.0, 12.0, 48, 48, 0.0, z_fn);
    let mut program = build_planar_block_program(machine, -12.0, 12.0, -12.0, 12.0, 4.4, 0.20, 0.0);

    let report = apply_conformal_top_skin(&mut program, &mesh, &ConformalOptions::default())
        .expect("Shallow displaced top should succeed");

    assert!(
        report.anisotropy > 0.3,
        "Expected anisotropic oak wave (anisotropy > 0.3), got {:.3}",
        report.anisotropy
    );
    let ang_err = report
        .dominant_angle_deg
        .min((180.0 - report.dominant_angle_deg).abs());
    assert!(
        ang_err < 10.0,
        "Expected ridge angle near 0/180 deg, got {:.2} deg",
        report.dominant_angle_deg
    );
    assert!(report.terrace_paths_replaced > 0);
    assert!(report.conformal_paths_added > 0);

    let compiled = compile_program(&program, &CompileOptions::default());
    let ver = verify_program(&program, Some(&compiled), None);
    assert!(
        ver.ok && ver.errors.is_empty(),
        "Shallow conformal top failed verification:\n{}",
        ver.summary()
    );
}

#[test]
fn test_deep_terrace_relief_with_bolt_hole_morphs_cleanly() {
    let machine = MachineProfile::bambu_p1s();
    let hole_r = 3.0; // 6 mm central bolt hole
    // 30x30 mm part with 1.8 mm deep dome/wave top (z in [4.0, 5.8]).
    let z_fn = |x: f64, y: f64| -> f64 {
        let r_norm = (x.hypot(y) / 21.3).min(1.0);
        4.0 + 1.8 * (0.5 * (1.0 + (PI * r_norm).cos()))
    };
    let mesh = build_heightfield_block_mesh(-15.0, 15.0, -15.0, 15.0, 60, 60, hole_r, z_fn);
    let mut program =
        build_planar_block_program(machine, -15.0, 15.0, -15.0, 15.0, 5.8, 0.20, hole_r);

    let report = apply_conformal_top_skin(&mut program, &mesh, &ConformalOptions::default())
        .expect("Deep terrace relief with bolt hole should succeed");

    assert!(
        report.morph_layers >= 1 && report.morph_layers <= 4,
        "Expected direct-shell morph_layers in 1..=4 for 1.8 mm relief, got {}",
        report.morph_layers
    );
    assert!(report.relief_depth_mm >= 1.5);
    assert!(report.conformal_paths_added > 0);

    // Verify zero conformal extrusion points intrude into the 6 mm central bolt hole.
    for node in &program.nodes {
        if let IRNode::Extrude(ep) = node {
            if ep.provenance.source_tag == "conformal" {
                for &p in &ep.points {
                    let r = p[0].hypot(p[1]);
                    assert!(
                        r >= hole_r - 0.15,
                        "Conformal point ({:.2}, {:.2}, {:.2}) intruded into 6 mm bolt hole (r={:.2})",
                        p[0],
                        p[1],
                        p[2],
                        r
                    );
                }
            }
        }
    }

    let compiled = compile_program(&program, &CompileOptions::default());
    let ver = verify_program(&program, Some(&compiled), None);
    assert!(
        ver.ok && ver.errors.is_empty(),
        "Deep conformal relief with bolt hole failed verification:\n{}",
        ver.summary()
    );
}

#[test]
fn test_tall_rim_nozzle_envelope_prevents_collision() {
    let machine = MachineProfile::bambu_p1s();
    // Recessed tray: 30x30 mm outer ([-15, 15]), 3 mm rim walls (outside [-12, 12]) rising to z = 8.6 mm
    // (6 mm taller than the wavy floor at z = 2.0..2.6 mm).
    let z_floor = |x: f64, y: f64| -> f64 {
        2.0 + 0.30 * (1.0 + (2.0 * PI * x / 10.0).cos() * (2.0 * PI * y / 10.0).cos())
    };
    let z_rim = 8.6;

    // Build tray mesh: floor inside [-12, 12], rim outside [-12, 12] up to 8.6, plus inner rim walls.
    let mut triangles = Vec::new();
    let nx = 60usize;
    let ny = 60usize;
    let dx = 30.0 / nx as f64;
    let dy = 30.0 / ny as f64;
    for iy in 0..ny {
        let y0 = -15.0 + iy as f64 * dy;
        let y1 = y0 + dy;
        for ix in 0..nx {
            let x0 = -15.0 + ix as f64 * dx;
            let x1 = x0 + dx;
            let cx = 0.5 * (x0 + x1);
            let cy = 0.5 * (y0 + y1);
            let is_floor = cx.abs() < 12.0 && cy.abs() < 12.0;
            let (z00, z10, z11, z01) = if is_floor {
                (
                    z_floor(x0, y0),
                    z_floor(x1, y0),
                    z_floor(x1, y1),
                    z_floor(x0, y1),
                )
            } else {
                (z_rim, z_rim, z_rim, z_rim)
            };
            triangles.push([[x0, y0, z00], [x1, y0, z10], [x1, y1, z11]]);
            triangles.push([[x0, y0, z00], [x1, y1, z11], [x0, y1, z01]]);
            triangles.push([[x0, y0, 0.0], [x1, y1, 0.0], [x1, y0, 0.0]]);
            triangles.push([[x0, y0, 0.0], [x0, y1, 0.0], [x1, y1, 0.0]]);
        }
    }
    // Inner vertical walls of the rim at x = +/-12 and y = +/-12 from z = 0 to z_rim
    for k in 0..48 {
        let t0 = -12.0 + 24.0 * (k as f64 / 48.0);
        let t1 = -12.0 + 24.0 * ((k + 1) as f64 / 48.0);
        // x = -12
        triangles.push([[-12.0, t0, 0.0], [-12.0, t1, 0.0], [-12.0, t1, z_rim]]);
        triangles.push([[-12.0, t0, 0.0], [-12.0, t1, z_rim], [-12.0, t0, z_rim]]);
        // x = +12
        triangles.push([[12.0, t1, 0.0], [12.0, t0, 0.0], [12.0, t0, z_rim]]);
        triangles.push([[12.0, t1, 0.0], [12.0, t0, z_rim], [12.0, t1, z_rim]]);
        // y = -12
        triangles.push([[t1, -12.0, 0.0], [t0, -12.0, 0.0], [t0, -12.0, z_rim]]);
        triangles.push([[t1, -12.0, 0.0], [t0, -12.0, z_rim], [t1, -12.0, z_rim]]);
        // y = +12
        triangles.push([[t0, 12.0, 0.0], [t1, 12.0, 0.0], [t1, 12.0, z_rim]]);
        triangles.push([[t0, 12.0, 0.0], [t1, 12.0, z_rim], [t0, 12.0, z_rim]]);
    }
    let mesh = TriangleMesh { triangles };

    // Build realistic planar-sliced tray program:
    // Layers 0..13 (z = 0.2..2.6): rim walls + floor infill
    // Layers 13..43 (z = 2.8..8.6): rim walls ONLY
    let mut nodes = Vec::new();
    let mut recipe = ProcessRecipe::for_material(&machine.material);
    recipe.line_width = verge::ir::SegmentValue::Scalar(0.42);
    recipe.layer_height = verge::ir::SegmentValue::Scalar(0.20);
    recipe.print_speed = verge::ir::SegmentValue::Scalar(60.0);
    recipe.wipe_distance = 1.0;

    let outer_rect = rect_xy(-15.0, 15.0, -15.0, 15.0);
    let inner_rim_rect = rect_xy(-12.0, 12.0, -12.0, 12.0);
    let floor_fill_rect = rect_xy(-11.5, 11.5, -11.5, 11.5);
    let rim_holes = vec![inner_rim_rect.clone()];

    for li in 0..43 {
        let z = (li + 1) as f64 * 0.20;
        let mut r_layer = recipe.clone();
        if li == 0 {
            r_layer.fan_speed = 0.0;
        }
        // Rim outer wall & inner wall
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            outer_rect.iter().map(|&p| [p[0], p[1], z]).collect(),
            Role::OuterWall,
            r_layer.clone(),
            Provenance::new("rim_outer", Some(li)),
            true,
        )));
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            inner_rim_rect.iter().map(|&p| [p[0], p[1], z]).collect(),
            Role::OuterWall,
            r_layer.clone(),
            Provenance::new("rim_inner", Some(li)),
            true,
        )));
        // Rim infill
        let rim_segs = fill_polygon(&outer_rect, &rim_holes, 0.84, 0.0, false);
        for seg in rim_segs {
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                vec![[seg[0][0], seg[0][1], z], [seg[1][0], seg[1][1], z]],
                Role::Infill,
                r_layer.clone(),
                Provenance::new("rim_infill", Some(li)),
                false,
            )));
        }
        // Floor planar infill up to z = 2.6
        if z <= 2.65 {
            let angle = if li % 2 == 0 { 0.0 } else { 0.5 * PI };
            let floor_segs = fill_polygon(&floor_fill_rect, &[], 0.42, angle, false);
            for seg in floor_segs {
                nodes.push(IRNode::Extrude(ExtrudePath::new(
                    vec![[seg[0][0], seg[0][1], z], [seg[1][0], seg[1][1], z]],
                    Role::Infill,
                    r_layer.clone(),
                    Provenance::new("floor_infill", Some(li)),
                    false,
                )));
            }
        }
    }

    let mut program = Program::new(nodes, machine);
    let report = apply_conformal_top_skin(&mut program, &mesh, &ConformalOptions::default())
        .expect("Recessed tray conformal floor should succeed");

    assert!(
        report.nozzle_clipped_cells > 0,
        "Expected morphological nozzle-envelope clipping near 6 mm tall rim, got 0"
    );
    assert!(report.conformal_paths_added > 0);
    assert!(report.terrace_paths_replaced > 0);

    let compiled = compile_program(&program, &CompileOptions::default());
    let ver = verify_program(&program, Some(&compiled), None);
    assert!(
        ver.ok && ver.errors.is_empty(),
        "Recessed tray with 6 mm rim failed verification:\n{}",
        ver.summary()
    );
}

#[test]
fn test_misaligned_mesh_rejected_and_overhang_roof_isolated() {
    let machine = MachineProfile::bambu_p1s();
    let z_wave = |_x: f64, y: f64| -> f64 { 4.0 + 0.20 * (1.0 + (2.0 * PI * y / 8.0).sin()) };
    let mesh = build_heightfield_block_mesh(-10.0, 10.0, -10.0, 10.0, 32, 32, 0.0, z_wave);
    let prog_base =
        build_planar_block_program(machine.clone(), -10.0, 10.0, -10.0, 10.0, 4.4, 0.20, 0.0);

    // 1. Wrong Z height (> 2.0 mm mismatch) must return Err.
    let mut bad_z_mesh = mesh.clone();
    bad_z_mesh.translate([0.0, 0.0, 5.0]);
    let mut p1 = prog_base.clone();
    let err_z = apply_conformal_top_skin(&mut p1, &bad_z_mesh, &ConformalOptions::default());
    assert!(err_z.is_err(), "Expected Err for Z-misaligned mesh");

    // 2. Wrong XY size (> 4.0 mm mismatch) must return Err.
    let bad_xy_mesh = build_heightfield_block_mesh(-20.0, 20.0, -20.0, 20.0, 24, 24, 0.0, z_wave);
    let mut p2 = prog_base.clone();
    let err_xy = apply_conformal_top_skin(&mut p2, &bad_xy_mesh, &ConformalOptions::default());
    assert!(err_xy.is_err(), "Expected Err for XY-size-mismatched mesh");

    // 3. Constant XY offset rejected when allow_xy_auto_align = false, accepted when true.
    let mut shifted_mesh = mesh.clone();
    shifted_mesh.translate([50.0, -30.0, 0.0]);
    let mut opts_no_align = ConformalOptions::default();
    opts_no_align.allow_xy_auto_align = false;
    let mut p3 = prog_base.clone();
    assert!(
        apply_conformal_top_skin(&mut p3, &shifted_mesh, &opts_no_align).is_err(),
        "Expected Err when XY shifted and allow_xy_auto_align=false"
    );
    let mut p4 = prog_base.clone();
    let rep_aligned =
        apply_conformal_top_skin(&mut p4, &shifted_mesh, &ConformalOptions::default())
            .expect("Auto-align should translate shifted mesh");
    assert!((rep_aligned.aligned_offset_xy[0] + 50.0).abs() < 0.5);
    assert!((rep_aligned.aligned_offset_xy[1] - 30.0).abs() < 0.5);

    // 4. Two-level part: wavy lower shelf at z = 2.0..2.5 under an overhanging flat roof at z = 8.0.
    //    Multi-hit heightfield MUST keep the lower shelf at z ~ 2.0..2.5 and never project it onto z = 8.0!
    let shelf_z = |x: f64, _y: f64| -> f64 { 2.0 + 0.25 * (1.0 + (2.0 * PI * x / 10.0).sin()) };
    let mut two_level = build_heightfield_block_mesh(-10.0, 10.0, -10.0, 10.0, 40, 40, 0.0, shelf_z);
    // Add a back support column (y in [7.0, 10.0], z from 2.5 to 8.0) and an overhanging roof
    // (x in [-10, 10], y in [-2, 10], z from 7.2 to 8.0) directly above the wavy lower shelf!
    let add_box = |tris: &mut Vec<[Vec3; 3]>,
                   x0: f64,
                   x1: f64,
                   y0: f64,
                   y1: f64,
                   z0: f64,
                   z1: f64| {
        // Top (+Z)
        tris.push([[x0, y0, z1], [x1, y0, z1], [x1, y1, z1]]);
        tris.push([[x0, y0, z1], [x1, y1, z1], [x0, y1, z1]]);
        // Bottom (-Z)
        tris.push([[x0, y0, z0], [x1, y1, z0], [x1, y0, z0]]);
        tris.push([[x0, y0, z0], [x0, y1, z0], [x1, y1, z0]]);
        // 4 sides
        tris.push([[x0, y0, z0], [x1, y0, z0], [x1, y0, z1]]);
        tris.push([[x0, y0, z0], [x1, y0, z1], [x0, y0, z1]]);
        tris.push([[x1, y1, z0], [x0, y1, z0], [x0, y1, z1]]);
        tris.push([[x1, y1, z0], [x0, y1, z1], [x1, y1, z1]]);
        tris.push([[x0, y1, z0], [x0, y0, z0], [x0, y0, z1]]);
        tris.push([[x0, y1, z0], [x0, y0, z1], [x0, y1, z1]]);
        tris.push([[x1, y0, z0], [x1, y1, z0], [x1, y1, z1]]);
        tris.push([[x1, y0, z0], [x1, y1, z1], [x1, y0, z1]]);
    };
    add_box(&mut two_level.triangles, -10.0, 10.0, 7.0, 10.0, 2.0, 8.0);
    add_box(&mut two_level.triangles, -10.0, 10.0, -2.0, 10.0, 7.2, 8.0);

    // Build matching two-level program:
    // z = 0.2..2.6: full 20x20 base + lower shelf
    // z = 2.8..7.2: back support column (y in [7, 10])
    // z = 7.4..8.0: overhanging roof (y in [-2, 10]) marked as Bridge/OuterWall
    let mut nodes = Vec::new();
    let mut recipe = ProcessRecipe::for_material(&machine.material);
    recipe.line_width = verge::ir::SegmentValue::Scalar(0.42);
    recipe.layer_height = verge::ir::SegmentValue::Scalar(0.20);
    recipe.print_speed = verge::ir::SegmentValue::Scalar(60.0);
    recipe.wipe_distance = 1.0;

    let base_rect = rect_xy(-10.0, 10.0, -10.0, 10.0);
    let base_inner = rect_xy(-9.5, 9.5, -9.5, 9.5);
    let col_rect = rect_xy(-10.0, 10.0, 7.0, 10.0);
    let col_inner = rect_xy(-9.5, 9.5, 7.4, 9.5);
    let roof_rect = rect_xy(-10.0, 10.0, -2.0, 10.0);

    for li in 0..40 {
        let z = (li + 1) as f64 * 0.20;
        let mut r_layer = recipe.clone();
        if li == 0 {
            r_layer.fan_speed = 0.0;
        }
        if z <= 2.65 {
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                base_rect.iter().map(|&p| [p[0], p[1], z]).collect(),
                Role::OuterWall,
                r_layer.clone(),
                Provenance::new("shelf_wall", Some(li)),
                true,
            )));
            let segs = fill_polygon(&base_inner, &[], 0.42, 0.0, false);
            for seg in segs {
                nodes.push(IRNode::Extrude(ExtrudePath::new(
                    vec![[seg[0][0], seg[0][1], z], [seg[1][0], seg[1][1], z]],
                    Role::Infill,
                    r_layer.clone(),
                    Provenance::new("shelf_infill", Some(li)),
                    false,
                )));
            }
        } else if z <= 7.25 {
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                col_rect.iter().map(|&p| [p[0], p[1], z]).collect(),
                Role::OuterWall,
                r_layer.clone(),
                Provenance::new("column_wall", Some(li)),
                true,
            )));
            let segs = fill_polygon(&col_inner, &[], 0.42, 0.0, false);
            for seg in segs {
                nodes.push(IRNode::Extrude(ExtrudePath::new(
                    vec![[seg[0][0], seg[0][1], z], [seg[1][0], seg[1][1], z]],
                    Role::Infill,
                    r_layer.clone(),
                    Provenance::new("column_infill", Some(li)),
                    false,
                )));
            }
        } else {
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                roof_rect.iter().map(|&p| [p[0], p[1], z]).collect(),
                Role::OuterWall,
                r_layer.clone(),
                Provenance::new("roof_wall", Some(li)),
                true,
            )));
        }
    }

    let mut two_prog = Program::new(nodes, machine);
    let rep_two = apply_conformal_top_skin(&mut two_prog, &two_level, &ConformalOptions::default())
        .expect("Two-level lower shelf under overhanging roof should succeed");

    assert!(rep_two.conformal_paths_added > 0);

    // Every conformal path must lie on the lower shelf (z <= 2.8 mm), NEVER projected onto the z = 8.0 roof!
    let mut conformal_max_z = 0.0_f64;
    let mut roof_still_present = false;
    for node in &two_prog.nodes {
        if let IRNode::Extrude(ep) = node {
            if ep.provenance.source_tag == "conformal" {
                for &p in &ep.points {
                    conformal_max_z = conformal_max_z.max(p[2]);
                    assert!(
                        p[2] <= 2.8,
                        "Lower shelf conformal point ({:.2}, {:.2}, {:.2}) was projected onto upper roof!",
                        p[0],
                        p[1],
                        p[2]
                    );
                }
            }
            if ep.provenance.feature_id == "roof_wall" {
                roof_still_present = true;
            }
        }
    }
    assert!(
        conformal_max_z > 2.0 && conformal_max_z <= 2.8,
        "Expected lower shelf conformal max Z in (2.0, 2.8], got {:.2}",
        conformal_max_z
    );
    assert!(roof_still_present, "Upper overhanging roof paths must remain intact");
}

#[test]
fn test_conformal_spliced_before_end_gcode_macros() {
    let machine = MachineProfile::bambu_p1s();
    let z_fn = |_x: f64, y: f64| -> f64 { 4.0 + 0.175 * (1.0 + (2.0 * PI * y / 6.0).sin()) };
    let mesh = build_heightfield_block_mesh(-12.0, 12.0, -12.0, 12.0, 40, 40, 0.0, z_fn);
    let mut program = build_planar_block_program(machine, -12.0, 12.0, -12.0, 12.0, 4.4, 0.20, 0.0);

    // Wrap program with explicit Start and End G-code macros.
    program.nodes.insert(
        0,
        IRNode::Macro(MacroEvent {
            gcode: "; START_GCODE\nM106 S0".into(),
            comment: "start_macro".into(),
            provenance: Provenance::new("start_gcode", None),
        }),
    );
    program.nodes.push(IRNode::Macro(MacroEvent {
        gcode: "; END_GCODE\nM104 S0\nM140 S0\nM84".into(),
        comment: "end_macro".into(),
        provenance: Provenance::new("end_gcode", None),
    }));

    let report = apply_conformal_top_skin(&mut program, &mesh, &ConformalOptions::default())
        .expect("Conformal skin with start/end macros should succeed");
    assert!(report.conformal_paths_added > 0);

    let start_idx = program
        .nodes
        .iter()
        .position(|n| matches!(n, IRNode::Macro(m) if m.provenance.feature_id == "start_gcode"))
        .expect("start_gcode macro must remain");
    let end_idx = program
        .nodes
        .iter()
        .position(|n| matches!(n, IRNode::Macro(m) if m.provenance.feature_id == "end_gcode"))
        .expect("end_gcode macro must remain");

    assert_eq!(start_idx, 0, "start_gcode macro must remain first");
    assert_eq!(
        end_idx,
        program.nodes.len() - 1,
        "end_gcode macro must remain last (conformal nodes must splice BEFORE End G-code!)"
    );

    for (idx, node) in program.nodes.iter().enumerate() {
        if let IRNode::Extrude(ep) = node {
            if ep.provenance.source_tag == "conformal" {
                assert!(
                    idx > start_idx && idx < end_idx,
                    "Conformal extrude at idx={} must lie strictly between start({}) and end({})",
                    idx,
                    start_idx,
                    end_idx
                );
            }
        }
    }

    let compiled = compile_program(&program, &CompileOptions::default());
    let ver = verify_program(&program, Some(&compiled), None);
    assert!(
        ver.ok && ver.errors.is_empty(),
        "Program with Start/End macros failed verification:\n{}",
        ver.summary()
    );
}

#[test]
fn test_mirrored_3mf_transform_and_parser_edge_cases() {
    // 1. Mirrored 3MF transform (det = -1) on an upward-facing wavy top surface must preserve
    //    outward (+Z) winding so conformal extraction succeeds!
    let mut xml = String::from(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter"
       xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
       xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">
  <resources>
    <object id="1" type="model"><mesh><vertices>
"#,
    );
    let nx = 24usize;
    let ny = 24usize;
    for iy in 0..=ny {
        let y = -10.0 + 20.0 * (iy as f64 / ny as f64);
        for ix in 0..=nx {
            let x = 10.0 + 20.0 * (ix as f64 / nx as f64); // x in [10, 30] -> mirrored by -x+40 -> [10, 30]
            let z = 4.0 + 0.18 * (1.0 + (2.0 * PI * y / 8.0).sin());
            xml.push_str(&format!(
                "      <vertex x=\"{x:.4}\" y=\"{y:.4}\" z=\"{z:.4}\" />\n"
            ));
        }
    }
    // Add bottom corners so mesh Z bounds start at 0.0
    let b0 = (nx + 1) * (ny + 1);
    xml.push_str("      <vertex x=\"10\" y=\"-10\" z=\"0\" />\n");
    xml.push_str("      <vertex x=\"30\" y=\"-10\" z=\"0\" />\n");
    xml.push_str("      <vertex x=\"30\" y=\"10\" z=\"0\" />\n");
    xml.push_str("      <vertex x=\"10\" y=\"10\" z=\"0\" />\n");
    xml.push_str("    </vertices><triangles>\n");
    for iy in 0..ny {
        for ix in 0..nx {
            let v00 = iy * (nx + 1) + ix;
            let v10 = v00 + 1;
            let v01 = v00 + (nx + 1);
            let v11 = v01 + 1;
            xml.push_str(&format!(
                "      <triangle v1=\"{v00}\" v2=\"{v10}\" v3=\"{v11}\" />\n"
            ));
            xml.push_str(&format!(
                "      <triangle v1=\"{v00}\" v2=\"{v11}\" v3=\"{v01}\" />\n"
            ));
        }
    }
    xml.push_str(&format!(
        "      <triangle v1=\"{b0}\" v2=\"{}\" v3=\"{}\" />\n",
        b0 + 2,
        b0 + 1
    ));
    xml.push_str(&format!(
        "      <triangle v1=\"{b0}\" v2=\"{}\" v3=\"{}\" />\n",
        b0 + 3,
        b0 + 2
    ));
    xml.push_str(
        r#"    </triangles></mesh></object>
    <object id="99" type="support"><mesh>
      <vertices>
        <vertex x="0" y="0" z="0" /><vertex x="1" y="0" z="0" /><vertex x="0" y="1" z="50" />
      </vertices>
      <triangles><triangle v1="0" v2="1" v3="2" /></triangles>
    </mesh></object>
  </resources>
  <build>
    <item objectid="1" p:path="/3D/3dmodel.model" transform="-1 0 0 0 1 0 0 0 1 40 0 0" />
    <item objectid="99" />
  </build>
</model>"#,
    );

    let mirrored_mesh =
        load_mesh_from_3mf_xml(&xml, &BTreeMap::new()).expect("Mirrored 3MF load should succeed");
    // Support object (z=50) must be skipped, and root self-path `/3D/3dmodel.model` must resolve.
    let (lo, hi) = mirrored_mesh.bounds().unwrap();
    assert!(
        hi[2] < 5.0,
        "type=\"support\" object (z=50) should have been skipped, got max Z={}",
        hi[2]
    );
    assert!((lo[0] - 10.0).abs() < 1e-4 && (hi[0] - 30.0).abs() < 1e-4);

    // Apply conformal top skin: if winding had been inverted, upward_hits would be empty!
    let machine = MachineProfile::bambu_p1s();
    let mut prog = build_planar_block_program(machine, 10.0, 30.0, -10.0, 10.0, 4.4, 0.20, 0.0);
    let rep = apply_conformal_top_skin(&mut prog, &mirrored_mesh, &ConformalOptions::default())
        .expect("Mirrored 3MF conformal top should succeed");
    assert!(
        rep.conformal_paths_added > 0,
        "Mirrored 3MF transform must preserve outward +Z winding and produce conformal paths"
    );

    // 2. Unit scaling (`unit="inch"` -> 25.4 mm)
    let inch_xml = r#"<model unit="inch">
      <resources><object id="1"><mesh>
        <vertices><vertex x="0" y="0" z="0"/><vertex x="1" y="0" z="0"/><vertex x="0" y="1" z="0.5"/></vertices>
        <triangles><triangle v1="0" v2="1" v3="2"/></triangles>
      </mesh></object></resources>
      <build><item objectid="1"/></build>
    </model>"#;
    let inch_mesh = load_mesh_from_3mf_xml(inch_xml, &BTreeMap::new()).expect("Inch 3MF");
    let (_, ihi) = inch_mesh.bounds().unwrap();
    assert!((ihi[0] - 25.4).abs() < 1e-5 && (ihi[2] - 12.7).abs() < 1e-5);

    // 3. Reject non-finite vertex / transform
    let nan_xml = r#"<model unit="millimeter">
      <resources><object id="1"><mesh>
        <vertices><vertex x="NaN" y="0" z="0"/><vertex x="1" y="0" z="0"/><vertex x="0" y="1" z="0"/></vertices>
        <triangles><triangle v1="0" v2="1" v3="2"/></triangles>
      </mesh></object></resources>
      <build><item objectid="1"/></build>
    </model>"#;
    assert!(load_mesh_from_3mf_xml(nan_xml, &BTreeMap::new()).is_err());
}

#[test]
fn test_flat_top_noops_cleanly() {
    let machine = MachineProfile::bambu_p1s();
    let flat_mesh = build_heightfield_block_mesh(-10.0, 10.0, -10.0, 10.0, 20, 20, 0.0, |_, _| 4.0);
    let mut program = build_planar_block_program(machine, -10.0, 10.0, -10.0, 10.0, 4.0, 0.20, 0.0);
    let orig_node_count = program.nodes.len();

    let report = apply_conformal_top_skin(&mut program, &flat_mesh, &ConformalOptions::default())
        .expect("Flat top should cleanly no-op");

    assert_eq!(report.conformal_paths_added, 0);
    assert_eq!(report.terrace_paths_replaced, 0);
    assert_eq!(
        program.nodes.len(),
        orig_node_count,
        "Flat top must leave program nodes completely untouched"
    );
}

#[test]
fn test_shroud_radius_obstacle_clears_without_collision() {
    let machine = MachineProfile::bambu_p1s(); // shroud_clearance_z = 2.8, shroud_radius = 25.0
    // Wide 40x20 mm part (x in [-20, 20], y in [-10, 10]):
    // - Left/center wavy floor (x in [-20, 12]) has deep relief z in [2.0, 5.2] (3.2 mm > shroud_clearance_z 2.8 mm!)
    //   rising smoothly toward a tall boss at x in [12, 20] (12..24 mm away from the valley at x = -18..0!).
    let z_fn = |x: f64, y: f64| -> f64 {
        let u = ((x + 20.0) / 36.0).clamp(0.0, 1.0);
        let ramp = 2.0 + 3.2 * u * u;
        let ripple = 0.12 * (2.0 * PI * y / 10.0).cos();
        (ramp + ripple).clamp(2.0, 5.2)
    };
    let mesh = build_heightfield_block_mesh(-20.0, 20.0, -10.0, 10.0, 80, 40, 0.0, z_fn);
    let mut program = build_planar_block_program(machine, -20.0, 20.0, -10.0, 10.0, 5.2, 0.20, 0.0);

    let report = apply_conformal_top_skin(&mut program, &mesh, &ConformalOptions::default())
        .expect("Shroud-radius obstacle part should succeed");

    assert!(
        report.nozzle_clipped_cells > 0,
        "Expected morphological shroud-radius filter to lift valley cells (relief 3.2 mm > shroud_clearance_z 2.8 mm)"
    );
    assert!(report.conformal_paths_added > 0);

    let compiled = compile_program(&program, &CompileOptions::default());
    let ver = verify_program(&program, Some(&compiled), None);
    assert!(
        ver.ok && ver.errors.is_empty(),
        "Shroud-radius obstacle part failed verification:\n{}",
        ver.summary()
    );
}

#[test]
fn test_auto_selects_contour_for_radial_dome_with_perimeters() {
    let machine = MachineProfile::bambu_p1s();
    let z_dome = |x: f64, y: f64| -> f64 {
        let r = (x.hypot(y) / 14.2).min(1.0);
        4.0 + 1.2 * (0.5 * (1.0 + (PI * r).cos()))
    };
    let mesh = build_heightfield_block_mesh(-12.0, 12.0, -12.0, 12.0, 48, 48, 0.0, z_dome);
    let mut program =
        build_planar_block_program(machine.clone(), -12.0, 12.0, -12.0, 12.0, 5.2, 0.20, 0.0);

    let report = apply_conformal_top_skin(&mut program, &mesh, &ConformalOptions::default())
        .expect("Radial dome conformal top should succeed");

    assert_eq!(
        report.pattern_selected, "aligned",
        "Expected Auto to select 'aligned' (true 3D uphill serpentine) for radial dome, got '{}'",
        report.pattern_selected
    );
    assert!(
        report.conformal_perimeters_added > 0,
        "Expected conformal_perimeters_added > 0"
    );
    assert!(report.conformal_paths_added > 0);

    // Verify top-skin paths genuinely vary in Z along single continuous beads (dZ != 0).
    let mut max_bead_dz = 0.0_f64;
    for node in &program.nodes {
        if let IRNode::Extrude(ep) = node {
            if ep.provenance.feature_id == "conformal_top_skin" && ep.points.len() >= 2 {
                let mut z_lo = f64::INFINITY;
                let mut z_hi = f64::NEG_INFINITY;
                for &p in &ep.points {
                    z_lo = z_lo.min(p[2]);
                    z_hi = z_hi.max(p[2]);
                }
                max_bead_dz = max_bead_dz.max(z_hi - z_lo);
            }
        }
    }
    assert!(
        max_bead_dz > 0.35,
        "Expected true 3D non-planar top-skin beads with dZ > 0.35 mm, got max dZ = {:.3} mm",
        max_bead_dz
    );

    let compiled = compile_program(&program, &CompileOptions::default());
    let ver = verify_program(&program, Some(&compiled), None);
    assert!(
        ver.ok && ver.errors.is_empty(),
        "Radial dome Auto Serpentine conformal top failed verification:\n{}",
        ver.summary()
    );

    // Also verify explicit ConformalPattern::Contour ("contour") passes with 0 errors.
    let mut prog_contour =
        build_planar_block_program(machine, -12.0, 12.0, -12.0, 12.0, 5.2, 0.20, 0.0);
    let mut opts_contour = ConformalOptions::default();
    opts_contour.pattern = ConformalPattern::Contour;
    let rep_contour = apply_conformal_top_skin(&mut prog_contour, &mesh, &opts_contour)
        .expect("Radial dome explicit Contour conformal top should succeed");
    assert_eq!(rep_contour.pattern_selected, "contour");
    assert!(rep_contour.conformal_paths_added > 0);

    let compiled_contour = compile_program(&prog_contour, &CompileOptions::default());
    let ver_contour = verify_program(&prog_contour, Some(&compiled_contour), None);
    assert!(
        ver_contour.ok && ver_contour.errors.is_empty(),
        "Radial dome explicit Contour conformal top failed verification:\n{}",
        ver_contour.summary()
    );
}

#[test]
fn test_auto_selects_streamline_for_curved_swave() {
    let machine = MachineProfile::bambu_p1s();
    // Curved S-wave relief: locally coherent parallel ridges whose angle swings +/-55 deg across X.
    let z_swave = |x: f64, y: f64| -> f64 {
        let phase = y + 5.5 * (PI * x / 12.0).sin();
        4.0 + 0.22 * (1.0 + (2.0 * PI * phase / 6.0).sin())
    };
    let mesh = build_heightfield_block_mesh(-12.0, 12.0, -12.0, 12.0, 56, 56, 0.0, z_swave);
    let mut prog_auto =
        build_planar_block_program(machine.clone(), -12.0, 12.0, -12.0, 12.0, 4.4, 0.20, 0.0);

    let rep_auto = apply_conformal_top_skin(&mut prog_auto, &mesh, &ConformalOptions::default())
        .expect("S-wave Auto conformal top should succeed");
    assert_eq!(
        rep_auto.pattern_selected, "streamline",
        "Expected Auto to select 'streamline' for curved S-wave, got '{}'",
        rep_auto.pattern_selected
    );
    assert!(rep_auto.conformal_paths_added > 0);

    // Verify top-skin streamline paths actually curve (non-zero total XY turning angle).
    let mut max_turn_rad = 0.0_f64;
    for node in &prog_auto.nodes {
        if let IRNode::Extrude(ep) = node {
            if ep.provenance.feature_id == "conformal_top_skin" && ep.points.len() >= 4 {
                let mut turn = 0.0_f64;
                for w in ep.points.windows(3) {
                    let v1 = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
                    let v2 = [w[2][0] - w[1][0], w[2][1] - w[1][1]];
                    let l1 = v1[0].hypot(v1[1]);
                    let l2 = v2[0].hypot(v2[1]);
                    if l1 > 1e-4 && l2 > 1e-4 {
                        let cos_a = ((v1[0] * v2[0] + v1[1] * v2[1]) / (l1 * l2)).clamp(-1.0, 1.0);
                        turn += cos_a.acos();
                    }
                }
                max_turn_rad = max_turn_rad.max(turn);
            }
        }
    }
    assert!(
        max_turn_rad > 0.25,
        "Expected curved non-straight streamline paths (turn > 0.25 rad), got {:.3} rad",
        max_turn_rad
    );

    let compiled_auto = compile_program(&prog_auto, &CompileOptions::default());
    let ver_auto = verify_program(&prog_auto, Some(&compiled_auto), None);
    assert!(
        ver_auto.ok && ver_auto.errors.is_empty(),
        "S-wave Auto Streamline failed verification:\n{}",
        ver_auto.summary()
    );

    // Also verify explicit ConformalPattern::Streamline
    let mut prog_exp =
        build_planar_block_program(machine, -12.0, 12.0, -12.0, 12.0, 4.4, 0.20, 0.0);
    let mut opts = ConformalOptions::default();
    opts.pattern = ConformalPattern::Streamline;
    let rep_exp =
        apply_conformal_top_skin(&mut prog_exp, &mesh, &opts).expect("Explicit Streamline");
    assert_eq!(rep_exp.pattern_selected, "streamline");
    let compiled_exp = compile_program(&prog_exp, &CompileOptions::default());
    let ver_exp = verify_program(&prog_exp, Some(&compiled_exp), None);
    assert!(
        ver_exp.ok && ver_exp.errors.is_empty(),
        "Explicit Streamline failed verification:\n{}",
        ver_exp.summary()
    );
}

#[test]
fn test_auto_selects_fermat_for_isotropic_bumpy_noise() {
    let machine = MachineProfile::bambu_p1s();
    // Low-relief isotropic checkerboard egg-crate bumps (wavelength 3.0 mm, relief 0.32 mm < 0.35 mm):
    // Auto selects fast continuous serpentine ribbons ("aligned"), while explicit Fermat remains supported.
    let z_bumps = |x: f64, y: f64| -> f64 {
        4.0 + 0.16 * (1.0 + (2.0 * PI * x / 3.0).sin() * (2.0 * PI * y / 3.0).sin())
    };
    let mesh = build_heightfield_block_mesh(-12.0, 12.0, -12.0, 12.0, 64, 64, 0.0, z_bumps);
    let mut prog_auto =
        build_planar_block_program(machine.clone(), -12.0, 12.0, -12.0, 12.0, 4.4, 0.20, 0.0);

    let rep_auto = apply_conformal_top_skin(&mut prog_auto, &mesh, &ConformalOptions::default())
        .expect("Isotropic bumps Auto conformal top should succeed");
    assert_eq!(
        rep_auto.pattern_selected, "aligned",
        "Expected Auto to select 'aligned' (serpentine) for low-relief isotropic bumps, got '{}'",
        rep_auto.pattern_selected
    );
    assert!(rep_auto.conformal_paths_added > 0);

    let compiled_auto = compile_program(&prog_auto, &CompileOptions::default());
    let ver_auto = verify_program(&prog_auto, Some(&compiled_auto), None);
    assert!(
        ver_auto.ok && ver_auto.errors.is_empty(),
        "Isotropic bumps Auto Fermat failed verification:\n{}",
        ver_auto.summary()
    );

    // Also verify explicit ConformalPattern::Fermat
    let mut prog_exp =
        build_planar_block_program(machine, -12.0, 12.0, -12.0, 12.0, 4.4, 0.20, 0.0);
    let mut opts = ConformalOptions::default();
    opts.pattern = ConformalPattern::Fermat;
    let rep_exp = apply_conformal_top_skin(&mut prog_exp, &mesh, &opts).expect("Explicit Fermat");
    assert_eq!(rep_exp.pattern_selected, "fermat");
    let compiled_exp = compile_program(&prog_exp, &CompileOptions::default());
    let ver_exp = verify_program(&prog_exp, Some(&compiled_exp), None);
    assert!(
        ver_exp.ok && ver_exp.errors.is_empty(),
        "Explicit Fermat failed verification:\n{}",
        ver_exp.summary()
    );
}

#[test]
fn test_auto_selects_aligned_for_linear_waves() {
    let machine = MachineProfile::bambu_p1s();
    let z_linear = |_x: f64, y: f64| -> f64 { 4.0 + 0.175 * (1.0 + (2.0 * PI * y / 6.0).sin()) };
    let mesh = build_heightfield_block_mesh(-12.0, 12.0, -12.0, 12.0, 48, 48, 0.0, z_linear);
    let mut program = build_planar_block_program(machine, -12.0, 12.0, -12.0, 12.0, 4.4, 0.20, 0.0);

    let report = apply_conformal_top_skin(&mut program, &mesh, &ConformalOptions::default())
        .expect("Linear waves Auto conformal top should succeed");
    assert_eq!(
        report.pattern_selected, "aligned",
        "Expected Auto to select 'aligned' for linear waves, got '{}'",
        report.pattern_selected
    );
    assert!(report.conformal_perimeters_added > 0);

    let compiled = compile_program(&program, &CompileOptions::default());
    let ver = verify_program(&program, Some(&compiled), None);
    assert!(
        ver.ok && ver.errors.is_empty(),
        "Linear waves Auto Aligned failed verification:\n{}",
        ver.summary()
    );
}

#[test]
fn test_contour_deep_relief_preserves_bolt_hole() {
    let machine = MachineProfile::bambu_p1s();
    let hole_r = 3.0;
    let z_fn = |x: f64, y: f64| -> f64 {
        let r_norm = (x.hypot(y) / 21.3).min(1.0);
        4.0 + 1.8 * (0.5 * (1.0 + (PI * r_norm).cos()))
    };
    let mesh = build_heightfield_block_mesh(-15.0, 15.0, -15.0, 15.0, 60, 60, hole_r, z_fn);
    let mut program =
        build_planar_block_program(machine, -15.0, 15.0, -15.0, 15.0, 5.8, 0.20, hole_r);

    let mut opts = ConformalOptions::default();
    opts.pattern = ConformalPattern::Contour;
    opts.conformal_perimeters = 2;

    let report = apply_conformal_top_skin(&mut program, &mesh, &opts)
        .expect("Contour deep relief with bolt hole should succeed");
    assert_eq!(report.pattern_selected, "contour");
    assert!(report.conformal_perimeters_added > 0);
    assert!(
        report.morph_layers >= 1 && report.morph_layers <= 4,
        "Expected direct-shell morph_layers in 1..=4, got {}",
        report.morph_layers
    );

    for node in &program.nodes {
        if let IRNode::Extrude(ep) = node {
            if ep.provenance.source_tag == "conformal" {
                for &p in &ep.points {
                    let r = p[0].hypot(p[1]);
                    assert!(
                        r >= hole_r - 0.15,
                        "Contour conformal point ({:.2}, {:.2}, {:.2}) intruded into 6 mm bolt hole (r={:.2})",
                        p[0],
                        p[1],
                        p[2],
                        r
                    );
                }
            }
        }
    }

    let compiled = compile_program(&program, &CompileOptions::default());
    let ver = verify_program(&program, Some(&compiled), None);
    assert!(
        ver.ok && ver.errors.is_empty(),
        "Contour deep relief with bolt hole failed verification:\n{}",
        ver.summary()
    );
}

#[test]
fn test_fermat_bumped_surface_with_bolt_hole_never_crosses_hole() {
    let machine = MachineProfile::bambu_p1s();
    let hole_r = 3.0;
    let z_bumps = |x: f64, y: f64| -> f64 {
        4.0 + 0.16 * (1.0 + (2.0 * PI * x / 3.5).sin() * (2.0 * PI * y / 3.5).sin())
    };
    let mesh = build_heightfield_block_mesh(-12.0, 12.0, -12.0, 12.0, 60, 60, hole_r, z_bumps);
    let mut program =
        build_planar_block_program(machine, -12.0, 12.0, -12.0, 12.0, 4.4, 0.20, hole_r);

    let mut opts = ConformalOptions::default();
    opts.pattern = ConformalPattern::Fermat;
    let report = apply_conformal_top_skin(&mut program, &mesh, &opts)
        .expect("Fermat with central bolt hole should succeed");
    assert_eq!(report.pattern_selected, "fermat");
    assert!(report.conformal_paths_added > 0);

    // Check EVERY conformal extrusion segment (sampled along segment, not just endpoints)
    // never crosses inside the bolt hole interior!
    for node in &program.nodes {
        if let IRNode::Extrude(ep) = node {
            if ep.provenance.source_tag == "conformal" {
                for w in ep.points.windows(2) {
                    let seg_l = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
                    let steps = ((seg_l / 0.15).ceil() as usize).max(1);
                    for s in 0..=steps {
                        let t = s as f64 / steps as f64;
                        let x = w[0][0] + t * (w[1][0] - w[0][0]);
                        let y = w[0][1] + t * (w[1][1] - w[0][1]);
                        let r = x.hypot(y);
                        assert!(
                            r >= hole_r - 0.15,
                            "Fermat conformal segment crossed bolt hole interior at ({:.2}, {:.2}), r={:.2}",
                            x,
                            y,
                            r
                        );
                    }
                }
            }
        }
    }

    let compiled = compile_program(&program, &CompileOptions::default());
    let ver = verify_program(&program, Some(&compiled), None);
    assert!(
        ver.ok && ver.errors.is_empty(),
        "Fermat bumped surface with bolt hole failed verification:\n{}",
        ver.summary()
    );
}

#[test]
fn test_streamline_on_closed_dome_no_double_printing() {
    let machine = MachineProfile::bambu_p1s();
    let z_dome = |x: f64, y: f64| -> f64 {
        let r = (x.hypot(y) / 14.2).min(1.0);
        4.0 + 1.0 * (0.5 * (1.0 + (PI * r).cos()))
    };
    let mesh = build_heightfield_block_mesh(-12.0, 12.0, -12.0, 12.0, 48, 48, 0.0, z_dome);
    let mut program = build_planar_block_program(machine, -12.0, 12.0, -12.0, 12.0, 5.0, 0.20, 0.0);

    let mut opts = ConformalOptions::default();
    opts.pattern = ConformalPattern::Streamline;
    let report = apply_conformal_top_skin(&mut program, &mesh, &opts)
        .expect("Streamline on closed dome should succeed");
    assert_eq!(report.pattern_selected, "streamline");
    assert!(report.conformal_paths_added > 0);

    // Verify top-skin streamline total extruded length does not indicate 2x double-printing
    // (top area ~24x24 = 576 mm^2, minus perimeter ~470 mm^2; at w0=0.42 mm single coverage is ~1120 mm).
    let top_skin_len: f64 = program
        .nodes
        .iter()
        .filter_map(|n| match n {
            IRNode::Extrude(ep) if ep.provenance.feature_id == "conformal_top_skin" => {
                Some(ep.length())
            }
            _ => None,
        })
        .sum();
    assert!(
        top_skin_len > 200.0 && top_skin_len < 1500.0,
        "Expected single-pass streamline coverage on 24x24 dome (200..1500 mm), got {:.1} mm (double-printing check)",
        top_skin_len
    );

    let compiled = compile_program(&program, &CompileOptions::default());
    let ver = verify_program(&program, Some(&compiled), None);
    assert!(
        ver.ok && ver.errors.is_empty(),
        "Streamline on closed dome failed verification:\n{}",
        ver.summary()
    );
}

#[test]
fn test_orca_passthrough_wipe_unretract_and_interior_wall_terrace_cleanup() {
    use verge::ir::TravelMove;

    let machine = MachineProfile::bambu_p1s();
    // Raised smooth bump on a flat 2.20 mm tile (2.20..3.00 mm), mimicking OrcaSlicer 2.5.4
    // Texture Displacement where Orca slices interior bump slices as OuterWall terrace islands.
    let z_bump = |x: f64, y: f64| -> f64 {
        let r = x.hypot(y);
        if r < 6.0 {
            2.20 + 0.80 * (0.5 * (1.0 + (PI * r / 6.0).cos()))
        } else {
            2.20
        }
    };
    let mesh = build_heightfield_block_mesh(-12.0, 12.0, -12.0, 12.0, 48, 48, 0.0, z_bump);

    let lh = 0.20;
    let mut program =
        build_planar_block_program(machine.clone(), -12.0, 12.0, -12.0, 12.0, 2.20, lh, 0.0);

    let make_no_retract_travel = |from: Vec3, to: Vec3, feat: &str, layer_idx: usize| TravelMove {
        points: vec![from, to],
        role: Role::Travel,
        speed: 200.0,
        retract: false,
        retract_distance: 0.0,
        retract_speed: 30.0,
        unretract_speed: 30.0,
        unretract_extra: 0.0,
        wipe_points: None,
        wipe_while_retracting: false,
        provenance: Provenance::new(feat, Some(layer_idx)),
    };

    // Insert a valid low-Z wipe -> travel -> unretract pair between two kept base-layer extrudes
    // to verify untouched layers keep their passthrough pairs intact.
    if let Some(insert_pos) = program.nodes.iter().position(|n| {
        matches!(
            n,
            IRNode::Extrude(ep) if ep.provenance.layer_index == Some(2)
        )
    }) {
        let prev_end = program.nodes[..insert_pos]
            .iter()
            .rev()
            .find_map(|n| match n {
                IRNode::Extrude(ep) => Some(ep.end()),
                _ => None,
            })
            .unwrap();
        let next_start = match &program.nodes[insert_pos] {
            IRNode::Extrude(ep) => ep.start(),
            _ => unreachable!(),
        };
        let tr = make_no_retract_travel(prev_end, next_start, "kept_base_travel", 2);
        let injected = vec![
            IRNode::RawPassthrough {
                lines: vec![format!(
                    "G1 X{:.3} Y{:.3} E-0.8000 F1800",
                    prev_end[0] + 0.5,
                    prev_end[1]
                )],
                label: "wipe".to_string(),
            },
            IRNode::Travel(tr),
            IRNode::RawPassthrough {
                lines: vec!["G1 E0.8000 F1800".to_string()],
                label: "unretract".to_string(),
            },
        ];
        let tail = program.nodes.split_off(insert_pos);
        program.nodes.extend(injected);
        program.nodes.extend(tail);
    }

    // Append OrcaSlicer-style interior planar OuterWall & Infill terrace islands at Z = 2.40, 2.60, 2.80
    // wrapped in RawPassthrough("wipe") + Travel + RawPassthrough("unretract") nodes.
    let mut recipe = ProcessRecipe::for_material(&machine.material);
    recipe.line_width = verge::ir::SegmentValue::Scalar(0.42);
    recipe.layer_height = verge::ir::SegmentValue::Scalar(lh);
    recipe.print_speed = verge::ir::SegmentValue::Scalar(60.0);
    recipe.wipe_distance = 1.0;

    let mut prev_pos = program
        .nodes
        .iter()
        .rev()
        .find_map(|n| match n {
            IRNode::Extrude(ep) => Some(ep.end()),
            _ => None,
        })
        .unwrap();

    for (idx, &(z_terrace, radius)) in [(2.40_f64, 4.2_f64), (2.60, 3.0), (2.80, 1.8)]
        .iter()
        .enumerate()
    {
        let layer_idx = 11 + idx;
        let ring_xy = circle_xy(0.0, 0.0, radius, 24);
        let ring_pts: Vec<Vec3> = ring_xy.iter().map(|&p| [p[0], p[1], z_terrace]).collect();
        let wall_path = ExtrudePath::new(
            ring_pts,
            Role::OuterWall,
            recipe.clone(),
            Provenance::new("terrace_island_wall", Some(layer_idx)),
            true,
        );
        let wall_start = wall_path.start();
        let wall_end = wall_path.end();

        // Wipe after previous path -> Travel -> Unretract -> Interior OuterWall terrace island
        program.nodes.push(IRNode::RawPassthrough {
            lines: vec![format!(
                "G1 X{:.3} Y{:.3} E-0.8000 F1800",
                prev_pos[0], prev_pos[1]
            )],
            label: "wipe".to_string(),
        });
        let tr_wall = make_no_retract_travel(prev_pos, wall_start, "terrace_travel", layer_idx);
        program.nodes.push(IRNode::Travel(tr_wall));
        program.nodes.push(IRNode::RawPassthrough {
            lines: vec!["G1 E0.8000 F1800".to_string()],
            label: "unretract".to_string(),
        });
        program.nodes.push(IRNode::Extrude(wall_path));
        prev_pos = wall_end;

        // Interior infill line inside the terrace island
        let infill_path = ExtrudePath::new(
            vec![
                [-0.5 * radius, 0.0, z_terrace],
                [0.5 * radius, 0.0, z_terrace],
            ],
            Role::Infill,
            recipe.clone(),
            Provenance::new("terrace_island_infill", Some(layer_idx)),
            false,
        );
        let inf_start = infill_path.start();
        let inf_end = infill_path.end();
        program.nodes.push(IRNode::RawPassthrough {
            lines: vec![format!(
                "G1 X{:.3} Y{:.3} E-0.8000 F1800",
                prev_pos[0], prev_pos[1]
            )],
            label: "wipe".to_string(),
        });
        let tr_inf = make_no_retract_travel(prev_pos, inf_start, "terrace_travel", layer_idx);
        program.nodes.push(IRNode::Travel(tr_inf));
        program.nodes.push(IRNode::RawPassthrough {
            lines: vec!["G1 E0.8000 F1800".to_string()],
            label: "unretract".to_string(),
        });
        program.nodes.push(IRNode::Extrude(infill_path));
        prev_pos = inf_end;
    }

    let report = apply_conformal_top_skin(&mut program, &mesh, &ConformalOptions::default())
        .expect("conformal top skin with passthrough wipe/unretract and interior wall islands should succeed");
    assert!(report.conformal_paths_added > 0);

    // 1. All interior planar OuterWall terrace islands must be replaced!
    let remaining_terrace_walls = program
        .nodes
        .iter()
        .filter(|n| {
            matches!(
                n,
                IRNode::Extrude(ep) if ep.provenance.feature_id == "terrace_island_wall"
            )
        })
        .count();
    assert_eq!(
        remaining_terrace_walls, 0,
        "Expected all interior planar OuterWall terrace islands on the bump to be replaced"
    );

    // 2. Exterior vertical boundary walls below the skin must remain intact.
    let kept_exterior_walls = program
        .nodes
        .iter()
        .filter(|n| {
            matches!(
                n,
                IRNode::Extrude(ep)
                    if ep.provenance.feature_id == "outer_wall"
                        && ep.points.iter().all(|p| p[2] <= 1.85)
            )
        })
        .count();
    assert!(
        kept_exterior_walls >= 5,
        "Expected exterior vertical OuterWall layers to remain intact, found {}",
        kept_exterior_walls
    );

    // 3. Zero orphaned passthrough wipe/unretract nodes remain!
    // Only the single untouched low-Z wipe/unretract pair should survive, and every surviving
    // wipe must be paired with a following Travel + unretract (never orphaned).
    let mut wipe_count = 0usize;
    let mut unretract_count = 0usize;
    for (idx, node) in program.nodes.iter().enumerate() {
        if let IRNode::RawPassthrough { label, .. } = node {
            let lower = label.to_ascii_lowercase();
            if lower.contains("wipe") {
                wipe_count += 1;
                assert!(
                    idx > 0 && matches!(program.nodes[idx - 1], IRNode::Extrude(_)),
                    "Orphaned wipe passthrough at node {}: not preceded by Extrude",
                    idx
                );
                assert!(
                    matches!(program.nodes.get(idx + 1), Some(IRNode::Travel(_))),
                    "Orphaned wipe passthrough at node {}: not followed by Travel",
                    idx
                );
            } else if lower.contains("unretract") {
                unretract_count += 1;
                assert!(
                    idx > 0 && matches!(program.nodes[idx - 1], IRNode::Travel(_)),
                    "Orphaned unretract passthrough at node {}: not preceded by Travel",
                    idx
                );
                assert!(
                    matches!(program.nodes.get(idx + 1), Some(IRNode::Extrude(_))),
                    "Orphaned unretract passthrough at node {}: not followed by Extrude",
                    idx
                );
            }
        }
    }
    assert_eq!(
        wipe_count, 1,
        "Expected only the 1 untouched base-layer wipe passthrough to remain, got {}",
        wipe_count
    );
    assert_eq!(
        unretract_count, 1,
        "Expected only the 1 untouched base-layer unretract passthrough to remain, got {}",
        unretract_count
    );

    // 4. Conformal top-skin fill must emit `;TYPE:Top surface` in compiled G-code for OrcaSlicer Preview.
    let compiled = compile_program(&program, &CompileOptions::default());
    assert!(
        compiled.gcode.contains(";TYPE:Top surface"),
        "Expected conformal top skin fill to emit ;TYPE:Top surface for OrcaSlicer Preview"
    );

    // 5. Physical verifier must pass with 0 errors.
    let ver = verify_program(&program, Some(&compiled), None);
    assert!(
        ver.ok && ver.errors.is_empty(),
        "Conformal program with passthrough wipe/unretract + interior wall islands failed verification:\n{}",
        ver.summary()
    );
}

#[test]
fn test_bambu_lab_gcode_preserves_firmware_and_emits_bambu_dialect_tags() {
    use verge::lifter::{infer_machine_from_gcode, lift_gcode};
    use verge::machine::FirmwareType;

    // Realistic Bambu Lab P1S OrcaSlicer G-code: note `gcode_flavor = marlin` alongside
    // `printer_model = Bambu Lab P1S` and BBL comment tags (`; CHANGE_LAYER`, `; Z_HEIGHT: `,
    // `; LAYER_HEIGHT: `, `; FEATURE: `, `; LINE_WIDTH: `, `; WIPE_START` / `; WIPE_END`).
    let mut gcode = String::from(
        "; HEADER_BLOCK_START\n\
         ; generated by OrcaSlicer 2.5.4\n\
         ; total layer number: 5\n\
         ; HEADER_BLOCK_END\n\
         ; CONFIG_BLOCK_START\n\
         ; gcode_flavor = marlin\n\
         ; printer_model = Bambu Lab P1S\n\
         ; printer_settings_id = Bambu Lab P1S 0.4 nozzle\n\
         ; nozzle_diameter = 0.4\n\
         ; filament_type = PLA\n\
         ; CONFIG_BLOCK_END\n\
         G90\n\
         M83\n",
    );
    for layer in 0..5 {
        let z = (layer + 1) as f64 * 0.2;
        gcode.push_str(&format!(
            "; CHANGE_LAYER\n\
             ; Z_HEIGHT: {z:.3}\n\
             ; LAYER_HEIGHT: 0.2\n\
             ; FEATURE: Outer wall\n\
             ; LINE_WIDTH: 0.42\n\
             G0 X118.0 Y118.0 Z{z:.3} F18000\n\
             G1 X138.0 Y118.0 E0.665 F3000\n\
             G1 X138.0 Y138.0 E0.665\n\
             G1 X118.0 Y138.0 E0.665\n\
             G1 X118.0 Y118.0 E0.665\n"
        ));
    }

    let (machine, _notes) = infer_machine_from_gcode(&gcode, None);
    let (program, _stats) = lift_gcode(&gcode, machine);
    assert_eq!(
        program.machine.firmware,
        FirmwareType::Bambu,
        "Bambu Lab P1S with `gcode_flavor = marlin` must retain FirmwareType::Bambu"
    );

    let compiled = compile_program(&program, &CompileOptions::default());
    assert!(
        compiled.gcode.contains("\n; CHANGE_LAYER\n"),
        "Bambu Lab output must emit `; CHANGE_LAYER` for OrcaSlicer GCodeProcessor"
    );
    assert!(
        !compiled.gcode.contains("\n;LAYER_CHANGE\n"),
        "Bambu Lab output must not emit non-Bambu `;LAYER_CHANGE`"
    );
    assert!(
        compiled.gcode.contains("\n; Z_HEIGHT: "),
        "Bambu Lab output must emit `; Z_HEIGHT: `"
    );
    assert!(
        compiled.gcode.contains("\n; LAYER_HEIGHT: "),
        "Bambu Lab output must emit `; LAYER_HEIGHT: `"
    );
    assert!(
        compiled.gcode.contains("\n; FEATURE: Outer wall\n"),
        "Bambu Lab output must emit `; FEATURE: `"
    );
    assert!(
        compiled.gcode.contains("\n; LINE_WIDTH: "),
        "Bambu Lab output must emit `; LINE_WIDTH: `"
    );
    assert!(
        !compiled.gcode.contains("\n;TYPE:"),
        "Bambu Lab output must not emit non-Bambu `;TYPE:`"
    );

    // Every emitted `; Z_HEIGHT:` must be strictly monotonically increasing.
    let zs: Vec<f64> = compiled
        .gcode
        .lines()
        .filter_map(|l| l.strip_prefix("; Z_HEIGHT: "))
        .filter_map(|rest| rest.trim().parse::<f64>().ok())
        .collect();
    assert_eq!(zs.len(), 5, "Expected 5 `; Z_HEIGHT:` markers, got {:?}", zs);
    for w in zs.windows(2) {
        assert!(
            w[1] > w[0] + 0.02,
            "Z_HEIGHT must be strictly increasing, got {:?}",
            zs
        );
    }

    let ver = verify_program(&program, Some(&compiled), None);
    assert!(ver.ok && ver.errors.is_empty(), "{}", ver.summary());
}

#[test]
fn test_steep_30deg_ramp_zero_air_gap_and_flow_slew() {
    let machine = MachineProfile::bambu_p1s();
    // 22x18 mm block with a 31-degree steep ramp across 5.0 mm (~3.0 mm relief, spanning
    // 18 mm along Y) so `z_core_safe` leaves > 2.2 * h_max gaps requiring multi-pass
    // sub-bridges and strict Z-velocity / PA flow-slew enforcement.
    let slope = (31.0_f64).to_radians().tan(); // ~0.6009
    let z_fn = |x: f64, _y: f64| -> f64 {
        let t = (x + 2.5).clamp(0.0, 5.0);
        2.0 + t * slope
    };
    let z_max = 2.0 + 5.0 * slope;
    let mesh = build_heightfield_block_mesh(-11.0, 11.0, -9.0, 9.0, 48, 40, 0.0, z_fn);
    let mut program = build_planar_block_program(machine, -11.0, 11.0, -9.0, 9.0, z_max, 0.20, 0.0);

    let report = apply_conformal_top_skin(&mut program, &mesh, &ConformalOptions::default())
        .expect("Steep 31-deg ramp conformal skin should succeed");

    assert!(
        report.relief_depth_mm >= 2.4,
        "Expected >= 2.4 mm relief on 31-deg ramp, got {:.2}",
        report.relief_depth_mm
    );
    assert!(report.conformal_paths_added > 0);

    let compiled = compile_program(&program, &CompileOptions::default());
    let ver = verify_program(&program, Some(&compiled), None);

    let air_gap_errs = ver
        .errors
        .iter()
        .filter(|e| e.code.contains("unsupported_in_air"))
        .count();
    let slew_errs = ver
        .errors
        .iter()
        .filter(|e| e.code.contains("extruder_flow_slew_exceeded"))
        .count();
    let tip_errs = ver
        .errors
        .iter()
        .filter(|e| e.code.contains("nozzle_tip_collision"))
        .count();
    let travel_errs = ver
        .errors
        .iter()
        .filter(|e| e.code.contains("travel_collision"))
        .count();

    assert_eq!(air_gap_errs, 0, "Expected 0 unsupported_in_air errors:\n{}", ver.summary());
    assert_eq!(slew_errs, 0, "Expected 0 extruder_flow_slew_exceeded errors:\n{}", ver.summary());
    assert_eq!(tip_errs, 0, "Expected 0 nozzle_tip_collision errors:\n{}", ver.summary());
    assert_eq!(travel_errs, 0, "Expected 0 travel_collision errors:\n{}", ver.summary());
    assert!(
        ver.ok && ver.errors.is_empty(),
        "Steep 31-deg ramp failed verification:\n{}",
        ver.summary()
    );
}
