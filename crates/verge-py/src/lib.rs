//! PyO3 native extension module `verge._native` exposing Verge's Rust compiler,
//! physical verifier, G-code lifter, RL environment, and geometry kernels to Python.

use std::collections::{BTreeMap, HashMap};

use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use serde::{Deserialize, Serialize};

use verge::compiler::{
    CompileOptions, CompileStats, CompiledProgram, compile_program, insert_pause_at_z,
};
use verge::conformal::{
    ConformalOptions, ConformalPattern, apply_conformal_top_skin, load_mesh_from_3mf_xml,
    load_mesh_from_stl_bytes,
};
use verge::env::{DefectReport, TaskSpec, ToolpathEnv};
use verge::geometry::{
    fill_polygon, generate_fermat_spiral_fill, offset_polygon, polyhole_xy,
};
use verge::ir::{Program, StressField, TargetGeometry};
use verge::lifter::{LiftStats, infer_machine_from_gcode, lift_gcode, splice_region};
use verge::machine::{MachineProfile, MaterialProfile};
use verge::paint::{
    PostProcessSpec, TextureKind, TextureSurface, apply_spec_to_program, apply_texture_to_program,
    lift_and_apply_painted,
};
use verge::patch::{PatchSpec, RegionSelector, patch_program};
use verge::verifier::{
    VerificationReport, audit_raw_gcode, verify_program, verify_program_with_stress,
};

#[pyfunction]
fn version() -> &'static str {
    env!("CARGO_PKG_VERSION")
}

#[inline]
fn json_err(err: serde_json::Error) -> PyErr {
    PyValueError::new_err(err.to_string())
}

#[derive(Serialize)]
struct CheckGcodeOutput {
    lift_stats: LiftStats,
    report: VerificationReport,
}

#[derive(Serialize)]
struct EvaluateEnvOutput<'a> {
    reward: f64,
    breakdown: &'a HashMap<String, f64>,
    report: &'a VerificationReport,
    gcode: &'a str,
    stats: &'a CompileStats,
    compiled: &'a CompiledProgram,
}

#[pyfunction]
fn machine_preset_json(name: &str) -> PyResult<String> {
    let profile = match name.to_ascii_lowercase().as_str() {
        "a1-mini" | "a1_mini" | "a1mini" => MachineProfile::bambu_a1_mini(),
        "p1s" | "bambu-p1s" | "bambu_p1s" => MachineProfile::bambu_p1s(),
        "voron" | "voron-2.4" | "voron_24" => MachineProfile::voron_24_klipper(),
        "prusa_mk4" | "prusa-mk4" | "mk4" => MachineProfile::prusa_mk4(),
        "cc2-cosmos" | "cc2_cosmos" | "cc2" | "elegoo-cc2" | "elegoo_cc2" => {
            MachineProfile::elegoo_cc2_cosmos()
        }
        other => {
            return Err(PyValueError::new_err(format!(
                "Unknown machine preset '{other}'. Expected one of: a1-mini, p1s, voron, prusa-mk4, cc2-cosmos"
            )));
        }
    };
    serde_json::to_string(&profile).map_err(json_err)
}

#[pyfunction]
#[pyo3(signature = (program_json, options_json=None))]
fn compile_program_json(program_json: &str, options_json: Option<&str>) -> PyResult<String> {
    let program: Program = serde_json::from_str(program_json).map_err(json_err)?;
    let options: CompileOptions = match options_json {
        Some(s) => serde_json::from_str(s).map_err(json_err)?,
        None => CompileOptions::default(),
    };
    let compiled = compile_program(&program, &options);
    serde_json::to_string(&compiled).map_err(json_err)
}

#[pyfunction]
#[pyo3(signature = (program_json, compiled_json=None, target_json=None, stress_json=None))]
fn verify_program_json(
    program_json: &str,
    compiled_json: Option<&str>,
    target_json: Option<&str>,
    stress_json: Option<&str>,
) -> PyResult<String> {
    let program: Program = serde_json::from_str(program_json).map_err(json_err)?;
    let compiled: Option<CompiledProgram> = match compiled_json {
        Some(s) => Some(serde_json::from_str(s).map_err(json_err)?),
        None => None,
    };
    let target: Option<TargetGeometry> = match target_json {
        Some(s) => Some(serde_json::from_str(s).map_err(json_err)?),
        None => None,
    };
    let stress: Option<StressField> = match stress_json {
        Some(s) => Some(serde_json::from_str(s).map_err(json_err)?),
        None => None,
    };
    let report = verify_program_with_stress(
        &program,
        compiled.as_ref(),
        target.as_ref(),
        stress.as_ref(),
    );
    serde_json::to_string(&report).map_err(json_err)
}

#[pyfunction]
fn check_gcode_json(gcode: &str, machine_json: &str) -> PyResult<String> {
    let machine: MachineProfile = serde_json::from_str(machine_json).map_err(json_err)?;
    let (prog, lift_stats) = lift_gcode(gcode, machine);
    let mut report = verify_program(&prog, None, None);
    let (raw_errors, raw_warnings) = audit_raw_gcode(gcode, &prog.machine);
    report.errors.extend(raw_errors);
    report.warnings.extend(raw_warnings);
    report.ok = report.errors.is_empty();

    let out = CheckGcodeOutput { lift_stats, report };
    serde_json::to_string(&out).map_err(json_err)
}

#[pyfunction]
#[pyo3(signature = (gcode, machine_json=None))]
fn lift_gcode_json(
    gcode: &str,
    machine_json: Option<&str>,
) -> PyResult<(String, String, Vec<String>)> {
    let (machine, notes) = match machine_json {
        Some(s) => (
            serde_json::from_str::<MachineProfile>(s).map_err(json_err)?,
            Vec::new(),
        ),
        None => infer_machine_from_gcode(gcode, None),
    };
    let inferred_machine_json = serde_json::to_string(&machine).map_err(json_err)?;
    let (prog, _stats) = lift_gcode(gcode, machine);
    let program_json = serde_json::to_string(&prog).map_err(json_err)?;
    Ok((program_json, inferred_machine_json, notes))
}

#[pyfunction]
#[pyo3(signature = (program_json, z_mm, message=None))]
fn insert_pause_at_z_json(
    program_json: &str,
    z_mm: f64,
    message: Option<&str>,
) -> PyResult<(String, usize)> {
    let program: Program = serde_json::from_str(program_json).map_err(json_err)?;
    let (updated, idx) = insert_pause_at_z(&program, z_mm, message.map(|s| s.to_string()))
        .map_err(PyValueError::new_err)?;
    let out_json = serde_json::to_string(&updated).map_err(json_err)?;
    Ok((out_json, idx))
}

#[pyfunction]
fn splice_region_json(
    base_program_json: &str,
    z_min: f64,
    z_max: f64,
    replacement_program_json: &str,
) -> PyResult<String> {
    let base: Program = serde_json::from_str(base_program_json).map_err(json_err)?;
    let replacement: Program = serde_json::from_str(replacement_program_json).map_err(json_err)?;
    let spliced = splice_region(&base, z_min, z_max, replacement.nodes);
    serde_json::to_string(&spliced).map_err(json_err)
}

#[pyfunction]
fn patch_program_json(
    program_json: &str,
    selector_json: &str,
    spec_json: &str,
) -> PyResult<(String, String)> {
    let program: Program = serde_json::from_str(program_json).map_err(json_err)?;
    let selector: RegionSelector = serde_json::from_str(selector_json).map_err(json_err)?;
    let spec: PatchSpec = serde_json::from_str(spec_json).map_err(json_err)?;
    let (patched, report) = patch_program(&program, &selector, &spec);
    let patched_json = serde_json::to_string(&patched).map_err(json_err)?;
    let report_json = serde_json::to_string(&report).map_err(json_err)?;
    Ok((patched_json, report_json))
}

#[pyfunction]
#[pyo3(signature = (spec_json, program_json, options_json=None))]
fn evaluate_env_json(
    spec_json: &str,
    program_json: &str,
    options_json: Option<&str>,
) -> PyResult<String> {
    let spec: TaskSpec = serde_json::from_str(spec_json).map_err(json_err)?;
    let program: Program = serde_json::from_str(program_json).map_err(json_err)?;
    let options: CompileOptions = match options_json {
        Some(s) => serde_json::from_str(s).map_err(json_err)?,
        None => CompileOptions::default(),
    };

    let env = ToolpathEnv::new(spec);
    let res = env.evaluate(&program, &options);
    let out = EvaluateEnvOutput {
        reward: res.reward,
        breakdown: &res.breakdown,
        report: &res.report,
        gcode: &res.compiled.gcode,
        stats: &res.compiled.stats,
        compiled: &res.compiled,
    };
    serde_json::to_string(&out).map_err(json_err)
}

#[pyfunction]
#[pyo3(signature = (spec_json, program_json, defect_json, compiled_json=None))]
fn attribute_defect_json(
    spec_json: &str,
    program_json: &str,
    defect_json: &str,
    compiled_json: Option<&str>,
) -> PyResult<String> {
    let spec: TaskSpec = serde_json::from_str(spec_json).map_err(json_err)?;
    let program: Program = serde_json::from_str(program_json).map_err(json_err)?;
    let defect: DefectReport = serde_json::from_str(defect_json).map_err(json_err)?;
    let compiled: Option<CompiledProgram> = match compiled_json {
        Some(s) => Some(serde_json::from_str(s).map_err(json_err)?),
        None => None,
    };

    let env = ToolpathEnv::new(spec);
    let attr = env.attribute_defect(&program, &defect, compiled.as_ref());
    serde_json::to_string(&attr).map_err(json_err)
}

#[pyfunction]
#[pyo3(signature = (poly, distance, mitre_limit=2.0))]
fn offset_polygon_native(
    poly: Vec<[f64; 2]>,
    distance: f64,
    mitre_limit: f64,
) -> PyResult<Vec<Vec<[f64; 2]>>> {
    Ok(offset_polygon(&poly, distance, mitre_limit))
}

#[pyfunction]
#[pyo3(signature = (exterior, holes, spacing, angle_rad=0.0, monotonic=false))]
fn fill_polygon_native(
    exterior: Vec<[f64; 2]>,
    holes: Vec<Vec<[f64; 2]>>,
    spacing: f64,
    angle_rad: f64,
    monotonic: bool,
) -> PyResult<Vec<[[f64; 2]; 2]>> {
    Ok(fill_polygon(&exterior, &holes, spacing, angle_rad, monotonic))
}

#[pyfunction]
fn fermat_spiral_native(
    cx: f64,
    cy: f64,
    radius: f64,
    spacing: f64,
    z: f64,
) -> PyResult<Vec<[f64; 3]>> {
    Ok(generate_fermat_spiral_fill(cx, cy, radius, spacing, z))
}

#[pyfunction]
fn polyhole_native(cx: f64, cy: f64, target_radius: f64) -> PyResult<Vec<[f64; 2]>> {
    Ok(polyhole_xy(cx, cy, target_radius))
}

#[pyfunction]
#[pyo3(signature = (gcode, machine_json=None, material=None))]
fn apply_painted_gcode_json(
    gcode: &str,
    machine_json: Option<&str>,
    material: Option<&str>,
) -> PyResult<(String, String)> {
    let machine_override: Option<MachineProfile> = match machine_json {
        Some(s) => Some(serde_json::from_str(s).map_err(json_err)?),
        None => None,
    };
    let material_override: Option<MaterialProfile> = match material {
        Some(name) => Some(match name.trim().to_ascii_lowercase().as_str() {
            "pla" => MaterialProfile::pla(),
            "petg" => MaterialProfile::petg(),
            "abs" | "asa" => MaterialProfile::abs(),
            "tpu" => MaterialProfile::tpu(),
            _ => return Err(PyValueError::new_err(format!("Unknown material: {name}"))),
        }),
        None => None,
    };
    let (prog, report) = lift_and_apply_painted(gcode, machine_override, material_override)
        .map_err(PyValueError::new_err)?;
    let prog_json = serde_json::to_string(&prog).map_err(json_err)?;
    let rep_json = serde_json::to_string(&report).map_err(json_err)?;
    Ok((prog_json, rep_json))
}

#[pyfunction]
#[pyo3(signature = (program_json, kind, surface="all", z_min=None, z_max=None))]
fn apply_texture_program_json(
    program_json: &str,
    kind: &str,
    surface: &str,
    z_min: Option<f64>,
    z_max: Option<f64>,
) -> PyResult<(String, usize)> {
    let mut prog: Program = serde_json::from_str(program_json).map_err(json_err)?;
    let tex_kind = TextureKind::from_name(kind).ok_or_else(|| {
        PyValueError::new_err(format!(
            "Unknown texture '{kind}' (expected oak|knurl|scales|ripple)"
        ))
    })?;
    let tex_surface = TextureSurface::from_name(surface).ok_or_else(|| {
        PyValueError::new_err(format!(
            "Unknown surface '{surface}' (expected all|walls|top)"
        ))
    })?;
    let z_band = match (z_min, z_max) {
        (Some(lo), Some(hi)) => Some((lo, hi)),
        (None, None) => None,
        _ => {
            return Err(PyValueError::new_err(
                "z_min and z_max must both be provided or both omitted",
            ))
        }
    };
    let n = apply_texture_to_program(&mut prog, tex_kind, tex_surface, z_band);
    let out_json = serde_json::to_string(&prog).map_err(json_err)?;
    Ok((out_json, n))
}

#[pyfunction]
fn apply_spec_program_json(program_json: &str, spec_json: &str) -> PyResult<(String, String)> {
    let mut prog: Program = serde_json::from_str(program_json).map_err(json_err)?;
    let spec: PostProcessSpec = serde_json::from_str(spec_json).map_err(json_err)?;
    let report = apply_spec_to_program(&mut prog, &spec).map_err(PyValueError::new_err)?;
    let out_json = serde_json::to_string(&prog).map_err(json_err)?;
    let rep_json = serde_json::to_string(&report).map_err(json_err)?;
    Ok((out_json, rep_json))
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct PartialConformalOptions {
    max_slope_deg: Option<f64>,
    max_relief_mm: Option<f64>,
    grid_step_mm: Option<f64>,
    max_seg_len_mm: Option<f64>,
    skin_layers: Option<usize>,
    allow_xy_auto_align: Option<bool>,
    pattern: Option<ConformalPattern>,
    conformal_perimeters: Option<usize>,
}

fn parse_conformal_options(options_json: &str) -> PyResult<ConformalOptions> {
    let trimmed = options_json.trim();
    if trimmed.is_empty() {
        return Ok(ConformalOptions::default());
    }
    let partial: PartialConformalOptions = serde_json::from_str(trimmed).map_err(json_err)?;
    let mut opts = ConformalOptions::default();
    if let Some(v) = partial.max_slope_deg {
        opts.max_slope_deg = v;
    }
    if let Some(v) = partial.max_relief_mm {
        opts.max_relief_mm = v;
    }
    if let Some(v) = partial.grid_step_mm {
        opts.grid_step_mm = v;
    }
    if let Some(v) = partial.max_seg_len_mm {
        opts.max_seg_len_mm = v;
    }
    if let Some(v) = partial.skin_layers {
        opts.skin_layers = v;
    }
    if let Some(v) = partial.allow_xy_auto_align {
        opts.allow_xy_auto_align = v;
    }
    if let Some(v) = partial.pattern {
        opts.pattern = v;
    }
    if let Some(v) = partial.conformal_perimeters {
        opts.conformal_perimeters = v;
    }
    Ok(opts)
}

#[pyfunction]
fn conformal_top_3mf_json(
    program_json: &str,
    root_model_xml: &str,
    object_models_json: &str,
    options_json: &str,
) -> PyResult<(String, String)> {
    let mut prog: Program = serde_json::from_str(program_json).map_err(json_err)?;
    let object_models: BTreeMap<String, String> =
        serde_json::from_str(object_models_json).map_err(json_err)?;
    let options = parse_conformal_options(options_json)?;
    let mesh =
        load_mesh_from_3mf_xml(root_model_xml, &object_models).map_err(PyValueError::new_err)?;
    let report =
        apply_conformal_top_skin(&mut prog, &mesh, &options).map_err(PyValueError::new_err)?;
    let out_json = serde_json::to_string(&prog).map_err(json_err)?;
    let rep_json = serde_json::to_string(&report).map_err(json_err)?;
    Ok((out_json, rep_json))
}

#[pyfunction]
fn conformal_top_stl_json(
    program_json: &str,
    stl_bytes: &[u8],
    options_json: &str,
) -> PyResult<(String, String)> {
    let mut prog: Program = serde_json::from_str(program_json).map_err(json_err)?;
    let options = parse_conformal_options(options_json)?;
    let mesh = load_mesh_from_stl_bytes(stl_bytes).map_err(PyValueError::new_err)?;
    let report =
        apply_conformal_top_skin(&mut prog, &mesh, &options).map_err(PyValueError::new_err)?;
    let out_json = serde_json::to_string(&prog).map_err(json_err)?;
    let rep_json = serde_json::to_string(&report).map_err(json_err)?;
    Ok((out_json, rep_json))
}

#[pymodule]
fn _native(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(version, m)?)?;
    m.add_function(wrap_pyfunction!(machine_preset_json, m)?)?;
    m.add_function(wrap_pyfunction!(compile_program_json, m)?)?;
    m.add_function(wrap_pyfunction!(verify_program_json, m)?)?;
    m.add_function(wrap_pyfunction!(check_gcode_json, m)?)?;
    m.add_function(wrap_pyfunction!(lift_gcode_json, m)?)?;
    m.add_function(wrap_pyfunction!(insert_pause_at_z_json, m)?)?;
    m.add_function(wrap_pyfunction!(splice_region_json, m)?)?;
    m.add_function(wrap_pyfunction!(patch_program_json, m)?)?;
    m.add_function(wrap_pyfunction!(apply_painted_gcode_json, m)?)?;
    m.add_function(wrap_pyfunction!(apply_texture_program_json, m)?)?;
    m.add_function(wrap_pyfunction!(apply_spec_program_json, m)?)?;
    m.add_function(wrap_pyfunction!(conformal_top_3mf_json, m)?)?;
    m.add_function(wrap_pyfunction!(conformal_top_stl_json, m)?)?;
    m.add_function(wrap_pyfunction!(evaluate_env_json, m)?)?;
    m.add_function(wrap_pyfunction!(attribute_defect_json, m)?)?;
    m.add_function(wrap_pyfunction!(offset_polygon_native, m)?)?;
    m.add_function(wrap_pyfunction!(fill_polygon_native, m)?)?;
    m.add_function(wrap_pyfunction!(fermat_spiral_native, m)?)?;
    m.add_function(wrap_pyfunction!(polyhole_native, m)?)?;
    Ok(())
}
