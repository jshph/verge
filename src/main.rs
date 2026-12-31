//! `verge` CLI binary: G-code safety linter, slicer post-processor, and IR compiler.

use md5::{Digest, Md5};
use serde::Serialize;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::env;
use std::fmt::Write as _;
use std::fs;
use std::io::{Read, Write};
use std::path::Path;
use std::process::ExitCode;
use zip::write::SimpleFileOptions;
use zip::{CompressionMethod, ZipArchive, ZipWriter};

use verge::compiler::{CompileOptions, CompileStats, compile_program, insert_pause_at_z};
use verge::ir::{IRNode, Program, Role, Vec3};
use verge::kinematics::simulate_kinematics;
use verge::lifter::{LiftStats, infer_machine_from_gcode, lift_gcode};
use verge::machine::{MachineProfile, MaterialProfile};
use verge::patch::{
    DefectKind, PatchReport, PatchSpec, RegionSelector, patch_program, recommended_compile_options,
};
use verge::verifier::{VerificationReport, audit_raw_gcode, verify_program};

#[derive(Serialize)]
struct CheckJsonOutput {
    file: String,
    machine: String,
    geometry: verge::paint::PlateGeometrySummary,
    lift_stats: LiftStats,
    report: VerificationReport,
}

#[derive(Serialize)]
struct PostprocessPlateReport {
    plate: String,
    machine: String,
    inference_notes: Vec<String>,
    lift_stats: LiftStats,
    #[serde(skip_serializing_if = "Option::is_none")]
    spec_report: Option<verge::paint::SpecReport>,
    #[serde(skip_serializing_if = "Option::is_none")]
    conformal: Option<verge::conformal::ConformalReport>,
    compile_stats: CompileStats,
    verification: Option<VerificationReport>,
}

#[derive(Serialize)]
struct PostprocessJsonReport {
    input: String,
    output: String,
    ok: bool,
    plates: Vec<PostprocessPlateReport>,
}

#[derive(Serialize)]
struct PatchPlateReport {
    plate: String,
    machine: String,
    inference_notes: Vec<String>,
    lift_stats: LiftStats,
    patch_report: PatchReport,
    compile_stats: CompileStats,
    time_before_s: f64,
    time_after_s: f64,
    time_delta_s: f64,
    report: Option<VerificationReport>,
}

#[derive(Serialize)]
struct PatchJsonReport {
    input: String,
    output: String,
    ok: bool,
    plates: Vec<PatchPlateReport>,
}

fn print_usage() {
    println!(
        "\
verge - Fast G-code safety linter and OrcaSlicer/PrusaSlicer post-processor

USAGE:
    verge check <file.gcode|file.bgcode|file.gcode.3mf> [--machine <preset|path.json>] [--material <mat>] [--json]
    verge patch <file.gcode|file.bgcode|file.gcode.3mf> [SELECTOR] [PATCH] [OPTIONS]
    verge postprocess [OPTIONS] <file.gcode|file.bgcode|file.gcode.3mf>
    verge machine list
    verge machine dump <a1-mini|p1s|voron|prusa-mk4|cc2-cosmos> [--material <pla|petg|abs|tpu>]
    verge --version | -V
    verge --help | -h

SUBCOMMANDS:
    check         Audit raw G-code (.gcode, .bgcode, or .gcode.3mf) for safety, thermal, and kinematic issues.
                  Auto-infers machine profile when --machine is omitted. Exits 0 on pass, 1 on fail.
    patch         Surgically fix a localized defect in a .gcode, .bgcode, or .gcode.3mf without touching
                  the rest of the print. Verifies by default before writing (--no-verify to skip).
    postprocess   Drop-in OrcaSlicer / PrusaSlicer post-processing binary.
                  Verifies by default (--no-verify to skip). If no transform flags and no -o are set,
                  verifies and reports PASS/FAIL without modifying <file> in-place.
                  Supports .gcode, .bgcode, and .gcode.3mf transparently.
    machine list  List built-in printer presets with bed dimensions and firmware.
    machine dump  Print a preset machine profile as pretty JSON to stdout.

ADVANCED:
    compile       Compile a Verge IR JSON program to G-code, verifying by default.
                  Usage: verge compile <program.json> [-o <out.gcode>] [--no-verify]

OPTIONS (patch):
    --at <x,y,z>            Select nodes within --radius of 3D point (mm)
    --radius <mm>           Radius for --at selector (default: 10.0)
    --z-band <zmin..zmax>   Select nodes intersecting Z band [zmin, zmax] (mm)
    --box <x0,y0,z0..x1,y1,z1>  Select nodes inside 3D bounding box (mm)
    --feature <id>          Select nodes matching provenance feature_id (case-insensitive)
    --fix <defect>          Defect preset: overhang|stringing|seam|bridge|ringing|weak-layer|under-extrusion|over-extrusion
    --speed-scale <factor>  Multiply print speed in matched region
    --fan <pct>             Set part-cooling fan speed percentage (0..100, clamped to material ceiling)
    --fan-lead <sec>        Set fan look-ahead pre-ramp lead time in seconds
    --flow-scale <factor>   Multiply extrusion flow ratio in matched region
    --wipe <mm>             Set wipe distance (mm) in matched region
    --scarf <mm>            Set scarf seam ramp length (mm) on closed outer walls
    --z-hop <mm>            Set Z-hop lift (mm) in matched region
    --accel <mm/s2>         Set print acceleration (mm/s^2, clamped to machine max_accel)
    --temp-delta <C>        Adjust nozzle temperature by delta degrees C (clamped to extruder limits)
    --machine <profile>     Override auto-inferred machine (a1-mini|p1s|voron|prusa-mk4|cc2-cosmos|<path.json>)
    --material <mat>        Override material thermal profile (pla|petg|abs|tpu)
    -o, --output <file>     Write output to <file> instead of modifying input in-place
    --no-verify             Skip physical verification before writing output
    --report <path.json>    Write JSON patch & verification report to <path.json>
    --json                  Emit machine-readable JSON report to stdout

OPTIONS (postprocess):
    --no-verify             Skip verification before writing output (verified by default)
    --verify                Verify output (default; accepted for compatibility)
    --scarf                 Enable volume-conserving scarf seams on closed outer walls
    --fan-lookahead         Enable backward time-integrated fan spin-up look-ahead
    --cooling               Enable dynamic layer-time cooling throttle & fan boost
    --auto-fan              Enable parametric feature-aware cooling fan control
    --travel-opt            Enable island reordering and keep-out combing
    --bricklayers           Stagger alternating intermediate inner walls by +0.5*layer_height (BrickLayers)
    --apply-painted         Apply OrcaSlicer painted textures/fixes (; VERGE:TEXTURE=... / Verge: Oak) & strip virtual toolchanges
    --texture <name>        Apply a texture directly to unpainted parts: oak|knurl|scales|ripple
    --surface <kind>        Surface target for --texture: all|walls|top (default: all)
    --z-band <min..max>     Optional Z range for --texture in mm or % (e.g. 10..40 or 25%..75%)
    --reverse-overhangs     Reverse overhang paths on odd layers to cancel curling torque
    --spiral-zhop           Use helical spiral Z-hop lifts (clamped to bed & keep-outs)
    --conformal-top         Replace stepped top-surface terraces with a collision-verified non-planar conformal skin
    --conformal-pattern <p> Conformal top-skin fill pattern: auto|aligned|contour|streamline|fermat (default: auto)
    --mesh <path>           Optional .3mf, .gcode.3mf, or .stl mesh for --conformal-top (auto-extracted from .gcode.3mf if omitted)
    --max-slope <deg>       Maximum non-planar slope angle in degrees for --conformal-top (default: 35.0)
    --pause-at-z <mm>       Insert a verified mid-print pause at layer Z >= <mm> (repeatable)
    --pause-message <text>  Message for --pause-at-z (default: \"Insert hardware and resume\")
    --spec <file.json|->    Apply a composable JSON post-process spec (use '-' to read from stdin)
    --machine <profile>     Override auto-inferred machine (a1-mini|p1s|voron|prusa-mk4|cc2-cosmos|<path.json>)
    --material <mat>        Override material thermal profile (pla|petg|abs|tpu)
    --report <path.json>    Write JSON verification & compilation report to <path.json>
    --json                  Emit machine-readable JSON report (including spec_report + verification) to stdout
    -o, --output <file>     Write output to <file> instead of modifying input in-place

OPTIONS (check):
    --machine <profile>     Target machine profile (auto-inferred from G-code if omitted)
    --material <mat>        Override material profile (pla|petg|abs|tpu)
    --json                  Emit machine-readable JSON instead of human summary

OPTIONS (compile):
    -o, --output <file>     Write compiled G-code to <file> instead of stdout
    --no-verify             Skip physical verification after compiling"
    );
}

fn parse_machine(name: &str) -> Result<MachineProfile, String> {
    if Path::new(name).is_file() {
        let json_text = fs::read_to_string(name)
            .map_err(|e| format!("Failed to read machine profile '{name}': {e}"))?;
        return MachineProfile::from_json_str(&json_text)
            .map_err(|e| format!("Failed to parse machine profile '{name}': {e}"));
    }
    if name.ends_with(".json") {
        return Err(format!("Machine profile JSON file '{name}' not found"));
    }
    match name.to_ascii_lowercase().as_str() {
        "a1-mini" | "a1_mini" | "a1mini" => Ok(MachineProfile::bambu_a1_mini()),
        "p1s" | "bambu-p1s" | "bambu_p1s" => Ok(MachineProfile::bambu_p1s()),
        "voron" | "voron-2.4" | "voron_24" => Ok(MachineProfile::voron_24_klipper()),
        "prusa-mk4" | "prusa_mk4" | "mk4" => Ok(MachineProfile::prusa_mk4()),
        "cc2-cosmos" | "cc2_cosmos" | "cc2" | "elegoo-cc2" | "elegoo_cc2" => {
            Ok(MachineProfile::elegoo_cc2_cosmos())
        }
        other => Err(format!(
            "Unknown machine profile '{other}'. Expected one of: a1-mini, p1s, voron, prusa-mk4, cc2-cosmos, or a path to a .json profile"
        )),
    }
}

fn parse_material(name: &str) -> Result<MaterialProfile, String> {
    match name.to_ascii_lowercase().as_str() {
        "pla" => Ok(MaterialProfile::pla()),
        "petg" => Ok(MaterialProfile::petg()),
        "abs" => Ok(MaterialProfile::abs()),
        "tpu" => Ok(MaterialProfile::tpu()),
        other => Err(format!(
            "Unknown material '{other}'. Expected one of: pla, petg, abs, tpu"
        )),
    }
}

fn resolve_machine(
    gcode: &str,
    machine_opt: Option<&str>,
    material_opt: Option<&str>,
) -> Result<(MachineProfile, Vec<String>), String> {
    let (mut machine, notes) = if let Some(name) = machine_opt {
        (parse_machine(name)?, Vec::new())
    } else {
        let env_map: HashMap<String, String> = env::vars().collect();
        infer_machine_from_gcode(gcode, Some(&env_map))
    };

    if let Some(mat_name) = material_opt {
        let mat = parse_material(mat_name)?;
        machine = machine.with_material(mat);
    }

    Ok((machine, notes))
}

fn is_3mf_archive(path: &str) -> bool {
    if path.to_ascii_lowercase().ends_with(".3mf") {
        return true;
    }
    if let Ok(mut f) = fs::File::open(path) {
        let mut magic = [0u8; 4];
        if f.read_exact(&mut magic).is_ok() && &magic == b"PK\x03\x04" {
            return true;
        }
    }
    false
}

fn md5_hex_upper(data: &[u8]) -> String {
    let digest = Md5::digest(data);
    let mut hex = String::with_capacity(32);
    for byte in digest {
        let _ = write!(&mut hex, "{byte:02X}");
    }
    hex
}

fn read_3mf_plates(path: &str) -> Result<Vec<(String, String)>, String> {
    let file = fs::File::open(path)
        .map_err(|e| format!("Failed to open .gcode.3mf archive '{path}': {e}"))?;
    let mut archive = ZipArchive::new(file)
        .map_err(|e| format!("Failed to read .gcode.3mf archive '{path}': {e}"))?;

    let mut names: Vec<String> = archive
        .file_names()
        .filter(|n| n.starts_with("Metadata/plate_") && n.ends_with(".gcode"))
        .map(String::from)
        .collect();
    if names.is_empty() {
        names = archive
            .file_names()
            .filter(|n| n.to_ascii_lowercase().ends_with(".gcode"))
            .map(String::from)
            .collect();
    }
    names.sort();

    if names.is_empty() {
        return Err(format!(
            "No G-code plate entries (Metadata/plate_*.gcode) found in '{path}'"
        ));
    }

    let mut plates = Vec::with_capacity(names.len());
    for name in names {
        let mut entry = archive
            .by_name(&name)
            .map_err(|e| format!("Failed to read entry '{name}' in '{path}': {e}"))?;
        let mut bytes = Vec::with_capacity(entry.size() as usize);
        entry
            .read_to_end(&mut bytes)
            .map_err(|e| format!("Failed to decompress entry '{name}' in '{path}': {e}"))?;
        let text = match String::from_utf8(bytes) {
            Ok(s) => s,
            Err(e) => String::from_utf8_lossy(e.as_bytes()).into_owned(),
        };
        plates.push((name, text));
    }

    Ok(plates)
}

fn write_3mf_plates_to_path(
    src: &str,
    tmp_path: &str,
    plates: &[(String, String)],
) -> Result<(), String> {
    let updates: HashMap<&str, &[u8]> = plates
        .iter()
        .map(|(name, text)| (name.as_str(), text.as_bytes()))
        .collect();
    let md5_updates: HashMap<String, Vec<u8>> = plates
        .iter()
        .map(|(name, text)| {
            (
                format!("{name}.md5"),
                md5_hex_upper(text.as_bytes()).into_bytes(),
            )
        })
        .collect();

    let src_file = fs::File::open(src)
        .map_err(|e| format!("Failed to open source .gcode.3mf archive '{src}': {e}"))?;
    let mut zin = ZipArchive::new(src_file)
        .map_err(|e| format!("Failed to read source .gcode.3mf archive '{src}': {e}"))?;

    let tmp_file = fs::File::create(tmp_path)
        .map_err(|e| format!("Failed to create temporary .gcode.3mf file '{tmp_path}': {e}"))?;
    let mut zout = ZipWriter::new(tmp_file);

    let mut seen: HashSet<String> = HashSet::with_capacity(updates.len());
    for i in 0..zin.len() {
        let entry = zin
            .by_index(i)
            .map_err(|e| format!("Failed to read entry #{i} from '{src}': {e}"))?;
        let name = entry.name().to_string();

        let replacement: Option<&[u8]> = if let Some(&data) = updates.get(name.as_str()) {
            seen.insert(name.clone());
            Some(data)
        } else {
            md5_updates.get(&name).map(Vec::as_slice)
        };

        if let Some(data) = replacement {
            let method = match entry.compression() {
                CompressionMethod::Stored => CompressionMethod::Stored,
                _ => CompressionMethod::Deflated,
            };
            let mut opts = SimpleFileOptions::default().compression_method(method);
            if let Some(dt) = entry.last_modified() {
                opts = opts.last_modified_time(dt);
            }
            if let Some(mode) = entry.unix_mode() {
                opts = opts.unix_permissions(mode);
            }
            zout.start_file(&name, opts)
                .map_err(|e| format!("Failed to start entry '{name}' in '{tmp_path}': {e}"))?;
            zout.write_all(data)
                .map_err(|e| format!("Failed to write entry '{name}' in '{tmp_path}': {e}"))?;
        } else {
            zout.raw_copy_file(entry)
                .map_err(|e| format!("Failed to copy entry '{name}' from '{src}': {e}"))?;
        }
    }

    for (name, text) in plates {
        if !seen.contains(name) {
            let opts = SimpleFileOptions::default().compression_method(CompressionMethod::Deflated);
            zout.start_file(name, opts)
                .map_err(|e| format!("Failed to start entry '{name}' in '{tmp_path}': {e}"))?;
            zout.write_all(text.as_bytes())
                .map_err(|e| format!("Failed to write entry '{name}' in '{tmp_path}': {e}"))?;
        }
    }

    let mut out_file = zout
        .finish()
        .map_err(|e| format!("Failed to finalize .gcode.3mf archive '{tmp_path}': {e}"))?;
    out_file
        .flush()
        .map_err(|e| format!("Failed to flush .gcode.3mf archive '{tmp_path}': {e}"))?;
    Ok(())
}

fn write_3mf_plates(src: &str, dst: &str, plates: &[(String, String)]) -> Result<(), String> {
    let tmp_path = format!("{dst}.verge.{}.tmp", std::process::id());
    let write_res = write_3mf_plates_to_path(src, &tmp_path, plates);
    if let Err(err) = write_res {
        let _ = fs::remove_file(&tmp_path);
        return Err(err);
    }
    if let Err(e) = fs::rename(&tmp_path, dst) {
        let _ = fs::remove_file(&tmp_path);
        return Err(format!("Failed to write .gcode.3mf archive '{dst}': {e}"));
    }
    Ok(())
}

fn read_input_plates(path: &str) -> Result<(bool, Vec<(String, String)>), String> {
    if is_3mf_archive(path) {
        let plates = read_3mf_plates(path)?;
        Ok((true, plates))
    } else if verge::bgcode::is_bgcode(path) {
        let text = verge::bgcode::decode_bgcode_file(path)?;
        Ok((false, vec![(path.to_string(), text)]))
    } else {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("Failed to read '{path}': {e}"))?;
        Ok((false, vec![(path.to_string(), text)]))
    }
}

fn load_mesh_from_3mf_archive(path: &str) -> Result<verge::conformal::TriangleMesh, String> {
    let file = fs::File::open(path)
        .map_err(|e| format!("Failed to open 3MF archive '{path}': {e}"))?;
    let mut archive = ZipArchive::new(file)
        .map_err(|e| format!("Failed to read 3MF archive '{path}': {e}"))?;

    let mut root_model_xml: Option<String> = None;
    let mut object_models: BTreeMap<String, String> = BTreeMap::new();

    for i in 0..archive.len() {
        let mut entry = archive
            .by_index(i)
            .map_err(|e| format!("Failed to read entry #{i} in '{path}': {e}"))?;
        let norm = entry.name().trim().trim_start_matches('/').replace('\\', "/");
        let lower = norm.to_ascii_lowercase();
        let is_root = lower == "3d/3dmodel.model";
        let is_object = lower.starts_with("3d/objects/") && lower.ends_with(".model");
        if !is_root && !is_object {
            continue;
        }
        let mut bytes = Vec::with_capacity(entry.size() as usize);
        entry
            .read_to_end(&mut bytes)
            .map_err(|e| format!("Failed to decompress entry '{norm}' in '{path}': {e}"))?;
        let text = match String::from_utf8(bytes) {
            Ok(s) => s,
            Err(e) => String::from_utf8_lossy(e.as_bytes()).into_owned(),
        };
        if is_root {
            root_model_xml = Some(text);
        } else {
            object_models.insert(norm, text);
        }
    }

    let root_xml = root_model_xml.ok_or_else(|| {
        format!("3MF archive '{path}' does not contain a 3D/3dmodel.model entry")
    })?;
    verge::conformal::load_mesh_from_3mf_xml(&root_xml, &object_models)
}

fn load_mesh_from_path(path: &str) -> Result<verge::conformal::TriangleMesh, String> {
    if is_3mf_archive(path) {
        load_mesh_from_3mf_archive(path)
    } else {
        let bytes = fs::read(path)
            .map_err(|e| format!("Failed to read mesh file '{path}': {e}"))?;
        verge::conformal::load_mesh_from_stl_bytes(&bytes)
            .map_err(|e| format!("Failed to parse STL mesh '{path}': {e}"))
    }
}

fn parse_vec3_csv(s: &str, flag: &str) -> Result<Vec3, String> {
    let parts: Vec<&str> = s.split(',').map(|p| p.trim()).collect();
    if parts.len() != 3 {
        return Err(format!(
            "Invalid value '{s}' for {flag}: expected 'x,y,z' (3 comma-separated numbers)"
        ));
    }
    let x = parts[0]
        .parse::<f64>()
        .map_err(|_| format!("Invalid X coordinate '{}' in {flag}", parts[0]))?;
    let y = parts[1]
        .parse::<f64>()
        .map_err(|_| format!("Invalid Y coordinate '{}' in {flag}", parts[1]))?;
    let z = parts[2]
        .parse::<f64>()
        .map_err(|_| format!("Invalid Z coordinate '{}' in {flag}", parts[2]))?;
    if !x.is_finite() || !y.is_finite() || !z.is_finite() {
        return Err(format!("Non-finite coordinate in {flag}: '{s}'"));
    }
    Ok([x, y, z])
}

fn parse_z_band(s: &str) -> Result<(f64, f64), String> {
    let Some((lo_s, hi_s)) = s.split_once("..") else {
        return Err(format!(
            "Invalid value '{s}' for --z-band: expected 'zmin..zmax' (e.g. 5.0..15.0)"
        ));
    };
    let lo = lo_s
        .trim()
        .parse::<f64>()
        .map_err(|_| format!("Invalid zmin '{lo_s}' in --z-band"))?;
    let hi = hi_s
        .trim()
        .parse::<f64>()
        .map_err(|_| format!("Invalid zmax '{hi_s}' in --z-band"))?;
    if !lo.is_finite() || !hi.is_finite() {
        return Err(format!("Non-finite Z bound in --z-band: '{s}'"));
    }
    Ok((lo.min(hi), lo.max(hi)))
}

fn parse_box3d(s: &str) -> Result<(Vec3, Vec3), String> {
    let Some((min_s, max_s)) = s.split_once("..") else {
        return Err(format!(
            "Invalid value '{s}' for --box: expected 'x0,y0,z0..x1,y1,z1'"
        ));
    };
    let min = parse_vec3_csv(min_s, "--box")?;
    let max = parse_vec3_csv(max_s, "--box")?;
    Ok((min, max))
}

fn parse_conformal_pattern(s: &str) -> Result<verge::conformal::ConformalPattern, String> {
    match s.trim().to_ascii_lowercase().as_str() {
        "auto" => Ok(verge::conformal::ConformalPattern::Auto),
        "aligned" => Ok(verge::conformal::ConformalPattern::Aligned),
        "contour" => Ok(verge::conformal::ConformalPattern::Contour),
        "streamline" => Ok(verge::conformal::ConformalPattern::Streamline),
        "fermat" => Ok(verge::conformal::ConformalPattern::Fermat),
        other => Err(format!(
            "Unknown --conformal-pattern '{other}'. Expected one of: auto, aligned, contour, streamline, fermat"
        )),
    }
}

fn parse_f64_flag(s: &str, flag: &str) -> Result<f64, String> {
    let v = s
        .trim()
        .parse::<f64>()
        .map_err(|_| format!("Invalid numeric value '{s}' for {flag}"))?;
    if !v.is_finite() {
        return Err(format!("Non-finite numeric value '{s}' for {flag}"));
    }
    Ok(v)
}

fn cmd_patch(args: &[String]) -> ExitCode {
    let mut input_path: Option<String> = None;
    let mut output_path: Option<String> = None;
    let mut machine_opt: Option<String> = None;
    let mut material_opt: Option<String> = None;
    let mut report_path: Option<String> = None;
    let mut opt_verify = true;
    let mut as_json = false;

    let mut at_point: Option<Vec3> = None;
    let mut radius_mm: f64 = 10.0;
    let mut radius_set = false;
    let mut z_band: Option<(f64, f64)> = None;
    let mut box3d: Option<(Vec3, Vec3)> = None;
    let mut feature_id: Option<String> = None;

    let mut spec = PatchSpec::default();

    macro_rules! next_val {
        ($i:expr, $args:expr, $flag:expr) => {{
            $i += 1;
            if $i >= $args.len() {
                eprintln!("Error: {} requires a value", $flag);
                return ExitCode::from(2);
            }
            $args[$i].as_str()
        }};
    }

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--help" | "-h" => {
                print_usage();
                return ExitCode::SUCCESS;
            }
            "--verify" => opt_verify = true,
            "--no-verify" => opt_verify = false,
            "--json" => as_json = true,
            "--at" => {
                let v = next_val!(i, args, "--at");
                match parse_vec3_csv(v, "--at") {
                    Ok(pt) => at_point = Some(pt),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--at=") => {
                match parse_vec3_csv(arg.trim_start_matches("--at="), "--at") {
                    Ok(pt) => at_point = Some(pt),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--radius" => {
                let v = next_val!(i, args, "--radius");
                match parse_f64_flag(v, "--radius") {
                    Ok(r) if r >= 0.0 => {
                        radius_mm = r;
                        radius_set = true;
                    }
                    Ok(_) => {
                        eprintln!("Error: --radius must be >= 0");
                        return ExitCode::from(2);
                    }
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--radius=") => {
                match parse_f64_flag(arg.trim_start_matches("--radius="), "--radius") {
                    Ok(r) if r >= 0.0 => {
                        radius_mm = r;
                        radius_set = true;
                    }
                    Ok(_) => {
                        eprintln!("Error: --radius must be >= 0");
                        return ExitCode::from(2);
                    }
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--z-band" => {
                let v = next_val!(i, args, "--z-band");
                match parse_z_band(v) {
                    Ok(b) => z_band = Some(b),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--z-band=") => {
                match parse_z_band(arg.trim_start_matches("--z-band=")) {
                    Ok(b) => z_band = Some(b),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--box" => {
                let v = next_val!(i, args, "--box");
                match parse_box3d(v) {
                    Ok(b) => box3d = Some(b),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--box=") => {
                match parse_box3d(arg.trim_start_matches("--box=")) {
                    Ok(b) => box3d = Some(b),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--feature" => {
                let v = next_val!(i, args, "--feature");
                feature_id = Some(v.to_string());
            }
            arg if arg.starts_with("--feature=") => {
                feature_id = Some(arg.trim_start_matches("--feature=").to_string());
            }
            "--fix" => {
                let v = next_val!(i, args, "--fix");
                match v.parse::<DefectKind>() {
                    Ok(d) => spec.fix = Some(d),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--fix=") => {
                match arg.trim_start_matches("--fix=").parse::<DefectKind>() {
                    Ok(d) => spec.fix = Some(d),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--speed-scale" => {
                let v = next_val!(i, args, "--speed-scale");
                match parse_f64_flag(v, "--speed-scale") {
                    Ok(f) if f > 0.0 => spec.speed_scale = Some(f),
                    Ok(_) => {
                        eprintln!("Error: --speed-scale must be > 0");
                        return ExitCode::from(2);
                    }
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--speed-scale=") => {
                match parse_f64_flag(arg.trim_start_matches("--speed-scale="), "--speed-scale") {
                    Ok(f) if f > 0.0 => spec.speed_scale = Some(f),
                    Ok(_) => {
                        eprintln!("Error: --speed-scale must be > 0");
                        return ExitCode::from(2);
                    }
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--fan" => {
                let v = next_val!(i, args, "--fan");
                match parse_f64_flag(v, "--fan") {
                    Ok(f) => spec.fan_speed = Some(f),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--fan=") => {
                match parse_f64_flag(arg.trim_start_matches("--fan="), "--fan") {
                    Ok(f) => spec.fan_speed = Some(f),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--fan-lead" => {
                let v = next_val!(i, args, "--fan-lead");
                match parse_f64_flag(v, "--fan-lead") {
                    Ok(f) => spec.fan_lead_time = Some(f),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--fan-lead=") => {
                match parse_f64_flag(arg.trim_start_matches("--fan-lead="), "--fan-lead") {
                    Ok(f) => spec.fan_lead_time = Some(f),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--flow-scale" => {
                let v = next_val!(i, args, "--flow-scale");
                match parse_f64_flag(v, "--flow-scale") {
                    Ok(f) if f > 0.0 => spec.flow_scale = Some(f),
                    Ok(_) => {
                        eprintln!("Error: --flow-scale must be > 0");
                        return ExitCode::from(2);
                    }
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--flow-scale=") => {
                match parse_f64_flag(arg.trim_start_matches("--flow-scale="), "--flow-scale") {
                    Ok(f) if f > 0.0 => spec.flow_scale = Some(f),
                    Ok(_) => {
                        eprintln!("Error: --flow-scale must be > 0");
                        return ExitCode::from(2);
                    }
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--wipe" => {
                let v = next_val!(i, args, "--wipe");
                match parse_f64_flag(v, "--wipe") {
                    Ok(f) => spec.wipe_distance = Some(f),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--wipe=") => {
                match parse_f64_flag(arg.trim_start_matches("--wipe="), "--wipe") {
                    Ok(f) => spec.wipe_distance = Some(f),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--scarf" => {
                let v = next_val!(i, args, "--scarf");
                match parse_f64_flag(v, "--scarf") {
                    Ok(f) => spec.scarf_seam_length = Some(f),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--scarf=") => {
                match parse_f64_flag(arg.trim_start_matches("--scarf="), "--scarf") {
                    Ok(f) => spec.scarf_seam_length = Some(f),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--z-hop" => {
                let v = next_val!(i, args, "--z-hop");
                match parse_f64_flag(v, "--z-hop") {
                    Ok(f) => spec.z_hop = Some(f),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--z-hop=") => {
                match parse_f64_flag(arg.trim_start_matches("--z-hop="), "--z-hop") {
                    Ok(f) => spec.z_hop = Some(f),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--accel" => {
                let v = next_val!(i, args, "--accel");
                match parse_f64_flag(v, "--accel") {
                    Ok(f) if f > 0.0 => spec.accel = Some(f),
                    Ok(_) => {
                        eprintln!("Error: --accel must be > 0");
                        return ExitCode::from(2);
                    }
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--accel=") => {
                match parse_f64_flag(arg.trim_start_matches("--accel="), "--accel") {
                    Ok(f) if f > 0.0 => spec.accel = Some(f),
                    Ok(_) => {
                        eprintln!("Error: --accel must be > 0");
                        return ExitCode::from(2);
                    }
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--temp-delta" => {
                let v = next_val!(i, args, "--temp-delta");
                match parse_f64_flag(v, "--temp-delta") {
                    Ok(f) => spec.nozzle_temp_delta = Some(f),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--temp-delta=") => {
                match parse_f64_flag(arg.trim_start_matches("--temp-delta="), "--temp-delta") {
                    Ok(f) => spec.nozzle_temp_delta = Some(f),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--machine" | "-m" => {
                let v = next_val!(i, args, "--machine");
                machine_opt = Some(v.to_string());
            }
            arg if arg.starts_with("--machine=") => {
                machine_opt = Some(arg.trim_start_matches("--machine=").to_string());
            }
            "--material" => {
                let v = next_val!(i, args, "--material");
                material_opt = Some(v.to_string());
            }
            arg if arg.starts_with("--material=") => {
                material_opt = Some(arg.trim_start_matches("--material=").to_string());
            }
            "--report" => {
                let v = next_val!(i, args, "--report");
                report_path = Some(v.to_string());
            }
            arg if arg.starts_with("--report=") => {
                report_path = Some(arg.trim_start_matches("--report=").to_string());
            }
            "-o" | "--output" => {
                let v = next_val!(i, args, "-o/--output");
                output_path = Some(v.to_string());
            }
            arg if arg.starts_with("--output=") => {
                output_path = Some(arg.trim_start_matches("--output=").to_string());
            }
            arg if arg.starts_with('-') => {
                eprintln!("Error: unknown option '{arg}'");
                return ExitCode::from(2);
            }
            positional => {
                if input_path.is_some() {
                    eprintln!("Error: unexpected extra argument '{positional}'");
                    return ExitCode::from(2);
                }
                input_path = Some(positional.to_string());
            }
        }
        i += 1;
    }

    let Some(in_path) = input_path else {
        eprintln!("Error: missing <file.gcode|file.gcode.3mf> argument.\n");
        print_usage();
        return ExitCode::from(2);
    };

    let selector_count = usize::from(at_point.is_some())
        + usize::from(z_band.is_some())
        + usize::from(box3d.is_some())
        + usize::from(feature_id.is_some());

    if selector_count == 0 {
        eprintln!(
            "Error: at least one selector is required (--at <x,y,z>, --z-band <zmin..zmax>, --box <x0,y0,z0..x1,y1,z1>, or --feature <id>)."
        );
        return ExitCode::from(2);
    }
    if selector_count > 1 {
        eprintln!("Error: specify only one selector (--at, --z-band, --box, or --feature).");
        return ExitCode::from(2);
    }
    if radius_set && at_point.is_none() {
        eprintln!("Error: --radius can only be used together with --at <x,y,z>.");
        return ExitCode::from(2);
    }
    if spec.is_empty() {
        eprintln!(
            "Error: at least one patch action is required (--fix <defect> or an explicit override like --speed-scale, --fan, --wipe, --scarf, --z-hop, --accel, --flow-scale, --temp-delta)."
        );
        return ExitCode::from(2);
    }

    let selector = if let Some(xyz) = at_point {
        RegionSelector::AtPoint { xyz, radius_mm }
    } else if let Some((z_min, z_max)) = z_band {
        RegionSelector::ZBand { z_min, z_max }
    } else if let Some((min, max)) = box3d {
        RegionSelector::Box3D { min, max }
    } else {
        RegionSelector::FeatureId(feature_id.unwrap())
    };

    let is_in_place = output_path.is_none();
    if is_in_place && verge::bgcode::is_bgcode(&in_path) {
        eprintln!(
            "Error: cannot overwrite binary .bgcode file '{in_path}' in-place; verge writes text .gcode or .3mf. Pass -o <out.gcode> to write patched output."
        );
        return ExitCode::from(2);
    }
    let out_path = output_path.unwrap_or_else(|| in_path.clone());

    let (is_3mf, plates) = match read_input_plates(&in_path) {
        Ok(v) => v,
        Err(msg) => {
            eprintln!("Error: {msg}");
            return ExitCode::from(1);
        }
    };

    let compile_opts = recommended_compile_options(&spec);
    let mut updated_plates: Vec<(String, String)> = Vec::with_capacity(plates.len());
    let mut plate_reports: Vec<PatchPlateReport> = Vec::with_capacity(plates.len());
    let mut all_ok = true;

    for (plate_name, gcode_text) in plates {
        let (machine, notes) = match resolve_machine(
            &gcode_text,
            machine_opt.as_deref(),
            material_opt.as_deref(),
        ) {
            Ok(v) => v,
            Err(msg) => {
                eprintln!("Error: {msg}");
                return ExitCode::from(2);
            }
        };

        for note in &notes {
            eprintln!("[verge] {note}");
        }

        let (prog, lift_stats) = lift_gcode(&gcode_text, machine);
        let time_before_s = simulate_kinematics(&prog.nodes, &prog.machine).total_time_s;

        let (patched_prog, patch_report) = patch_program(&prog, &selector, &spec);
        let compiled = compile_program(&patched_prog, &compile_opts);

        let report = if opt_verify || report_path.is_some() || as_json {
            let rep = verify_program(&patched_prog, Some(&compiled), None);
            if !rep.ok {
                all_ok = false;
            }
            Some(rep)
        } else {
            None
        };

        let time_after_s = report
            .as_ref()
            .map(|r| r.kinematics.total_time_s)
            .unwrap_or_else(|| {
                simulate_kinematics(&compiled.resolved_nodes, &patched_prog.machine).total_time_s
            });
        let time_delta_s = time_after_s - time_before_s;

        if !as_json {
            let z_str = match patch_report.z_range_affected {
                Some([lo, hi]) => format!("{lo:.2}..{hi:.2} mm"),
                None => "none".to_string(),
            };
            let actions_str = if patch_report.actions_applied.is_empty() {
                "none".to_string()
            } else {
                patch_report.actions_applied.join(", ")
            };
            let status_str = match &report {
                Some(r) if r.ok => format!("PASS ({} warnings)", r.warnings.len()),
                Some(r) => format!("FAIL ({} errors, {} warnings)", r.errors.len(), r.warnings.len()),
                None => "SKIPPED (--no-verify)".to_string(),
            };
            println!(
                "Verge Patch: {plate_name} ({})\n  Matched: {} nodes ({} extrude, {} travel) | Z range: {z_str}\n  Actions: {actions_str}\n  Time: {time_before_s:.1}s -> {time_after_s:.1}s ({time_delta_s:+.1}s) | Verify: {status_str}",
                patched_prog.machine.name,
                patch_report.matched_nodes,
                patch_report.matched_extrude_nodes,
                patch_report.matched_travel_nodes,
            );
            if let Some(ref r) = report {
                if !r.ok {
                    for err in r.errors.iter().take(5) {
                        eprintln!("  [ERROR {}] {}", err.code, err.message);
                    }
                }
            }
        }

        plate_reports.push(PatchPlateReport {
            plate: plate_name.clone(),
            machine: patched_prog.machine.name.clone(),
            inference_notes: notes,
            lift_stats,
            patch_report,
            compile_stats: compiled.stats,
            time_before_s,
            time_after_s,
            time_delta_s,
            report,
        });

        updated_plates.push((plate_name, compiled.gcode));
    }

    let json_report = PatchJsonReport {
        input: in_path.clone(),
        output: out_path.clone(),
        ok: all_ok,
        plates: plate_reports,
    };

    if let Some(ref rp) = report_path {
        match serde_json::to_string_pretty(&json_report) {
            Ok(s) => {
                if let Err(err) = fs::write(rp, s) {
                    eprintln!("Error: failed to write report '{rp}': {err}");
                    return ExitCode::from(1);
                }
                eprintln!("[verge] Wrote report: {rp}");
            }
            Err(err) => {
                eprintln!("Error: failed to serialize report: {err}");
                return ExitCode::from(1);
            }
        }
    }

    if as_json {
        match serde_json::to_string_pretty(&json_report) {
            Ok(s) => println!("{s}"),
            Err(err) => {
                eprintln!("Error: failed to serialize JSON output: {err}");
                return ExitCode::from(1);
            }
        }
    }

    if opt_verify && !all_ok {
        eprintln!("Error: verification failed; '{out_path}' was NOT modified.");
        return ExitCode::from(1);
    }

    let total_matched: usize = json_report
        .plates
        .iter()
        .map(|p| p.patch_report.matched_nodes)
        .sum();
    if total_matched == 0 && is_in_place {
        eprintln!("[verge] Warning: selector matched 0 nodes; input left unmodified");
        return ExitCode::SUCCESS;
    }

    if is_3mf {
        if let Err(msg) = write_3mf_plates(&in_path, &out_path, &updated_plates) {
            eprintln!("Error: {msg}");
            return ExitCode::from(1);
        }
    } else if let Some((_, gcode)) = updated_plates.first() {
        let tmp_path = format!("{out_path}.verge.tmp");
        if let Err(err) = fs::write(&tmp_path, gcode) {
            eprintln!("Error: failed to write temporary output '{tmp_path}': {err}");
            return ExitCode::from(1);
        }
        if let Err(err) = fs::rename(&tmp_path, &out_path) {
            let _ = fs::remove_file(&tmp_path);
            eprintln!("Error: failed to finalize output '{out_path}': {err}");
            return ExitCode::from(1);
        }
    }

    if !as_json {
        eprintln!("[verge] Patched: {out_path}");
    }
    ExitCode::SUCCESS
}

fn cmd_postprocess(args: &[String]) -> ExitCode {
    let mut input_path: Option<String> = None;
    let mut output_path: Option<String> = None;
    let mut machine_opt: Option<String> = None;
    let mut material_opt: Option<String> = None;
    let mut report_path: Option<String> = None;
    let mut spec_path: Option<String> = None;
    let mut as_json = false;
    let mut opt_verify = true;
    let mut opt_scarf = false;
    let mut opt_fan_lookahead = false;
    let mut opt_cooling = false;
    let mut opt_auto_fan = false;
    let mut opt_travel = false;
    let mut opt_bricklayers = false;
    let mut opt_apply_painted = false;
    let mut opt_texture: Option<verge::paint::TextureKind> = None;
    let mut opt_surface = verge::paint::TextureSurface::All;
    let mut opt_z_band: Option<String> = None;
    let mut opt_reverse_overhangs = false;
    let mut opt_spiral_zhop = false;
    let mut opt_conformal_top = false;
    let mut opt_conformal_pattern: Option<verge::conformal::ConformalPattern> = None;
    let mut opt_conformal_perimeters: Option<usize> = None;
    let mut opt_mesh: Option<String> = None;
    let mut opt_max_slope: Option<f64> = None;
    let mut pause_at_zs: Vec<f64> = Vec::new();
    let mut pause_message: Option<String> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--help" | "-h" => {
                print_usage();
                return ExitCode::SUCCESS;
            }
            "--verify" => opt_verify = true,
            "--no-verify" => opt_verify = false,
            "--json" => as_json = true,
            "--spec" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --spec requires a JSON file path or '-' for stdin");
                    return ExitCode::from(2);
                }
                spec_path = Some(args[i].clone());
            }
            arg if arg.starts_with("--spec=") => {
                spec_path = Some(arg.trim_start_matches("--spec=").to_string());
            }
            "--scarf" => opt_scarf = true,
            "--fan-lookahead" => opt_fan_lookahead = true,
            "--cooling" => opt_cooling = true,
            "--auto-fan" => opt_auto_fan = true,
            "--travel-opt" => opt_travel = true,
            "--bricklayers" => opt_bricklayers = true,
            "--apply-painted" => opt_apply_painted = true,
            "--texture" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --texture requires a value (oak|knurl|scales|ripple)");
                    return ExitCode::from(2);
                }
                match verge::paint::TextureKind::from_name(&args[i]) {
                    Some(k) => opt_texture = Some(k),
                    None => {
                        eprintln!(
                            "Error: unknown --texture '{}' (expected oak|knurl|scales|ripple)",
                            args[i]
                        );
                        return ExitCode::from(2);
                    }
                }
            }
            "--surface" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --surface requires a value (all|walls|top)");
                    return ExitCode::from(2);
                }
                match verge::paint::TextureSurface::from_name(&args[i]) {
                    Some(s) => opt_surface = s,
                    None => {
                        eprintln!(
                            "Error: unknown --surface '{}' (expected all|walls|top)",
                            args[i]
                        );
                        return ExitCode::from(2);
                    }
                }
            }
            "--z-band" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --z-band requires <min..max> (e.g. 10..40 or 25%..75%)");
                    return ExitCode::from(2);
                }
                opt_z_band = Some(args[i].clone());
            }
            "--reverse-overhangs" => opt_reverse_overhangs = true,
            "--spiral-zhop" => opt_spiral_zhop = true,
            "--conformal-top" => opt_conformal_top = true,
            "--conformal-pattern" => {
                i += 1;
                if i >= args.len() {
                    eprintln!(
                        "Error: --conformal-pattern requires a value (auto|aligned|contour|streamline|fermat)"
                    );
                    return ExitCode::from(2);
                }
                match parse_conformal_pattern(&args[i]) {
                    Ok(pat) => opt_conformal_pattern = Some(pat),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--conformal-pattern=") => {
                match parse_conformal_pattern(arg.trim_start_matches("--conformal-pattern=")) {
                    Ok(pat) => opt_conformal_pattern = Some(pat),
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--mesh" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --mesh requires a .3mf, .gcode.3mf, or .stl file path");
                    return ExitCode::from(2);
                }
                opt_mesh = Some(args[i].clone());
            }
            arg if arg.starts_with("--mesh=") => {
                opt_mesh = Some(arg.trim_start_matches("--mesh=").to_string());
            }
            "--max-slope" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --max-slope requires a numeric angle in degrees (0..90)");
                    return ExitCode::from(2);
                }
                match parse_f64_flag(&args[i], "--max-slope") {
                    Ok(deg) if deg > 0.0 && deg < 90.0 => opt_max_slope = Some(deg),
                    Ok(_) => {
                        eprintln!("Error: --max-slope must be between 0 and 90 degrees");
                        return ExitCode::from(2);
                    }
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--max-slope=") => {
                match parse_f64_flag(arg.trim_start_matches("--max-slope="), "--max-slope") {
                    Ok(deg) if deg > 0.0 && deg < 90.0 => opt_max_slope = Some(deg),
                    Ok(_) => {
                        eprintln!("Error: --max-slope must be between 0 and 90 degrees");
                        return ExitCode::from(2);
                    }
                    Err(e) => {
                        eprintln!("Error: {e}");
                        return ExitCode::from(2);
                    }
                }
            }
            "--pause-at-z" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --pause-at-z requires a numeric height in mm");
                    return ExitCode::from(2);
                }
                match args[i].parse::<f64>() {
                    Ok(z) if z.is_finite() && z > 0.0 => pause_at_zs.push(z),
                    _ => {
                        eprintln!(
                            "Error: invalid --pause-at-z value '{}' (expected positive number in mm)",
                            args[i]
                        );
                        return ExitCode::from(2);
                    }
                }
            }
            arg if arg.starts_with("--pause-at-z=") => {
                let raw = arg.trim_start_matches("--pause-at-z=");
                match raw.parse::<f64>() {
                    Ok(z) if z.is_finite() && z > 0.0 => pause_at_zs.push(z),
                    _ => {
                        eprintln!(
                            "Error: invalid --pause-at-z value '{raw}' (expected positive number in mm)"
                        );
                        return ExitCode::from(2);
                    }
                }
            }
            "--pause-message" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --pause-message requires a text value");
                    return ExitCode::from(2);
                }
                pause_message = Some(args[i].clone());
            }
            arg if arg.starts_with("--pause-message=") => {
                pause_message = Some(arg.trim_start_matches("--pause-message=").to_string());
            }
            "--machine" | "-m" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --machine requires a value");
                    return ExitCode::from(2);
                }
                machine_opt = Some(args[i].clone());
            }
            arg if arg.starts_with("--machine=") => {
                machine_opt = Some(arg.trim_start_matches("--machine=").to_string());
            }
            "--material" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --material requires a value (pla|petg|abs|tpu)");
                    return ExitCode::from(2);
                }
                material_opt = Some(args[i].clone());
            }
            arg if arg.starts_with("--material=") => {
                material_opt = Some(arg.trim_start_matches("--material=").to_string());
            }
            "--report" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --report requires a file path");
                    return ExitCode::from(2);
                }
                report_path = Some(args[i].clone());
            }
            arg if arg.starts_with("--report=") => {
                report_path = Some(arg.trim_start_matches("--report=").to_string());
            }
            "-o" | "--output" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: -o/--output requires a file path");
                    return ExitCode::from(2);
                }
                output_path = Some(args[i].clone());
            }
            arg if arg.starts_with("--output=") => {
                output_path = Some(arg.trim_start_matches("--output=").to_string());
            }
            arg if arg.starts_with('-') => {
                eprintln!("Error: unknown option '{arg}'");
                return ExitCode::from(2);
            }
            positional => {
                if input_path.is_some() {
                    eprintln!("Error: unexpected extra argument '{positional}'");
                    return ExitCode::from(2);
                }
                input_path = Some(positional.to_string());
            }
        }
        i += 1;
    }

    let Some(in_path) = input_path else {
        eprintln!("Error: missing <file.gcode|file.gcode.3mf> argument.\n");
        print_usage();
        return ExitCode::from(2);
    };

    let opt_spec: Option<verge::paint::PostProcessSpec> = if let Some(ref sp_path) = spec_path {
        let raw_json = if sp_path == "-" {
            let mut buf = String::new();
            if let Err(err) = std::io::stdin().read_to_string(&mut buf) {
                eprintln!("Error: failed to read --spec from stdin: {err}");
                return ExitCode::from(1);
            }
            buf
        } else {
            match fs::read_to_string(sp_path) {
                Ok(s) => s,
                Err(err) => {
                    eprintln!("Error: failed to read --spec '{sp_path}': {err}");
                    return ExitCode::from(1);
                }
            }
        };
        match serde_json::from_str::<verge::paint::PostProcessSpec>(&raw_json) {
            Ok(parsed) => Some(parsed),
            Err(err) => {
                eprintln!("Error: invalid postprocess spec JSON: {err}");
                return ExitCode::from(2);
            }
        }
    } else {
        None
    };

    if let Some(ref sp) = opt_spec {
        opt_bricklayers |= sp.mods.bricklayers;
        opt_reverse_overhangs |= sp.mods.reverse_overhangs;
        opt_spiral_zhop |= sp.mods.spiral_z_hop;
        opt_auto_fan |= sp.mods.auto_fan;
        opt_scarf |= sp.mods.scarf;
        opt_cooling |= sp.mods.cooling;
        opt_fan_lookahead |= sp.mods.fan_lookahead;
        opt_travel |= sp.mods.travel_opt;
        opt_apply_painted |= sp.mods.apply_painted;
        opt_conformal_top |= sp.mods.conformal_top;
        if opt_conformal_pattern.is_none() {
            opt_conformal_pattern = sp.mods.conformal_pattern;
        }
        if opt_conformal_perimeters.is_none() {
            opt_conformal_perimeters = sp.mods.conformal_perimeters;
        }
        if opt_max_slope.is_none() {
            if let Some(deg) = sp.mods.conformal_max_slope_deg {
                if !deg.is_finite() || deg <= 0.0 || deg >= 90.0 {
                    eprintln!("Error: spec.mods.conformal_max_slope_deg must be a finite angle in (0, 90)");
                    return ExitCode::from(2);
                }
                opt_max_slope = Some(deg);
            }
        }
    }

    let has_transforms = opt_scarf
        || opt_fan_lookahead
        || opt_cooling
        || opt_auto_fan
        || opt_travel
        || opt_bricklayers
        || opt_apply_painted
        || opt_texture.is_some()
        || opt_spec.is_some()
        || opt_reverse_overhangs
        || opt_spiral_zhop
        || opt_conformal_top
        || !pause_at_zs.is_empty();
    let should_write = has_transforms || output_path.is_some();
    if output_path.is_none() && has_transforms && verge::bgcode::is_bgcode(&in_path) {
        eprintln!(
            "Error: cannot overwrite binary .bgcode file '{in_path}' in-place; verge writes text .gcode or .3mf. Pass -o <out.gcode> to write post-processed output."
        );
        return ExitCode::from(2);
    }
    let out_path = output_path.unwrap_or_else(|| in_path.clone());

    pause_at_zs.sort_by(|a, b| a.total_cmp(b));
    pause_at_zs.dedup_by(|a, b| (*a - *b).abs() < 1e-6);

    let (is_3mf, plates) = match read_input_plates(&in_path) {
        Ok(v) => v,
        Err(msg) => {
            eprintln!("Error: {msg}");
            return ExitCode::from(1);
        }
    };

    let conformal_mesh: Option<verge::conformal::TriangleMesh> = if opt_conformal_top {
        let mesh_res = if let Some(ref mesh_path) = opt_mesh {
            load_mesh_from_path(mesh_path)
        } else if is_3mf {
            load_mesh_from_3mf_archive(&in_path)
        } else {
            eprintln!(
                "Error: --conformal-top requires a 3D mesh; pass --mesh <file.3mf|file.stl> when post-processing plain G-code."
            );
            return ExitCode::from(2);
        };
        match mesh_res {
            Ok(m) => Some(m),
            Err(msg) => {
                eprintln!("Error: {msg}");
                return ExitCode::from(1);
            }
        }
    } else {
        None
    };

    let conformal_opts = verge::conformal::ConformalOptions {
        max_slope_deg: opt_max_slope.unwrap_or(35.0),
        pattern: opt_conformal_pattern.unwrap_or_default(),
        conformal_perimeters: opt_conformal_perimeters
            .unwrap_or_else(|| verge::conformal::ConformalOptions::default().conformal_perimeters),
        ..verge::conformal::ConformalOptions::default()
    };

    let compile_opts = CompileOptions {
        enable_island_ordering: opt_travel,
        enable_cooling_pass: opt_cooling,
        enable_fan_lookahead: opt_fan_lookahead,
        enable_parametric_fan: opt_auto_fan,
        enable_combing: opt_travel,
        enable_wipe: false,
        enable_scarf_seam: opt_scarf,
        enable_safc: false,
        enable_bricklayers: opt_bricklayers,
        bricklayers_flow_boost: 1.05,
        enable_reverse_overhangs: opt_reverse_overhangs,
        spiral_z_hop: opt_spiral_zhop,
        ..CompileOptions::default()
    };

    let mut updated_plates: Vec<(String, String)> = Vec::with_capacity(plates.len());
    let mut plate_reports: Vec<PostprocessPlateReport> = Vec::with_capacity(plates.len());
    let mut all_ok = true;
    let mut spec_failed = false;

    for (plate_name, gcode_text) in plates {
        let (machine, notes) = match resolve_machine(
            &gcode_text,
            machine_opt.as_deref(),
            material_opt.as_deref(),
        ) {
            Ok(v) => v,
            Err(msg) => {
                eprintln!("Error: {msg}");
                return ExitCode::from(2);
            }
        };

        for note in &notes {
            eprintln!("[verge] {note}");
        }

        let (mut prog, lift_stats) = if opt_apply_painted {
            match verge::paint::lift_and_apply_painted(&gcode_text, Some(machine), None) {
                Ok((p, paint_rep)) => {
                    if paint_rep.painted_paths > 0 || paint_rep.stripped_toolchanges > 0 {
                        eprintln!(
                            "[verge] painted: {} path(s), {} virtual toolchange(s) stripped (textures={:?}, fixes={:?})",
                            paint_rep.painted_paths,
                            paint_rep.stripped_toolchanges,
                            paint_rep.applied_textures,
                            paint_rep.applied_fixes
                        );
                    }
                    let extrude_count = p
                        .nodes
                        .iter()
                        .filter(|n| matches!(n, IRNode::Extrude(_)))
                        .count();
                    let stats = LiftStats {
                        extrude_paths: extrude_count,
                        ..LiftStats::default()
                    };
                    (p, stats)
                }
                Err(msg) => {
                    eprintln!("Error applying painted directives in '{plate_name}': {msg}");
                    return ExitCode::from(1);
                }
            }
        } else {
            lift_gcode(&gcode_text, machine)
        };

        if lift_stats.extrude_paths == 0 {
            eprintln!(
                "Error: no extrusion paths found in '{plate_name}'; refusing to overwrite with empty boilerplate."
            );
            return ExitCode::from(1);
        }

        if let Some(tex_kind) = opt_texture {
            let geom = verge::paint::summarize_plate_geometry(&prog, &gcode_text);
            let z_band = match opt_z_band.as_deref() {
                Some(spec) => match verge::paint::parse_z_band_spec(
                    spec,
                    geom.z_range[0],
                    geom.z_range[1],
                ) {
                    Ok(band) => Some(band),
                    Err(msg) => {
                        eprintln!("Error: {msg}");
                        return ExitCode::from(2);
                    }
                },
                None => None,
            };
            let n_mod =
                verge::paint::apply_texture_to_program(&mut prog, tex_kind, opt_surface, z_band);
            eprintln!(
                "[verge] texture '{}': modified {} path(s) (surface={:?}, z_band={:?})",
                tex_kind.as_str(),
                n_mod,
                opt_surface,
                z_band
            );
        }

        let spec_report = if let Some(ref sp) = opt_spec {
            match verge::paint::apply_spec_to_program(&mut prog, sp) {
                Ok(sr) => {
                    if !sr.ok {
                        all_ok = false;
                        spec_failed = true;
                    }
                    Some(sr)
                }
                Err(msg) => {
                    eprintln!("Error: {msg}");
                    return ExitCode::from(1);
                }
            }
        } else {
            None
        };

        if opt_scarf {
            for node in &mut prog.nodes {
                if let IRNode::Extrude(p) = node {
                    if p.closed
                        && p.role == Role::OuterWall
                        && p.recipe.scarf_seam_length <= 0.0
                    {
                        p.recipe.scarf_seam_length = 10.0;
                    }
                }
            }
        }

        let conformal = if let Some(ref mesh) = conformal_mesh {
            match verge::conformal::apply_conformal_top_skin(&mut prog, mesh, &conformal_opts) {
                Ok(rep) => {
                    if !as_json {
                        eprintln!(
                            "[verge] {plate_name}: conformal top skin — pattern={}, perimeters={}, {} path(s) added, {} terrace(s) replaced, relief {:.2} mm, angle {:.1}° (anisotropy {:.2})",
                            rep.pattern_selected,
                            rep.conformal_perimeters_added,
                            rep.conformal_paths_added,
                            rep.terrace_paths_replaced,
                            rep.relief_depth_mm,
                            rep.dominant_angle_deg,
                            rep.anisotropy,
                        );
                    }
                    Some(rep)
                }
                Err(msg) => {
                    eprintln!("Error applying conformal top skin to '{plate_name}': {msg}");
                    return ExitCode::from(1);
                }
            }
        } else {
            None
        };

        for &z_mm in &pause_at_zs {
            match insert_pause_at_z(&prog, z_mm, pause_message.clone()) {
                Ok((updated, _idx)) => prog = updated,
                Err(msg) => {
                    eprintln!("Error: {msg}");
                    return ExitCode::from(1);
                }
            }
        }

        let compiled = compile_program(&prog, &compile_opts);

        let verification = if opt_verify || report_path.is_some() || as_json {
            let rep = verify_program(&prog, Some(&compiled), None);
            if opt_verify && !rep.ok {
                all_ok = false;
            }
            Some(rep)
        } else {
            None
        };

        if !as_json {
            if let Some(ref rep) = verification {
                eprintln!("[verge] {plate_name}: {}", rep.summary());
            } else {
                eprintln!(
                    "[verge] {plate_name}: compiled {} lines ({} scarf seams, {} fan preramps)",
                    compiled.lines.len(),
                    compiled.stats.scarf_seams,
                    compiled.stats.fan_preramps
                );
            }
        }

        plate_reports.push(PostprocessPlateReport {
            plate: plate_name.clone(),
            machine: prog.machine.name.clone(),
            inference_notes: notes,
            lift_stats,
            spec_report,
            conformal,
            compile_stats: compiled.stats,
            verification,
        });

        updated_plates.push((plate_name, compiled.gcode));
    }

    let json_report = PostprocessJsonReport {
        input: in_path.clone(),
        output: out_path.clone(),
        ok: all_ok,
        plates: plate_reports,
    };

    if let Some(ref rp) = report_path {
        match serde_json::to_string_pretty(&json_report) {
            Ok(s) => {
                if let Err(err) = fs::write(rp, s) {
                    eprintln!("Error: failed to write report '{rp}': {err}");
                    return ExitCode::from(1);
                }
                eprintln!("[verge] Wrote report: {rp}");
            }
            Err(err) => {
                eprintln!("Error: failed to serialize report: {err}");
                return ExitCode::from(1);
            }
        }
    }

    if as_json {
        match serde_json::to_string_pretty(&json_report) {
            Ok(s) => println!("{s}"),
            Err(err) => {
                eprintln!("Error: failed to serialize JSON report: {err}");
                return ExitCode::from(1);
            }
        }
    }

    if spec_failed || (opt_verify && !all_ok) {
        if spec_failed {
            eprintln!("Error: spec operation matched 0 paths (empty_error); '{out_path}' was NOT modified.");
        } else {
            eprintln!("Error: verification failed; '{out_path}' was NOT modified.");
        }
        return ExitCode::from(1);
    }

    if !should_write {
        let status = if all_ok { "PASS" } else { "FAIL" };
        eprintln!(
            "[verge] Verification {status} for '{in_path}' (no transform flags or -o set; file not modified)."
        );
        return if all_ok {
            ExitCode::SUCCESS
        } else {
            ExitCode::from(1)
        };
    }

    if is_3mf {
        if let Err(msg) = write_3mf_plates(&in_path, &out_path, &updated_plates) {
            eprintln!("Error: {msg}");
            return ExitCode::from(1);
        }
    } else if let Some((_, gcode)) = updated_plates.first() {
        let tmp_path = format!("{out_path}.verge.tmp");
        if let Err(err) = fs::write(&tmp_path, gcode) {
            eprintln!("Error: failed to write temporary output '{tmp_path}': {err}");
            return ExitCode::from(1);
        }
        if let Err(err) = fs::rename(&tmp_path, &out_path) {
            let _ = fs::remove_file(&tmp_path);
            eprintln!("Error: failed to finalize output '{out_path}': {err}");
            return ExitCode::from(1);
        }
    }

    eprintln!("[verge] Post-processed: {out_path}");
    ExitCode::SUCCESS
}

fn cmd_check(args: &[String]) -> ExitCode {
    let mut file_path: Option<String> = None;
    let mut machine_opt: Option<String> = None;
    let mut material_opt: Option<String> = None;
    let mut as_json = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--help" | "-h" => {
                print_usage();
                return ExitCode::SUCCESS;
            }
            "--json" => {
                as_json = true;
            }
            "--machine" | "-m" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --machine requires a value (a1-mini|p1s|voron|prusa-mk4|cc2-cosmos|<path.json>)");
                    return ExitCode::from(2);
                }
                machine_opt = Some(args[i].clone());
            }
            arg if arg.starts_with("--machine=") => {
                machine_opt = Some(arg.trim_start_matches("--machine=").to_string());
            }
            "--material" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --material requires a value (pla|petg|abs|tpu)");
                    return ExitCode::from(2);
                }
                material_opt = Some(args[i].clone());
            }
            arg if arg.starts_with("--material=") => {
                material_opt = Some(arg.trim_start_matches("--material=").to_string());
            }
            arg if arg.starts_with('-') => {
                eprintln!("Error: unknown option '{arg}'");
                return ExitCode::from(2);
            }
            positional => {
                if file_path.is_some() {
                    eprintln!("Error: unexpected extra argument '{positional}'");
                    return ExitCode::from(2);
                }
                file_path = Some(positional.to_string());
            }
        }
        i += 1;
    }

    let Some(path) = file_path else {
        eprintln!("Error: missing <file.gcode|file.gcode.3mf> argument.\n");
        print_usage();
        return ExitCode::from(2);
    };

    let (is_3mf, plates) = match read_input_plates(&path) {
        Ok(v) => v,
        Err(msg) => {
            eprintln!("Error: {msg}");
            return ExitCode::from(1);
        }
    };

    let mut json_outputs: Vec<CheckJsonOutput> = Vec::with_capacity(plates.len());
    let mut all_ok = true;

    for (plate_name, text) in plates {
        let (machine, notes) = match resolve_machine(
            &text,
            machine_opt.as_deref(),
            material_opt.as_deref(),
        ) {
            Ok(v) => v,
            Err(msg) => {
                eprintln!("Error: {msg}");
                return ExitCode::from(2);
            }
        };

        for note in &notes {
            eprintln!("[verge] {note}");
        }

        let (prog, stats) = lift_gcode(&text, machine);
        let mut report = verify_program(&prog, None, None);
        let (raw_errors, raw_warnings) = audit_raw_gcode(&text, &prog.machine);
        report.errors.extend(raw_errors);
        report.warnings.extend(raw_warnings);
        report.ok = report.errors.is_empty();
        if !report.ok {
            all_ok = false;
        }

        let label = if is_3mf {
            format!("{path}::{plate_name}")
        } else {
            path.clone()
        };

        if as_json {
            let geometry = verge::paint::summarize_plate_geometry(&prog, &text);
            json_outputs.push(CheckJsonOutput {
                file: label,
                machine: prog.machine.name.clone(),
                geometry,
                lift_stats: stats,
                report,
            });
        } else {
            println!("Verge Check: {label}");
            println!("Machine: {}", prog.machine.name);
            println!(
                "Parsed: {} G-code lines | {} extrusion paths | {} travels | {} pauses | {} tool changes",
                stats.lines_parsed,
                stats.extrude_paths,
                stats.travel_moves,
                stats.pause_events,
                stats.tool_changes,
            );
            println!("{}", report.summary());
        }
    }

    if as_json {
        let json_res = if json_outputs.len() == 1 {
            serde_json::to_string_pretty(&json_outputs[0])
        } else {
            serde_json::to_string_pretty(&json_outputs)
        };
        match json_res {
            Ok(json) => println!("{json}"),
            Err(err) => {
                eprintln!("Error: failed to serialize JSON report: {err}");
                return ExitCode::from(1);
            }
        }
    }

    if all_ok {
        ExitCode::SUCCESS
    } else {
        ExitCode::from(1)
    }
}

fn cmd_machine(args: &[String]) -> ExitCode {
    if args.is_empty() {
        eprintln!(
            "Error: missing machine subcommand. Expected 'list' or 'dump <a1-mini|p1s|voron|prusa-mk4|cc2-cosmos> [--material <mat>]'.\n"
        );
        print_usage();
        return ExitCode::from(2);
    }

    match args[0].as_str() {
        "--help" | "-h" | "help" => {
            print_usage();
            ExitCode::SUCCESS
        }
        "list" => {
            let presets: [(&str, MachineProfile); 5] = [
                ("a1-mini", MachineProfile::bambu_a1_mini()),
                ("p1s", MachineProfile::bambu_p1s()),
                ("voron", MachineProfile::voron_24_klipper()),
                ("prusa-mk4", MachineProfile::prusa_mk4()),
                ("cc2-cosmos", MachineProfile::elegoo_cc2_cosmos()),
            ];
            println!(
                "{:<12} {:<44} {:<16} {}",
                "PRESET", "PRINTER", "BED (mm)", "FIRMWARE"
            );
            for (slug, m) in &presets {
                let bed = format!(
                    "{:.0}x{:.0}x{:.0}",
                    m.bed_size[0], m.bed_size[1], m.printable_height
                );
                println!("{:<12} {:<44} {:<16} {:?}", slug, m.name, bed, m.firmware);
            }
            ExitCode::SUCCESS
        }
        "dump" => {
            let rest = &args[1..];
            let mut preset: Option<String> = None;
            let mut material_opt: Option<String> = None;

            let mut i = 0;
            while i < rest.len() {
                match rest[i].as_str() {
                    "--help" | "-h" => {
                        print_usage();
                        return ExitCode::SUCCESS;
                    }
                    "--material" => {
                        i += 1;
                        if i >= rest.len() {
                            eprintln!("Error: --material requires a value (pla|petg|abs|tpu)");
                            return ExitCode::from(2);
                        }
                        material_opt = Some(rest[i].clone());
                    }
                    arg if arg.starts_with("--material=") => {
                        material_opt = Some(arg.trim_start_matches("--material=").to_string());
                    }
                    arg if arg.starts_with('-') => {
                        eprintln!("Error: unknown option '{arg}'");
                        return ExitCode::from(2);
                    }
                    positional => {
                        if preset.is_some() {
                            eprintln!("Error: unexpected extra argument '{positional}'");
                            return ExitCode::from(2);
                        }
                        preset = Some(positional.to_string());
                    }
                }
                i += 1;
            }

            let Some(preset_name) = preset else {
                eprintln!("Error: missing machine preset (a1-mini|p1s|voron|prusa-mk4|cc2-cosmos).\n");
                print_usage();
                return ExitCode::from(2);
            };

            let mut machine = match parse_machine(&preset_name) {
                Ok(m) => m,
                Err(msg) => {
                    eprintln!("Error: {msg}");
                    return ExitCode::from(2);
                }
            };

            if let Some(ref mat_name) = material_opt {
                match parse_material(mat_name) {
                    Ok(mat) => machine = machine.with_material(mat),
                    Err(msg) => {
                        eprintln!("Error: {msg}");
                        return ExitCode::from(2);
                    }
                }
            }

            match machine.to_json_pretty() {
                Ok(json) => {
                    println!("{json}");
                    ExitCode::SUCCESS
                }
                Err(err) => {
                    eprintln!("Error: failed to serialize machine profile: {err}");
                    ExitCode::from(1)
                }
            }
        }
        other => {
            eprintln!("Error: unknown machine subcommand '{other}'. Expected 'list' or 'dump'.\n");
            print_usage();
            ExitCode::from(2)
        }
    }
}

fn cmd_compile(args: &[String]) -> ExitCode {
    let mut program_path: Option<String> = None;
    let mut output_path: Option<String> = None;
    let mut no_verify = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--help" | "-h" => {
                print_usage();
                return ExitCode::SUCCESS;
            }
            "--no-verify" => {
                no_verify = true;
            }
            "-o" | "--output" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: -o/--output requires a file path");
                    return ExitCode::from(2);
                }
                output_path = Some(args[i].clone());
            }
            arg if arg.starts_with("--output=") => {
                output_path = Some(arg.trim_start_matches("--output=").to_string());
            }
            arg if arg.starts_with('-') => {
                eprintln!("Error: unknown option '{arg}'");
                return ExitCode::from(2);
            }
            positional => {
                if program_path.is_some() {
                    eprintln!("Error: unexpected extra argument '{positional}'");
                    return ExitCode::from(2);
                }
                program_path = Some(positional.to_string());
            }
        }
        i += 1;
    }

    let Some(path) = program_path else {
        eprintln!("Error: missing <program.json> argument.\n");
        print_usage();
        return ExitCode::from(2);
    };

    let json_text = match fs::read_to_string(&path) {
        Ok(s) => s,
        Err(err) => {
            eprintln!("Error: failed to read '{path}': {err}");
            return ExitCode::from(1);
        }
    };

    let prog: Program = match serde_json::from_str(&json_text) {
        Ok(p) => p,
        Err(err) => {
            eprintln!("Error: failed to parse program JSON '{path}': {err}");
            return ExitCode::from(1);
        }
    };

    let compiled = compile_program(&prog, &CompileOptions::default());

    if !no_verify {
        let report = verify_program(&prog, Some(&compiled), None);
        if !report.ok {
            eprintln!("{}", report.summary());
            return ExitCode::from(1);
        }
    }

    if let Some(ref out_path) = output_path {
        if let Err(err) = fs::write(out_path, &compiled.gcode) {
            eprintln!("Error: failed to write '{out_path}': {err}");
            return ExitCode::from(1);
        }
    } else {
        println!("{}", compiled.gcode);
    }

    eprintln!(
        "Compiled: {} lines | {:.2} mm extrusion | {} extrude moves | {} travels | {} retractions | {} wipes",
        compiled.lines.len(),
        compiled.stats.total_extrusion_mm,
        compiled.stats.extrude_moves,
        compiled.stats.travel_moves,
        compiled.stats.retractions,
        compiled.stats.wipes
    );

    ExitCode::SUCCESS
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() {
        print_usage();
        return ExitCode::SUCCESS;
    }

    match args[0].as_str() {
        "patch" => cmd_patch(&args[1..]),
        "postprocess" => cmd_postprocess(&args[1..]),
        "compile" => cmd_compile(&args[1..]),
        "check" => cmd_check(&args[1..]),
        "machine" => cmd_machine(&args[1..]),
        "--version" | "-V" => {
            println!("verge {}", env!("CARGO_PKG_VERSION"));
            ExitCode::SUCCESS
        }
        "--help" | "-h" | "help" => {
            print_usage();
            ExitCode::SUCCESS
        }
        other => {
            eprintln!("Error: unknown subcommand '{other}'\n");
            print_usage();
            ExitCode::from(2)
        }
    }
}
