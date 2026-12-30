//! `pathcraft` CLI binary: post-processor, G-code verifier, IR compiler, 3D previewer, and benchmark CLI.

use serde::Serialize;
use std::collections::HashMap;
use std::env;
use std::fs;
use std::io::{Read, Write};
use std::path::Path;
use std::process::{Command, ExitCode, Stdio};
use std::time::Instant;

use pathcraft::compiler::{CompileOptions, CompileStats, compile_program};
use pathcraft::demos::{
    apply_self_healing_patch, demo_1_nonplanar_bracket, demo_2_zero_travel_auxetic,
    demo_3_support_free_overhang, demo_4_multiprocess_enclosure, demo_5_self_healing_loop,
};
use pathcraft::env::ToolpathEnv;
use pathcraft::ir::{IRNode, Program, Role};
use pathcraft::lifter::{LiftStats, infer_machine_from_gcode, lift_gcode};
use pathcraft::machine::{MachineProfile, MaterialProfile};
use pathcraft::preview::render_preview_html;
use pathcraft::verifier::{VerificationReport, audit_raw_gcode, verify_program};

#[derive(Serialize)]
struct CheckJsonOutput {
    file: String,
    machine: String,
    lift_stats: LiftStats,
    report: VerificationReport,
}

#[derive(Serialize)]
struct PostprocessPlateReport {
    plate: String,
    machine: String,
    inference_notes: Vec<String>,
    lift_stats: LiftStats,
    compile_stats: CompileStats,
    report: Option<VerificationReport>,
}

#[derive(Serialize)]
struct PostprocessJsonReport {
    input: String,
    output: String,
    ok: bool,
    plates: Vec<PostprocessPlateReport>,
}

fn print_usage() {
    println!(
        "\
pathcraft - Semantic Toolpath IR compiler, post-processor, verifier, 3D previewer, and benchmark CLI

USAGE:
    pathcraft postprocess [OPTIONS] <file.gcode|file.gcode.3mf>
    pathcraft check <file.gcode|file.gcode.3mf> [--machine <preset|path.json>] [--material <mat>] [--json]
    pathcraft preview <file.gcode|file.gcode.3mf|program.json> [-o <preview.html>] [--machine <preset|path.json>]
    pathcraft compile <program.json> [-o <out.gcode>] [--no-verify]
    pathcraft machine dump <a1-mini|p1s|voron|prusa-mk4> [--material <pla|petg|abs|tpu>]
    pathcraft benchmark
    pathcraft --help | -h

SUBCOMMANDS:
    postprocess   Drop-in OrcaSlicer / PrusaSlicer post-processing binary.
                  Modifies <file> in-place by default (or writes to -o <out>).
                  Supports .gcode and .gcode.3mf transparently.
    check         Lift raw G-code (.gcode or .gcode.3mf) into PathCraft IR and run physical verification.
                  Auto-infers machine profile when --machine is omitted. Exits 0 on pass, 1 on fail.
    preview       Generate a zero-dependency self-contained 3D HTML5 viewer for G-code or IR JSON.
    compile       Compile a PathCraft IR JSON program to G-code, verifying by default.
    machine dump  Print a preset machine profile as pretty JSON to stdout.
    benchmark     Run all 5 flagship demos through ToolpathEnv and print a summary table.

OPTIONS (postprocess):
    --verify                Verify compiled output; exit 1 without modifying file on hard errors
    --scarf                 Enable volume-conserving scarf seams on closed outer walls
    --fan-lookahead         Enable backward time-integrated fan spin-up look-ahead
    --cooling               Enable dynamic layer-time cooling throttle & fan boost
    --travel-opt            Enable island reordering and keep-out combing
    --machine <profile>     Override auto-inferred machine (a1-mini|p1s|voron|prusa-mk4|<path.json>)
    --material <mat>        Override material thermal profile (pla|petg|abs|tpu)
    --report <path.json>    Write JSON verification & compilation report to <path.json>
    --preview <path.html>   Write self-contained 3D HTML5 preview to <path.html>
    -o, --output <file>     Write output to <file> instead of modifying input in-place

OPTIONS (check):
    --machine <profile>     Target machine profile (auto-inferred from G-code if omitted)
    --material <mat>        Override material profile (pla|petg|abs|tpu)
    --json                  Emit machine-readable JSON instead of human summary

OPTIONS (preview):
    -o, --output <file>     Output HTML file path (default: preview.html)
    --machine <profile>     Target machine profile for G-code input (auto-inferred if omitted)
    --material <mat>        Override material profile (pla|petg|abs|tpu)
    --no-verify             Skip running verification checks for the preview sidebar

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
        other => Err(format!(
            "Unknown machine profile '{other}'. Expected one of: a1-mini, p1s, voron, prusa-mk4, or a path to a .json profile"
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

const PY_READ_3MF: &str = r#"
import sys, zipfile, json
path = sys.argv[1]
with zipfile.ZipFile(path, 'r') as zf:
    names = sorted(n for n in zf.namelist() if n.startswith('Metadata/plate_') and n.endswith('.gcode'))
    if not names:
        names = sorted(n for n in zf.namelist() if n.lower().endswith('.gcode'))
    out = [[n, zf.read(n).decode('utf-8', errors='replace')] for n in names]
sys.stdout.write(json.dumps(out))
"#;

const PY_WRITE_3MF: &str = r#"
import sys, os, json, zipfile, hashlib
payload = json.load(sys.stdin)
src = payload['src']
dst = payload['dst']
updates = {name: text.encode('utf-8') for name, text in payload['plates']}
md5_updates = {name + '.md5': hashlib.md5(data).hexdigest().upper().encode('ascii') for name, data in updates.items()}
tmp = dst + '.pathcraft.tmp'
try:
    with zipfile.ZipFile(src, 'r') as zin, zipfile.ZipFile(tmp, 'w', compression=zipfile.ZIP_DEFLATED) as zout:
        seen = set()
        for item in zin.infolist():
            if item.filename in updates:
                zout.writestr(item, updates[item.filename])
                seen.add(item.filename)
            elif item.filename in md5_updates:
                zout.writestr(item, md5_updates[item.filename])
            else:
                zout.writestr(item, zin.read(item.filename))
        for name, data in updates.items():
            if name not in seen:
                zout.writestr(name, data)
    os.replace(tmp, dst)
except Exception:
    if os.path.exists(tmp):
        os.unlink(tmp)
    raise
"#;

fn read_3mf_plates(path: &str) -> Result<Vec<(String, String)>, String> {
    let output = Command::new("python3")
        .arg("-c")
        .arg(PY_READ_3MF)
        .arg(path)
        .output()
        .map_err(|e| {
            if e.kind() == std::io::ErrorKind::NotFound {
                "Reading .gcode.3mf archives requires 'python3' (stdlib zipfile) on PATH."
                    .to_string()
            } else {
                format!("Failed to invoke python3 to read '{path}': {e}")
            }
        })?;

    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        return Err(format!(
            "Failed to read .gcode.3mf archive '{path}': {}",
            stderr.trim()
        ));
    }

    let plates: Vec<(String, String)> = serde_json::from_slice(&output.stdout)
        .map_err(|e| format!("Failed to decode .gcode.3mf plate list from '{path}': {e}"))?;

    if plates.is_empty() {
        return Err(format!(
            "No G-code plate entries (Metadata/plate_*.gcode) found in '{path}'"
        ));
    }
    Ok(plates)
}

fn write_3mf_plates(src: &str, dst: &str, plates: &[(String, String)]) -> Result<(), String> {
    #[derive(Serialize)]
    struct WritePayload<'a> {
        src: &'a str,
        dst: &'a str,
        plates: &'a [(String, String)],
    }

    let payload_bytes = serde_json::to_vec(&WritePayload { src, dst, plates })
        .map_err(|e| format!("Failed to serialize .gcode.3mf update payload: {e}"))?;

    let mut child = Command::new("python3")
        .arg("-c")
        .arg(PY_WRITE_3MF)
        .stdin(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| {
            if e.kind() == std::io::ErrorKind::NotFound {
                "Writing .gcode.3mf archives requires 'python3' (stdlib zipfile) on PATH."
                    .to_string()
            } else {
                format!("Failed to invoke python3 to write '{dst}': {e}")
            }
        })?;

    if let Some(mut stdin) = child.stdin.take() {
        stdin
            .write_all(&payload_bytes)
            .map_err(|e| format!("Failed to stream plate updates to python3: {e}"))?;
    }

    let output = child
        .wait_with_output()
        .map_err(|e| format!("Failed waiting for python3 while writing '{dst}': {e}"))?;

    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        return Err(format!(
            "Failed to write .gcode.3mf archive '{dst}': {}",
            stderr.trim()
        ));
    }
    Ok(())
}

fn read_input_plates(path: &str) -> Result<(bool, Vec<(String, String)>), String> {
    if is_3mf_archive(path) {
        let plates = read_3mf_plates(path)?;
        Ok((true, plates))
    } else {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("Failed to read '{path}': {e}"))?;
        Ok((false, vec![(path.to_string(), text)]))
    }
}

fn cmd_postprocess(args: &[String]) -> ExitCode {
    let mut input_path: Option<String> = None;
    let mut output_path: Option<String> = None;
    let mut machine_opt: Option<String> = None;
    let mut material_opt: Option<String> = None;
    let mut report_path: Option<String> = None;
    let mut preview_path: Option<String> = None;
    let mut opt_verify = false;
    let mut opt_scarf = false;
    let mut opt_fan_lookahead = false;
    let mut opt_cooling = false;
    let mut opt_travel = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--help" | "-h" => {
                print_usage();
                return ExitCode::SUCCESS;
            }
            "--verify" => opt_verify = true,
            "--scarf" => opt_scarf = true,
            "--fan-lookahead" => opt_fan_lookahead = true,
            "--cooling" => opt_cooling = true,
            "--travel-opt" => opt_travel = true,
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
            "--preview" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: --preview requires a file path");
                    return ExitCode::from(2);
                }
                preview_path = Some(args[i].clone());
            }
            arg if arg.starts_with("--preview=") => {
                preview_path = Some(arg.trim_start_matches("--preview=").to_string());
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

    let out_path = output_path.unwrap_or_else(|| in_path.clone());

    let (is_3mf, plates) = match read_input_plates(&in_path) {
        Ok(v) => v,
        Err(msg) => {
            eprintln!("Error: {msg}");
            return ExitCode::from(1);
        }
    };

    let compile_opts = CompileOptions {
        enable_island_ordering: opt_travel,
        enable_cooling_pass: opt_cooling,
        enable_fan_lookahead: opt_fan_lookahead,
        enable_combing: opt_travel,
        enable_wipe: false,
        enable_scarf_seam: opt_scarf,
        enable_safc: false,
    };

    let mut updated_plates: Vec<(String, String)> = Vec::with_capacity(plates.len());
    let mut plate_reports: Vec<PostprocessPlateReport> = Vec::with_capacity(plates.len());
    let mut first_preview_data: Option<(Program, Option<VerificationReport>, String)> = None;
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
            eprintln!("[pathcraft] {note}");
        }

        let (mut prog, lift_stats) = lift_gcode(&gcode_text, machine);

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

        let compiled = compile_program(&prog, &compile_opts);

        let report = if opt_verify || report_path.is_some() || preview_path.is_some() {
            let rep = verify_program(&prog, Some(&compiled), None);
            if !rep.ok {
                all_ok = false;
            }
            Some(rep)
        } else {
            None
        };

        if let Some(ref rep) = report {
            eprintln!("[pathcraft] {plate_name}: {}", rep.summary());
        } else {
            eprintln!(
                "[pathcraft] {plate_name}: compiled {} lines ({} scarf seams, {} fan preramps)",
                compiled.lines.len(),
                compiled.stats.scarf_seams,
                compiled.stats.fan_preramps
            );
        }

        if first_preview_data.is_none() && preview_path.is_some() {
            first_preview_data = Some((prog.clone(), report.clone(), plate_name.clone()));
        }

        plate_reports.push(PostprocessPlateReport {
            plate: plate_name.clone(),
            machine: prog.machine.name.clone(),
            inference_notes: notes,
            lift_stats,
            compile_stats: compiled.stats,
            report,
        });

        updated_plates.push((plate_name, compiled.gcode));
    }

    if let Some(ref rp) = report_path {
        let json_report = PostprocessJsonReport {
            input: in_path.clone(),
            output: out_path.clone(),
            ok: all_ok,
            plates: plate_reports,
        };
        match serde_json::to_string_pretty(&json_report) {
            Ok(s) => {
                if let Err(err) = fs::write(rp, s) {
                    eprintln!("Error: failed to write report '{rp}': {err}");
                    return ExitCode::from(1);
                }
                eprintln!("[pathcraft] Wrote report: {rp}");
            }
            Err(err) => {
                eprintln!("Error: failed to serialize report: {err}");
                return ExitCode::from(1);
            }
        }
    }

    if let (Some(pp), Some((prog, rep, title))) = (preview_path.as_ref(), first_preview_data) {
        let html = render_preview_html(&prog, rep.as_ref(), &title);
        if let Err(err) = fs::write(pp, html) {
            eprintln!("Error: failed to write preview '{pp}': {err}");
            return ExitCode::from(1);
        }
        eprintln!("[pathcraft] Wrote 3D preview: {pp}");
    }

    if opt_verify && !all_ok {
        eprintln!("Error: verification failed; '{out_path}' was NOT modified.");
        return ExitCode::from(1);
    }

    if is_3mf {
        if let Err(msg) = write_3mf_plates(&in_path, &out_path, &updated_plates) {
            eprintln!("Error: {msg}");
            return ExitCode::from(1);
        }
    } else if let Some((_, gcode)) = updated_plates.first() {
        let tmp_path = format!("{out_path}.pathcraft.tmp");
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

    eprintln!("[pathcraft] Post-processed: {out_path}");
    ExitCode::SUCCESS
}

fn cmd_preview(args: &[String]) -> ExitCode {
    let mut input_path: Option<String> = None;
    let mut output_path = String::from("preview.html");
    let mut machine_opt: Option<String> = None;
    let mut material_opt: Option<String> = None;
    let mut no_verify = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--help" | "-h" => {
                print_usage();
                return ExitCode::SUCCESS;
            }
            "--no-verify" => no_verify = true,
            "-o" | "--output" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("Error: -o/--output requires a file path");
                    return ExitCode::from(2);
                }
                output_path = args[i].clone();
            }
            arg if arg.starts_with("--output=") => {
                output_path = arg.trim_start_matches("--output=").to_string();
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

    let Some(path) = input_path else {
        eprintln!("Error: missing <file.gcode|file.gcode.3mf|program.json> argument.\n");
        print_usage();
        return ExitCode::from(2);
    };

    let (prog, report, title) = if path.to_ascii_lowercase().ends_with(".json") {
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
        let rep = if no_verify {
            None
        } else {
            Some(verify_program(&prog, None, None))
        };
        (prog, rep, path.clone())
    } else {
        let (is_3mf, plates) = match read_input_plates(&path) {
            Ok(v) => v,
            Err(msg) => {
                eprintln!("Error: {msg}");
                return ExitCode::from(1);
            }
        };
        if is_3mf && plates.len() > 1 {
            eprintln!(
                "[pathcraft] Archive contains {} plates; previewing first plate '{}'",
                plates.len(),
                plates[0].0
            );
        }
        let (plate_name, gcode_text) = &plates[0];
        let (machine, notes) = match resolve_machine(
            gcode_text,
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
            eprintln!("[pathcraft] {note}");
        }
        let (prog, _stats) = lift_gcode(gcode_text, machine);
        let rep = if no_verify {
            None
        } else {
            let mut r = verify_program(&prog, None, None);
            let (raw_errors, raw_warnings) = audit_raw_gcode(gcode_text, &prog.machine);
            r.errors.extend(raw_errors);
            r.warnings.extend(raw_warnings);
            r.ok = r.errors.is_empty();
            Some(r)
        };
        let title = if is_3mf {
            format!("{path} ({plate_name})")
        } else {
            path.clone()
        };
        (prog, rep, title)
    };

    let html = render_preview_html(&prog, report.as_ref(), &title);
    if let Err(err) = fs::write(&output_path, html) {
        eprintln!("Error: failed to write preview '{output_path}': {err}");
        return ExitCode::from(1);
    }

    eprintln!("Wrote 3D preview to {output_path}");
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
                    eprintln!("Error: --machine requires a value (a1-mini|p1s|voron|prusa-mk4|<path.json>)");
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
            eprintln!("[pathcraft] {note}");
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
            json_outputs.push(CheckJsonOutput {
                file: label,
                machine: prog.machine.name.clone(),
                lift_stats: stats,
                report,
            });
        } else {
            println!("PathCraft Check: {label}");
            println!("Machine: {}", prog.machine.name);
            println!(
                "Lifted: {} lines | {} extrude paths | {} travels | {} pauses | {} tool changes | {} macros | {} unknown",
                stats.lines_parsed,
                stats.extrude_paths,
                stats.travel_moves,
                stats.pause_events,
                stats.tool_changes,
                stats.macro_events,
                stats.unknown_commands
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

struct BenchRow {
    demo: &'static str,
    variant: &'static str,
    elapsed_ms: f64,
    reward: f64,
    ok: bool,
    errors: usize,
    warnings: usize,
}

fn cmd_benchmark() -> ExitCode {
    let opts = CompileOptions::default();
    let mut no_comb = CompileOptions::default();
    no_comb.enable_combing = false;
    no_comb.enable_island_ordering = false;

    let mut rows: Vec<BenchRow> = Vec::new();
    let total_start = Instant::now();

    // Demo 1: Non-planar stress-aligned cantilever bracket
    {
        let d = demo_1_nonplanar_bracket();
        let env = ToolpathEnv::new(d.spec.clone());

        let t0 = Instant::now();
        let imp = env.evaluate(&d.improved, &opts);
        rows.push(BenchRow {
            demo: "1. Non-Planar Bracket",
            variant: "improved",
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            reward: imp.reward,
            ok: imp.report.ok,
            errors: imp.report.errors.len(),
            warnings: imp.report.warnings.len(),
        });

        let t0 = Instant::now();
        let base = env.evaluate(&d.baseline, &opts);
        rows.push(BenchRow {
            demo: "1. Non-Planar Bracket",
            variant: "baseline",
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            reward: base.reward,
            ok: base.report.ok,
            errors: base.report.errors.len(),
            warnings: base.report.warnings.len(),
        });
    }

    // Demo 2: Zero-travel auxetic lattice
    {
        let d = demo_2_zero_travel_auxetic();
        let env = ToolpathEnv::new(d.spec.clone());

        let t0 = Instant::now();
        let imp = env.evaluate(&d.improved, &opts);
        rows.push(BenchRow {
            demo: "2. Zero-Travel Auxetic",
            variant: "improved",
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            reward: imp.reward,
            ok: imp.report.ok,
            errors: imp.report.errors.len(),
            warnings: imp.report.warnings.len(),
        });

        let t0 = Instant::now();
        let base = env.evaluate(&d.baseline, &opts);
        rows.push(BenchRow {
            demo: "2. Zero-Travel Auxetic",
            variant: "baseline",
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            reward: base.reward,
            ok: base.report.ok,
            errors: base.report.errors.len(),
            warnings: base.report.warnings.len(),
        });
    }

    // Demo 3: Support-free overhang
    {
        let d = demo_3_support_free_overhang();
        let env = ToolpathEnv::new(d.spec.clone());

        let t0 = Instant::now();
        let imp = env.evaluate(&d.improved, &opts);
        rows.push(BenchRow {
            demo: "3. Support-Free Overhang",
            variant: "improved",
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            reward: imp.reward,
            ok: imp.report.ok,
            errors: imp.report.errors.len(),
            warnings: imp.report.warnings.len(),
        });

        let t0 = Instant::now();
        let base = env.evaluate(&d.baseline, &opts);
        rows.push(BenchRow {
            demo: "3. Support-Free Overhang",
            variant: "baseline",
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            reward: base.reward,
            ok: base.report.ok,
            errors: base.report.errors.len(),
            warnings: base.report.warnings.len(),
        });
    }

    // Demo 4: Multi-process enclosure
    {
        let d = demo_4_multiprocess_enclosure();
        let env = ToolpathEnv::new(d.spec.clone());

        let t0 = Instant::now();
        let imp = env.evaluate(&d.improved, &opts);
        rows.push(BenchRow {
            demo: "4. Multi-Proc Enclosure",
            variant: "improved",
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            reward: imp.reward,
            ok: imp.report.ok,
            errors: imp.report.errors.len(),
            warnings: imp.report.warnings.len(),
        });

        let t0 = Instant::now();
        let base = env.evaluate(&d.baseline, &no_comb);
        rows.push(BenchRow {
            demo: "4. Multi-Proc Enclosure",
            variant: "baseline",
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            reward: base.reward,
            ok: base.report.ok,
            errors: base.report.errors.len(),
            warnings: base.report.warnings.len(),
        });
    }

    // Demo 5: Self-healing defect loop
    {
        let d = demo_5_self_healing_loop();
        let env = ToolpathEnv::new(d.spec.clone());

        let t0 = Instant::now();
        let def = env.evaluate(&d.defective, &opts);
        rows.push(BenchRow {
            demo: "5. Self-Healing Loop",
            variant: "defective",
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            reward: def.reward,
            ok: def.report.ok,
            errors: def.report.errors.len(),
            warnings: def.report.warnings.len(),
        });

        let t0 = Instant::now();
        let attrs: Vec<_> = d
            .defects
            .iter()
            .map(|df| env.attribute_defect(&d.defective, df, Some(&def.compiled)))
            .collect();
        let healed = apply_self_healing_patch(&d.defective, &attrs);
        let heal = env.evaluate(&healed, &opts);
        rows.push(BenchRow {
            demo: "5. Self-Healing Loop",
            variant: "healed",
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            reward: heal.reward,
            ok: heal.report.ok,
            errors: heal.report.errors.len(),
            warnings: heal.report.warnings.len(),
        });
    }

    let total_ms = total_start.elapsed().as_secs_f64() * 1000.0;

    println!(
        "{:<26} {:<10} {:>10} {:>10} {:>6} {:>7} {:>9}",
        "Demo", "Variant", "Time (ms)", "Reward", "OK", "Errors", "Warnings"
    );
    println!("{}", "-".repeat(84));
    for r in &rows {
        println!(
            "{:<26} {:<10} {:>10.2} {:>10.2} {:>6} {:>7} {:>9}",
            r.demo,
            r.variant,
            r.elapsed_ms,
            r.reward,
            if r.ok { "PASS" } else { "FAIL" },
            r.errors,
            r.warnings
        );
    }
    println!("{}", "-".repeat(84));
    println!("Total benchmark wall-clock time: {:.2} ms", total_ms);

    ExitCode::SUCCESS
}

fn cmd_machine(args: &[String]) -> ExitCode {
    if args.is_empty() {
        eprintln!(
            "Error: missing machine subcommand. Expected 'dump <a1-mini|p1s|voron|prusa-mk4> [--material <mat>]'.\n"
        );
        print_usage();
        return ExitCode::from(2);
    }

    match args[0].as_str() {
        "--help" | "-h" | "help" => {
            print_usage();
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
                eprintln!("Error: missing machine preset (a1-mini|p1s|voron|prusa-mk4).\n");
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
            eprintln!("Error: unknown machine subcommand '{other}'. Expected 'dump'.\n");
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
        "postprocess" => cmd_postprocess(&args[1..]),
        "preview" => cmd_preview(&args[1..]),
        "compile" => cmd_compile(&args[1..]),
        "check" => cmd_check(&args[1..]),
        "machine" => cmd_machine(&args[1..]),
        "benchmark" => cmd_benchmark(),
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
