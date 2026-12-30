//! `pathcraft` CLI binary: verify raw G-code files via the G-code -> IR lifter and run benchmarks.

use serde::Serialize;
use std::env;
use std::fs;
use std::path::Path;
use std::process::ExitCode;
use std::time::Instant;

use pathcraft::compiler::{CompileOptions, compile_program};
use pathcraft::demos::{
    apply_self_healing_patch, demo_1_nonplanar_bracket, demo_2_zero_travel_auxetic,
    demo_3_support_free_overhang, demo_4_multiprocess_enclosure, demo_5_self_healing_loop,
};
use pathcraft::env::ToolpathEnv;
use pathcraft::ir::Program;
use pathcraft::lifter::{LiftStats, lift_gcode};
use pathcraft::machine::MachineProfile;
use pathcraft::verifier::{VerificationReport, audit_raw_gcode, verify_program};

#[derive(Serialize)]
struct CheckJsonOutput {
    file: String,
    machine: String,
    lift_stats: LiftStats,
    report: VerificationReport,
}

fn print_usage() {
    println!(
        "\
pathcraft - Semantic Toolpath IR compiler, verifier, G-code lifter, and benchmark CLI

USAGE:
    pathcraft compile <program.json> [-o <out.gcode>] [--no-verify]
    pathcraft check <file.gcode> [--machine a1-mini|p1s|voron|<path.json>] [--json]
    pathcraft machine dump <a1-mini|p1s|voron>
    pathcraft benchmark
    pathcraft --help | -h

SUBCOMMANDS:
    compile       Compile a PathCraft IR JSON program to G-code, verifying by default.
                  Exits 0 on success, 1 if verification fails or I/O fails.
    check         Lift raw G-code into PathCraft IR and run full physical verification.
                  Exits 0 if verification passes, 1 otherwise.
    machine dump  Print a preset machine profile as pretty JSON to stdout.
    benchmark     Run all 5 flagship demos through ToolpathEnv and print a summary table.

OPTIONS (compile):
    -o, --output <file>   Write compiled G-code to <file> instead of stdout
    --no-verify           Skip physical verification after compiling

OPTIONS (check):
    --machine <profile>   Target machine profile: a1-mini (default), p1s, voron, or path to a JSON profile
    --json                Emit machine-readable JSON instead of human summary"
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
        other => Err(format!(
            "Unknown machine profile '{other}'. Expected one of: a1-mini, p1s, voron, or a path to a .json profile"
        )),
    }
}

fn cmd_check(args: &[String]) -> ExitCode {
    let mut file_path: Option<String> = None;
    let mut machine_name = String::from("a1-mini");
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
                    eprintln!("Error: --machine requires a value (a1-mini|p1s|voron)");
                    return ExitCode::from(2);
                }
                machine_name = args[i].clone();
            }
            arg if arg.starts_with("--machine=") => {
                machine_name = arg.trim_start_matches("--machine=").to_string();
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
        eprintln!("Error: missing <file.gcode> argument.\n");
        print_usage();
        return ExitCode::from(2);
    };

    let machine = match parse_machine(&machine_name) {
        Ok(m) => m,
        Err(msg) => {
            eprintln!("Error: {msg}");
            return ExitCode::from(2);
        }
    };

    let text = match fs::read_to_string(&path) {
        Ok(s) => s,
        Err(err) => {
            eprintln!("Error: failed to read '{path}': {err}");
            return ExitCode::from(1);
        }
    };

    let (prog, stats) = lift_gcode(&text, machine);
    let mut report = verify_program(&prog, None, None);
    let (raw_errors, raw_warnings) = audit_raw_gcode(&text, &prog.machine);
    report.errors.extend(raw_errors);
    report.warnings.extend(raw_warnings);
    report.ok = report.errors.is_empty();

    if as_json {
        let out = CheckJsonOutput {
            file: path,
            machine: prog.machine.name.clone(),
            lift_stats: stats,
            report,
        };
        match serde_json::to_string_pretty(&out) {
            Ok(json) => println!("{json}"),
            Err(err) => {
                eprintln!("Error: failed to serialize JSON report: {err}");
                return ExitCode::from(1);
            }
        }
        if out.report.ok {
            ExitCode::SUCCESS
        } else {
            ExitCode::from(1)
        }
    } else {
        println!("PathCraft Check: {path}");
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
        if report.ok {
            ExitCode::SUCCESS
        } else {
            ExitCode::from(1)
        }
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
        eprintln!("Error: missing machine subcommand. Expected 'dump <a1-mini|p1s|voron>'.\n");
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
            if rest.is_empty() {
                eprintln!("Error: missing machine preset (a1-mini|p1s|voron).\n");
                print_usage();
                return ExitCode::from(2);
            }
            if matches!(rest[0].as_str(), "--help" | "-h") {
                print_usage();
                return ExitCode::SUCCESS;
            }
            if rest.len() > 1 {
                eprintln!("Error: unexpected extra argument '{}'", rest[1]);
                return ExitCode::from(2);
            }
            let machine = match parse_machine(&rest[0]) {
                Ok(m) => m,
                Err(msg) => {
                    eprintln!("Error: {msg}");
                    return ExitCode::from(2);
                }
            };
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
