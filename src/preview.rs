//! Zero-dependency self-contained HTML5 3D toolpath viewer for `verge preview` and `postprocess`.

use serde::Serialize;
use std::collections::BTreeSet;

use crate::ir::{IRNode, Program, Role, Vec3};
use crate::verifier::{Issue, Severity, VerificationReport};

#[derive(Serialize)]
struct PreviewPath {
    role: &'static str,
    layer: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    feature_id: Option<String>,
    /// Flat `[x0, y0, z0, x1, y1, z1, ...]` coordinates rounded to 2 decimals.
    pts: Vec<f64>,
    /// Per-segment extrusion line widths (mm, rounded to 3 decimals); omitted for travels.
    #[serde(skip_serializing_if = "Option::is_none")]
    widths: Option<Vec<f64>>,
}

#[derive(Serialize)]
struct PreviewIssue {
    severity: &'static str,
    code: String,
    message: String,
    node_index: Option<usize>,
    feature_id: Option<String>,
    xyz: Option<[f64; 3]>,
}

#[derive(Serialize)]
struct PreviewMetrics {
    ok: bool,
    error_count: usize,
    warning_count: usize,
    total_time_s: f64,
    extrude_length_mm: f64,
    travel_length_mm: f64,
    peak_volumetric_flow: f64,
    travel_count: usize,
    retraction_count: usize,
}

#[derive(Serialize)]
struct PreviewPayload {
    title: String,
    machine_name: String,
    bed_bounds: [f64; 4],
    printable_height: f64,
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
    layer_count: usize,
    paths: Vec<PreviewPath>,
    metrics: Option<PreviewMetrics>,
    issues: Vec<PreviewIssue>,
}

#[inline]
fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

#[inline]
fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn role_bucket(role: Role) -> &'static str {
    match role {
        Role::OuterWall | Role::Optical | Role::Texture => "outer_wall",
        Role::InnerWall | Role::Anchor => "inner_wall",
        Role::Infill => "infill",
        Role::Overhang | Role::Bridge | Role::SupportFreeLedge => "overhang",
        Role::Travel | Role::Wipe => "travel",
        Role::Skirt | Role::Brim => "skirt",
        Role::Pause | Role::ToolChange | Role::Macro => "other",
    }
}

fn node_representative_xyz(node: &IRNode) -> Option<Vec3> {
    match node {
        IRNode::Extrude(p) => {
            if p.points.is_empty() {
                None
            } else {
                Some(p.points[p.points.len() / 2])
            }
        }
        IRNode::Travel(t) => {
            if t.points.is_empty() {
                None
            } else {
                Some(t.points[t.points.len() / 2])
            }
        }
        _ => None,
    }
}

fn escape_html(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&#39;"),
            _ => out.push(ch),
        }
    }
    out
}

/// Render a zero-dependency, self-contained HTML5 3D Canvas preview of `program`
/// with optional `VerificationReport` markers and interactive sidebar.
pub fn render_preview_html(
    program: &Program,
    report: Option<&VerificationReport>,
    title: &str,
) -> String {
    // First pass: gather Z buckets for nodes without explicit layer_index.
    let mut z_buckets: BTreeSet<i64> = BTreeSet::new();
    let mut has_explicit_layers = false;
    for node in &program.nodes {
        match node {
            IRNode::Extrude(p) => {
                if p.provenance.layer_index.is_some() {
                    has_explicit_layers = true;
                } else if !p.points.is_empty() {
                    let z_avg = p.points.iter().map(|pt| pt[2]).sum::<f64>() / p.points.len() as f64;
                    z_buckets.insert((z_avg * 20.0).round() as i64);
                }
            }
            IRNode::Travel(t) => {
                if t.provenance.layer_index.is_none() && !t.points.is_empty() {
                    let z_avg = t.points.iter().map(|pt| pt[2]).sum::<f64>() / t.points.len() as f64;
                    z_buckets.insert((z_avg * 20.0).round() as i64);
                }
            }
            _ => {}
        }
    }
    let z_sorted: Vec<i64> = z_buckets.into_iter().collect();
    let lookup_z_layer = |pts: &[Vec3]| -> usize {
        if pts.is_empty() || z_sorted.is_empty() {
            return 0;
        }
        let z_avg = pts.iter().map(|pt| pt[2]).sum::<f64>() / pts.len() as f64;
        let key = (z_avg * 20.0).round() as i64;
        match z_sorted.binary_search(&key) {
            Ok(idx) => idx,
            Err(idx) => idx.saturating_sub(1),
        }
    };

    let mut paths: Vec<PreviewPath> = Vec::new();
    let mut min_pt = [f64::INFINITY; 3];
    let mut max_pt = [f64::NEG_INFINITY; 3];
    let mut max_layer = 0usize;

    let mut update_bbox = |pt: Vec3| {
        for d in 0..3 {
            if pt[d] < min_pt[d] {
                min_pt[d] = pt[d];
            }
            if pt[d] > max_pt[d] {
                max_pt[d] = pt[d];
            }
        }
    };

    for node in &program.nodes {
        match node {
            IRNode::Extrude(p) => {
                if p.points.len() < 2 {
                    continue;
                }
                let layer = if has_explicit_layers {
                    p.provenance
                        .layer_index
                        .unwrap_or_else(|| lookup_z_layer(&p.points))
                } else {
                    lookup_z_layer(&p.points)
                };
                if layer > max_layer {
                    max_layer = layer;
                }
                let mut flat = Vec::with_capacity(p.points.len() * 3);
                for &pt in &p.points {
                    update_bbox(pt);
                    flat.push(round2(pt[0]));
                    flat.push(round2(pt[1]));
                    flat.push(round2(pt[2]));
                }
                let n_segs = p.points.len() - 1;
                let mut widths = Vec::with_capacity(n_segs);
                for k in 0..n_segs {
                    widths.push(round3(p.recipe.line_width.at(k)));
                }
                paths.push(PreviewPath {
                    role: role_bucket(p.role),
                    layer,
                    feature_id: if p.provenance.feature_id.is_empty() {
                        None
                    } else {
                        Some(p.provenance.feature_id.clone())
                    },
                    pts: flat,
                    widths: Some(widths),
                });
            }
            IRNode::Travel(t) => {
                if t.points.len() < 2 {
                    continue;
                }
                let layer = if has_explicit_layers {
                    t.provenance
                        .layer_index
                        .unwrap_or_else(|| lookup_z_layer(&t.points))
                } else {
                    lookup_z_layer(&t.points)
                };
                if layer > max_layer {
                    max_layer = layer;
                }
                let mut flat = Vec::with_capacity(t.points.len() * 3);
                for &pt in &t.points {
                    update_bbox(pt);
                    flat.push(round2(pt[0]));
                    flat.push(round2(pt[1]));
                    flat.push(round2(pt[2]));
                }
                paths.push(PreviewPath {
                    role: "travel",
                    layer,
                    feature_id: if t.provenance.feature_id.is_empty() {
                        None
                    } else {
                        Some(t.provenance.feature_id.clone())
                    },
                    pts: flat,
                    widths: None,
                });
            }
            _ => {}
        }
    }

    let (xmin, xmax, ymin, ymax) = program.machine.bed_bounds_object();
    if !min_pt[0].is_finite() {
        min_pt = [xmin, ymin, 0.0];
        max_pt = [xmax, ymax, 20.0];
    }

    let mut preview_issues: Vec<PreviewIssue> = Vec::new();
    let metrics = report.map(|rep| {
        let mut push_issue = |issue: &Issue| {
            let xyz = issue.location_xyz.or_else(|| {
                issue
                    .node_index
                    .and_then(|idx| program.nodes.get(idx))
                    .and_then(node_representative_xyz)
            });
            preview_issues.push(PreviewIssue {
                severity: match issue.severity {
                    Severity::Error => "error",
                    Severity::Warning => "warning",
                },
                code: issue.code.clone(),
                message: issue.message.clone(),
                node_index: issue.node_index,
                feature_id: issue.feature_id.clone(),
                xyz: xyz.map(|p| [round2(p[0]), round2(p[1]), round2(p[2])]),
            });
        };
        for e in rep.errors.iter().take(250) {
            push_issue(e);
        }
        for w in rep.warnings.iter().take(250) {
            push_issue(w);
        }

        PreviewMetrics {
            ok: rep.ok,
            error_count: rep.errors.len(),
            warning_count: rep.warnings.len(),
            total_time_s: round2(rep.kinematics.total_time_s),
            extrude_length_mm: round2(rep.metrics.extrude_length_mm),
            travel_length_mm: round2(rep.metrics.travel_length_mm),
            peak_volumetric_flow: round2(rep.kinematics.peak_volumetric_flow),
            travel_count: rep.metrics.travel_count,
            retraction_count: rep.metrics.retraction_count,
        }
    });

    let payload = PreviewPayload {
        title: title.to_string(),
        machine_name: program.machine.name.clone(),
        bed_bounds: [round2(xmin), round2(xmax), round2(ymin), round2(ymax)],
        printable_height: round2(program.machine.printable_height),
        bbox_min: [round2(min_pt[0]), round2(min_pt[1]), round2(min_pt[2])],
        bbox_max: [round2(max_pt[0]), round2(max_pt[1]), round2(max_pt[2])],
        layer_count: if paths.is_empty() { 0 } else { max_layer + 1 },
        paths,
        metrics,
        issues: preview_issues,
    };

    let json_raw = serde_json::to_string(&payload).unwrap_or_else(|_| "{}".to_string());
    // Prevent accidental </script> termination inside inline JS.
    let json_safe = json_raw.replace("</", "<\\/");
    let safe_title = escape_html(title);

    HTML_TEMPLATE
        .replace("__TITLE__", &safe_title)
        .replace("__DATA_JSON__", &json_safe)
}

const HTML_TEMPLATE: &str = r##"<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Verge 3D Preview — __TITLE__</title>
<style>
  :root {
    --bg: #0b0f17;
    --panel: #111827;
    --panel-border: #1f2937;
    --text: #e5e7eb;
    --muted: #9ca3af;
    --accent: #38bdf8;
    --err: #ef4444;
    --warn: #f59e0b;
    --ok: #22c55e;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  html, body {
    width: 100%; height: 100%; overflow: hidden;
    background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Inter, sans-serif;
    font-size: 13px;
  }
  #app { display: flex; width: 100%; height: 100%; }
  #viewport {
    position: relative; flex: 1; min-width: 0; height: 100%;
    background: radial-gradient(circle at 50% 40%, #131c2e 0%, #090d14 100%);
  }
  canvas { display: block; width: 100%; height: 100%; cursor: grab; }
  canvas:active { cursor: grabbing; }
  #hud-top {
    position: absolute; top: 12px; left: 12px; right: 12px;
    display: flex; align-items: center; justify-content: space-between;
    pointer-events: none; gap: 10px;
  }
  .pill {
    pointer-events: auto;
    background: rgba(17, 24, 39, 0.86);
    border: 1px solid var(--panel-border);
    backdrop-filter: blur(8px);
    border-radius: 8px; padding: 8px 12px;
    display: flex; align-items: center; gap: 10px;
  }
  .title-text { font-weight: 600; font-size: 14px; color: #f9fafb; }
  .sub-text { color: var(--muted); font-size: 12px; }
  .badge {
    font-size: 11px; font-weight: 700; padding: 2px 8px; border-radius: 999px;
    letter-spacing: 0.04em; text-transform: uppercase;
  }
  .badge-ok { background: rgba(34,197,94,0.18); color: var(--ok); border: 1px solid rgba(34,197,94,0.4); }
  .badge-err { background: rgba(239,68,68,0.18); color: var(--err); border: 1px solid rgba(239,68,68,0.45); }
  #controls {
    position: absolute; bottom: 14px; left: 14px; right: 14px;
    background: rgba(17, 24, 39, 0.9);
    border: 1px solid var(--panel-border);
    backdrop-filter: blur(8px);
    border-radius: 10px; padding: 10px 14px;
    display: flex; flex-direction: column; gap: 8px;
  }
  .ctrl-row { display: flex; align-items: center; gap: 12px; flex-wrap: wrap; }
  .ctrl-row label { display: flex; align-items: center; gap: 6px; color: var(--muted); white-space: nowrap; }
  input[type="range"] { flex: 1; min-width: 120px; accent-color: var(--accent); cursor: pointer; }
  button {
    background: #1f2937; color: var(--text); border: 1px solid #374151;
    border-radius: 6px; padding: 5px 11px; font-size: 12px; cursor: pointer; font-weight: 500;
  }
  button:hover { background: #293548; border-color: #4b5563; }
  button.primary { background: #0284c7; border-color: #0ea5e9; color: #fff; }
  button.primary:hover { background: #0369a1; }
  select {
    background: #1f2937; color: var(--text); border: 1px solid #374151;
    border-radius: 6px; padding: 4px 8px; font-size: 12px; cursor: pointer; font-weight: 500;
  }
  select:hover { background: #293548; border-color: #4b5563; }
  .legend { display: flex; align-items: center; gap: 10px; flex-wrap: wrap; font-size: 12px; color: var(--muted); }
  .swatch { display: inline-block; width: 10px; height: 10px; border-radius: 2px; margin-right: 4px; vertical-align: middle; }
  .width-grad {
    display: inline-block; width: 120px; height: 10px; border-radius: 4px;
    background: linear-gradient(90deg, #38bdf8 0%, #34d399 33%, #facc15 67%, #f97316 100%);
    vertical-align: middle; border: 1px solid rgba(255,255,255,0.15);
  }
  #sidebar {
    width: 320px; max-width: 38vw; height: 100%;
    background: var(--panel); border-left: 1px solid var(--panel-border);
    display: flex; flex-direction: column; overflow: hidden;
  }
  .side-section { padding: 12px 14px; border-bottom: 1px solid var(--panel-border); }
  .side-title {
    font-size: 11px; font-weight: 700; text-transform: uppercase;
    letter-spacing: 0.06em; color: var(--muted); margin-bottom: 8px;
  }
  .metrics-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
  .metric-card {
    background: #0d131f; border: 1px solid #1f2937; border-radius: 6px; padding: 7px 9px;
  }
  .metric-val { font-size: 15px; font-weight: 600; color: #f3f4f6; }
  .metric-lbl { font-size: 11px; color: var(--muted); margin-top: 2px; }
  #issues-list { flex: 1; overflow-y: auto; padding: 10px 12px; display: flex; flex-direction: column; gap: 7px; }
  .issue-item {
    background: #0d131f; border: 1px solid #1f2937; border-left: 3px solid var(--err);
    border-radius: 6px; padding: 8px 10px; cursor: pointer; transition: border-color 0.15s, background 0.15s;
  }
  .issue-item.warning { border-left-color: var(--warn); }
  .issue-item:hover, .issue-item.active { background: #172133; border-color: #374151; }
  .issue-head { display: flex; align-items: center; justify-content: space-between; gap: 6px; margin-bottom: 3px; }
  .issue-code { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 11px; font-weight: 600; }
  .issue-code.error { color: #fca5a5; }
  .issue-code.warning { color: #fcd34d; }
  .issue-msg { color: #d1d5db; font-size: 12px; line-height: 1.35; word-break: break-word; }
  .issue-meta { color: var(--muted); font-size: 11px; margin-top: 4px; font-family: ui-monospace, monospace; }
  .empty-state { color: var(--muted); font-size: 12px; padding: 12px 4px; }
  .hint { font-size: 11px; color: var(--muted); }
  #patch-panel {
    position: absolute; top: 68px; right: 14px; width: 356px; max-width: calc(100% - 28px);
    background: rgba(17, 24, 39, 0.94); border: 1px solid rgba(56, 189, 248, 0.45);
    box-shadow: 0 12px 32px rgba(0, 0, 0, 0.55);
    backdrop-filter: blur(10px); border-radius: 10px; padding: 11px 13px;
    display: none; flex-direction: column; gap: 9px; z-index: 20;
  }
  #patch-panel.open { display: flex; }
  .patch-head { display: flex; align-items: center; justify-content: space-between; gap: 8px; }
  .patch-title {
    font-size: 12px; font-weight: 700; letter-spacing: 0.05em; text-transform: uppercase;
    color: var(--accent); display: flex; align-items: center; gap: 6px;
  }
  .patch-close {
    background: transparent; border: 1px solid #374151; color: var(--muted);
    width: 22px; height: 22px; padding: 0; line-height: 20px; text-align: center;
    border-radius: 5px; font-size: 14px;
  }
  .patch-close:hover { color: #fff; border-color: #64748b; background: #1f2937; }
  .patch-meta-grid {
    display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 5px 8px;
    background: #0b111d; border: 1px solid #1f2937; border-radius: 7px; padding: 7px 9px;
  }
  .patch-meta-item { min-width: 0; }
  .patch-meta-item.full { grid-column: 1 / -1; }
  .patch-meta-k { font-size: 10px; text-transform: uppercase; letter-spacing: 0.05em; color: var(--muted); }
  .patch-meta-v {
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 11.5px; color: #f3f4f6;
    white-space: nowrap; overflow: hidden; text-overflow: ellipsis;
  }
  .patch-ctrl-row { display: flex; align-items: center; gap: 8px; }
  .patch-ctrl-row label { font-size: 11.5px; color: var(--muted); white-space: nowrap; }
  .patch-ctrl-row select { flex: 1; }
  .patch-cmd-block { display: flex; flex-direction: column; gap: 4px; }
  .patch-cmd-head { display: flex; align-items: center; justify-content: space-between; gap: 6px; }
  .patch-cmd-lbl { font-size: 10.5px; font-weight: 600; text-transform: uppercase; letter-spacing: 0.05em; color: var(--muted); }
  .patch-code {
    background: #090d16; border: 1px solid #1f2937; border-radius: 6px; padding: 6px 8px;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 11px;
    color: #e2e8f0; line-height: 1.4; word-break: break-all; user-select: all;
  }
  button.copy-btn { padding: 2px 8px; font-size: 11px; }
  button.copy-btn.copied { background: rgba(34, 197, 94, 0.22); border-color: rgba(34, 197, 94, 0.55); color: #86efac; }
</style>
</head>
<body>
<div id="app">
  <div id="viewport">
    <canvas id="canvas"></canvas>
    <div id="hud-top">
      <div class="pill">
        <div>
          <div class="title-text" id="hdr-title"></div>
          <div class="sub-text" id="hdr-machine"></div>
        </div>
        <span id="hdr-badge"></span>
      </div>
      <div class="pill">
        <span class="hint">Click: Patch &bull; Drag: Orbit &bull; Shift+Drag: Pan &bull; Scroll: Zoom</span>
        <button id="btn-reset">Reset View</button>
      </div>
    </div>
    <div id="patch-panel" role="dialog" aria-label="Patch This Spot">
      <div class="patch-head">
        <span class="patch-title">Patch This Spot</span>
        <button id="btn-patch-close" class="patch-close" title="Dismiss (Esc)" aria-label="Close">&times;</button>
      </div>
      <div class="patch-meta-grid">
        <div class="patch-meta-item full">
          <div class="patch-meta-k">Coordinates (X, Y, Z)</div>
          <div class="patch-meta-v" id="patch-xyz">—</div>
        </div>
        <div class="patch-meta-item">
          <div class="patch-meta-k">Layer</div>
          <div class="patch-meta-v" id="patch-layer">—</div>
        </div>
        <div class="patch-meta-item">
          <div class="patch-meta-k">Role</div>
          <div class="patch-meta-v" id="patch-role">—</div>
        </div>
        <div class="patch-meta-item">
          <div class="patch-meta-k">Feature ID</div>
          <div class="patch-meta-v" id="patch-fid">—</div>
        </div>
        <div class="patch-meta-item">
          <div class="patch-meta-k">Bead Width</div>
          <div class="patch-meta-v" id="patch-width">—</div>
        </div>
      </div>
      <div class="patch-ctrl-row">
        <label for="sel-patch-fix">Defect Preset</label>
        <select id="sel-patch-fix">
          <option value="overhang">overhang</option>
          <option value="stringing">stringing</option>
          <option value="seam">seam</option>
          <option value="bridge">bridge</option>
          <option value="ringing">ringing</option>
          <option value="weak-layer">weak-layer</option>
          <option value="under-extrusion">under-extrusion</option>
          <option value="over-extrusion">over-extrusion</option>
        </select>
      </div>
      <div class="patch-ctrl-row">
        <label for="rng-patch-radius">Radius <strong id="lbl-patch-radius">8 mm</strong></label>
        <input id="rng-patch-radius" type="range" min="2" max="25" step="1" value="8">
      </div>
      <div class="patch-cmd-block">
        <div class="patch-cmd-head">
          <span class="patch-cmd-lbl">CLI Command</span>
          <button id="btn-copy-cli" class="copy-btn">Copy</button>
        </div>
        <pre class="patch-code" id="patch-cli"></pre>
      </div>
      <div class="patch-cmd-block">
        <div class="patch-cmd-head">
          <span class="patch-cmd-lbl">Python Snippet</span>
          <button id="btn-copy-py" class="copy-btn">Copy</button>
        </div>
        <pre class="patch-code" id="patch-py"></pre>
      </div>
    </div>
    <div id="controls">
      <div class="ctrl-row">
        <button id="btn-play" class="primary">Play</button>
        <label>Layer <strong id="lbl-layer">0/0</strong></label>
        <input id="rng-layer" type="range" min="0" max="0" value="0">
        <label>Progress <strong id="lbl-prog">100%</strong></label>
        <input id="rng-prog" type="range" min="0" max="1000" value="1000">
      </div>
      <div class="ctrl-row" style="justify-content: space-between;">
        <div class="legend" id="legend-role">
          <span><i class="swatch" style="background:#f97316"></i>OuterWall</span>
          <span><i class="swatch" style="background:#38bdf8"></i>InnerWall</span>
          <span><i class="swatch" style="background:#facc15"></i>Infill</span>
          <span><i class="swatch" style="background:#c084fc"></i>Overhang</span>
          <span><i class="swatch" style="background:#34d399"></i>Skirt/Brim</span>
          <span><i class="swatch" style="background:#64748b"></i>Travel</span>
          <span><i class="swatch" style="background:#ef4444;border-radius:50%"></i>Issue</span>
        </div>
        <div class="legend" id="legend-width" style="display:none;">
          <span>Bead Width:</span>
          <span>0.25 mm</span>
          <i class="width-grad"></i>
          <span>0.85 mm</span>
          <span id="lbl-width-range" style="color:#e5e7eb;"></span>
        </div>
        <div class="ctrl-row">
          <label>Color
            <select id="sel-color">
              <option value="role">Role</option>
              <option value="width">Bead Width</option>
            </select>
          </label>
          <label><input type="checkbox" id="chk-travel" checked> Travel</label>
          <label><input type="checkbox" id="chk-bed" checked> Bed Grid</label>
          <label><input type="checkbox" id="chk-issues" checked> Issue Markers</label>
        </div>
      </div>
    </div>
  </div>
  <aside id="sidebar">
    <div class="side-section">
      <div class="side-title">Verification &amp; Kinematics</div>
      <div class="metrics-grid" id="metrics-grid"></div>
    </div>
    <div class="side-section" style="padding-bottom:8px;border-bottom:none;">
      <div class="side-title" id="issues-header">Issues</div>
    </div>
    <div id="issues-list"></div>
  </aside>
</div>

<script>
const DATA = __DATA_JSON__;

const ROLE_COLORS = {
  outer_wall: '#f97316',
  inner_wall: '#38bdf8',
  infill:     '#facc15',
  overhang:   '#c084fc',
  skirt:      '#34d399',
  travel:     'rgba(100,116,139,0.42)',
  other:      '#94a3b8'
};

const WIDTH_MIN_MM = 0.25;
const WIDTH_MAX_MM = 0.85;
const WIDTH_STOPS = [
  [0.00, [56, 189, 248]],   // #38bdf8 cyan (thin)
  [0.33, [52, 211, 153]],   // #34d399 emerald (nominal)
  [0.67, [250, 204, 21]],   // #facc15 yellow (wide)
  [1.00, [249, 115, 22]],   // #f97316 amber (extra wide)
];

function widthColor(w) {
  const t = Math.max(0, Math.min(1, (w - WIDTH_MIN_MM) / (WIDTH_MAX_MM - WIDTH_MIN_MM)));
  for (let i = 0; i < WIDTH_STOPS.length - 1; i++) {
    const [t0, c0] = WIDTH_STOPS[i];
    const [t1, c1] = WIDTH_STOPS[i + 1];
    if (t <= t1 || i === WIDTH_STOPS.length - 2) {
      const u = Math.max(0, Math.min(1, (t - t0) / (t1 - t0)));
      const r = Math.round(c0[0] + u * (c1[0] - c0[0]));
      const g = Math.round(c0[1] + u * (c1[1] - c0[1]));
      const b = Math.round(c0[2] + u * (c1[2] - c0[2]));
      return `rgb(${r},${g},${b})`;
    }
  }
  return 'rgb(249,115,22)';
}

// Compute observed extruded bead width statistics
let obsMinW = Infinity;
let obsMaxW = -Infinity;
for (let i = 0; i < DATA.paths.length; i++) {
  const ws = DATA.paths[i].widths;
  if (!ws) continue;
  for (let k = 0; k < ws.length; k++) {
    const w = ws[k];
    if (w < obsMinW) obsMinW = w;
    if (w > obsMaxW) obsMaxW = w;
  }
}
const hasObservedWidths = Number.isFinite(obsMinW) && Number.isFinite(obsMaxW);
const widthRangeText = hasObservedWidths
  ? (Math.abs(obsMaxW - obsMinW) < 0.005
      ? `${obsMinW.toFixed(2)} mm`
      : `${obsMinW.toFixed(2)}–${obsMaxW.toFixed(2)} mm`)
  : 'n/a';
document.getElementById('lbl-width-range').textContent = hasObservedWidths
  ? `(Observed: ${widthRangeText})`
  : '';

// Populate header & sidebar
document.getElementById('hdr-title').textContent = DATA.title;
document.getElementById('hdr-machine').textContent =
  `${DATA.machine_name} • ${DATA.paths.length.toLocaleString()} paths • ${DATA.layer_count} layers`;

const badgeEl = document.getElementById('hdr-badge');
if (DATA.metrics) {
  badgeEl.className = 'badge ' + (DATA.metrics.ok ? 'badge-ok' : 'badge-err');
  badgeEl.textContent = DATA.metrics.ok
    ? `PASS (${DATA.metrics.warning_count} warn)`
    : `FAIL (${DATA.metrics.error_count} err, ${DATA.metrics.warning_count} warn)`;
} else {
  badgeEl.style.display = 'none';
}

const metricsGrid = document.getElementById('metrics-grid');
if (DATA.metrics) {
  const m = DATA.metrics;
  const mins = Math.floor(m.total_time_s / 60);
  const secs = (m.total_time_s % 60).toFixed(0).padStart(2, '0');
  const cards = [
    ['Est. Time', mins > 0 ? `${mins}m ${secs}s` : `${m.total_time_s.toFixed(1)}s`],
    ['Peak Flow', `${m.peak_volumetric_flow.toFixed(1)} mm³/s`],
    ['Extrude Len', `${(m.extrude_length_mm / 1000).toFixed(2)} m`],
    ['Travel Len', `${(m.travel_length_mm / 1000).toFixed(2)} m`],
    ['Travels', `${m.travel_count.toLocaleString()}`],
    ['Retractions', `${m.retraction_count.toLocaleString()}`],
  ];
  if (hasObservedWidths) {
    cards.push(['Bead Width', widthRangeText]);
  }
  for (const [lbl, val] of cards) {
    const d = document.createElement('div');
    d.className = 'metric-card';
    d.innerHTML = `<div class="metric-val">${val}</div><div class="metric-lbl">${lbl}</div>`;
    metricsGrid.appendChild(d);
  }
} else {
  metricsGrid.innerHTML = '<div class="empty-state">No verification report attached.</div>';
}

let selectedIssueIdx = -1;
const issuesList = document.getElementById('issues-list');
const issuesHeader = document.getElementById('issues-header');
issuesHeader.textContent = `Issues (${DATA.issues.length})`;
if (DATA.issues.length === 0) {
  issuesList.innerHTML = '<div class="empty-state">No verification errors or warnings.</div>';
} else {
  DATA.issues.forEach((iss, idx) => {
    const el = document.createElement('div');
    el.className = 'issue-item ' + iss.severity;
    const loc = iss.xyz ? `@ (${iss.xyz[0].toFixed(1)}, ${iss.xyz[1].toFixed(1)}, ${iss.xyz[2].toFixed(1)})` : '';
    const nodeStr = iss.node_index != null ? `node ${iss.node_index}` : '';
    el.innerHTML =
      `<div class="issue-head"><span class="issue-code ${iss.severity}">[${iss.code}]</span><span class="issue-meta">${nodeStr}</span></div>` +
      `<div class="issue-msg"></div>` +
      (loc ? `<div class="issue-meta">${loc}</div>` : '');
    el.querySelector('.issue-msg').textContent = iss.message;
    el.addEventListener('click', () => {
      selectedIssueIdx = idx;
      document.querySelectorAll('.issue-item').forEach((n, j) => n.classList.toggle('active', j === idx));
      if (iss.xyz) {
        cam.target = [iss.xyz[0], iss.xyz[1], iss.xyz[2]];
        selectPatchFromIssue(iss);
      }
      requestDraw();
    });
    issuesList.appendChild(el);
  });
}

// Camera state (Z-up right-handed)
const bmin = DATA.bbox_min;
const bmax = DATA.bbox_max;
const cx = 0.5 * (bmin[0] + bmax[0]);
const cy = 0.5 * (bmin[1] + bmax[1]);
const cz = 0.5 * (bmin[2] + bmax[2]);
const span = Math.max(bmax[0] - bmin[0], bmax[1] - bmin[1], bmax[2] - bmin[2], 40);

const cam = {
  target: [cx, cy, cz],
  yaw: -Math.PI * 0.25,
  pitch: 0.62,
  dist: span * 2.1
};

function resetCamera() {
  cam.target = [cx, cy, cz];
  cam.yaw = -Math.PI * 0.25;
  cam.pitch = 0.62;
  cam.dist = span * 2.1;
  requestDraw();
}

// Controls
const rngLayer = document.getElementById('rng-layer');
const lblLayer = document.getElementById('lbl-layer');
const rngProg = document.getElementById('rng-prog');
const lblProg = document.getElementById('lbl-prog');
const btnPlay = document.getElementById('btn-play');
const chkTravel = document.getElementById('chk-travel');
const chkBed = document.getElementById('chk-bed');
const chkIssues = document.getElementById('chk-issues');
const selColor = document.getElementById('sel-color');
const legendRole = document.getElementById('legend-role');
const legendWidth = document.getElementById('legend-width');

function updateLegendVisibility() {
  const isWidth = selColor.value === 'width';
  legendRole.style.display = isWidth ? 'none' : 'flex';
  legendWidth.style.display = isWidth ? 'flex' : 'none';
}
updateLegendVisibility();

const maxLayerIdx = Math.max(0, DATA.layer_count - 1);
rngLayer.max = String(maxLayerIdx);
rngLayer.value = String(maxLayerIdx);

function updateLabels() {
  lblLayer.textContent = `${rngLayer.value}/${maxLayerIdx}`;
  lblProg.textContent = `${(Number(rngProg.value) / 10).toFixed(0)}%`;
}
updateLabels();

rngLayer.addEventListener('input', () => { updateLabels(); requestDraw(); });
rngProg.addEventListener('input', () => { updateLabels(); requestDraw(); });
chkTravel.addEventListener('change', requestDraw);
chkBed.addEventListener('change', requestDraw);
chkIssues.addEventListener('change', requestDraw);
selColor.addEventListener('change', () => { updateLegendVisibility(); requestDraw(); });
document.getElementById('btn-reset').addEventListener('click', resetCamera);

let playing = false;
let lastFrameTime = 0;
btnPlay.addEventListener('click', () => {
  playing = !playing;
  btnPlay.textContent = playing ? 'Pause' : 'Play';
  if (playing) {
    if (Number(rngProg.value) >= 1000) rngProg.value = '0';
    lastFrameTime = performance.now();
    requestAnimationFrame(tickPlay);
  }
});

function tickPlay(now) {
  if (!playing) return;
  const dt = Math.min(0.1, (now - lastFrameTime) / 1000);
  lastFrameTime = now;
  let next = Number(rngProg.value) + dt * 140;
  if (next >= 1000) {
    next = 1000;
    playing = false;
    btnPlay.textContent = 'Play';
  }
  rngProg.value = String(Math.round(next));
  updateLabels();
  draw();
  if (playing) requestAnimationFrame(tickPlay);
}

// Canvas setup & interaction
const canvas = document.getElementById('canvas');
const ctx = canvas.getContext('2d');
let width = 1, height = 1, dpr = 1;

function resize() {
  const rect = canvas.parentElement.getBoundingClientRect();
  dpr = Math.min(window.devicePixelRatio || 1, 2);
  width = Math.max(1, rect.width);
  height = Math.max(1, rect.height);
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  requestDraw();
}
window.addEventListener('resize', resize);

// Click-to-Patch inspector state & helpers
const patchPanel = document.getElementById('patch-panel');
const patchXyzEl = document.getElementById('patch-xyz');
const patchLayerEl = document.getElementById('patch-layer');
const patchRoleEl = document.getElementById('patch-role');
const patchFidEl = document.getElementById('patch-fid');
const patchWidthEl = document.getElementById('patch-width');
const selPatchFix = document.getElementById('sel-patch-fix');
const rngPatchRadius = document.getElementById('rng-patch-radius');
const lblPatchRadius = document.getElementById('lbl-patch-radius');
const patchCliEl = document.getElementById('patch-cli');
const patchPyEl = document.getElementById('patch-py');
const btnCopyCli = document.getElementById('btn-copy-cli');
const btnCopyPy = document.getElementById('btn-copy-py');
const btnPatchClose = document.getElementById('btn-patch-close');

let pickedSpot = null;

function fmtCoord(v) {
  const n = Math.round(v * 100) / 100;
  return String(Object.is(n, -0) ? 0 : n);
}

function updatePatchCommands() {
  const r = Number(rngPatchRadius.value);
  lblPatchRadius.textContent = `${r} mm`;
  if (!pickedSpot) return;
  const x = fmtCoord(pickedSpot.xyz[0]);
  const y = fmtCoord(pickedSpot.xyz[1]);
  const z = fmtCoord(pickedSpot.xyz[2]);
  const fix = selPatchFix.value;
  patchCliEl.textContent =
    `verge patch plate.gcode.3mf --at ${x},${y},${z} --radius ${r} --fix ${fix} -o fixed.gcode.3mf`;
  patchPyEl.textContent =
    `patched, _ = prog.patch_at(${x}, ${y}, ${z}, radius=${r}, fix="${fix}")`;
}

function showPatchSpot(spot) {
  pickedSpot = spot;
  const [x, y, z] = spot.xyz;
  patchXyzEl.textContent = `(${fmtCoord(x)}, ${fmtCoord(y)}, ${fmtCoord(z)}) mm`;
  patchLayerEl.textContent = spot.layer != null ? String(spot.layer) : '—';
  patchRoleEl.textContent = spot.role || '—';
  patchFidEl.textContent = spot.feature_id || '—';
  patchFidEl.title = spot.feature_id || '';
  patchWidthEl.textContent = spot.width != null ? `${spot.width.toFixed(3)} mm` : '—';
  updatePatchCommands();
  patchPanel.classList.add('open');
  requestDraw();
}

function clearPatchSelection() {
  pickedSpot = null;
  patchPanel.classList.remove('open');
  requestDraw();
}

function selectPatchFromIssue(iss) {
  if (!iss || !iss.xyz) return;
  showPatchSpot({
    xyz: [iss.xyz[0], iss.xyz[1], iss.xyz[2]],
    layer: null,
    role: `issue:${iss.code}`,
    feature_id: iss.feature_id || null,
    width: null
  });
}

function fallbackCopy(text, onDone) {
  const ta = document.createElement('textarea');
  ta.value = text;
  ta.setAttribute('readonly', '');
  ta.style.position = 'fixed';
  ta.style.left = '-9999px';
  ta.style.top = '0';
  document.body.appendChild(ta);
  ta.select();
  try { document.execCommand('copy'); } catch (_) {}
  document.body.removeChild(ta);
  onDone();
}

function copyText(text, btn) {
  if (!text) return;
  const markCopied = () => {
    const orig = btn.dataset.origLabel || btn.textContent;
    btn.dataset.origLabel = orig;
    btn.textContent = 'Copied!';
    btn.classList.add('copied');
    clearTimeout(btn._copyTimer);
    btn._copyTimer = setTimeout(() => {
      btn.textContent = orig;
      btn.classList.remove('copied');
    }, 1400);
  };
  if (navigator.clipboard && typeof navigator.clipboard.writeText === 'function') {
    navigator.clipboard.writeText(text).then(markCopied).catch(() => fallbackCopy(text, markCopied));
  } else {
    fallbackCopy(text, markCopied);
  }
}

selPatchFix.addEventListener('change', () => { updatePatchCommands(); });
rngPatchRadius.addEventListener('input', () => { updatePatchCommands(); requestDraw(); });
btnCopyCli.addEventListener('click', () => copyText(patchCliEl.textContent, btnCopyCli));
btnCopyPy.addEventListener('click', () => copyText(patchPyEl.textContent, btnCopyPy));
btnPatchClose.addEventListener('click', clearPatchSelection);
window.addEventListener('keydown', (e) => {
  if (e.key === 'Escape' && pickedSpot) {
    clearPatchSelection();
  }
});

let dragMode = null;
let lastX = 0, lastY = 0;
let downButton = -1;
let dragDist = 0;
canvas.addEventListener('mousedown', (e) => {
  dragMode = (e.button === 2 || e.shiftKey) ? 'pan' : 'orbit';
  downButton = e.button;
  dragDist = 0;
  lastX = e.clientX; lastY = e.clientY;
});
window.addEventListener('mouseup', (e) => {
  const wasClick = dragMode !== null && downButton === 0 && dragDist < 4 && e.target === canvas;
  dragMode = null;
  downButton = -1;
  if (wasClick) {
    const rect = canvas.getBoundingClientRect();
    pickAtScreen(e.clientX - rect.left, e.clientY - rect.top);
  }
});
window.addEventListener('mousemove', (e) => {
  if (!dragMode) return;
  const dx = e.clientX - lastX;
  const dy = e.clientY - lastY;
  dragDist += Math.hypot(dx, dy);
  lastX = e.clientX; lastY = e.clientY;
  if (dragMode === 'orbit') {
    cam.yaw -= dx * 0.008;
    cam.pitch = Math.max(-1.48, Math.min(1.48, cam.pitch + dy * 0.008));
  } else {
    const scale = cam.dist * 0.0018;
    const cyaw = Math.cos(cam.yaw), syaw = Math.sin(cam.yaw);
    // Screen right in XY plane
    cam.target[0] -= (dx * -syaw) * scale;
    cam.target[1] -= (dx * cyaw) * scale;
    cam.target[2] += dy * scale;
  }
  requestDraw();
});
canvas.addEventListener('contextmenu', (e) => e.preventDefault());
canvas.addEventListener('dblclick', resetCamera);
canvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  const factor = Math.exp(e.deltaY * 0.0012);
  cam.dist = Math.max(10, Math.min(span * 20, cam.dist * factor));
  requestDraw();
}, { passive: false });

// 3D Z-up perspective projection
let drawQueued = false;
function requestDraw() {
  if (!drawQueued) {
    drawQueued = true;
    requestAnimationFrame(() => { drawQueued = false; draw(); });
  }
}

function makeProjector() {
  const cyaw = Math.cos(cam.yaw), syaw = Math.sin(cam.yaw);
  const cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
  const ex = cam.target[0] + cam.dist * cp * cyaw;
  const ey = cam.target[1] + cam.dist * cp * syaw;
  const ez = cam.target[2] + cam.dist * sp;

  // Forward (from eye to target)
  let fx = cam.target[0] - ex, fy = cam.target[1] - ey, fz = cam.target[2] - ez;
  const fl = Math.hypot(fx, fy, fz) || 1;
  fx /= fl; fy /= fl; fz /= fl;

  // Right = normalize(forward x worldUp(0,0,1))
  let rx = fy, ry = -fx, rz = 0;
  const rl = Math.hypot(rx, ry) || 1;
  rx /= rl; ry /= rl;

  // Up = right x forward
  const ux = ry * fz - rz * fy;
  const uy = rz * fx - rx * fz;
  const uz = rx * fy - ry * fx;

  const fovScale = Math.min(width, height) * 0.92;
  const halfW = width * 0.5;
  const halfH = height * 0.5;

  return function project(x, y, z) {
    const dx = x - ex, dy = y - ey, dz = z - ez;
    const depth = dx * fx + dy * fy + dz * fz;
    if (depth <= 0.5) return null;
    const sx = halfW + ((dx * rx + dy * ry + dz * rz) / depth) * fovScale;
    const sy = halfH - ((dx * ux + dy * uy + dz * uz) / depth) * fovScale;
    return [sx, sy, depth];
  };
}

function pickAtScreen(mx, my) {
  const proj = makeProjector();
  const HIT_RADIUS = 14;
  const HIT_RADIUS_SQ = HIT_RADIUS * HIT_RADIUS;
  const CORE_RADIUS_SQ = 25;

  // 1. Check visible verification issue markers first
  if (chkIssues.checked && DATA.issues.length > 0) {
    let bestIssIdx = -1;
    let bestIssDistSq = HIT_RADIUS_SQ;
    let bestIssDepth = Infinity;
    for (let i = 0; i < DATA.issues.length; i++) {
      const iss = DATA.issues[i];
      if (!iss.xyz) continue;
      const sp = proj(iss.xyz[0], iss.xyz[1], iss.xyz[2]);
      if (!sp) continue;
      const dx = mx - sp[0], dy = my - sp[1];
      const d2 = dx * dx + dy * dy;
      if (d2 <= HIT_RADIUS_SQ) {
        if (bestIssIdx < 0 || d2 < bestIssDistSq - 4 || (Math.abs(d2 - bestIssDistSq) <= 4 && sp[2] < bestIssDepth)) {
          bestIssIdx = i;
          bestIssDistSq = d2;
          bestIssDepth = sp[2];
        }
      }
    }
    if (bestIssIdx >= 0) {
      selectedIssueIdx = bestIssIdx;
      document.querySelectorAll('.issue-item').forEach((n, j) => n.classList.toggle('active', j === bestIssIdx));
      selectPatchFromIssue(DATA.issues[bestIssIdx]);
      return;
    }
  }

  // 2. Pick closest visible extruded bead segment within current layer & progress
  const maxLayer = Number(rngLayer.value);
  const showTravel = chkTravel.checked;
  const visible = [];
  for (let i = 0; i < DATA.paths.length; i++) {
    const p = DATA.paths[i];
    if (p.layer > maxLayer) continue;
    if (p.role === 'travel' && !showTravel) continue;
    visible.push(p);
  }
  const limitCount = Math.ceil(visible.length * (Number(rngProg.value) / 1000));

  let best = null;
  for (let i = 0; i < limitCount; i++) {
    const path = visible[i];
    if (path.role === 'travel') continue;
    const pts = path.pts;
    const nVerts = Math.floor(pts.length / 3);
    if (nVerts < 2) continue;
    const widths = path.widths;
    let p0 = proj(pts[0], pts[1], pts[2]);
    for (let s = 0; s < nVerts - 1; s++) {
      const i1 = (s + 1) * 3;
      const p1 = proj(pts[i1], pts[i1 + 1], pts[i1 + 2]);
      if (p0 && p1) {
        const minX = p0[0] < p1[0] ? p0[0] : p1[0];
        const maxX = p0[0] > p1[0] ? p0[0] : p1[0];
        if (mx >= minX - HIT_RADIUS && mx <= maxX + HIT_RADIUS) {
          const minY = p0[1] < p1[1] ? p0[1] : p1[1];
          const maxY = p0[1] > p1[1] ? p0[1] : p1[1];
          if (my >= minY - HIT_RADIUS && my <= maxY + HIT_RADIUS) {
            const vx = p1[0] - p0[0], vy = p1[1] - p0[1];
            const lenSq = vx * vx + vy * vy;
            let t = lenSq > 1e-9 ? ((mx - p0[0]) * vx + (my - p0[1]) * vy) / lenSq : 0;
            if (t < 0) t = 0;
            else if (t > 1) t = 1;
            const cx = p0[0] + t * vx, cy = p0[1] + t * vy;
            const d2 = (mx - cx) * (mx - cx) + (my - cy) * (my - cy);
            if (d2 <= HIT_RADIUS_SQ) {
              const depth = p0[2] + t * (p1[2] - p0[2]);
              const beats = !best
                || (d2 <= CORE_RADIUS_SQ && best.d2 <= CORE_RADIUS_SQ && depth < best.depth)
                || (d2 <= CORE_RADIUS_SQ && best.d2 > CORE_RADIUS_SQ)
                || (best.d2 > CORE_RADIUS_SQ && d2 < best.d2);
              if (beats) {
                const i0 = s * 3;
                const w = widths && widths.length > 0 ? widths[Math.min(s, widths.length - 1)] : null;
                best = {
                  d2,
                  depth,
                  xyz: [
                    pts[i0] + t * (pts[i1] - pts[i0]),
                    pts[i0 + 1] + t * (pts[i1 + 1] - pts[i0 + 1]),
                    pts[i0 + 2] + t * (pts[i1 + 2] - pts[i0 + 2])
                  ],
                  layer: path.layer,
                  role: path.role,
                  feature_id: path.feature_id || null,
                  width: w
                };
              }
            }
          }
        }
      }
      p0 = p1;
    }
  }

  if (best) {
    showPatchSpot(best);
  }
}

function drawCircle3D(proj, cx, cy, cz, radius, plane, steps) {
  ctx.beginPath();
  let started = false;
  for (let i = 0; i <= steps; i++) {
    const a = (i / steps) * Math.PI * 2;
    const ca = Math.cos(a) * radius;
    const sa = Math.sin(a) * radius;
    let x = cx, y = cy, z = cz;
    if (plane === 'xy') { x += ca; y += sa; }
    else if (plane === 'xz') { x += ca; z += sa; }
    else { y += ca; z += sa; }
    const sp = proj(x, y, z);
    if (!sp) { started = false; continue; }
    if (!started) { ctx.moveTo(sp[0], sp[1]); started = true; }
    else { ctx.lineTo(sp[0], sp[1]); }
  }
}

function drawPatchOverlay(proj) {
  if (!pickedSpot) return;
  const [px, py, pz] = pickedSpot.xyz;
  const radius = Number(rngPatchRadius.value);
  const steps = 48;

  ctx.save();
  // Translucent horizontal patch disk + crisp ring
  drawCircle3D(proj, px, py, pz, radius, 'xy', steps);
  ctx.fillStyle = 'rgba(56, 189, 248, 0.13)';
  ctx.fill();
  ctx.strokeStyle = 'rgba(56, 189, 248, 0.9)';
  ctx.lineWidth = 1.8;
  ctx.stroke();

  // Subtle vertical meridian rings to visualize the 3D spherical patch zone
  ctx.setLineDash([4, 4]);
  ctx.strokeStyle = 'rgba(56, 189, 248, 0.35)';
  ctx.lineWidth = 1.1;
  drawCircle3D(proj, px, py, pz, radius, 'xz', steps);
  ctx.stroke();
  drawCircle3D(proj, px, py, pz, radius, 'yz', steps);
  ctx.stroke();
  ctx.setLineDash([]);

  // 3D crosshair arms
  const arm = Math.max(1.5, Math.min(radius * 0.45, 5.5));
  ctx.strokeStyle = 'rgba(125, 211, 252, 0.95)';
  ctx.lineWidth = 1.6;
  ctx.shadowColor = '#38bdf8';
  ctx.shadowBlur = 8;
  drawLine3D(proj, [px - arm, py, pz], [px + arm, py, pz]);
  drawLine3D(proj, [px, py - arm, pz], [px, py + arm, pz]);
  drawLine3D(proj, [px, py, pz - arm], [px, py, pz + arm]);

  // Crisp glowing screen-space center reticle
  const sp = proj(px, py, pz);
  if (sp) {
    ctx.beginPath();
    ctx.arc(sp[0], sp[1], 7, 0, Math.PI * 2);
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.95)';
    ctx.lineWidth = 1.8;
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(sp[0], sp[1], 3.2, 0, Math.PI * 2);
    ctx.fillStyle = '#e0f2fe';
    ctx.fill();

    ctx.shadowBlur = 0;
    ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.fillStyle = '#bae6fd';
    ctx.fillText(`(${fmtCoord(px)}, ${fmtCoord(py)}, ${fmtCoord(pz)}) R=${radius}mm`, sp[0] + 11, sp[1] - 8);
  }
  ctx.restore();
}

function drawLine3D(proj, a, b) {
  const p0 = proj(a[0], a[1], a[2]);
  const p1 = proj(b[0], b[1], b[2]);
  if (!p0 || !p1) return;
  ctx.beginPath();
  ctx.moveTo(p0[0], p0[1]);
  ctx.lineTo(p1[0], p1[1]);
  ctx.stroke();
}

function draw() {
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, width, height);

  const proj = makeProjector();

  // 1. Build plate grid (Z = 0)
  if (chkBed.checked) {
    const [xmin, xmax, ymin, ymax] = DATA.bed_bounds;
    const step = Math.max(10, Math.round((xmax - xmin) / 10 / 5) * 5);
    ctx.lineWidth = 1;
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
    for (let x = Math.ceil(xmin / step) * step; x <= xmax; x += step) {
      drawLine3D(proj, [x, ymin, 0], [x, ymax, 0]);
    }
    for (let y = Math.ceil(ymin / step) * step; y <= ymax; y += step) {
      drawLine3D(proj, [xmin, y, 0], [xmax, y, 0]);
    }
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.42)';
    ctx.lineWidth = 1.4;
    drawLine3D(proj, [xmin, ymin, 0], [xmax, ymin, 0]);
    drawLine3D(proj, [xmax, ymin, 0], [xmax, ymax, 0]);
    drawLine3D(proj, [xmax, ymax, 0], [xmin, ymax, 0]);
    drawLine3D(proj, [xmin, ymax, 0], [xmin, ymin, 0]);

    // Origin XYZ triad
    const axisLen = Math.min(25, (xmax - xmin) * 0.15);
    ctx.lineWidth = 2;
    ctx.strokeStyle = '#ef4444'; drawLine3D(proj, [xmin, ymin, 0], [xmin + axisLen, ymin, 0]);
    ctx.strokeStyle = '#22c55e'; drawLine3D(proj, [xmin, ymin, 0], [xmin, ymin + axisLen, 0]);
    ctx.strokeStyle = '#3b82f6'; drawLine3D(proj, [xmin, ymin, 0], [xmin, ymin, axisLen]);
  }

  // 2. Toolpaths up to selected layer & progress
  const maxLayer = Number(rngLayer.value);
  const showTravel = chkTravel.checked;
  const visible = [];
  for (let i = 0; i < DATA.paths.length; i++) {
    const p = DATA.paths[i];
    if (p.layer > maxLayer) continue;
    if (p.role === 'travel' && !showTravel) continue;
    visible.push(p);
  }
  const limitCount = Math.ceil(visible.length * (Number(rngProg.value) / 1000));

  const colorMode = selColor.value;
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';
  for (let i = 0; i < limitCount; i++) {
    const path = visible[i];
    const pts = path.pts;
    if (pts.length < 6) continue;
    const isTop = path.layer === maxLayer;
    if (path.role === 'travel' || !path.widths || path.widths.length === 0) {
      ctx.strokeStyle = ROLE_COLORS[path.role] || ROLE_COLORS.other;
      ctx.lineWidth = path.role === 'travel' ? 0.9 : (isTop ? 2.1 : 1.35);
      ctx.globalAlpha = path.role === 'travel' ? 0.55 : (isTop ? 1.0 : 0.78);
      ctx.beginPath();
      let started = false;
      for (let k = 0; k < pts.length; k += 3) {
        const sp = proj(pts[k], pts[k + 1], pts[k + 2]);
        if (!sp) { started = false; continue; }
        if (!started) {
          ctx.moveTo(sp[0], sp[1]);
          started = true;
        } else {
          ctx.lineTo(sp[0], sp[1]);
        }
      }
      ctx.stroke();
      continue;
    }

    const baseWidth = isTop ? 2.1 : 1.35;
    const widths = path.widths;
    ctx.globalAlpha = isTop ? 1.0 : 0.78;
    const nSegs = Math.floor(pts.length / 3) - 1;
    let curW = -1;
    let started = false;
    for (let s = 0; s < nSegs; s++) {
      const w = widths[Math.min(s, widths.length - 1)];
      const p0 = proj(pts[s * 3], pts[s * 3 + 1], pts[s * 3 + 2]);
      const p1 = proj(pts[(s + 1) * 3], pts[(s + 1) * 3 + 1], pts[(s + 1) * 3 + 2]);
      if (!p0 || !p1) {
        if (started) { ctx.stroke(); started = false; curW = -1; }
        continue;
      }
      if (!started || Math.abs(w - curW) > 0.004) {
        if (started) ctx.stroke();
        curW = w;
        ctx.strokeStyle = colorMode === 'width'
          ? widthColor(w)
          : (ROLE_COLORS[path.role] || ROLE_COLORS.other);
        ctx.lineWidth = Math.max(0.6, Math.min(7.5, baseWidth * (w / 0.42)));
        ctx.beginPath();
        ctx.moveTo(p0[0], p0[1]);
        ctx.lineTo(p1[0], p1[1]);
        started = true;
      } else {
        ctx.lineTo(p1[0], p1[1]);
      }
    }
    if (started) ctx.stroke();
  }
  ctx.globalAlpha = 1.0;

  // 3. Verification issue markers
  if (chkIssues.checked && DATA.issues.length > 0) {
    for (let i = 0; i < DATA.issues.length; i++) {
      const iss = DATA.issues[i];
      if (!iss.xyz) continue;
      const sp = proj(iss.xyz[0], iss.xyz[1], iss.xyz[2]);
      if (!sp) continue;
      const isSelected = i === selectedIssueIdx;
      const r = isSelected ? 8 : 5;
      ctx.beginPath();
      ctx.arc(sp[0], sp[1], r, 0, Math.PI * 2);
      ctx.fillStyle = iss.severity === 'error' ? 'rgba(239, 68, 68, 0.88)' : 'rgba(245, 158, 11, 0.88)';
      ctx.fill();
      ctx.lineWidth = isSelected ? 2.5 : 1.5;
      ctx.strokeStyle = '#ffffff';
      ctx.stroke();
      if (isSelected) {
        ctx.font = '11px ui-monospace, monospace';
        ctx.fillStyle = '#fef2f2';
        ctx.fillText(iss.code, sp[0] + 11, sp[1] + 4);
      }
    }
  }
  // 4. Click-to-Patch 3D crosshair & spherical radius zone
  drawPatchOverlay(proj);
}

resize();
</script>
</body>
</html>
"##;
