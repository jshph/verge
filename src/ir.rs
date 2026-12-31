//! Semantic Toolpath Intermediate Representation (IR) with provenance, process recipes, and target geometry.

use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::sync::OnceLock;

use crate::machine::MachineProfile;

pub type Vec2 = [f64; 2];
pub type Vec3 = [f64; 3];

#[inline]
pub fn dist2(a: Vec2, b: Vec2) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
}

#[inline]
pub fn dist3(a: Vec3, b: Vec3) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

#[inline]
pub fn dist_xy(a: Vec3, b: Vec3) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
}

/// Semantic role of a toolpath node, used by compiler passes and physical verifiers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Role {
    OuterWall,
    InnerWall,
    Infill,
    Bridge,
    Overhang,
    Optical,
    Anchor,
    SupportFreeLedge,
    Texture,
    Skirt,
    Brim,
    Travel,
    Wipe,
    Pause,
    ToolChange,
    Macro,
}

impl Role {
    pub fn as_str(&self) -> &'static str {
        match self {
            Role::OuterWall => "outer_wall",
            Role::InnerWall => "inner_wall",
            Role::Infill => "infill",
            Role::Bridge => "bridge",
            Role::Overhang => "overhang",
            Role::Optical => "optical",
            Role::Anchor => "anchor",
            Role::SupportFreeLedge => "support_free_ledge",
            Role::Texture => "texture",
            Role::Skirt => "skirt",
            Role::Brim => "brim",
            Role::Travel => "travel",
            Role::Wipe => "wipe",
            Role::Pause => "pause",
            Role::ToolChange => "tool_change",
            Role::Macro => "macro",
        }
    }

    pub fn is_visible_surface(&self) -> bool {
        matches!(self, Role::OuterWall | Role::Optical | Role::Texture | Role::Overhang)
    }
}

/// Links every IR node (and compiled G-code line) back to semantic intent.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Provenance {
    pub feature_id: String,
    pub layer_index: Option<usize>,
    pub source_tag: String,
    pub notes: String,
}

impl Default for Provenance {
    fn default() -> Self {
        Self {
            feature_id: "default".into(),
            layer_index: None,
            source_tag: String::new(),
            notes: String::new(),
        }
    }
}

impl Provenance {
    pub fn new(feature_id: impl Into<String>, layer_index: Option<usize>) -> Self {
        Self {
            feature_id: feature_id.into(),
            layer_index,
            source_tag: String::new(),
            notes: String::new(),
        }
    }

    pub fn with_tag(mut self, tag: impl Into<String>) -> Self {
        self.source_tag = tag.into();
        self
    }
}

/// Scalar or per-segment value for line width, layer height, or print speed.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum SegmentValue {
    Scalar(f64),
    PerSegment(Vec<f64>),
}

impl SegmentValue {
    pub fn at(&self, seg_idx: usize) -> f64 {
        match self {
            SegmentValue::Scalar(v) => *v,
            SegmentValue::PerSegment(arr) => {
                if arr.is_empty() {
                    0.0
                } else {
                    arr[seg_idx.min(arr.len() - 1)]
                }
            }
        }
    }

    pub fn expand(&self, n_segments: usize) -> Vec<f64> {
        match self {
            SegmentValue::Scalar(v) => vec![*v; n_segments],
            SegmentValue::PerSegment(arr) => {
                if arr.len() == n_segments {
                    arr.clone()
                } else if arr.len() > n_segments {
                    arr[..n_segments].to_vec()
                } else {
                    let mut out = arr.clone();
                    let last = *arr.last().unwrap_or(&0.0);
                    out.resize(n_segments, last);
                    out
                }
            }
        }
    }

    pub fn mean(&self) -> f64 {
        match self {
            SegmentValue::Scalar(v) => *v,
            SegmentValue::PerSegment(arr) => {
                if arr.is_empty() {
                    0.0
                } else {
                    arr.iter().sum::<f64>() / arr.len() as f64
                }
            }
        }
    }

    pub fn scaled(&self, factor: f64, min_val: f64) -> Self {
        match self {
            SegmentValue::Scalar(v) => SegmentValue::Scalar((v * factor).max(min_val)),
            SegmentValue::PerSegment(arr) => {
                SegmentValue::PerSegment(arr.iter().map(|v| (v * factor).max(min_val)).collect())
            }
        }
    }

    pub fn reversed(&self) -> Self {
        match self {
            SegmentValue::Scalar(v) => SegmentValue::Scalar(*v),
            SegmentValue::PerSegment(arr) => {
                let mut r = arr.clone();
                r.reverse();
                SegmentValue::PerSegment(r)
            }
        }
    }
}

/// Per-path or per-segment physical process parameters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProcessRecipe {
    pub line_width: SegmentValue,
    pub layer_height: SegmentValue,
    pub print_speed: SegmentValue,
    pub travel_speed: f64,
    pub retract_distance: f64,
    pub retract_speed: f64,
    pub unretract_speed: f64,
    pub unretract_extra: f64,
    pub min_travel_for_retract: f64,
    pub wipe_distance: f64,
    pub wipe_while_retracting: bool,
    pub z_hop: f64,
    pub fan_speed: f64,
    pub fan_lead_time: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub aux_fan_speed: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chamber_fan_speed: Option<f64>,
    pub nozzle_temp: f64,
    pub bed_temp: f64,
    pub flow_ratio: f64,
    pub accel: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pressure_advance: Option<f64>,
    /// Scarf seam ramp length (mm) for closed outer walls (0.0 = disabled).
    pub scarf_seam_length: f64,
}

impl Default for ProcessRecipe {
    fn default() -> Self {
        Self {
            line_width: SegmentValue::Scalar(0.42),
            layer_height: SegmentValue::Scalar(0.20),
            print_speed: SegmentValue::Scalar(60.0),
            travel_speed: 180.0,
            retract_distance: 0.8,
            retract_speed: 35.0,
            unretract_speed: 30.0,
            unretract_extra: 0.0,
            min_travel_for_retract: 1.5,
            wipe_distance: 0.0,
            wipe_while_retracting: true,
            z_hop: 0.0,
            fan_speed: 100.0,
            fan_lead_time: 0.0,
            aux_fan_speed: None,
            chamber_fan_speed: None,
            nozzle_temp: 215.0,
            bed_temp: 60.0,
            flow_ratio: 1.0,
            accel: None,
            pressure_advance: None,
            scarf_seam_length: 0.0,
        }
    }
}

impl ProcessRecipe {
    /// Builds a `ProcessRecipe` initialized with a material's default temperatures and fan ceiling.
    pub fn for_material(mat: &crate::machine::MaterialProfile) -> Self {
        Self {
            nozzle_temp: mat.default_nozzle_temp_c,
            bed_temp: mat.default_bed_temp_c,
            fan_speed: mat.max_fan_speed_pct,
            ..Self::default()
        }
    }
}

/// Semantic functional contract declared on an extruded path for domain-specific physical verification.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum FunctionalContract {
    Airtight,
    ConductiveTrace,
    IntentionalUnderExtrusion { min_flow_ratio: f64 },
    StressAligned,
    InterlockingInterface,
}

/// Preserved native `G2`/`G3` arc span referencing a contiguous range of tessellated points
/// `[start_idx..=end_idx]` in `ExtrudePath::points` (object coordinates).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ArcSpan {
    pub start_idx: usize,
    pub end_idx: usize,
    pub cw: bool,
    pub center_xy: [f64; 2],
}

/// A 3D extruded polyline with explicit semantic role, recipe, and provenance.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ExtrudePath {
    pub points: Vec<Vec3>,
    pub role: Role,
    pub recipe: ProcessRecipe,
    pub provenance: Provenance,
    pub closed: bool,
    /// Optional per-segment target stress direction unit vectors (for anisotropic strength alignment).
    pub stress_direction: Option<Vec<Vec3>>,
    /// Functional contracts enforced by the physical verifier.
    #[serde(default)]
    pub contracts: Vec<FunctionalContract>,
    /// Optional per-point or per-segment 5-axis tool orientation unit normals.
    #[serde(default)]
    pub tool_normals: Option<Vec<Vec3>>,
    /// Optional per-segment flow multiplier (e.g., complementary scarf-seam flow taper).
    #[serde(default)]
    pub segment_flow_scale: Option<Vec<f64>>,
    /// Optional preserved native `G2`/`G3` arc spans over tessellated `points`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub arcs: Vec<ArcSpan>,
}

impl ExtrudePath {
    pub fn new(points: Vec<Vec3>, role: Role, mut recipe: ProcessRecipe, provenance: Provenance, closed: bool) -> Self {
        let mut pts = points;
        if closed && pts.len() >= 2 && dist3(pts[0], *pts.last().unwrap()) > 0.05 {
            pts.push(pts[0]);
            let n_segs = pts.len() - 1;
            for sv in [
                &mut recipe.line_width,
                &mut recipe.layer_height,
                &mut recipe.print_speed,
            ] {
                if let SegmentValue::PerSegment(arr) = sv {
                    if arr.len() == n_segs - 1 {
                        if let Some(&last) = arr.last() {
                            arr.push(last);
                        }
                    }
                }
            }
        }
        Self {
            points: pts,
            role,
            recipe,
            provenance,
            closed,
            stress_direction: None,
            contracts: Vec::new(),
            tool_normals: None,
            segment_flow_scale: None,
            arcs: Vec::new(),
        }
    }

    pub fn with_stress(mut self, stress: Vec<Vec3>) -> Self {
        self.stress_direction = Some(stress);
        self
    }

    pub fn with_contract(mut self, c: FunctionalContract) -> Self {
        self.contracts.push(c);
        self
    }

    pub fn with_normals(mut self, normals: Vec<Vec3>) -> Self {
        self.tool_normals = Some(normals);
        self
    }

    #[inline]
    pub fn start(&self) -> Vec3 {
        self.points[0]
    }

    #[inline]
    pub fn end(&self) -> Vec3 {
        *self.points.last().unwrap()
    }

    pub fn length(&self) -> f64 {
        self.points.windows(2).map(|w| dist3(w[0], w[1])).sum()
    }

    pub fn reversed(&self) -> Self {
        let mut pts = self.points.clone();
        pts.reverse();
        let mut recipe = self.recipe.clone();
        recipe.line_width = recipe.line_width.reversed();
        recipe.layer_height = recipe.layer_height.reversed();
        recipe.print_speed = recipe.print_speed.reversed();
        let stress = self.stress_direction.as_ref().map(|s| {
            let mut r = s.clone();
            r.reverse();
            r
        });
        let normals = self.tool_normals.as_ref().map(|n| {
            let mut r = n.clone();
            r.reverse();
            r
        });
        let flow_scale = self.segment_flow_scale.as_ref().map(|s| {
            let mut r = s.clone();
            r.reverse();
            r
        });
        let n_pts = self.points.len();
        let mut arcs: Vec<ArcSpan> = self
            .arcs
            .iter()
            .filter(|a| a.start_idx < a.end_idx && a.end_idx < n_pts)
            .map(|a| ArcSpan {
                start_idx: n_pts - 1 - a.end_idx,
                end_idx: n_pts - 1 - a.start_idx,
                cw: !a.cw,
                center_xy: a.center_xy,
            })
            .collect();
        arcs.reverse();
        Self {
            points: pts,
            role: self.role,
            recipe,
            provenance: self.provenance.clone(),
            closed: self.closed,
            stress_direction: stress,
            contracts: self.contracts.clone(),
            tool_normals: normals,
            segment_flow_scale: flow_scale,
            arcs,
        }
    }
}

/// An explicit non-extruding travel path, optionally with wipe-while-retracting.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TravelMove {
    pub points: Vec<Vec3>,
    pub role: Role,
    pub speed: f64,
    pub retract: bool,
    pub retract_distance: f64,
    pub retract_speed: f64,
    pub unretract_speed: f64,
    pub unretract_extra: f64,
    pub wipe_points: Option<Vec<Vec3>>,
    pub wipe_while_retracting: bool,
    pub provenance: Provenance,
}

/// Mid-print pause (e.g., insert captive M3 nuts, magnets, PCB).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PauseEvent {
    pub reason: String,
    pub park_xy: Vec2,
    pub park_z_lift: f64,
    pub message: String,
    pub provenance: Provenance,
}

/// Multi-material / AMS tool change event.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToolChangeEvent {
    pub tool_index: u8,
    pub purge_length_mm: f64,
    pub new_nozzle_temp: Option<f64>,
    pub provenance: Provenance,
}

/// Raw firmware G-code / macro escape hatch.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MacroEvent {
    pub gcode: String,
    pub comment: String,
    pub provenance: Provenance,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum IRNode {
    Extrude(ExtrudePath),
    Travel(TravelMove),
    Pause(PauseEvent),
    ToolChange(ToolChangeEvent),
    Macro(MacroEvent),
    RawPassthrough {
        lines: Vec<String>,
        label: String,
    },
}

impl IRNode {
    pub fn provenance(&self) -> &Provenance {
        static RAW_PASSTHROUGH_PROV: OnceLock<Provenance> = OnceLock::new();
        match self {
            IRNode::Extrude(p) => &p.provenance,
            IRNode::Travel(t) => &t.provenance,
            IRNode::Pause(p) => &p.provenance,
            IRNode::ToolChange(t) => &t.provenance,
            IRNode::Macro(m) => &m.provenance,
            IRNode::RawPassthrough { .. } => {
                RAW_PASSTHROUGH_PROV.get_or_init(|| Provenance::new("raw_passthrough", None))
            }
        }
    }

    pub fn role(&self) -> Role {
        match self {
            IRNode::Extrude(p) => p.role,
            IRNode::Travel(t) => t.role,
            IRNode::Pause(_) => Role::Pause,
            IRNode::ToolChange(_) => Role::ToolChange,
            IRNode::Macro(_) => Role::Macro,
            IRNode::RawPassthrough { .. } => Role::Macro,
        }
    }
}

/// XY polygon + Z range that non-extruding travels must not cross.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct KeepOutZone {
    pub name: String,
    pub polygon_xy: Vec<Vec2>,
    pub z_min: f64,
    pub z_max: f64,
}

/// External ground-truth principal stress vector field for evaluating anisotropic toolpath alignment.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum StressField {
    Uniform(Vec3),
    CantileverArch {
        length: f64,
        height: f64,
        amp: f64,
    },
}

impl StressField {
    /// Returns the normalized unit tangent of the principal stress field at 3D point `pt`.
    pub fn direction_at(&self, pt: Vec3) -> Vec3 {
        let raw = match *self {
            StressField::Uniform(v) => v,
            StressField::CantileverArch {
                length,
                height,
                amp,
            } => {
                let z_norm = if height.abs() > 1e-12 {
                    (pt[2] / height).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let half_len = 0.5 * length;
                let dz_dx = if half_len.abs() > 1e-12 {
                    let u = (pt[0] / half_len).clamp(-1.0, 1.0);
                    amp * z_norm
                        * (-0.5 * std::f64::consts::PI / half_len)
                        * (std::f64::consts::PI * u).sin()
                } else {
                    0.0
                };
                [1.0, 0.0, dz_dx]
            }
        };
        let len = (raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2]).sqrt();
        if len > 1e-12 {
            [raw[0] / len, raw[1] / len, raw[2] / len]
        } else {
            [1.0, 0.0, 0.0]
        }
    }
}

/// Target geometric specification to prevent reward hacking (e.g., 5mm stub getting 100/100).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TargetGeometry {
    /// Expected bounding box min `[x, y, z]` in mm.
    pub bbox_min: Vec3,
    /// Expected bounding box max `[x, y, z]` in mm.
    pub bbox_max: Vec3,
    /// Minimum total extruded filament length (mm) or path length (mm) expected.
    pub min_extrude_length_mm: f64,
    /// Target 3D sample points that deposited material should cover (within `coverage_radius_mm`).
    pub target_points: Vec<Vec3>,
    pub coverage_radius_mm: f64,
    /// Required semantic `feature_id`s that must appear in the program.
    pub required_features: Vec<String>,
    /// Negative-space / void 3D sample points where material must NOT be deposited.
    #[serde(default)]
    pub forbidden_points: Vec<Vec3>,
}

/// A complete semantic toolpath program targeting a `MachineProfile`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Program {
    pub nodes: Vec<IRNode>,
    pub machine: MachineProfile,
    pub keepout_zones: Vec<KeepOutZone>,
    pub metadata: HashMap<String, String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub preamble_raw: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub epilogue_raw: Option<String>,
}

impl Program {
    pub fn new(nodes: Vec<IRNode>, machine: MachineProfile) -> Self {
        Self {
            nodes,
            machine,
            keepout_zones: Vec::new(),
            metadata: HashMap::new(),
            preamble_raw: None,
            epilogue_raw: None,
        }
    }

    pub fn with_keepouts(mut self, zones: Vec<KeepOutZone>) -> Self {
        self.keepout_zones = zones;
        self
    }
}
