//! Non-planar conformal top-skin engine for curved and displaced 3D meshes.
//!
//! Turns OrcaSlicer/PrusaSlicer's planar-terraced top layers over curved or displaced
//! 3D surfaces into physically verified, nozzle-envelope-safe, structure-tensor-aligned
//! conformal toolpaths.
//!
//! Four-primitive architecture (pure Rust, zero new external dependencies):
//! 1. Pure-Rust 3MF Production Extension & binary/ASCII STL mesh loader.
//! 2. Multi-hit upward-facing spatial heightfield + morphological nozzle-envelope filter.
//! 3. Mesh-clipped progressive morphing stack with surgical terrace-cap replacement.
//! 4. Structure-tensor-aligned conformal top skin with slope-compensated bead geometry
//!    and volumetric-flow / flow-slew-safe speed scheduling.

use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::f64::consts::PI;

use crate::compiler::stadium_area_mm2;
use crate::geometry::compute_wipe_points;
use crate::ir::{
    ExtrudePath, IRNode, ProcessRecipe, Program, Provenance, Role, SegmentValue, TravelMove, Vec2,
    Vec3, dist2, dist3,
};
use crate::machine::{MachineProfile, PrintheadEnvelope};

// ============================================================================
// Primitive 1: Pure-Rust 3MF Production Extension & STL Mesh Loader
// ============================================================================

/// A 3D triangle soup in millimeters.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TriangleMesh {
    pub triangles: Vec<[Vec3; 3]>,
}

impl TriangleMesh {
    /// Axis-aligned bounding box `(min_xyz, max_xyz)` of all vertices, or `None` if empty.
    pub fn bounds(&self) -> Option<(Vec3, Vec3)> {
        if self.triangles.is_empty() {
            return None;
        }
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        let mut any = false;
        for tri in &self.triangles {
            for &v in tri {
                if v[0].is_finite() && v[1].is_finite() && v[2].is_finite() {
                    any = true;
                    for d in 0..3 {
                        lo[d] = lo[d].min(v[d]);
                        hi[d] = hi[d].max(v[d]);
                    }
                }
            }
        }
        if any { Some((lo, hi)) } else { None }
    }

    /// Translate all vertices in-place by `delta`.
    pub fn translate(&mut self, delta: Vec3) {
        for tri in &mut self.triangles {
            for v in tri.iter_mut() {
                v[0] += delta[0];
                v[1] += delta[1];
                v[2] += delta[2];
            }
        }
    }
}

/// Identity 3MF 12-float affine matrix:
/// `[m00, m01, m02, m10, m11, m12, m20, m21, m22, tx, ty, tz]`.
const IDENTITY_3MF: [f64; 12] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0];

#[inline]
fn apply_3mf_transform(p: Vec3, m: &[f64; 12]) -> Vec3 {
    [
        p[0] * m[0] + p[1] * m[3] + p[2] * m[6] + m[9],
        p[0] * m[1] + p[1] * m[4] + p[2] * m[7] + m[10],
        p[0] * m[2] + p[1] * m[5] + p[2] * m[8] + m[11],
    ]
}

/// Compose two 3MF row-vector affine transforms so `compose(outer, inner)(p) == outer(inner(p))`.
fn compose_3mf_transform(outer: &[f64; 12], inner: &[f64; 12]) -> [f64; 12] {
    // Row-vector convention: p' = p * A + t.
    // outer(inner(p)) = (p * A_in + t_in) * A_out + t_out
    //                 = p * (A_in * A_out) + (t_in * A_out + t_out).
    let mut out = [0.0; 12];
    for r in 0..3 {
        for c in 0..3 {
            out[r * 3 + c] = inner[r * 3] * outer[c]
                + inner[r * 3 + 1] * outer[3 + c]
                + inner[r * 3 + 2] * outer[6 + c];
        }
    }
    for c in 0..3 {
        out[9 + c] = inner[9] * outer[c]
            + inner[10] * outer[3 + c]
            + inner[11] * outer[6 + c]
            + outer[9 + c];
    }
    out
}

fn parse_3mf_transform(s: &str) -> Result<[f64; 12], String> {
    let vals: Vec<f64> = s
        .split_whitespace()
        .map(|tok| {
            let v = tok
                .parse::<f64>()
                .map_err(|_| format!("Invalid float '{tok}' in 3MF transform attribute"))?;
            if !v.is_finite() {
                return Err(format!("Non-finite float '{tok}' in 3MF transform attribute"));
            }
            Ok(v)
        })
        .collect::<Result<Vec<_>, _>>()?;
    if vals.len() != 12 {
        return Err(format!(
            "Expected 12 floats in 3MF transform attribute, found {}",
            vals.len()
        ));
    }
    let mut arr = [0.0; 12];
    arr.copy_from_slice(&vals);
    Ok(arr)
}

fn unit_scale_to_mm(unit: &str) -> Result<f64, String> {
    match unit.trim().to_ascii_lowercase().as_str() {
        "millimeter" | "millimeters" | "mm" => Ok(1.0),
        "micron" | "microns" => Ok(0.001),
        "centimeter" | "centimeters" | "cm" => Ok(10.0),
        "meter" | "meters" | "m" => Ok(1000.0),
        "inch" | "inches" | "in" => Ok(25.4),
        "foot" | "feet" | "ft" => Ok(304.8),
        other => Err(format!("Unsupported 3MF model unit '{other}'")),
    }
}

#[derive(Debug, Clone)]
struct XmlComponentRef {
    object_id: String,
    path: Option<String>,
    transform: [f64; 12],
}

#[derive(Debug, Clone, Default)]
struct XmlObject {
    vertices: Vec<Vec3>,
    triangles: Vec<[usize; 3]>,
    components: Vec<XmlComponentRef>,
    /// True for non-part 3MF objects (`type="support"` or `type="other"`).
    skip: bool,
}

#[derive(Debug, Clone)]
struct Parsed3mfModel {
    unit_scale: f64,
    objects: HashMap<String, XmlObject>,
    object_order: Vec<String>,
    build_items: Vec<XmlComponentRef>,
}

impl Default for Parsed3mfModel {
    fn default() -> Self {
        Self {
            unit_scale: 1.0,
            objects: HashMap::new(),
            object_order: Vec::new(),
            build_items: Vec::new(),
        }
    }
}

/// Normalize a 3MF internal model path (e.g. `"/3D/Objects/obj.model"` -> `"3D/Objects/obj.model"`).
fn normalize_3mf_path(p: &str) -> String {
    p.trim().trim_start_matches('/').replace('\\', "/")
}

/// Strip XML namespace prefix (`"p:path"` -> `"path"`).
#[inline]
fn xml_local_name(name: &str) -> &str {
    match name.rsplit_once(':') {
        Some((_, local)) => local,
        None => name,
    }
}

/// Parse attributes from the inside of an XML start/empty tag (after the tag name).
fn parse_xml_attrs(attr_str: &str) -> Vec<(&str, &str)> {
    let bytes = attr_str.as_bytes();
    let n = bytes.len();
    let mut i = 0;
    let mut out = Vec::new();

    while i < n {
        while i < n && (bytes[i].is_ascii_whitespace() || bytes[i] == b'/') {
            i += 1;
        }
        if i >= n {
            break;
        }
        let key_start = i;
        while i < n && !bytes[i].is_ascii_whitespace() && bytes[i] != b'=' && bytes[i] != b'/' {
            i += 1;
        }
        let key = &attr_str[key_start..i];
        while i < n && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= n || bytes[i] != b'=' {
            continue;
        }
        i += 1; // skip '='
        while i < n && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= n {
            break;
        }
        let quote = bytes[i];
        if quote == b'"' || quote == b'\'' {
            i += 1;
            let val_start = i;
            while i < n && bytes[i] != quote {
                i += 1;
            }
            let val = &attr_str[val_start..i];
            if i < n {
                i += 1; // skip closing quote
            }
            out.push((key, val));
        } else {
            let val_start = i;
            while i < n && !bytes[i].is_ascii_whitespace() && bytes[i] != b'/' {
                i += 1;
            }
            out.push((key, &attr_str[val_start..i]));
        }
    }
    out
}

fn find_attr<'a>(attrs: &[(&'a str, &'a str)], local_key: &str) -> Option<&'a str> {
    for &(k, v) in attrs {
        if xml_local_name(k).eq_ignore_ascii_case(local_key) {
            return Some(v);
        }
    }
    None
}

/// Defensive pure-Rust scanner for a 3MF `.model` XML document.
fn parse_3mf_model_xml(xml: &str) -> Result<Parsed3mfModel, String> {
    let bytes = xml.as_bytes();
    let n = bytes.len();
    let mut i = 0;

    let mut model = Parsed3mfModel::default();
    let mut cur_object_id: Option<String> = None;
    let mut in_build = false;

    while i < n {
        let Some(rel_lt) = xml[i..].find('<') else {
            break;
        };
        i += rel_lt;

        // Skip XML comments `<!-- ... -->`
        if xml[i..].starts_with("<!--") {
            if let Some(end_c) = xml[i + 4..].find("-->") {
                i += 4 + end_c + 3;
                continue;
            } else {
                break;
            }
        }
        // Skip processing instructions `<? ... ?>` or declarations `<! ... >`
        if xml[i..].starts_with("<?") {
            if let Some(end_pi) = xml[i + 2..].find("?>") {
                i += 2 + end_pi + 2;
                continue;
            } else {
                break;
            }
        }
        if xml[i..].starts_with("<!") {
            if let Some(end_d) = xml[i + 2..].find('>') {
                i += 2 + end_d + 1;
                continue;
            } else {
                break;
            }
        }

        // Find matching '>' outside quotes
        let tag_start = i + 1;
        let mut j = tag_start;
        let mut quote: u8 = 0;
        while j < n {
            let b = bytes[j];
            if quote != 0 {
                if b == quote {
                    quote = 0;
                }
            } else if b == b'"' || b == b'\'' {
                quote = b;
            } else if b == b'>' {
                break;
            }
            j += 1;
        }
        if j >= n {
            break;
        }
        let raw_tag = xml[tag_start..j].trim();
        i = j + 1;

        if raw_tag.is_empty() {
            continue;
        }

        if let Some(close_name) = raw_tag.strip_prefix('/') {
            let local = xml_local_name(close_name.trim());
            if local.eq_ignore_ascii_case("object") {
                cur_object_id = None;
            } else if local.eq_ignore_ascii_case("build") {
                in_build = false;
            }
            continue;
        }

        let self_closing = raw_tag.ends_with('/');
        let tag_body = raw_tag.trim_end_matches('/').trim();
        let name_end = tag_body
            .find(|c: char| c.is_ascii_whitespace())
            .unwrap_or(tag_body.len());
        let tag_name = xml_local_name(&tag_body[..name_end]);
        let attr_str = &tag_body[name_end..];

        if tag_name.eq_ignore_ascii_case("model") {
            let attrs = parse_xml_attrs(attr_str);
            if let Some(u) = find_attr(&attrs, "unit") {
                model.unit_scale = unit_scale_to_mm(u)?;
            }
        } else if tag_name.eq_ignore_ascii_case("object") {
            let attrs = parse_xml_attrs(attr_str);
            if let Some(id) = find_attr(&attrs, "id") {
                let id_str = id.to_string();
                let skip = find_attr(&attrs, "type").is_some_and(|t| {
                    t.eq_ignore_ascii_case("support") || t.eq_ignore_ascii_case("other")
                });
                if !model.objects.contains_key(&id_str) {
                    model.object_order.push(id_str.clone());
                    let mut obj = XmlObject::default();
                    obj.skip = skip;
                    model.objects.insert(id_str.clone(), obj);
                } else if let Some(obj) = model.objects.get_mut(&id_str) {
                    obj.skip = skip;
                }
                if !self_closing {
                    cur_object_id = Some(id_str);
                }
            }
        } else if tag_name.eq_ignore_ascii_case("vertex") {
            if let Some(ref oid) = cur_object_id {
                let attrs = parse_xml_attrs(attr_str);
                if let (Some(xs), Some(ys), Some(zs)) = (
                    find_attr(&attrs, "x"),
                    find_attr(&attrs, "y"),
                    find_attr(&attrs, "z"),
                ) {
                    let x = xs
                        .parse::<f64>()
                        .map_err(|_| format!("Invalid vertex x='{xs}'"))?;
                    let y = ys
                        .parse::<f64>()
                        .map_err(|_| format!("Invalid vertex y='{ys}'"))?;
                    let z = zs
                        .parse::<f64>()
                        .map_err(|_| format!("Invalid vertex z='{zs}'"))?;
                    if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                        return Err(format!("Non-finite 3MF vertex ({xs}, {ys}, {zs})"));
                    }
                    let s = model.unit_scale;
                    if let Some(obj) = model.objects.get_mut(oid) {
                        obj.vertices.push([x * s, y * s, z * s]);
                    }
                }
            }
        } else if tag_name.eq_ignore_ascii_case("triangle") {
            if let Some(ref oid) = cur_object_id {
                let attrs = parse_xml_attrs(attr_str);
                if let (Some(v1s), Some(v2s), Some(v3s)) = (
                    find_attr(&attrs, "v1"),
                    find_attr(&attrs, "v2"),
                    find_attr(&attrs, "v3"),
                ) {
                    let v1 = v1s
                        .parse::<usize>()
                        .map_err(|_| format!("Invalid triangle v1='{v1s}'"))?;
                    let v2 = v2s
                        .parse::<usize>()
                        .map_err(|_| format!("Invalid triangle v2='{v2s}'"))?;
                    let v3 = v3s
                        .parse::<usize>()
                        .map_err(|_| format!("Invalid triangle v3='{v3s}'"))?;
                    if let Some(obj) = model.objects.get_mut(oid) {
                        obj.triangles.push([v1, v2, v3]);
                    }
                }
            }
        } else if tag_name.eq_ignore_ascii_case("component") {
            if let Some(ref oid) = cur_object_id {
                let attrs = parse_xml_attrs(attr_str);
                if let Some(comp_id) = find_attr(&attrs, "objectid") {
                    let path = find_attr(&attrs, "path").map(normalize_3mf_path);
                    let mut transform = match find_attr(&attrs, "transform") {
                        Some(ts) => parse_3mf_transform(ts)?,
                        None => IDENTITY_3MF,
                    };
                    transform[9] *= model.unit_scale;
                    transform[10] *= model.unit_scale;
                    transform[11] *= model.unit_scale;
                    if let Some(obj) = model.objects.get_mut(oid) {
                        obj.components.push(XmlComponentRef {
                            object_id: comp_id.to_string(),
                            path,
                            transform,
                        });
                    }
                }
            }
        } else if tag_name.eq_ignore_ascii_case("build") {
            if !self_closing {
                in_build = true;
            }
        } else if tag_name.eq_ignore_ascii_case("item") && in_build {
            let attrs = parse_xml_attrs(attr_str);
            if let Some(item_id) = find_attr(&attrs, "objectid") {
                let path = find_attr(&attrs, "path").map(normalize_3mf_path);
                let mut transform = match find_attr(&attrs, "transform") {
                    Some(ts) => parse_3mf_transform(ts)?,
                    None => IDENTITY_3MF,
                };
                transform[9] *= model.unit_scale;
                transform[10] *= model.unit_scale;
                transform[11] *= model.unit_scale;
                model.build_items.push(XmlComponentRef {
                    object_id: item_id.to_string(),
                    path,
                    transform,
                });
            }
        }
    }

    Ok(model)
}

fn emit_3mf_object(
    model_key: &str,
    object_id: &str,
    xform: &[f64; 12],
    models: &HashMap<String, Parsed3mfModel>,
    out: &mut Vec<[Vec3; 3]>,
    depth: usize,
) -> Result<(), String> {
    if depth > 32 {
        return Err("3MF component recursion depth exceeded 32 (possible cycle)".into());
    }
    let resolved_key = if models.contains_key(model_key) {
        model_key
    } else if model_key.eq_ignore_ascii_case("3D/3dmodel.model") {
        "__root__"
    } else {
        model_key
    };
    let model = models
        .get(resolved_key)
        .ok_or_else(|| format!("Referenced 3MF model '{model_key}' not found"))?;
    let obj = model.objects.get(object_id).ok_or_else(|| {
        format!("Referenced 3MF object id='{object_id}' not found in '{model_key}'")
    })?;
    if obj.skip {
        return Ok(());
    }

    // Preserve outward winding under mirrored transforms (det < 0) by swapping p2 and p3.
    let det3 = xform[0] * (xform[4] * xform[8] - xform[5] * xform[7])
        - xform[1] * (xform[3] * xform[8] - xform[5] * xform[6])
        + xform[2] * (xform[3] * xform[7] - xform[4] * xform[6]);
    let flip_winding = det3 < 0.0;

    for &[v1, v2, v3] in &obj.triangles {
        if v1 >= obj.vertices.len() || v2 >= obj.vertices.len() || v3 >= obj.vertices.len() {
            return Err(format!(
                "3MF triangle vertex index ({v1}, {v2}, {v3}) out of bounds (len={})",
                obj.vertices.len()
            ));
        }
        let p1 = apply_3mf_transform(obj.vertices[v1], xform);
        let p2 = apply_3mf_transform(obj.vertices[v2], xform);
        let p3 = apply_3mf_transform(obj.vertices[v3], xform);
        if flip_winding {
            out.push([p1, p3, p2]);
        } else {
            out.push([p1, p2, p3]);
        }
    }

    for comp in &obj.components {
        let target_model = comp.path.as_deref().unwrap_or(resolved_key);
        let combined = compose_3mf_transform(xform, &comp.transform);
        emit_3mf_object(target_model, &comp.object_id, &combined, models, out, depth + 1)?;
    }

    Ok(())
}

/// Load a `TriangleMesh` from a 3MF root model XML and optional Production Extension
/// external object model XMLs (`path -> xml`).
pub fn load_mesh_from_3mf_xml(
    root_model_xml: &str,
    object_models: &BTreeMap<String, String>,
) -> Result<TriangleMesh, String> {
    const ROOT_KEY: &str = "__root__";
    let mut parsed_models: HashMap<String, Parsed3mfModel> = HashMap::new();
    let root = parse_3mf_model_xml(root_model_xml)?;
    parsed_models.insert(ROOT_KEY.to_string(), root);

    for (raw_path, xml) in object_models {
        let norm = normalize_3mf_path(raw_path);
        let parsed = parse_3mf_model_xml(xml)?;
        parsed_models.insert(norm, parsed);
    }

    let mut triangles = Vec::new();
    let root_items: Vec<XmlComponentRef> = parsed_models[ROOT_KEY].build_items.clone();

    if !root_items.is_empty() {
        for item in &root_items {
            let target_model = item.path.as_deref().unwrap_or(ROOT_KEY);
            emit_3mf_object(
                target_model,
                &item.object_id,
                &item.transform,
                &parsed_models,
                &mut triangles,
                0,
            )?;
        }
    } else {
        // Fallback when `<build>` is omitted: emit all mesh objects in root model.
        let root_order = parsed_models[ROOT_KEY].object_order.clone();
        for oid in &root_order {
            emit_3mf_object(
                ROOT_KEY,
                oid,
                &IDENTITY_3MF,
                &parsed_models,
                &mut triangles,
                0,
            )?;
        }
    }

    if triangles.is_empty() {
        return Err("3MF XML contained no triangles".into());
    }

    Ok(TriangleMesh { triangles })
}

fn parse_ascii_stl(text: &str) -> Result<TriangleMesh, String> {
    let mut triangles = Vec::new();
    let mut verts: [Vec3; 3] = [[0.0; 3]; 3];
    let mut v_count = 0usize;

    for line in text.lines() {
        let trimmed = line.trim();
        let mut iter = trimmed.split_whitespace();
        let Some(first) = iter.next() else {
            continue;
        };
        if first.eq_ignore_ascii_case("vertex") {
            let xs = iter.next().ok_or("Incomplete ASCII STL vertex (missing x)")?;
            let ys = iter.next().ok_or("Incomplete ASCII STL vertex (missing y)")?;
            let zs = iter.next().ok_or("Incomplete ASCII STL vertex (missing z)")?;
            let x = xs
                .parse::<f64>()
                .map_err(|_| format!("Invalid ASCII STL vertex x='{xs}'"))?;
            let y = ys
                .parse::<f64>()
                .map_err(|_| format!("Invalid ASCII STL vertex y='{ys}'"))?;
            let z = zs
                .parse::<f64>()
                .map_err(|_| format!("Invalid ASCII STL vertex z='{zs}'"))?;
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                return Err("ASCII STL contains non-finite vertex coordinate".into());
            }
            verts[v_count] = [x, y, z];
            v_count += 1;
            if v_count == 3 {
                triangles.push(verts);
                v_count = 0;
            }
        }
    }

    if triangles.is_empty() {
        return Err("ASCII STL contained no triangles".into());
    }
    Ok(TriangleMesh { triangles })
}

fn parse_binary_stl(bytes: &[u8]) -> Result<TriangleMesh, String> {
    if bytes.len() < 84 {
        return Err("Binary STL shorter than 84-byte header".into());
    }
    let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
    let expected = 84usize
        .checked_add(count.checked_mul(50).ok_or("Binary STL triangle count overflow")?)
        .ok_or("Binary STL size overflow")?;
    if bytes.len() < expected || count == 0 {
        return Err(format!(
            "Binary STL size mismatch: len={} bytes, expected {} for {} triangles",
            bytes.len(),
            expected,
            count
        ));
    }

    let mut triangles = Vec::with_capacity(count);
    let mut off = 84usize;
    for _ in 0..count {
        // Skip 12-byte facet normal
        off += 12;
        let mut tri = [[0.0; 3]; 3];
        for v in &mut tri {
            for coord in v.iter_mut() {
                let val = f32::from_le_bytes([
                    bytes[off],
                    bytes[off + 1],
                    bytes[off + 2],
                    bytes[off + 3],
                ]) as f64;
                if !val.is_finite() {
                    return Err("Binary STL contains non-finite vertex coordinate".into());
                }
                *coord = val;
                off += 4;
            }
        }
        // Skip 2-byte attribute byte count
        off += 2;
        triangles.push(tri);
    }

    Ok(TriangleMesh { triangles })
}

/// Load a `TriangleMesh` from either binary or ASCII STL bytes.
pub fn load_mesh_from_stl_bytes(bytes: &[u8]) -> Result<TriangleMesh, String> {
    if bytes.is_empty() {
        return Err("STL buffer is empty".into());
    }

    // Check for exact binary STL length first (handles binary STLs whose 80-byte header starts with "solid").
    if bytes.len() >= 84 {
        let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
        if let Some(expected) = count.checked_mul(50).and_then(|n| n.checked_add(84)) {
            if count > 0 && expected == bytes.len() {
                return parse_binary_stl(bytes);
            }
        }
    }

    // Try ASCII STL if UTF-8 and looks like text.
    if let Ok(text) = std::str::from_utf8(bytes) {
        if text.trim_start().len() >= 5
            && text.trim_start()[..5].eq_ignore_ascii_case("solid")
        {
            if let Ok(mesh) = parse_ascii_stl(text) {
                return Ok(mesh);
            }
        }
    }

    // Fallback to binary STL (handles files with trailing padding bytes).
    parse_binary_stl(bytes)
}

// ============================================================================
// Primitive 2, 3, 4: Conformal Top-Skin Configuration & Report
// ============================================================================

/// Configuration for the non-planar conformal top-skin engine.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConformalOptions {
    /// Maximum upward-facing surface slope (degrees from horizontal) eligible for conformal skinning.
    pub max_slope_deg: f64,
    /// Maximum peak-to-valley relief depth (mm) for a single conformal region.
    pub max_relief_mm: f64,
    /// Spatial heightfield grid resolution (mm).
    pub grid_step_mm: f64,
    /// Maximum XY segment length (mm) for subdivided conformal paths.
    pub max_seg_len_mm: f64,
    /// Number of full-density conformal top skin layers printed above the morphing stack.
    pub skin_layers: usize,
    /// Automatically translate the mesh in XY when dimensions match and only a constant bed offset exists.
    pub allow_xy_auto_align: bool,
}

impl Default for ConformalOptions {
    fn default() -> Self {
        Self {
            max_slope_deg: 35.0,
            max_relief_mm: 4.0,
            grid_step_mm: 0.30,
            max_seg_len_mm: 0.65,
            skin_layers: 2,
            allow_xy_auto_align: true,
        }
    }
}

/// Summary metrics emitted by `apply_conformal_top_skin`.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ConformalReport {
    pub mesh_triangles: usize,
    pub aligned_offset_xy: [f64; 2],
    pub relief_depth_mm: f64,
    pub morph_layers: usize,
    pub conformal_paths_added: usize,
    pub terrace_paths_replaced: usize,
    pub dominant_angle_deg: f64,
    pub anisotropy: f64,
    pub nozzle_clipped_cells: usize,
}

// ============================================================================
// Internal Spatial Grid & Region Helpers
// ============================================================================

struct HeightfieldGrid {
    x_min: f64,
    y_min: f64,
    step: f64,
    nx: usize,
    ny: usize,
    /// Sorted ascending upward-facing Z hits per cell (deduped within 0.03 mm).
    upward_hits: Vec<Vec<f64>>,
    /// Global max obstacle Z across all triangles (used for tall-rim detection).
    obstacle_max_z: Vec<f64>,
}

impl HeightfieldGrid {
    fn new(bounds_min: Vec3, bounds_max: Vec3, step: f64) -> Self {
        let pad = 2.0 * step;
        let x_min = bounds_min[0] - pad;
        let y_min = bounds_min[1] - pad;
        let x_max = bounds_max[0] + pad;
        let y_max = bounds_max[1] + pad;
        let nx = (((x_max - x_min) / step).ceil() as usize + 1).max(4);
        let ny = (((y_max - y_min) / step).ceil() as usize + 1).max(4);
        Self {
            x_min,
            y_min,
            step,
            nx,
            ny,
            upward_hits: vec![Vec::new(); nx * ny],
            obstacle_max_z: vec![f64::NEG_INFINITY; nx * ny],
        }
    }

    #[inline]
    fn cell_center(&self, ix: usize, iy: usize) -> (f64, f64) {
        (
            self.x_min + (ix as f64 + 0.5) * self.step,
            self.y_min + (iy as f64 + 0.5) * self.step,
        )
    }

    #[inline]
    fn xy_to_cell(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        let fx = (x - self.x_min) / self.step;
        let fy = (y - self.y_min) / self.step;
        if fx < 0.0 || fy < 0.0 {
            return None;
        }
        let ix = fx.floor() as usize;
        let iy = fy.floor() as usize;
        if ix < self.nx && iy < self.ny {
            Some((ix, iy))
        } else {
            None
        }
    }

    fn stamp_obstacle_edge(&mut self, a: Vec3, b: Vec3) {
        let len_xy = (b[0] - a[0]).hypot(b[1] - a[1]);
        let steps = ((len_xy / (self.step * 0.5)).ceil() as usize).max(1);
        for s in 0..=steps {
            let t = s as f64 / steps as f64;
            let x = a[0] + t * (b[0] - a[0]);
            let y = a[1] + t * (b[1] - a[1]);
            let z = a[2] + t * (b[2] - a[2]);
            if let Some((ix, iy)) = self.xy_to_cell(x, y) {
                let idx = iy * self.nx + ix;
                if z > self.obstacle_max_z[idx] {
                    self.obstacle_max_z[idx] = z;
                }
            }
        }
    }

    fn rasterize_mesh(&mut self, mesh: &TriangleMesh, cos_max_slope: f64) {
        for tri in &mesh.triangles {
            let [v0, v1, v2] = *tri;
            // Always stamp edges into obstacle grid so vertical walls are captured.
            self.stamp_obstacle_edge(v0, v1);
            self.stamp_obstacle_edge(v1, v2);
            self.stamp_obstacle_edge(v2, v0);

            let e1 = [v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]];
            let e2 = [v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]];
            let nx_v = e1[1] * e2[2] - e1[2] * e2[1];
            let ny_v = e1[2] * e2[0] - e1[0] * e2[2];
            let nz_v = e1[0] * e2[1] - e1[1] * e2[0];
            let n_len = (nx_v * nx_v + ny_v * ny_v + nz_v * nz_v).sqrt();
            if n_len < 1e-12 {
                continue;
            }
            let unit_nz = nz_v / n_len;

            // Signed 2x XY area for barycentric coordinates
            let det = (v1[0] - v0[0]) * (v2[1] - v0[1]) - (v2[0] - v0[0]) * (v1[1] - v0[1]);
            if det.abs() < 1e-10 {
                continue;
            }
            let inv_det = 1.0 / det;
            let is_upward = unit_nz >= cos_max_slope;

            let min_x = v0[0].min(v1[0]).min(v2[0]);
            let max_x = v0[0].max(v1[0]).max(v2[0]);
            let min_y = v0[1].min(v1[1]).min(v2[1]);
            let max_y = v0[1].max(v1[1]).max(v2[1]);

            let ix0 = (((min_x - self.x_min) / self.step).floor() as isize).clamp(0, self.nx as isize - 1) as usize;
            let ix1 = (((max_x - self.x_min) / self.step).ceil() as isize).clamp(0, self.nx as isize - 1) as usize;
            let iy0 = (((min_y - self.y_min) / self.step).floor() as isize).clamp(0, self.ny as isize - 1) as usize;
            let iy1 = (((max_y - self.y_min) / self.step).ceil() as isize).clamp(0, self.ny as isize - 1) as usize;

            for iy in iy0..=iy1 {
                let cy = self.y_min + (iy as f64 + 0.5) * self.step;
                for ix in ix0..=ix1 {
                    let cx = self.x_min + (ix as f64 + 0.5) * self.step;
                    let u = ((cx - v0[0]) * (v2[1] - v0[1]) - (v2[0] - v0[0]) * (cy - v0[1])) * inv_det;
                    let v = ((v1[0] - v0[0]) * (cy - v0[1]) - (cx - v0[0]) * (v1[1] - v0[1])) * inv_det;
                    let w = 1.0 - u - v;
                    if u >= -1e-6 && v >= -1e-6 && w >= -1e-6 {
                        let z = w * v0[2] + u * v1[2] + v * v2[2];
                        let idx = iy * self.nx + ix;
                        if z > self.obstacle_max_z[idx] {
                            self.obstacle_max_z[idx] = z;
                        }
                        if is_upward {
                            insert_sorted_z_hit(&mut self.upward_hits[idx], z);
                        }
                    }
                }
            }
        }
    }
}

fn insert_sorted_z_hit(hits: &mut Vec<f64>, z: f64) {
    for existing in hits.iter_mut() {
        if (*existing - z).abs() <= 0.03 {
            if z > *existing {
                *existing = z;
            }
            return;
        }
    }
    let pos = hits.partition_point(|&v| v < z);
    hits.insert(pos, z);
}

/// A connected upward-facing non-planar surface component extracted from the multi-hit grid.
struct SurfaceRegion {
    /// Morphologically nozzle-envelope filtered printable Z (`f64::NAN` outside component).
    z_printable: Vec<f64>,
    z_min: f64,
    z_max: f64,
    relief: f64,
    cell_count: usize,
    nozzle_clipped_cells: usize,
}

/// Extract connected upward-facing surface components from the multi-hit heightfield.
fn extract_surface_regions(
    grid: &HeightfieldGrid,
    mesh: &TriangleMesh,
    machine: &MachineProfile,
    options: &ConformalOptions,
) -> Vec<SurfaceRegion> {
    let n_cells = grid.nx * grid.ny;
    let mut visited: Vec<Vec<bool>> = grid
        .upward_hits
        .iter()
        .map(|hits| vec![false; hits.len()])
        .collect();

    let z_link_tol = (grid.step * options.max_slope_deg.to_radians().tan() * 2.0).max(0.35);
    let mut regions = Vec::new();
    let mut queue: VecDeque<(usize, usize, usize)> = VecDeque::new();

    for start_iy in 0..grid.ny {
        for start_ix in 0..grid.nx {
            let start_c = start_iy * grid.nx + start_ix;
            for start_h in 0..grid.upward_hits[start_c].len() {
                if visited[start_c][start_h] {
                    continue;
                }
                visited[start_c][start_h] = true;
                queue.clear();
                queue.push_back((start_ix, start_iy, start_h));

                let mut comp_cells: Vec<(usize, f64)> = Vec::new();
                while let Some((ix, iy, h_idx)) = queue.pop_front() {
                    let c_idx = iy * grid.nx + ix;
                    let z_cur = grid.upward_hits[c_idx][h_idx];
                    comp_cells.push((c_idx, z_cur));

                    let dirs: [(isize, isize); 4] = [(-1, 0), (1, 0), (0, -1), (0, 1)];
                    for (dx, dy) in dirs {
                        let nx_i = ix as isize + dx;
                        let ny_i = iy as isize + dy;
                        if nx_i < 0
                            || nx_i >= grid.nx as isize
                            || ny_i < 0
                            || ny_i >= grid.ny as isize
                        {
                            continue;
                        }
                        let n_ix = nx_i as usize;
                        let n_iy = ny_i as usize;
                        let n_c = n_iy * grid.nx + n_ix;
                        for nh in 0..grid.upward_hits[n_c].len() {
                            if visited[n_c][nh] {
                                continue;
                            }
                            let z_nbr = grid.upward_hits[n_c][nh];
                            if (z_nbr - z_cur).abs() <= z_link_tol {
                                visited[n_c][nh] = true;
                                queue.push_back((n_ix, n_iy, nh));
                            }
                        }
                    }
                }

                let mut z_raw = vec![f64::NAN; n_cells];
                let mut z_min = f64::INFINITY;
                let mut z_max = f64::NEG_INFINITY;
                let mut cell_count = 0usize;
                for (c_idx, z) in comp_cells {
                    if z_raw[c_idx].is_nan() {
                        z_raw[c_idx] = z;
                        cell_count += 1;
                    } else {
                        z_raw[c_idx] = z_raw[c_idx].max(z);
                    }
                    z_min = z_min.min(z);
                    z_max = z_max.max(z);
                }

                let area = cell_count as f64 * grid.step * grid.step;
                let relief = z_max - z_min;
                if relief <= 0.08 || relief > options.max_relief_mm || area < 4.0 {
                    continue;
                }

                // Build Z-band-scoped obstacle heightfield for this component so tall rims
                // crossing [z_min, z_max] create clearance ramps, while overhanging roofs
                // strictly above `z_max + 0.35` are excluded.
                let local_obs_z = build_local_obstacle_grid(grid, mesh, z_min, z_max);

                // Apply morphological nozzle-envelope upper filter.
                let (z_printable, nozzle_clipped_cells) = apply_nozzle_envelope_filter(
                    grid,
                    &z_raw,
                    &local_obs_z,
                    z_max,
                    &machine.printhead,
                    machine.nozzle_diameter,
                );

                let mut p_min = f64::INFINITY;
                let mut p_max = f64::NEG_INFINITY;
                for &zp in &z_printable {
                    if zp.is_finite() {
                        p_min = p_min.min(zp);
                        p_max = p_max.max(zp);
                    }
                }
                let p_relief = (p_max - p_min).max(0.0);
                if p_relief <= 0.08 || p_relief > options.max_relief_mm {
                    continue;
                }

                regions.push(SurfaceRegion {
                    z_printable,
                    z_min: p_min,
                    z_max: p_max,
                    relief: p_relief,
                    cell_count,
                    nozzle_clipped_cells,
                });
            }
        }
    }

    // Sort regions bottom-up by z_max so lower shelves are processed before upper surfaces.
    regions.sort_by(|a, b| a.z_max.total_cmp(&b.z_max));
    regions
}

/// Rasterize only mesh triangles intersecting `[z_min, z_max + 0.35]` into an obstacle grid
/// clamped to `z_max`. Tall rims passing through `[z_min, z_max]` register at `z_max`,
/// while floating overhanging roofs strictly above `z_max + 0.35` are completely ignored.
fn build_local_obstacle_grid(
    grid: &HeightfieldGrid,
    mesh: &TriangleMesh,
    z_min: f64,
    z_max: f64,
) -> Vec<f64> {
    let mut obs = vec![f64::NEG_INFINITY; grid.nx * grid.ny];
    let band_hi = z_max + 0.35;

    for tri in &mesh.triangles {
        let [v0, v1, v2] = *tri;
        let tri_lo = v0[2].min(v1[2]).min(v2[2]);
        let tri_hi = v0[2].max(v1[2]).max(v2[2]);
        if tri_hi < z_min - 0.1 || tri_lo > band_hi {
            continue;
        }

        // Stamp edges (captures vertical rim walls)
        for (a, b) in [(v0, v1), (v1, v2), (v2, v0)] {
            let len_xy = (b[0] - a[0]).hypot(b[1] - a[1]);
            let steps = ((len_xy / (grid.step * 0.5)).ceil() as usize).max(1);
            for s in 0..=steps {
                let t = s as f64 / steps as f64;
                let x = a[0] + t * (b[0] - a[0]);
                let y = a[1] + t * (b[1] - a[1]);
                let z = (a[2] + t * (b[2] - a[2])).min(z_max);
                if z >= z_min - 0.1 {
                    if let Some((ix, iy)) = grid.xy_to_cell(x, y) {
                        let idx = iy * grid.nx + ix;
                        if z > obs[idx] {
                            obs[idx] = z;
                        }
                    }
                }
            }
        }

        // Stamp interior for non-vertical triangles
        let det = (v1[0] - v0[0]) * (v2[1] - v0[1]) - (v2[0] - v0[0]) * (v1[1] - v0[1]);
        if det.abs() < 1e-10 {
            continue;
        }
        let inv_det = 1.0 / det;
        let min_x = v0[0].min(v1[0]).min(v2[0]);
        let max_x = v0[0].max(v1[0]).max(v2[0]);
        let min_y = v0[1].min(v1[1]).min(v2[1]);
        let max_y = v0[1].max(v1[1]).max(v2[1]);

        let ix0 = (((min_x - grid.x_min) / grid.step).floor() as isize)
            .clamp(0, grid.nx as isize - 1) as usize;
        let ix1 = (((max_x - grid.x_min) / grid.step).ceil() as isize)
            .clamp(0, grid.nx as isize - 1) as usize;
        let iy0 = (((min_y - grid.y_min) / grid.step).floor() as isize)
            .clamp(0, grid.ny as isize - 1) as usize;
        let iy1 = (((max_y - grid.y_min) / grid.step).ceil() as isize)
            .clamp(0, grid.ny as isize - 1) as usize;

        for iy in iy0..=iy1 {
            let cy = grid.y_min + (iy as f64 + 0.5) * grid.step;
            for ix in ix0..=ix1 {
                let cx = grid.x_min + (ix as f64 + 0.5) * grid.step;
                let u = ((cx - v0[0]) * (v2[1] - v0[1]) - (v2[0] - v0[0]) * (cy - v0[1])) * inv_det;
                let v = ((v1[0] - v0[0]) * (cy - v0[1]) - (cx - v0[0]) * (v1[1] - v0[1])) * inv_det;
                let w = 1.0 - u - v;
                if u >= -1e-6 && v >= -1e-6 && w >= -1e-6 {
                    let z = (w * v0[2] + u * v1[2] + v * v2[2]).min(z_max);
                    if z >= z_min - 0.1 {
                        let idx = iy * grid.nx + ix;
                        if z > obs[idx] {
                            obs[idx] = z;
                        }
                    }
                }
            }
        }
    }

    obs
}

/// Morphological upper-envelope nozzle-clearance filter:
/// `Z_printable(p) = max(Z_raw(p), max_{q in cone(p)} (Z_obs(q) - h_cone(dist(p, q))))`.
fn apply_nozzle_envelope_filter(
    grid: &HeightfieldGrid,
    z_raw: &[f64],
    local_obs_z: &[f64],
    z_region_max: f64,
    ph: &PrintheadEnvelope,
    nozzle_d: f64,
) -> (Vec<f64>, usize) {
    let tip_r = ph.tip_radius.max(nozzle_d * 1.1);
    let tan_cone = ph.cone_angle_deg.to_radians().tan().max(0.15);
    // Cap the external-obstacle clearance ramp slope so even across consecutive morph layers
    // (layer k-1 at uphill edge vs layer k at downhill edge within tip_radius), the flat
    // nozzle tip never scrapes the previous layer's ramp.
    let ramp_tan = tan_cone.min(0.25);
    // For external obstacles (rims/walls), inflate the flat tip clearance radius by
    // half a bead width + verifier grid cell quantization (0.55 mm) so the nozzle tip
    // never clips a printed rim wall's outer bead edge.
    let tip_r_obs = tip_r + 0.5 * nozzle_d + 0.55;
    let cone_outer_r = (tip_r_obs + ph.shroud_clearance_z / ramp_tan).min(ph.shroud_radius);
    let near_r_cells = (cone_outer_r / grid.step).ceil() as isize;

    // Precompute `(dx, dy, dist, clearance_z)` kernel offsets:
    // - Dense 1-cell stride inside `cone_outer_r` (nozzle tip + cone ramp).
    // - Coarser stride across `(cone_outer_r, ph.shroud_radius]` (fan shroud clearance),
    //   matching `src/verifier.rs:build_shroud_kernel`.
    let tip_tol = 0.04;
    let mut kernel: Vec<(isize, isize, f64, f64)> = Vec::new();
    for dy in -near_r_cells..=near_r_cells {
        for dx in -near_r_cells..=near_r_cells {
            if dx == 0 && dy == 0 {
                continue;
            }
            let dist = ((dx * dx + dy * dy) as f64).sqrt() * grid.step;
            if dist <= cone_outer_r + 1e-9 {
                let h_cone = if dist <= tip_r {
                    tip_tol
                } else {
                    ph.clearance_z(dist).min((dist - tip_r) * tan_cone) + tip_tol
                };
                kernel.push((dx, dy, dist, h_cone));
            }
        }
    }

    if ph.shroud_radius > cone_outer_r + grid.step {
        let far_r_cells = (ph.shroud_radius / grid.step).ceil() as isize;
        let stride_far = (1.0 / grid.step).round().max(2.0) as isize;
        let mut dy = -far_r_cells;
        while dy <= far_r_cells {
            let mut dx = -far_r_cells;
            while dx <= far_r_cells {
                let dist = ((dx * dx + dy * dy) as f64).sqrt() * grid.step;
                if dist > cone_outer_r + 1e-9 && dist <= ph.shroud_radius + 1e-9 {
                    kernel.push((dx, dy, dist, ph.shroud_clearance_z + tip_tol));
                }
                dx += stride_far;
            }
            dy += stride_far;
        }
    }

    let mut z_out = z_raw.to_vec();
    let mut clipped_cells = 0usize;

    for iy in 0..grid.ny {
        for ix in 0..grid.nx {
            let idx = iy * grid.nx + ix;
            let zr = z_raw[idx];
            if !zr.is_finite() {
                continue;
            }
            let mut z_req = zr;
            for &(dx, dy, dist, h_cone) in &kernel {
                let nx_i = ix as isize + dx;
                let ny_i = iy as isize + dy;
                if nx_i < 0
                    || nx_i >= grid.nx as isize
                    || ny_i < 0
                    || ny_i >= grid.ny as isize
                {
                    continue;
                }
                let n_idx = ny_i as usize * grid.nx + nx_i as usize;
                // Lift against external tall rims/walls (using inflated tip_r_obs and full
                // shroud_radius clearance) and steep internal surface peaks exceeding cone/shroud.
                let obs = local_obs_z[n_idx];
                if obs.is_finite() {
                    let is_external_obs = !z_raw[n_idx].is_finite() || (obs - z_raw[n_idx]) > 0.15;
                    let eff_h = if is_external_obs {
                        if dist <= tip_r_obs {
                            0.0
                        } else if dist <= cone_outer_r {
                            ((dist - tip_r_obs) * ramp_tan).min(ph.shroud_clearance_z)
                        } else {
                            ph.shroud_clearance_z
                        }
                    } else if dist > cone_outer_r {
                        ph.shroud_clearance_z
                    } else {
                        h_cone
                    };
                    let cand = (obs - eff_h).min(z_region_max);
                    if cand > z_req {
                        z_req = cand;
                    }
                }
            }
            if z_req > zr + 0.02 {
                clipped_cells += 1;
            }
            z_out[idx] = z_req;
        }
    }

    (z_out, clipped_cells)
}

/// Compute 2D gradient structure tensor `(dominant_ridge_angle_deg, anisotropy)` over `z_printable`.
fn compute_structure_tensor(grid: &HeightfieldGrid, z_printable: &[f64]) -> (f64, f64) {
    let mut jxx = 0.0_f64;
    let mut jxy = 0.0_f64;
    let mut jyy = 0.0_f64;
    let two_step = 2.0 * grid.step;

    for iy in 1..(grid.ny - 1) {
        for ix in 1..(grid.nx - 1) {
            let idx = iy * grid.nx + ix;
            if !z_printable[idx].is_finite() {
                continue;
            }
            let zl = z_printable[idx - 1];
            let zr = z_printable[idx + 1];
            let zd = z_printable[idx - grid.nx];
            let zu = z_printable[idx + grid.nx];
            if !zl.is_finite() || !zr.is_finite() || !zd.is_finite() || !zu.is_finite() {
                continue;
            }
            let gx = (zr - zl) / two_step;
            let gy = (zu - zd) / two_step;
            jxx += gx * gx;
            jxy += gx * gy;
            jyy += gy * gy;
        }
    }

    let trace = jxx + jyy;
    if trace <= 1e-12 {
        return (0.0, 0.0);
    }
    let diff = jxx - jyy;
    let disc = (diff * diff + 4.0 * jxy * jxy).sqrt();
    let lambda1 = 0.5 * (trace + disc);
    let lambda2 = (0.5 * (trace - disc)).max(0.0);
    let anisotropy = ((lambda1 - lambda2) / (lambda1 + lambda2)).clamp(0.0, 1.0);

    // Dominant gradient angle -> perpendicular is dominant ridge/contour direction.
    let grad_angle = 0.5 * (2.0 * jxy).atan2(jxx - jyy);
    let ridge_angle = grad_angle + 0.5 * PI;
    let dominant_angle_deg = ridge_angle.to_degrees().rem_euclid(180.0);
    (dominant_angle_deg, anisotropy)
}

/// Bilinearly sample `z_printable` and local gradient `(gx, gy)` at `(x, y)`.
fn sample_surface_and_grad(
    grid: &HeightfieldGrid,
    z_printable: &[f64],
    x: f64,
    y: f64,
) -> Option<(f64, f64, f64)> {
    let fx = (x - grid.x_min) / grid.step - 0.5;
    let fy = (y - grid.y_min) / grid.step - 0.5;
    let ix0 = fx.floor() as isize;
    let iy0 = fy.floor() as isize;
    let tx = (fx - ix0 as f64).clamp(0.0, 1.0);
    let ty = (fy - iy0 as f64).clamp(0.0, 1.0);

    let get_z = |ix: isize, iy: isize| -> Option<f64> {
        if ix >= 0 && (ix as usize) < grid.nx && iy >= 0 && (iy as usize) < grid.ny {
            let v = z_printable[iy as usize * grid.nx + ix as usize];
            if v.is_finite() { Some(v) } else { None }
        } else {
            None
        }
    };

    let z00 = get_z(ix0, iy0);
    let z10 = get_z(ix0 + 1, iy0);
    let z01 = get_z(ix0, iy0 + 1);
    let z11 = get_z(ix0 + 1, iy0 + 1);

    let z_val = match (z00, z10, z01, z11) {
        (Some(a), Some(b), Some(c), Some(d)) => {
            let z0 = a * (1.0 - tx) + b * tx;
            let z1 = c * (1.0 - tx) + d * tx;
            z0 * (1.0 - ty) + z1 * ty
        }
        _ => {
            // Fallback to nearest valid corner
            let cands = [
                (z00, tx * tx + ty * ty),
                (z10, (1.0 - tx).powi(2) + ty * ty),
                (z01, tx * tx + (1.0 - ty).powi(2)),
                (z11, (1.0 - tx).powi(2) + (1.0 - ty).powi(2)),
            ];
            let mut best: Option<(f64, f64)> = None;
            for (zv, d2) in cands {
                if let Some(z) = zv {
                    if best.map_or(true, |(_, bd)| d2 < bd) {
                        best = Some((z, d2));
                    }
                }
            }
            best?.0
        }
    };

    // Estimate local gradient
    let c_ix = fx.round() as isize;
    let c_iy = fy.round() as isize;
    let gx = match (get_z(c_ix - 1, c_iy), get_z(c_ix + 1, c_iy)) {
        (Some(l), Some(r)) => (r - l) / (2.0 * grid.step),
        (Some(l), None) => (z_val - l) / grid.step,
        (None, Some(r)) => (r - z_val) / grid.step,
        _ => 0.0,
    };
    let gy = match (get_z(c_ix, c_iy - 1), get_z(c_ix, c_iy + 1)) {
        (Some(d), Some(u)) => (u - d) / (2.0 * grid.step),
        (Some(d), None) => (z_val - d) / grid.step,
        (None, Some(u)) => (u - z_val) / grid.step,
        _ => 0.0,
    };

    Some((z_val, gx, gy))
}

/// Check if `(x, y)` is inside the valid surface mask with an inward margin `inset_mm`
/// from holes, mesh boundaries, and tall rim obstacles.
fn is_inside_inset_mask(
    grid: &HeightfieldGrid,
    z_printable: &[f64],
    x: f64,
    y: f64,
    inset_mm: f64,
) -> bool {
    let check_pt = |px: f64, py: f64| -> bool {
        grid.xy_to_cell(px, py)
            .is_some_and(|(ix, iy)| z_printable[iy * grid.nx + ix].is_finite())
    };
    if !check_pt(x, y) {
        return false;
    }
    if inset_mm <= 1e-6 {
        return true;
    }
    let diag = inset_mm * std::f64::consts::FRAC_1_SQRT_2;
    let offsets = [
        (inset_mm, 0.0),
        (-inset_mm, 0.0),
        (0.0, inset_mm),
        (0.0, -inset_mm),
        (diag, diag),
        (-diag, diag),
        (diag, -diag),
        (-diag, -diag),
    ];
    for (ox, oy) in offsets {
        if !check_pt(x + ox, y + oy) {
            return false;
        }
    }
    true
}

/// Generate mesh-clipped scanline segments `[start_xy, end_xy]` at `angle_rad` with `spacing`.
fn generate_clipped_scanlines(
    grid: &HeightfieldGrid,
    z_printable: &[f64],
    angle_rad: f64,
    spacing: f64,
    inset_mm: f64,
    min_run_len: f64,
) -> Vec<[Vec2; 2]> {
    let cos_a = angle_rad.cos();
    let sin_a = angle_rad.sin();

    // Find bounding box in rotated `(u, v)` space over valid cells
    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;
    for iy in 0..grid.ny {
        for ix in 0..grid.nx {
            if !z_printable[iy * grid.nx + ix].is_finite() {
                continue;
            }
            let (cx, cy) = grid.cell_center(ix, iy);
            let u = cx * cos_a + cy * sin_a;
            let v = -cx * sin_a + cy * cos_a;
            u_min = u_min.min(u);
            u_max = u_max.max(u);
            v_min = v_min.min(v);
            v_max = v_max.max(v);
        }
    }
    if !u_min.is_finite() || u_max <= u_min || v_max <= v_min {
        return Vec::new();
    }

    let du = (grid.step * 0.5).clamp(0.08, 0.16);
    let mut segments = Vec::new();
    let mut v = v_min + 0.5 * spacing;
    let mut row_idx = 0usize;

    while v <= v_max - 0.25 * spacing {
        let mut run_start: Option<f64> = None;
        let mut last_in: f64 = u_min;
        let mut row_segs: Vec<[Vec2; 2]> = Vec::new();

        let mut u = u_min;
        while u <= u_max + du {
            let x = u * cos_a - v * sin_a;
            let y = u * sin_a + v * cos_a;
            let inside = is_inside_inset_mask(grid, z_printable, x, y, inset_mm);
            if inside {
                if run_start.is_none() {
                    run_start = Some(u);
                }
                last_in = u;
            } else if let Some(us) = run_start.take() {
                if last_in - us >= min_run_len {
                    let p0 = [us * cos_a - v * sin_a, us * sin_a + v * cos_a];
                    let p1 = [last_in * cos_a - v * sin_a, last_in * sin_a + v * cos_a];
                    row_segs.push([p0, p1]);
                }
            }
            u += du;
        }
        if let Some(us) = run_start {
            if last_in - us >= min_run_len {
                let p0 = [us * cos_a - v * sin_a, us * sin_a + v * cos_a];
                let p1 = [last_in * cos_a - v * sin_a, last_in * sin_a + v * cos_a];
                row_segs.push([p0, p1]);
            }
        }

        if row_idx % 2 == 1 {
            row_segs.reverse();
            for s in &mut row_segs {
                s.swap(0, 1);
            }
        }
        segments.extend(row_segs);
        v += spacing;
        row_idx += 1;
    }

    segments
}

/// Solve `(morph_layers, z_start)` so every local morph layer thickness lies in `[h_min, h_max]`,
/// snapping `z_start` to an existing planar layer in `program_layer_zs` whenever possible.
fn solve_morph_stack(
    z_valley: f64,
    z_peak: f64,
    skin_thickness_total: f64,
    h_min: f64,
    h_max: f64,
    program_layer_zs: &[f64],
) -> (usize, f64) {
    let z_core_valley = z_valley - skin_thickness_total;
    let z_core_peak = z_peak - skin_thickness_total;
    let relief = (z_core_peak - z_core_valley).max(0.0);
    let min_n = ((relief / (h_max - h_min).max(0.02)).ceil() as usize).max(2);
    let min_base_z = program_layer_zs.first().copied().unwrap_or(0.2).max(0.2);

    // Search for the smallest N >= min_n whose valid z_start window contains an existing planar layer.
    for n in min_n..=40 {
        let lo = (z_core_peak - n as f64 * h_max).max(min_base_z);
        let hi = z_core_valley - n as f64 * h_min;
        if hi < min_base_z {
            break;
        }
        if lo <= hi + 1e-6 {
            // Pick the highest existing planar layer in [lo, hi]
            if let Some(&layer_z) = program_layer_zs
                .iter()
                .rev()
                .find(|&&lz| lz >= lo - 1e-4 && lz <= hi + 1e-4)
            {
                return (n, layer_z);
            }
        }
    }

    // Fallback: pick highest planar layer <= z_core_valley - min_n * h_min, and compute N from it.
    let target_start = (z_core_valley - min_n as f64 * h_min).max(min_base_z);
    let z_start = program_layer_zs
        .iter()
        .rev()
        .find(|&&lz| lz <= target_start + 1e-4)
        .copied()
        .unwrap_or(min_base_z);
    let n = (((z_core_peak - z_start) / h_max).ceil() as usize).max(min_n);
    (n, z_start)
}

/// Build one or more verification-safe conformal `ExtrudePath`s from a 2D scanline segment,
/// splitting at Z-band boundaries of width `band_h` so every point in band `b` prints before
/// any point in band `b + 1` (preventing uphill-to-downhill nozzle-tip collisions on slopes).
#[allow(clippy::too_many_arguments)]
fn build_conformal_paths_banded<F>(
    seg_xy: [Vec2; 2],
    grid: &HeightfieldGrid,
    z_printable: &[f64],
    z_and_lh_at: F,
    z_band_origin: f64,
    band_h: f64,
    base_recipe: &ProcessRecipe,
    machine: &MachineProfile,
    options: &ConformalOptions,
    role: Role,
    feature_id: &str,
    layer_index: usize,
    target_speed: f64,
    h_min: f64,
    h_max: f64,
) -> Vec<(i64, ExtrudePath)>
where
    F: Fn(f64, f64, f64) -> (f64, f64),
{
    let seg_len_xy = dist2(seg_xy[0], seg_xy[1]);
    if seg_len_xy < 0.2 {
        return Vec::new();
    }
    let n_sub = ((seg_len_xy / options.max_seg_len_mm.max(0.15)).ceil() as usize).max(1);
    let mut raw_pts = Vec::with_capacity(n_sub + 1);
    let mut raw_grads = Vec::with_capacity(n_sub + 1);
    let mut raw_lhs = Vec::with_capacity(n_sub + 1);

    for i in 0..=n_sub {
        let t = i as f64 / n_sub as f64;
        let x = seg_xy[0][0] + t * (seg_xy[1][0] - seg_xy[0][0]);
        let y = seg_xy[0][1] + t * (seg_xy[1][1] - seg_xy[0][1]);
        let Some((z_top, gx, gy)) = sample_surface_and_grad(grid, z_printable, x, y) else {
            return Vec::new();
        };
        let (z_cur, lh_cur) = z_and_lh_at(x, y, z_top);
        if !z_cur.is_finite() || z_cur <= 0.05 {
            return Vec::new();
        }
        raw_pts.push([x, y, z_cur]);
        raw_grads.push((gx, gy));
        raw_lhs.push(lh_cur.clamp(h_min, h_max));
    }

    // Split raw polyline into Z-band runs with exact interpolated boundary crossings.
    let band_of = |z: f64| -> i64 { ((z - z_band_origin) / band_h).floor() as i64 };
    let mut runs: Vec<(i64, Vec<Vec3>, Vec<(f64, f64)>, Vec<f64>)> = Vec::new();
    let mut cur_band = band_of(raw_pts[0][2]);
    let mut cur_pts = vec![raw_pts[0]];
    let mut cur_grads = vec![raw_grads[0]];
    let mut cur_lhs = vec![raw_lhs[0]];

    for i in 0..n_sub {
        let p0 = raw_pts[i];
        let p1 = raw_pts[i + 1];
        let g0 = raw_grads[i];
        let g1 = raw_grads[i + 1];
        let l0 = raw_lhs[i];
        let l1 = raw_lhs[i + 1];
        let b1 = band_of(p1[2]);

        if b1 == cur_band {
            cur_pts.push(p1);
            cur_grads.push(g1);
            cur_lhs.push(l1);
        } else {
            // Walk across each intermediate band boundary linearly.
            let step_dir: i64 = if b1 > cur_band { 1 } else { -1 };
            let dz = p1[2] - p0[2];
            while cur_band != b1 {
                let boundary_band = if step_dir > 0 { cur_band + 1 } else { cur_band };
                let z_cross = z_band_origin + boundary_band as f64 * band_h;
                let t = if dz.abs() > 1e-9 {
                    ((z_cross - p0[2]) / dz).clamp(0.0, 1.0)
                } else {
                    1.0
                };
                let pc = [
                    p0[0] + t * (p1[0] - p0[0]),
                    p0[1] + t * (p1[1] - p0[1]),
                    z_cross,
                ];
                let gc = (g0.0 + t * (g1.0 - g0.0), g0.1 + t * (g1.1 - g0.1));
                let lc = l0 + t * (l1 - l0);

                if cur_pts.last().map_or(true, |&prev| dist3(prev, pc) > 1e-5) {
                    cur_pts.push(pc);
                    cur_grads.push(gc);
                    cur_lhs.push(lc);
                }
                if cur_pts.len() >= 2 {
                    runs.push((
                        cur_band,
                        std::mem::take(&mut cur_pts),
                        std::mem::take(&mut cur_grads),
                        std::mem::take(&mut cur_lhs),
                    ));
                } else {
                    cur_pts.clear();
                    cur_grads.clear();
                    cur_lhs.clear();
                }
                cur_band += step_dir;
                cur_pts.push(pc);
                cur_grads.push(gc);
                cur_lhs.push(lc);
            }
            if cur_pts.last().map_or(true, |&prev| dist3(prev, p1) > 1e-5) {
                cur_pts.push(p1);
                cur_grads.push(g1);
                cur_lhs.push(l1);
            }
        }
    }
    if cur_pts.len() >= 2 {
        runs.push((cur_band, cur_pts, cur_grads, cur_lhs));
    }

    let d = machine.nozzle_diameter;
    let ext = &machine.extruder;
    let lw_lo = (0.85 * d).max(ext.min_line_width_ratio * d);
    let lw_hi = (1.55 * d).min(ext.max_line_width_ratio * d);
    let w0 = base_recipe.line_width.mean().clamp(0.95 * d, 1.25 * d);
    let flow_ratio = base_recipe.flow_ratio.clamp(0.5, 1.5);
    let max_q = 0.85 * machine.max_volumetric_flow;
    let min_v = machine.min_print_speed.max(5.0);
    let max_slew = 0.45 * ext.max_flow_slew_rate.max(10.0);

    let mut out = Vec::with_capacity(runs.len());
    for (band_id, pts, grads, lhs_v) in runs {
        let m_sub = pts.len() - 1;
        let run_len: f64 = pts.windows(2).map(|w| dist3(w[0], w[1])).sum();
        if m_sub == 0 || run_len < 0.08 {
            continue;
        }

        let mut per_lw = Vec::with_capacity(m_sub);
        let mut per_lh = Vec::with_capacity(m_sub);
        let mut per_spd = Vec::with_capacity(m_sub);
        let mut seg_lens = Vec::with_capacity(m_sub);
        let mut seg_areas = Vec::with_capacity(m_sub);

        for k in 0..m_sub {
            let p0 = pts[k];
            let p1 = pts[k + 1];
            let dx = p1[0] - p0[0];
            let dy = p1[1] - p0[1];
            let dz_seg = p1[2] - p0[2];
            let ds_xy = dx.hypot(dy).max(1e-6);
            let ds = (ds_xy * ds_xy + dz_seg * dz_seg).sqrt().max(1e-6);
            let abs_dz = dz_seg.abs();

            // Volume-conserving slope compensation:
            // - Cross-track slope widens bead `lw = w0 / cos(theta_cross)` to close inter-bead gaps.
            // - Effective normal thickness `lh` is scaled by `(ds_xy / ds) * (w0 / lw)` so
            //   `ds * stadium_area_mm2(lw, lh) ≈ ds_xy * stadium_area_mm2(w0, dz_nom)` without
            //   over-extruding on slopes (`compiler.rs` integrates extrusion along 3D length `ds`).
            let gx = 0.5 * (grads[k].0 + grads[k + 1].0);
            let gy = 0.5 * (grads[k].1 + grads[k + 1].1);
            let nx_t = -dy / ds_xy;
            let ny_t = dx / ds_xy;
            let g_cross = gx * nx_t + gy * ny_t;
            let cos_cross = (1.0 / (1.0 + g_cross * g_cross).sqrt()).clamp(0.5, 1.0);

            let dz_nom = (0.5 * (lhs_v[k] + lhs_v[k + 1])).clamp(h_min, h_max);
            let lw_raw = (w0 / cos_cross).clamp(lw_lo, lw_hi);
            let lh = (dz_nom * (ds_xy / ds) * (w0 / lw_raw)).clamp(h_min, h_max);
            let min_aspect_lw = lh * ext.min_width_to_height_ratio * 1.05;
            let lw = lw_raw.max(min_aspect_lw).clamp(lw_lo, lw_hi);

            let area = stadium_area_mm2(lw, lh) * flow_ratio;
            let v_flow = if area > 1e-6 {
                max_q / area
            } else {
                target_speed
            };
            let v_z = if abs_dz > 1e-6 {
                0.85 * machine.max_z_velocity * (ds / abs_dz)
            } else {
                f64::INFINITY
            };
            let spd = target_speed
                .min(v_flow)
                .min(v_z)
                .min(machine.max_velocity)
                .max(min_v);

            per_lw.push(lw);
            per_lh.push(lh);
            per_spd.push(spd);
            seg_lens.push(ds);
            seg_areas.push(area);
        }

        // Forward-backward flow-slew limiter so |dQ/dt| stays well below machine.extruder.max_flow_slew_rate.
        for _ in 0..2 {
            for k in 1..m_sub {
                let q_prev = seg_areas[k - 1] * per_spd[k - 1];
                let q_cur = seg_areas[k] * per_spd[k];
                let dt = (seg_lens[k] / per_spd[k].max(min_v)).max(1e-4);
                if q_cur - q_prev > max_slew * dt && seg_areas[k] > 1e-6 {
                    let q_cap = q_prev + max_slew * dt;
                    per_spd[k] = (q_cap / seg_areas[k]).clamp(min_v, per_spd[k]);
                }
            }
            for k in (0..(m_sub - 1)).rev() {
                let q_next = seg_areas[k + 1] * per_spd[k + 1];
                let q_cur = seg_areas[k] * per_spd[k];
                let dt = (seg_lens[k] / per_spd[k].max(min_v)).max(1e-4);
                if q_cur - q_next > max_slew * dt && seg_areas[k] > 1e-6 {
                    let q_cap = q_next + max_slew * dt;
                    per_spd[k] = (q_cap / seg_areas[k]).clamp(min_v, per_spd[k]);
                }
            }
        }

        let mut recipe = base_recipe.clone();
        recipe.line_width = SegmentValue::PerSegment(per_lw);
        recipe.layer_height = SegmentValue::PerSegment(per_lh);
        recipe.print_speed = SegmentValue::PerSegment(per_spd);
        recipe.retract_distance = recipe.retract_distance.clamp(0.0, ext.max_retract_distance);
        recipe.nozzle_temp = recipe
            .nozzle_temp
            .clamp(ext.min_nozzle_temp, ext.max_nozzle_temp);
        recipe.bed_temp = recipe.bed_temp.clamp(0.0, ext.max_bed_temp);
        recipe.scarf_seam_length = 0.0;

        out.push((
            band_id,
            ExtrudePath::new(
                pts,
                role,
                recipe,
                Provenance::new(feature_id, Some(layer_index)).with_tag("conformal"),
                false,
            ),
        ));
    }

    out
}

/// Build a lifted collision-free travel move between `from` and `to` clearing `safe_z`.
fn build_safe_travel(
    from: Vec3,
    to: Vec3,
    safe_z: f64,
    prev_path: Option<&ExtrudePath>,
    recipe: &ProcessRecipe,
    machine: &MachineProfile,
    layer_index: usize,
) -> TravelMove {
    let lift_z = safe_z
        .max(from[2])
        .max(to[2])
        .min(machine.printable_height);
    let xy_dist = (to[0] - from[0]).hypot(to[1] - from[1]);
    let retract = xy_dist >= recipe.min_travel_for_retract && recipe.retract_distance > 0.0;
    let wipe_points = if retract && xy_dist > 2.0 {
        let wipe_d = if recipe.wipe_distance > 0.0 {
            recipe.wipe_distance
        } else {
            1.2
        };
        // Only emit wipe-while-retracting if the preceding path is long enough to absorb
        // the retraction without exceeding the extruder's max E velocity.
        prev_path
            .filter(|p| p.length() >= wipe_d.max(1.2))
            .and_then(|p| compute_wipe_points(p, wipe_d))
    } else {
        None
    };
    let start_pt = wipe_points
        .as_ref()
        .and_then(|w| w.last().copied())
        .unwrap_or(from);

    let mut pts = Vec::with_capacity(4);
    pts.push(start_pt);
    let p_up = [start_pt[0], start_pt[1], lift_z];
    if dist3(start_pt, p_up) > 1e-4 {
        pts.push(p_up);
    }
    let p_over = [to[0], to[1], lift_z];
    if dist3(*pts.last().unwrap(), p_over) > 1e-4 {
        pts.push(p_over);
    }
    if dist3(*pts.last().unwrap(), to) > 1e-4 {
        pts.push(to);
    }

    TravelMove {
        points: pts,
        role: Role::Travel,
        speed: recipe.travel_speed.clamp(30.0, machine.max_velocity),
        retract,
        retract_distance: recipe
            .retract_distance
            .clamp(0.0, machine.extruder.max_retract_distance),
        retract_speed: recipe
            .retract_speed
            .clamp(10.0, machine.max_retract_speed),
        unretract_speed: recipe
            .unretract_speed
            .clamp(10.0, machine.max_retract_speed),
        unretract_extra: recipe.unretract_extra,
        wipe_points,
        wipe_while_retracting: recipe.wipe_while_retracting,
        provenance: Provenance::new("conformal_travel", Some(layer_index)).with_tag("conformal"),
    }
}

/// Extract the part's extrusion bounding box `(min_xyz, max_xyz)`, distinct planar layer Zs,
/// and a representative `ProcessRecipe` from `program`.
fn analyze_program(program: &Program) -> Result<(Vec3, Vec3, Vec<f64>, ProcessRecipe), String> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    let mut any_part = false;
    let mut layer_zs: Vec<f64> = Vec::new();
    let mut normal_recipe: Option<ProcessRecipe> = None;
    let mut fallback_recipe: Option<ProcessRecipe> = None;
    let min_lw = 0.5 * program.machine.nozzle_diameter;

    for node in &program.nodes {
        let IRNode::Extrude(path) = node else {
            continue;
        };
        if path.points.is_empty()
            || matches!(path.role, Role::Skirt | Role::Brim | Role::Wipe)
        {
            continue;
        }
        any_part = true;
        fallback_recipe = Some(path.recipe.clone());
        let is_normal_body = matches!(path.role, Role::Infill | Role::OuterWall | Role::InnerWall)
            && path.provenance.layer_index != Some(0)
            && !path
                .provenance
                .feature_id
                .to_ascii_lowercase()
                .contains("ironing")
            && path.recipe.flow_ratio >= 0.5
            && path.recipe.line_width.mean() >= min_lw;
        if is_normal_body {
            normal_recipe = Some(path.recipe.clone());
        }
        let mut z_sum = 0.0;
        for &p in &path.points {
            for d in 0..3 {
                lo[d] = lo[d].min(p[d]);
                hi[d] = hi[d].max(p[d]);
            }
            z_sum += p[2];
        }
        let z_mean = z_sum / path.points.len() as f64;
        if !layer_zs.iter().any(|&z| (z - z_mean).abs() < 0.04) {
            layer_zs.push(z_mean);
        }
    }

    if !any_part {
        return Err("Program contains no part extrusion paths".into());
    }

    layer_zs.sort_by(|a, b| a.total_cmp(b));
    let recipe = normal_recipe
        .or(fallback_recipe)
        .unwrap_or_else(|| ProcessRecipe::for_material(&program.machine.material));
    Ok((lo, hi, layer_zs, recipe))
}

/// Apply physically verified non-planar conformal top skins to `program` using `mesh`.
///
/// Replaces OrcaSlicer's planar-terraced top layers inside upward-facing non-planar regions
/// with a mesh-clipped progressive morphing stack and structure-tensor-aligned conformal
/// top skin layers, leaving vertical walls, tall rims, supports, and start/end G-code untouched.
pub fn apply_conformal_top_skin(
    program: &mut Program,
    mesh: &TriangleMesh,
    options: &ConformalOptions,
) -> Result<ConformalReport, String> {
    let (m_min, m_max) = mesh
        .bounds()
        .ok_or_else(|| "Mesh contains no valid triangles".to_string())?;
    let (p_min, p_max, layer_zs, base_recipe) = analyze_program(program)?;

    // Alignment self-check: Z bounds and XY extents must match.
    let dz_lo = (m_min[2] - p_min[2]).abs();
    let dz_hi = (m_max[2] - p_max[2]).abs();
    if dz_lo > 2.0 || dz_hi > 2.0 {
        return Err(format!(
            "Mesh Z bounds [{:.2}, {:.2}] mm mismatch program Z bounds [{:.2}, {:.2}] mm (delta > 2.0 mm)",
            m_min[2], m_max[2], p_min[2], p_max[2]
        ));
    }

    let mesh_dx = m_max[0] - m_min[0];
    let mesh_dy = m_max[1] - m_min[1];
    let prog_dx = p_max[0] - p_min[0];
    let prog_dy = p_max[1] - p_min[1];
    if (mesh_dx - prog_dx).abs() > 4.0 || (mesh_dy - prog_dy).abs() > 4.0 {
        return Err(format!(
            "Mesh XY size ({:.2}x{:.2} mm) disagrees with program XY size ({:.2}x{:.2} mm) by > 4.0 mm",
            mesh_dx, mesh_dy, prog_dx, prog_dy
        ));
    }

    let mesh_cx = 0.5 * (m_min[0] + m_max[0]);
    let mesh_cy = 0.5 * (m_min[1] + m_max[1]);
    let prog_cx = 0.5 * (p_min[0] + p_max[0]);
    let prog_cy = 0.5 * (p_min[1] + p_max[1]);
    let off_x = prog_cx - mesh_cx;
    let off_y = prog_cy - mesh_cy;

    let mut aligned_mesh = mesh.clone();
    let mut aligned_offset_xy = [0.0, 0.0];
    if off_x.hypot(off_y) > 0.25 {
        if options.allow_xy_auto_align {
            aligned_mesh.translate([off_x, off_y, 0.0]);
            aligned_offset_xy = [off_x, off_y];
        } else if off_x.hypot(off_y) > 2.0 {
            return Err(format!(
                "Mesh XY center offset ({:.2}, {:.2}) mm exceeds tolerance and allow_xy_auto_align is false",
                off_x, off_y
            ));
        }
    }

    let (am_min, am_max) = aligned_mesh.bounds().unwrap();
    let step = options.grid_step_mm.clamp(0.10, 1.0);
    let cos_max_slope = options.max_slope_deg.clamp(5.0, 75.0).to_radians().cos();

    // Primitive 2: Multi-hit spatial heightfield + morphological nozzle-envelope filter.
    let mut grid = HeightfieldGrid::new(am_min, am_max, step);
    grid.rasterize_mesh(&aligned_mesh, cos_max_slope);

    let regions = extract_surface_regions(&grid, &aligned_mesh, &program.machine, options);
    if regions.is_empty() {
        return Ok(ConformalReport {
            mesh_triangles: aligned_mesh.triangles.len(),
            aligned_offset_xy,
            ..ConformalReport::default()
        });
    }

    let machine = program.machine.clone();
    let d = machine.nozzle_diameter;
    let h_min = (0.25 * d).max(machine.extruder.min_layer_height_ratio * d);
    let h_max = (0.72 * d).min(machine.extruder.max_layer_height_ratio * d);
    let default_lh = (0.50 * d).clamp(h_min, h_max);
    let skin_layers = options.skin_layers.max(1);
    let h_skin = (0.45 * d).clamp(h_min, h_max);
    let line_spacing = (base_recipe.line_width.mean().clamp(0.95 * d, 1.25 * d)) * 0.96;
    let inset_mm = 0.5 * base_recipe.line_width.mean().clamp(0.95 * d, 1.25 * d);

    let mut report = ConformalReport {
        mesh_triangles: aligned_mesh.triangles.len(),
        aligned_offset_xy,
        ..ConformalReport::default()
    };

    let mut max_layer_index: usize = program
        .nodes
        .iter()
        .filter_map(|n| n.provenance().layer_index)
        .max()
        .unwrap_or(0);

    // Track primary (largest area) region for reporting dominant angle / anisotropy / relief.
    let primary_idx = regions
        .iter()
        .enumerate()
        .max_by_key(|(_, r)| r.cell_count)
        .map(|(i, _)| i)
        .unwrap_or(0);

    let min_base_z = layer_zs.first().copied().unwrap_or(0.2).max(0.2);

    // Process each conformal region bottom-up.
    for (r_idx, region) in regions.iter().enumerate() {
        // Bug 7: Thin-part guard — ensure enough Z headroom for at least 1 skin layer + 2 morph layers.
        let eff_skin_layers =
            if region.z_min >= min_base_z + skin_layers as f64 * h_skin + 2.0 * h_min {
                skin_layers
            } else if region.z_min >= min_base_z + h_skin + 2.0 * h_min {
                1
            } else {
                continue;
            };
        let eff_skin_thickness = eff_skin_layers as f64 * h_skin;

        let (morph_layers, z_start) = solve_morph_stack(
            region.z_min,
            region.z_max,
            eff_skin_thickness,
            h_min,
            h_max,
            &layer_zs,
        );

        let (dominant_angle_deg, anisotropy) =
            compute_structure_tensor(&grid, &region.z_printable);
        let dom_rad = dominant_angle_deg.to_radians();
        let cross_rad = (dominant_angle_deg + 90.0).to_radians();

        // Precompute mesh-clipped scanlines BEFORE removing any terraces so an empty
        // region can skip cleanly without leaving a hole in the program.
        let min_run_len = (2.0 * d).max(0.6);
        let segs_dom = generate_clipped_scanlines(
            &grid,
            &region.z_printable,
            dom_rad,
            line_spacing,
            inset_mm,
            min_run_len,
        );
        let segs_cross = generate_clipped_scanlines(
            &grid,
            &region.z_printable,
            cross_rad,
            line_spacing,
            inset_mm,
            min_run_len,
        );
        if segs_dom.is_empty() && segs_cross.is_empty() {
            continue;
        }

        if r_idx == primary_idx {
            report.relief_depth_mm = region.relief;
            report.morph_layers = morph_layers;
            report.dominant_angle_deg = dominant_angle_deg;
            report.anisotropy = anisotropy;
        } else {
            report.relief_depth_mm = report.relief_depth_mm.max(region.relief);
            report.morph_layers = report.morph_layers.max(morph_layers);
        }
        report.nozzle_clipped_cells += region.nozzle_clipped_cells;

        // Primitive 3: Surgical terrace-cap replacement inside this region's XY footprint
        // and Z band `(z_start, region.z_max + 0.6 * default_lh]`.
        let z_replace_lo = z_start + 0.05;
        let z_replace_hi = region.z_max + 0.6 * default_lh;
        let mut removed_mask = vec![false; program.nodes.len()];
        let mut replaced_count = 0usize;

        for (n_idx, node) in program.nodes.iter().enumerate() {
            let IRNode::Extrude(path) = node else {
                continue;
            };
            if path.points.is_empty()
                || matches!(path.role, Role::Skirt | Role::Brim | Role::Wipe)
                || path.provenance.source_tag == "conformal"
            {
                continue;
            }
            let pz_min = path
                .points
                .iter()
                .map(|p| p[2])
                .fold(f64::INFINITY, f64::min);
            let pz_max = path
                .points
                .iter()
                .map(|p| p[2])
                .fold(f64::NEG_INFINITY, f64::max);
            if pz_min <= z_replace_lo || pz_max > z_replace_hi {
                continue;
            }

            let is_wall = matches!(path.role, Role::OuterWall | Role::InnerWall);
            let mut in_region = 0usize;
            let mut above_local_core = 0usize;
            let mut near_tall_rim = 0usize;
            let mut total_pts = 0usize;
            for &p in &path.points {
                total_pts += 1;
                if let Some((ix, iy)) = grid.xy_to_cell(p[0], p[1]) {
                    let mut adj_region = false;
                    let mut adj_tall_rim = false;
                    let mut local_z_min = f64::INFINITY;
                    for dy in -1isize..=1 {
                        let ny_i = iy as isize + dy;
                        if ny_i < 0 || ny_i >= grid.ny as isize {
                            continue;
                        }
                        for dx in -1isize..=1 {
                            let nx_i = ix as isize + dx;
                            if nx_i < 0 || nx_i >= grid.nx as isize {
                                continue;
                            }
                            let c_idx = ny_i as usize * grid.nx + nx_i as usize;
                            let zp = region.z_printable[c_idx];
                            if zp.is_finite() {
                                adj_region = true;
                                local_z_min = local_z_min.min(zp);
                            }
                            if grid.obstacle_max_z[c_idx] > region.z_max + 0.5
                                && !zp.is_finite()
                            {
                                adj_tall_rim = true;
                            }
                        }
                    }
                    if adj_tall_rim {
                        near_tall_rim += 1;
                    } else if adj_region {
                        in_region += 1;
                        if local_z_min.is_finite() && p[2] > local_z_min - eff_skin_thickness + 0.05 {
                            above_local_core += 1;
                        }
                    }
                }
            }
            // Preserve vertical OuterWall/InnerWall shells that lie strictly below the local
            // core surface `z_printable - eff_skin_thickness` (keeping exterior walls and
            // bolt-hole bores intact); only replace horizontal infill or stepped terrace walls
            // protruding above the local core.
            let should_replace = if is_wall {
                total_pts > 0 && near_tall_rim == 0 && in_region * 2 >= total_pts && above_local_core > 0
            } else {
                total_pts > 0 && near_tall_rim == 0 && in_region * 2 >= total_pts
            };
            if should_replace {
                removed_mask[n_idx] = true;
                replaced_count += 1;
            }
        }

        // Also remove travel moves immediately preceding a removed extrude node.
        for n_idx in 0..program.nodes.len() {
            if matches!(program.nodes[n_idx], IRNode::Travel(_)) {
                let next_ext_removed = program.nodes[(n_idx + 1)..]
                    .iter()
                    .enumerate()
                    .find_map(|(off, n)| match n {
                        IRNode::Extrude(_) => Some(removed_mask[n_idx + 1 + off]),
                        _ => None,
                    })
                    .unwrap_or(false);
                if next_ext_removed {
                    removed_mask[n_idx] = true;
                }
            }
        }

        report.terrace_paths_replaced += replaced_count;

        let mut retained: Vec<IRNode> = Vec::with_capacity(program.nodes.len());
        for (n_idx, node) in program.nodes.drain(..).enumerate() {
            if !removed_mask[n_idx] {
                retained.push(node);
            }
        }

        // Bug 6: Repair any kept TravelMove whose origin was orphaned by a removed node.
        {
            let mut prev_end: Option<Vec3> = None;
            let mut max_z_so_far = 0.0_f64;
            for node in &mut retained {
                match node {
                    IRNode::Extrude(p) if !p.points.is_empty() => {
                        for &pt in &p.points {
                            max_z_so_far = max_z_so_far.max(pt[2]);
                        }
                        prev_end = Some(p.end());
                    }
                    IRNode::Travel(t) if !t.points.is_empty() => {
                        let dest = *t.points.last().unwrap();
                        if let Some(pe) = prev_end {
                            if dist3(pe, t.points[0]) > 1e-4 {
                                let safe_z = max_z_so_far.max(pe[2]).max(dest[2]) + 0.45;
                                *t = build_safe_travel(
                                    pe,
                                    dest,
                                    safe_z,
                                    None,
                                    &base_recipe,
                                    &machine,
                                    t.provenance.layer_index.unwrap_or(0),
                                );
                            }
                        }
                        prev_end = Some(dest);
                    }
                    _ => {}
                }
            }
        }

        // Helper to build one conformal layer's ExtrudePaths split into Z-monotone bands
        // and splice EACH band into `retained` at its exact Z-monotone position (interleaving
        // cleanly with tall rims and kept vertical exterior/hole walls, and ALWAYS strictly
        // before any trailing End G-code macros).
        let splice_conformal_layer = |retained: &mut Vec<IRNode>,
                                      segs: &[[Vec2; 2]],
                                      z_and_lh: &dyn Fn(f64, f64, f64) -> (f64, f64),
                                      min_lh_layer: f64,
                                      role: Role,
                                      feat: &str,
                                      layer_idx: usize,
                                      target_speed: f64|
         -> usize {
            let band_h = (0.45 * min_lh_layer).clamp(0.045, 0.085);
            let mut by_band: BTreeMap<i64, Vec<ExtrudePath>> = BTreeMap::new();

            for &seg in segs {
                let banded = build_conformal_paths_banded(
                    seg,
                    &grid,
                    &region.z_printable,
                    z_and_lh,
                    z_start,
                    band_h,
                    &base_recipe,
                    &machine,
                    options,
                    role,
                    feat,
                    layer_idx,
                    target_speed,
                    h_min,
                    h_max,
                );
                for (band_id, ep) in banded {
                    by_band.entry(band_id).or_default().push(ep);
                }
            }
            if by_band.is_empty() {
                return 0;
            }

            let mut total_added = 0usize;
            for (_band_id, band_paths) in by_band {
                let band_z_peak = band_paths
                    .iter()
                    .flat_map(|ep| ep.points.iter().map(|p| p[2]))
                    .fold(0.0_f64, f64::max);

                // Bug 1: Insert before the first retained Extrude strictly above `band_z_peak - 0.02`
                // (backing up past its immediately preceding Travel), or right after the LAST
                // Extrude node so we NEVER append after End G-code macros/homing!
                let mut ins_idx = match retained.iter().position(|node| match node {
                    IRNode::Extrude(path) if !path.points.is_empty() => {
                        let pz_min = path
                            .points
                            .iter()
                            .map(|p| p[2])
                            .fold(f64::INFINITY, f64::min);
                        pz_min > band_z_peak - 0.02
                    }
                    _ => false,
                }) {
                    Some(pos) => pos,
                    None => retained
                        .iter()
                        .rposition(|n| matches!(n, IRNode::Extrude(_)))
                        .map(|i| i + 1)
                        .unwrap_or(0),
                };
                // Remove any stale Travel(s) immediately preceding `ins_idx` that were
                // bridging the old pre-band Extrude to the post-band Extrude; our entry
                // and exit travels will bridge cleanly around the spliced band.
                let mut trim_start = ins_idx;
                while trim_start > 0 && matches!(retained[trim_start - 1], IRNode::Travel(_)) {
                    trim_start -= 1;
                }
                if trim_start < ins_idx {
                    retained.drain(trim_start..ins_idx);
                    ins_idx = trim_start;
                }

                let mut last_pos: Option<Vec3> =
                    retained[..ins_idx].iter().rev().find_map(|n| match n {
                        IRNode::Extrude(p) if !p.points.is_empty() => Some(p.end()),
                        IRNode::Travel(t) if !t.points.is_empty() => t.points.last().copied(),
                        _ => None,
                    });
                let max_z_prefix = retained[..ins_idx]
                    .iter()
                    .filter_map(|n| match n {
                        IRNode::Extrude(p) => p
                            .points
                            .iter()
                            .map(|pt| pt[2])
                            .fold(None, |acc: Option<f64>, z| Some(acc.map_or(z, |a| a.max(z)))),
                        _ => None,
                    })
                    .fold(0.0_f64, f64::max);
                let mut last_extrude: Option<ExtrudePath> = None;

                let safe_z = band_z_peak.max(max_z_prefix) + 0.45;
                let mut band_nodes: Vec<IRNode> = Vec::with_capacity(band_paths.len() * 2 + 2);
                total_added += band_paths.len();

                for ep in band_paths {
                    if let Some(prev) = last_pos {
                        if dist3(prev, ep.start()) > 1e-4 {
                            let travel = build_safe_travel(
                                prev,
                                ep.start(),
                                safe_z,
                                last_extrude.as_ref(),
                                &base_recipe,
                                &machine,
                                layer_idx,
                            );
                            band_nodes.push(IRNode::Travel(travel));
                        }
                    }
                    last_pos = Some(ep.end());
                    last_extrude = Some(ep.clone());
                    band_nodes.push(IRNode::Extrude(ep));
                }

                // Reconcile transition into the next retained Extrude/Travel (if any before trailing macros).
                if let Some(prev) = last_pos {
                    let next_target = retained[ins_idx..].iter().find_map(|n| match n {
                        IRNode::Extrude(p) if !p.points.is_empty() => Some(p.start()),
                        IRNode::Travel(t) if !t.points.is_empty() => t.points.first().copied(),
                        IRNode::Macro(_) | IRNode::RawPassthrough { .. } => None,
                        _ => None,
                    });
                    let has_later_extrude = retained[ins_idx..]
                        .iter()
                        .any(|n| matches!(n, IRNode::Extrude(_)));
                    if has_later_extrude {
                        if let Some(next_start) = next_target {
                            if dist3(prev, next_start) > 1e-4 {
                                let travel = build_safe_travel(
                                    prev,
                                    next_start,
                                    safe_z.max(next_start[2] + 0.45),
                                    last_extrude.as_ref(),
                                    &base_recipe,
                                    &machine,
                                    layer_idx,
                                );
                                band_nodes.push(IRNode::Travel(travel));
                            }
                        }
                    }
                }

                let tail = retained.split_off(ins_idx);
                retained.extend(band_nodes);
                retained.extend(tail);
            }

            total_added
        };

        // 1. Progressive morphing layers `k = 1..=morph_layers`.
        // Ensure the final morph layer (`k == morph_layers`) runs along `cross_rad` (dominant + 90°)
        // so the top skin layers along `dom_rad` bridge solidly across it.
        let min_morph_lh = ((region.z_min - eff_skin_thickness - z_start) / morph_layers as f64)
            .clamp(h_min, h_max);
        for k in 1..=morph_layers {
            max_layer_index += 1;
            let alpha = k as f64 / morph_layers as f64;
            let use_cross = (morph_layers - k) % 2 == 0;
            let segs = if use_cross { &segs_cross } else { &segs_dom };
            let z_fn = |_x: f64, _y: f64, z_top: f64| -> (f64, f64) {
                let z_core = z_top - eff_skin_thickness;
                let dz = ((z_core - z_start) / morph_layers as f64).clamp(h_min, h_max);
                let z_k = z_start + alpha * (z_core - z_start);
                (z_k, dz)
            };
            let added = splice_conformal_layer(
                &mut retained,
                segs,
                &z_fn,
                min_morph_lh,
                Role::Infill,
                "conformal_morph",
                max_layer_index,
                60.0,
            );
            report.conformal_paths_added += added;
        }

        // 2. Conformal top skin layers `s = 1..=eff_skin_layers`.
        // Top-most skin layer (`s == eff_skin_layers`) always aligns with `dominant_angle_deg`.
        for s in 1..=eff_skin_layers {
            max_layer_index += 1;
            let is_topmost = s == eff_skin_layers;
            let segs = if is_topmost || (eff_skin_layers - s) % 2 == 0 {
                &segs_dom
            } else {
                &segs_cross
            };
            let z_off = (eff_skin_layers - s) as f64 * h_skin;
            let z_fn = |_x: f64, _y: f64, z_top: f64| -> (f64, f64) {
                (z_top - z_off, h_skin)
            };
            let added = splice_conformal_layer(
                &mut retained,
                segs,
                &z_fn,
                h_skin,
                if is_topmost {
                    Role::Texture
                } else {
                    Role::Infill
                },
                if is_topmost {
                    "conformal_top_skin"
                } else {
                    "conformal_sub_skin"
                },
                max_layer_index,
                if is_topmost { 42.0 } else { 52.0 },
            );
            report.conformal_paths_added += added;
        }

        program.nodes = retained;
    }

    Ok(report)
}
