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
use std::cmp::Ordering;
use std::collections::{BTreeMap, BinaryHeap, HashMap, VecDeque};
use std::f64::consts::PI;

use crate::compiler::stadium_area_mm2;
use crate::geometry::{compute_wipe_points, point_in_polygon, polygon_signed_area};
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

/// Top-skin fill pattern strategy for non-planar conformal surfaces.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "lowercase")]
pub enum ConformalPattern {
    /// Physics-driven automatic selection from surface radial score, local coherence, and global anisotropy.
    #[default]
    Auto,
    /// Globally structure-tensor-aligned rectilinear scanlines (optimal for straight ramps & ribs).
    Aligned,
    /// 3D geodesic concentric iso-contour loops (optimal for domes, bowls, and radial peaks).
    Contour,
    /// Curved local ridge-following RK2 streamlines with adaptive line width (optimal for S-waves & wood grain).
    Streamline,
    /// Single-path connected Fermat spiral over nested geodesic rings (optimal for isotropic stipple/noise).
    Fermat,
}

impl ConformalPattern {
    pub fn as_str(self) -> &'static str {
        match self {
            ConformalPattern::Auto => "auto",
            ConformalPattern::Aligned => "aligned",
            ConformalPattern::Contour => "contour",
            ConformalPattern::Streamline => "streamline",
            ConformalPattern::Fermat => "fermat",
        }
    }
}

fn default_conformal_perimeters() -> usize {
    1
}

/// Configuration for the non-planar conformal top-skin engine.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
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
    /// Conformal top-skin fill pattern (`Auto`, `Aligned`, `Contour`, `Streamline`, `Fermat`).
    #[serde(default)]
    pub pattern: ConformalPattern,
    /// Number of conformal boundary & hole perimeter loops on top skin layers (clamped `0..=3`).
    #[serde(default = "default_conformal_perimeters")]
    pub conformal_perimeters: usize,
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
            pattern: ConformalPattern::Auto,
            conformal_perimeters: 1,
        }
    }
}

/// Summary metrics emitted by `apply_conformal_top_skin`.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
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
    #[serde(default)]
    pub pattern_selected: String,
    #[serde(default)]
    pub conformal_perimeters_added: usize,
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

    let z_link_tol = (grid.step * 2.8).max(0.85);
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

                // Close tiny 1-2 cell micro-cliff pinholes (>81 deg vertical facets inside
                // granular textures like Bark/Rock) ONLY where solid mesh geometry exists
                // (`local_obs_z[idx].is_finite()`). True bolt holes have `local_obs_z == -INF`
                // and are never closed.
                for _pass in 0..2 {
                    let prev = z_raw.clone();
                    let mut filled = 0usize;
                    for iy in 1..grid.ny.saturating_sub(1) {
                        for ix in 1..grid.nx.saturating_sub(1) {
                            let idx = iy * grid.nx + ix;
                            if prev[idx].is_finite() || !local_obs_z[idx].is_finite() {
                                continue;
                            }
                            let mut sum = 0.0;
                            let mut cnt = 0usize;
                            for dy in -1isize..=1 {
                                for dx in -1isize..=1 {
                                    if dx == 0 && dy == 0 {
                                        continue;
                                    }
                                    let n_idx = (iy as isize + dy) as usize * grid.nx
                                        + (ix as isize + dx) as usize;
                                    let zv = prev[n_idx];
                                    if zv.is_finite() {
                                        sum += zv;
                                        cnt += 1;
                                    }
                                }
                            }
                            if cnt >= 6 {
                                z_raw[idx] = (sum / cnt as f64).min(local_obs_z[idx]);
                                cell_count += 1;
                                filled += 1;
                            }
                        }
                    }
                    if filled == 0 {
                        break;
                    }
                }

                // Apply morphological nozzle-envelope upper filter (also caps internal micro-cliff
                // slopes to `max_slope_deg` via smooth morphological dilation instead of punching holes).
                let (z_printable, nozzle_clipped_cells) = apply_nozzle_envelope_filter(
                    grid,
                    &z_raw,
                    &local_obs_z,
                    z_max,
                    &machine.printhead,
                    machine.nozzle_diameter,
                    options.max_slope_deg,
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
    max_slope_deg: f64,
) -> (Vec<f64>, usize) {
    let tip_r = ph.tip_radius.max(nozzle_d * 1.1);
    let tan_max_slope = max_slope_deg.clamp(5.0, 75.0).to_radians().tan();
    // Apply a 0.78 safety margin on internal cone ramp slope so bilinear grid interpolation
    // between 0.30 mm cells never overshoots the verifier's physical nozzle cone on steep ridges.
    let tan_cone = (ph.cone_angle_deg.to_radians().tan() * 0.78)
        .min(tan_max_slope)
        .max(0.15);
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
                    ph.clearance_z(dist).min((dist - tip_r) * tan_cone)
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

/// Select the optimal top-skin fill pattern from surface geometry when `requested == Auto`.
fn select_conformal_pattern(
    grid: &HeightfieldGrid,
    z_printable: &[f64],
    global_anisotropy: f64,
    requested: ConformalPattern,
) -> ConformalPattern {
    if requested != ConformalPattern::Auto {
        return requested;
    }

    let n_cells = grid.nx * grid.ny;
    let two_step = 2.0 * grid.step;
    let mut grad_x = vec![f64::NAN; n_cells];
    let mut grad_y = vec![f64::NAN; n_cells];

    let mut peak_z = f64::NEG_INFINITY;
    let mut peak_xy = [0.0_f64; 2];
    let mut sum_x = 0.0_f64;
    let mut sum_y = 0.0_f64;
    let mut valid_cnt = 0usize;

    for iy in 0..grid.ny {
        for ix in 0..grid.nx {
            let idx = iy * grid.nx + ix;
            let zc = z_printable[idx];
            if !zc.is_finite() {
                continue;
            }
            let (cx, cy) = grid.cell_center(ix, iy);
            sum_x += cx;
            sum_y += cy;
            valid_cnt += 1;
            if zc > peak_z {
                peak_z = zc;
                peak_xy = [cx, cy];
            }
            if ix > 0 && ix + 1 < grid.nx && iy > 0 && iy + 1 < grid.ny {
                let zl = z_printable[idx - 1];
                let zr = z_printable[idx + 1];
                let zd = z_printable[idx - grid.nx];
                let zu = z_printable[idx + grid.nx];
                if zl.is_finite() && zr.is_finite() && zd.is_finite() && zu.is_finite() {
                    grad_x[idx] = (zr - zl) / two_step;
                    grad_y[idx] = (zu - zd) / two_step;
                }
            }
        }
    }

    if valid_cnt == 0 {
        return ConformalPattern::Aligned;
    }
    let centroid_xy = [sum_x / valid_cnt as f64, sum_y / valid_cnt as f64];

    // 1. Local coherence: mean 5x5 local structure-tensor anisotropy.
    let mut coh_sum = 0.0_f64;
    let mut coh_cnt = 0usize;
    for iy in 2..grid.ny.saturating_sub(2) {
        for ix in 2..grid.nx.saturating_sub(2) {
            let idx = iy * grid.nx + ix;
            if !grad_x[idx].is_finite() {
                continue;
            }
            let mut jxx = 0.0_f64;
            let mut jxy = 0.0_f64;
            let mut jyy = 0.0_f64;
            let mut w_cnt = 0usize;
            for dy in -2isize..=2 {
                for dx in -2isize..=2 {
                    let n_idx = (iy as isize + dy) as usize * grid.nx + (ix as isize + dx) as usize;
                    let gx = grad_x[n_idx];
                    let gy = grad_y[n_idx];
                    if gx.is_finite() && gy.is_finite() {
                        jxx += gx * gx;
                        jxy += gx * gy;
                        jyy += gy * gy;
                        w_cnt += 1;
                    }
                }
            }
            let trace = jxx + jyy;
            if w_cnt >= 5 && trace > 1e-6 {
                let diff = jxx - jyy;
                let disc = (diff * diff + 4.0 * jxy * jxy).sqrt();
                let l1 = 0.5 * (trace + disc);
                let l2 = (0.5 * (trace - disc)).max(0.0);
                coh_sum += ((l1 - l2) / (l1 + l2)).clamp(0.0, 1.0);
                coh_cnt += 1;
            }
        }
    }
    let local_coherence = if coh_cnt > 0 {
        coh_sum / coh_cnt as f64
    } else {
        global_anisotropy
    };

    // 2. Radial score: max mean |dot(unit_grad, unit_radial)| about peak or centroid.
    let radial_about = |center: [f64; 2]| -> f64 {
        let mut r_sum = 0.0_f64;
        let mut r_cnt = 0usize;
        let min_r = 1.5 * grid.step;
        for iy in 1..grid.ny.saturating_sub(1) {
            for ix in 1..grid.nx.saturating_sub(1) {
                let idx = iy * grid.nx + ix;
                let gx = grad_x[idx];
                let gy = grad_y[idx];
                if !gx.is_finite() || !gy.is_finite() {
                    continue;
                }
                let g_mag = gx.hypot(gy);
                if g_mag < 0.025 {
                    continue;
                }
                let (cx, cy) = grid.cell_center(ix, iy);
                let rx = cx - center[0];
                let ry = cy - center[1];
                let r_mag = rx.hypot(ry);
                if r_mag < min_r {
                    continue;
                }
                let dot = (gx * rx + gy * ry) / (g_mag * r_mag);
                r_sum += dot;
                r_cnt += 1;
            }
        }
        if r_cnt > 0 { (r_sum / r_cnt as f64).abs() } else { 0.0 }
    };
    let radial_score = radial_about(peak_xy).max(radial_about(centroid_xy));

    if radial_score >= 0.62 && global_anisotropy < 0.55 {
        ConformalPattern::Contour
    } else if local_coherence >= 0.40 && (local_coherence - global_anisotropy) >= 0.14 {
        ConformalPattern::Streamline
    } else if global_anisotropy < 0.28 {
        ConformalPattern::Fermat
    } else {
        ConformalPattern::Aligned
    }
}

#[derive(Copy, Clone)]
struct DistState {
    dist: f64,
    idx: usize,
}

impl PartialEq for DistState {
    fn eq(&self, other: &Self) -> bool {
        self.dist == other.dist && self.idx == other.idx
    }
}

impl Eq for DistState {}

impl Ord for DistState {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .dist
            .total_cmp(&self.dist)
            .then_with(|| self.idx.cmp(&other.idx))
    }
}

impl PartialOrd for DistState {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Multi-source Dijkstra distance transform inward from `!mask` cells.
/// When `z_field` is `None`, computes 2D Euclidean distance; when `Some(z)`,
/// computes 3D geodesic surface arc-length distance `sqrt(dx^2 + dy^2 + dz^2)`.
fn compute_distance_field(
    grid: &HeightfieldGrid,
    mask: &[bool],
    z_field: Option<&[f64]>,
) -> Vec<f64> {
    let n = grid.nx * grid.ny;
    let mut dist = vec![f64::INFINITY; n];
    let mut heap = BinaryHeap::new();
    let nbrs8: [(isize, isize, f64); 8] = [
        (-1, 0, grid.step),
        (1, 0, grid.step),
        (0, -1, grid.step),
        (0, 1, grid.step),
        (-1, -1, grid.step * std::f64::consts::SQRT_2),
        (1, -1, grid.step * std::f64::consts::SQRT_2),
        (-1, 1, grid.step * std::f64::consts::SQRT_2),
        (1, 1, grid.step * std::f64::consts::SQRT_2),
    ];

    for iy in 0..grid.ny {
        for ix in 0..grid.nx {
            let idx = iy * grid.nx + ix;
            if !mask[idx] {
                dist[idx] = 0.0;
                // Push invalid cells adjacent (8-connected) to at least one valid cell
                let adj_valid = nbrs8.iter().any(|&(dx, dy, _)| {
                    let nx_i = ix as isize + dx;
                    let ny_i = iy as isize + dy;
                    nx_i >= 0
                        && nx_i < grid.nx as isize
                        && ny_i >= 0
                        && ny_i < grid.ny as isize
                        && mask[ny_i as usize * grid.nx + nx_i as usize]
                });
                if adj_valid {
                    heap.push(DistState { dist: 0.0, idx });
                }
            } else if ix == 0 || iy == 0 || ix + 1 == grid.nx || iy + 1 == grid.ny {
                dist[idx] = 0.5 * grid.step;
                heap.push(DistState {
                    dist: 0.5 * grid.step,
                    idx,
                });
            }
        }
    }

    while let Some(DistState { dist: d, idx }) = heap.pop() {
        if d > dist[idx] + 1e-12 {
            continue;
        }
        let ix = idx % grid.nx;
        let iy = idx / grid.nx;
        let z_cur = z_field.and_then(|zf| {
            let v = zf[idx];
            if v.is_finite() { Some(v) } else { None }
        });
        for &(dx, dy, xy_len) in &nbrs8 {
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
            if !mask[n_idx] {
                continue;
            }
            let w = if let (Some(zc), Some(zf)) = (z_cur, z_field) {
                let zn = zf[n_idx];
                if zn.is_finite() {
                    xy_len.hypot(zn - zc)
                } else {
                    xy_len
                }
            } else {
                xy_len
            };
            let nd = d + w;
            if nd < dist[n_idx] - 1e-12 {
                dist[n_idx] = nd;
                heap.push(DistState { dist: nd, idx: n_idx });
            }
        }
    }

    for v in &mut dist {
        if !v.is_finite() {
            *v = 0.0;
        }
    }
    dist
}

/// Extract closed iso-contour polylines at `field == iso` via Marching Squares.
fn extract_marching_squares_loops(
    grid: &HeightfieldGrid,
    field: &[f64],
    iso: f64,
    min_perimeter: f64,
) -> Vec<Vec<Vec2>> {
    let mut segs: Vec<[Vec2; 2]> = Vec::new();
    let interp = |a: Vec2, b: Vec2, va: f64, vb: f64| -> Vec2 {
        let denom = vb - va;
        let t = if denom.abs() > 1e-12 {
            ((iso - va) / denom).clamp(0.0, 1.0)
        } else {
            0.5
        };
        [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
    };

    for iy in 0..grid.ny.saturating_sub(1) {
        for ix in 0..grid.nx.saturating_sub(1) {
            let v00 = field[iy * grid.nx + ix];
            let v10 = field[iy * grid.nx + (ix + 1)];
            let v11 = field[(iy + 1) * grid.nx + (ix + 1)];
            let v01 = field[(iy + 1) * grid.nx + ix];

            let b0 = if v00 >= iso { 1u8 } else { 0u8 };
            let b1 = if v10 >= iso { 2u8 } else { 0u8 };
            let b2 = if v11 >= iso { 4u8 } else { 0u8 };
            let b3 = if v01 >= iso { 8u8 } else { 0u8 };
            let case = b0 | b1 | b2 | b3;
            if case == 0 || case == 15 {
                continue;
            }

            let c00 = grid.cell_center(ix, iy);
            let c10 = grid.cell_center(ix + 1, iy);
            let c11 = grid.cell_center(ix + 1, iy + 1);
            let c01 = grid.cell_center(ix, iy + 1);
            let p00 = [c00.0, c00.1];
            let p10 = [c10.0, c10.1];
            let p11 = [c11.0, c11.1];
            let p01 = [c01.0, c01.1];

            // Edge crossings: e0=bottom(00-10), e1=right(10-11), e2=top(01-11), e3=left(00-01)
            let e0 = || interp(p00, p10, v00, v10);
            let e1 = || interp(p10, p11, v10, v11);
            let e2 = || interp(p01, p11, v01, v11);
            let e3 = || interp(p00, p01, v00, v01);

            // Directed segments with interior (>= iso) on the right (CW outer, CCW holes).
            match case {
                1 => segs.push([e3(), e0()]),
                2 => segs.push([e0(), e1()]),
                3 => segs.push([e3(), e1()]),
                4 => segs.push([e1(), e2()]),
                5 => {
                    let avg = 0.25 * (v00 + v10 + v11 + v01);
                    if avg >= iso {
                        segs.push([e3(), e2()]);
                        segs.push([e1(), e0()]);
                    } else {
                        segs.push([e3(), e0()]);
                        segs.push([e1(), e2()]);
                    }
                }
                6 => segs.push([e0(), e2()]),
                7 => segs.push([e3(), e2()]),
                8 => segs.push([e2(), e3()]),
                9 => segs.push([e2(), e0()]),
                10 => {
                    let avg = 0.25 * (v00 + v10 + v11 + v01);
                    if avg >= iso {
                        segs.push([e0(), e3()]);
                        segs.push([e2(), e1()]);
                    } else {
                        segs.push([e0(), e1()]);
                        segs.push([e2(), e3()]);
                    }
                }
                11 => segs.push([e2(), e1()]),
                12 => segs.push([e1(), e3()]),
                13 => segs.push([e1(), e0()]),
                14 => segs.push([e0(), e3()]),
                _ => {}
            }
        }
    }

    if segs.is_empty() {
        return Vec::new();
    }

    // Chain directed segments into closed loops by quantized endpoint key.
    let qkey = |p: Vec2| -> (i64, i64) { ((p[0] * 10_000.0).round() as i64, (p[1] * 10_000.0).round() as i64) };
    let mut start_map: HashMap<(i64, i64), Vec<usize>> = HashMap::with_capacity(segs.len());
    for (i, s) in segs.iter().enumerate() {
        let k0 = qkey(s[0]);
        let k1 = qkey(s[1]);
        if k0 != k1 {
            start_map.entry(k0).or_default().push(i);
        }
    }

    let mut used = vec![false; segs.len()];
    let mut loops = Vec::new();

    for i in 0..segs.len() {
        let start_k = qkey(segs[i][0]);
        let mut cur_k = qkey(segs[i][1]);
        if used[i] || start_k == cur_k {
            continue;
        }
        used[i] = true;
        let mut ring = vec![segs[i][0], segs[i][1]];

        while cur_k != start_k {
            let next_idx = start_map
                .get(&cur_k)
                .and_then(|list| list.iter().copied().find(|&idx| !used[idx]));
            let Some(ni) = next_idx else {
                break;
            };
            used[ni] = true;
            let nxt_pt = segs[ni][1];
            if dist2(*ring.last().unwrap(), nxt_pt) > 1e-5 {
                ring.push(nxt_pt);
            }
            cur_k = qkey(nxt_pt);
        }

        // Keep only closed loops with meaningful perimeter
        if cur_k == start_k && ring.len() >= 4 {
            if dist2(ring[0], *ring.last().unwrap()) < 1e-3 {
                ring.pop();
            }
            if ring.len() >= 3 {
                let perim: f64 = (0..ring.len())
                    .map(|k| dist2(ring[k], ring[(k + 1) % ring.len()]))
                    .sum();
                if perim >= min_perimeter {
                    loops.push(ring);
                }
            }
        }
    }

    loops
}

/// 1-pass Laplacian smoothing (clamped to valid surface mask) + segment resampling.
fn smooth_and_resample_loop(
    ring: &[Vec2],
    grid: &HeightfieldGrid,
    z_printable: &[f64],
    max_seg_len: f64,
) -> Vec<Vec2> {
    let n = ring.len();
    if n < 3 {
        return Vec::new();
    }
    let mut smoothed = Vec::with_capacity(n);
    for i in 0..n {
        let prev = ring[(i + n - 1) % n];
        let curr = ring[i];
        let next = ring[(i + 1) % n];
        let cand = [
            0.25 * prev[0] + 0.5 * curr[0] + 0.25 * next[0],
            0.25 * prev[1] + 0.5 * curr[1] + 0.25 * next[1],
        ];
        if sample_surface_and_grad(grid, z_printable, cand[0], cand[1]).is_some() {
            smoothed.push(cand);
        } else {
            smoothed.push(curr);
        }
    }

    // Resample to merge ultra-short segments (< 0.14 mm) and subdivide long ones (> max_seg_len).
    let target_step = max_seg_len.clamp(0.20, 0.80);
    let mut out: Vec<Vec2> = Vec::with_capacity(n);
    out.push(smoothed[0]);
    for i in 0..n {
        let a = smoothed[i];
        let b = smoothed[(i + 1) % n];
        let d = dist2(a, b);
        if d > target_step {
            let sub = (d / target_step).ceil() as usize;
            for k in 1..=sub {
                let t = k as f64 / sub as f64;
                let p = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
                if dist2(*out.last().unwrap(), p) >= 0.12 {
                    out.push(p);
                }
            }
        } else if i + 1 < n && dist2(*out.last().unwrap(), b) >= 0.14 {
            out.push(b);
        }
    }
    if out.len() >= 2 && dist2(out[0], *out.last().unwrap()) < 0.10 {
        out.pop();
    }
    out
}

/// Generate concentric 3D geodesic iso-contour loops at `D_geo = (k + 0.5) * w0`.
fn generate_contour_loops(
    grid: &HeightfieldGrid,
    z_printable: &[f64],
    d_geo: &[f64],
    w0: f64,
    max_seg_len: f64,
) -> Vec<Vec<Vec2>> {
    let d_max = d_geo.iter().copied().fold(0.0_f64, f64::max);
    let boundary_off = 0.5 * grid.step;
    let mut all_loops = Vec::new();
    let mut k = 0usize;
    loop {
        let iso = boundary_off + (k as f64 + 0.5) * w0;
        if iso >= d_max - 0.20 * w0 {
            break;
        }
        let raw_loops = extract_marching_squares_loops(grid, d_geo, iso, 2.5 * w0);
        for ring in raw_loops {
            let clean = smooth_and_resample_loop(&ring, grid, z_printable, max_seg_len);
            if clean.len() >= 3 {
                all_loops.push(clean);
            }
        }
        k += 1;
        if k > 256 {
            break;
        }
    }
    all_loops
}

/// Generate curved local ridge-following RK2 streamlines with adaptive line width.
fn generate_streamline_paths(
    grid: &HeightfieldGrid,
    z_printable: &[f64],
    interior_mask: &[bool],
    w0: f64,
    dom_rad: f64,
    nozzle_d: f64,
) -> Vec<(Vec<Vec2>, Vec<f64>)> {
    let n_cells = grid.nx * grid.ny;
    let two_step = 2.0 * grid.step;
    let mut raw_gx = vec![0.0_f64; n_cells];
    let mut raw_gy = vec![0.0_f64; n_cells];
    let mut has_grad = vec![false; n_cells];

    for iy in 1..grid.ny.saturating_sub(1) {
        for ix in 1..grid.nx.saturating_sub(1) {
            let idx = iy * grid.nx + ix;
            if !z_printable[idx].is_finite() {
                continue;
            }
            let zl = z_printable[idx - 1];
            let zr = z_printable[idx + 1];
            let zd = z_printable[idx - grid.nx];
            let zu = z_printable[idx + grid.nx];
            if zl.is_finite() && zr.is_finite() && zd.is_finite() && zu.is_finite() {
                raw_gx[idx] = (zr - zl) / two_step;
                raw_gy[idx] = (zu - zd) / two_step;
                has_grad[idx] = true;
            }
        }
    }

    // 1-pass 3x3 smoothed gradient field to suppress triangle faceting noise.
    let mut sm_gx = raw_gx.clone();
    let mut sm_gy = raw_gy.clone();
    for iy in 1..grid.ny.saturating_sub(1) {
        for ix in 1..grid.nx.saturating_sub(1) {
            let idx = iy * grid.nx + ix;
            if !has_grad[idx] {
                continue;
            }
            let mut sx = 0.0_f64;
            let mut sy = 0.0_f64;
            let mut w_sum = 0.0_f64;
            for dy in -1isize..=1 {
                for dx in -1isize..=1 {
                    let n_idx = (iy as isize + dy) as usize * grid.nx + (ix as isize + dx) as usize;
                    if has_grad[n_idx] {
                        let wt = if dx == 0 && dy == 0 { 4.0 } else if dx == 0 || dy == 0 { 2.0 } else { 1.0 };
                        sx += wt * raw_gx[n_idx];
                        sy += wt * raw_gy[n_idx];
                        w_sum += wt;
                    }
                }
            }
            if w_sum > 0.0 {
                sm_gx[idx] = sx / w_sum;
                sm_gy[idx] = sy / w_sum;
            }
        }
    }

    let fallback_t = [dom_rad.cos(), dom_rad.sin()];
    let sample_tangent = |x: f64, y: f64, prev_dir: Option<Vec2>| -> Vec2 {
        let Some((ix, iy)) = grid.xy_to_cell(x, y) else {
            return prev_dir.unwrap_or(fallback_t);
        };
        let idx = iy * grid.nx + ix;
        let gx = sm_gx[idx];
        let gy = sm_gy[idx];
        let mag = gx.hypot(gy);
        let mut t = if mag > 1e-4 {
            [-gy / mag, gx / mag]
        } else {
            prev_dir.unwrap_or(fallback_t)
        };
        if let Some(pd) = prev_dir {
            if t[0] * pd[0] + t[1] * pd[1] < 0.0 {
                t = [-t[0], -t[1]];
            }
        }
        t
    };

    let in_interior = |x: f64, y: f64| -> bool {
        grid.xy_to_cell(x, y)
            .is_some_and(|(ix, iy)| interior_mask[iy * grid.nx + ix])
    };

    // Spatial hash grid for O(1) nearest-streamline occupancy & adaptive width queries.
    let hash_cell = w0.max(0.25);
    let mut occ_hash: HashMap<(i32, i32), Vec<(u32, Vec2)>> = HashMap::new();
    let hkey = |p: Vec2| -> (i32, i32) {
        ((p[0] / hash_cell).floor() as i32, (p[1] / hash_cell).floor() as i32)
    };
    let nearest_other_dist = |occ: &HashMap<(i32, i32), Vec<(u32, Vec2)>>,
                              p: Vec2,
                              exclude_sid: Option<u32>|
     -> f64 {
        let (hx, hy) = hkey(p);
        let mut best_sq = f64::INFINITY;
        for dy in -2..=2 {
            for dx in -2..=2 {
                if let Some(bucket) = occ.get(&(hx + dx, hy + dy)) {
                    for &(sid, q) in bucket {
                        if exclude_sid == Some(sid) {
                            continue;
                        }
                        let d2 = (p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2);
                        if d2 < best_sq {
                            best_sq = d2;
                        }
                    }
                }
            }
        }
        best_sq.sqrt()
    };

    // Collect candidate seeds on a spacing ~ 0.90 * w0 inside `interior_mask`.
    let seed_stride = ((0.90 * w0) / grid.step).round().max(1.0) as usize;
    let mut seeds = Vec::new();
    let mut iy = 0;
    while iy < grid.ny {
        let mut ix = 0;
        while ix < grid.nx {
            let idx = iy * grid.nx + ix;
            if interior_mask[idx] {
                let (cx, cy) = grid.cell_center(ix, iy);
                seeds.push([cx, cy]);
            }
            ix += seed_stride;
        }
        iy += seed_stride;
    }

    let ds = 0.5 * w0;
    let min_sep = 0.68 * w0;
    let seed_sep = 0.72 * w0;
    let mut streamlines: Vec<(u32, Vec<Vec2>)> = Vec::new();
    let mut next_sid: u32 = 1;

    for seed in seeds {
        if nearest_other_dist(&occ_hash, seed, None) < seed_sep {
            continue;
        }
        let sid = next_sid;
        let t_init = sample_tangent(seed[0], seed[1], None);

        let trace_dir = |start_dir: Vec2, other_branch: &[Vec2]| -> Vec<Vec2> {
            let mut pts = Vec::new();
            let mut cur = seed;
            let mut dir = start_dir;
            for _ in 0..320 {
                let t0 = sample_tangent(cur[0], cur[1], Some(dir));
                let mid = [cur[0] + 0.5 * ds * t0[0], cur[1] + 0.5 * ds * t0[1]];
                let t_mid = sample_tangent(mid[0], mid[1], Some(t0));
                if t_mid[0] * dir[0] + t_mid[1] * dir[1] < 0.2 {
                    break;
                }
                let nxt = [cur[0] + ds * t_mid[0], cur[1] + ds * t_mid[1]];
                if !in_interior(nxt[0], nxt[1]) {
                    break;
                }
                if nearest_other_dist(&occ_hash, nxt, Some(sid)) < min_sep {
                    break;
                }
                // Prevent closed-loop bidirectional double-printing (CW + CCW)
                if other_branch.len() > 4
                    && other_branch[4..].iter().any(|&q| dist2(q, nxt) < min_sep)
                {
                    break;
                }
                // Prevent tight self-looping
                if pts.len() > 3 && pts[..pts.len() - 3].iter().any(|&q| dist2(q, nxt) < min_sep) {
                    break;
                }
                pts.push(nxt);
                cur = nxt;
                dir = t_mid;
            }
            pts
        };

        let mut back = trace_dir([-t_init[0], -t_init[1]], &[]);
        let fwd = trace_dir(t_init, &back);
        back.reverse();
        back.push(seed);
        back.extend(fwd);

        let arc_len: f64 = back.windows(2).map(|w| dist2(w[0], w[1])).sum();
        if back.len() >= 3 && arc_len >= 2.0 * w0 {
            for &p in &back {
                occ_hash.entry(hkey(p)).or_default().push((sid, p));
            }
            streamlines.push((sid, back));
            next_sid += 1;
        }
    }

    // Compute smooth adaptive line width per vertex based on nearest-other-streamline distance.
    let w_min = 0.85 * nozzle_d;
    let w_max = 1.55 * nozzle_d;
    let mut out = Vec::with_capacity(streamlines.len());
    for (sid, pts) in streamlines {
        let mut widths: Vec<f64> = pts
            .iter()
            .map(|&p| {
                let d_nbr = nearest_other_dist(&occ_hash, p, Some(sid));
                if d_nbr.is_finite() && d_nbr < 2.2 * w0 {
                    d_nbr.clamp(w_min, w_max)
                } else {
                    w0.clamp(w_min, w_max)
                }
            })
            .collect();
        // Rate-limit width gradient along the streamline so adaptive width never causes
        // abrupt volumetric flow-slew spikes on short curved segments.
        let max_dw_per_mm = 0.08;
        for i in 1..widths.len() {
            let max_dw = max_dw_per_mm * dist2(pts[i - 1], pts[i]);
            widths[i] = widths[i].clamp(widths[i - 1] - max_dw, widths[i - 1] + max_dw);
        }
        for i in (0..widths.len().saturating_sub(1)).rev() {
            let max_dw = max_dw_per_mm * dist2(pts[i], pts[i + 1]);
            widths[i] = widths[i].clamp(widths[i + 1] - max_dw, widths[i + 1] + max_dw);
        }
        if widths.len() >= 3 {
            let orig = widths.clone();
            for i in 1..(widths.len() - 1) {
                widths[i] = 0.25 * orig[i - 1] + 0.5 * orig[i] + 0.25 * orig[i + 1];
            }
        }
        out.push((pts, widths));
    }
    out
}

/// Rotate a closed CCW ring so it starts near `target_pt` and return an open arc with a gap of
/// `gap_len` centered at the seam.
fn open_ring_with_gap(ring: &[Vec2], target_pt: Vec2, gap_len: f64) -> Option<Vec<Vec2>> {
    let n = ring.len();
    if n < 4 {
        return None;
    }
    // Ensure CCW winding
    let mut pts = ring.to_vec();
    if polygon_signed_area(&pts) < 0.0 {
        pts.reverse();
    }
    let seam_idx = (0..n)
        .min_by(|&a, &b| dist2(pts[a], target_pt).total_cmp(&dist2(pts[b], target_pt)))
        .unwrap_or(0);
    pts.rotate_left(seam_idx);

    let perim: f64 = (0..n).map(|i| dist2(pts[i], pts[(i + 1) % n])).sum();
    if perim <= gap_len + 1.5 {
        return None;
    }

    let half_gap = 0.5 * gap_len;
    let mut cum = vec![0.0_f64; n + 1];
    for i in 0..n {
        cum[i + 1] = cum[i] + dist2(pts[i], pts[(i + 1) % n]);
    }
    let sample_at = |s: f64| -> Vec2 {
        let s_clamped = s.clamp(0.0, perim);
        for i in 0..n {
            if s_clamped <= cum[i + 1] + 1e-9 {
                let seg_l = (cum[i + 1] - cum[i]).max(1e-9);
                let t = ((s_clamped - cum[i]) / seg_l).clamp(0.0, 1.0);
                let a = pts[i];
                let b = pts[(i + 1) % n];
                return [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
            }
        }
        pts[0]
    };

    let s_start = half_gap;
    let s_end = perim - half_gap;
    let mut arc = Vec::with_capacity(n + 2);
    arc.push(sample_at(s_start));
    for i in 1..n {
        if cum[i] > s_start + 1e-4 && cum[i] < s_end - 1e-4 {
            arc.push(pts[i]);
        }
    }
    arc.push(sample_at(s_end));
    if arc.len() >= 2 { Some(arc) } else { None }
}

/// Generate continuous inward-then-outward Fermat spiral polylines from nested geodesic rings.
fn generate_fermat_spiral_paths(
    grid: &HeightfieldGrid,
    z_printable: &[f64],
    interior_mask: &[bool],
    d_geo: &[f64],
    w0: f64,
    max_seg_len: f64,
) -> Vec<Vec<Vec2>> {
    let d_max = d_geo.iter().copied().fold(0.0_f64, f64::max);
    let boundary_off = 0.5 * grid.step;
    let mut levels: Vec<Vec<Vec<Vec2>>> = Vec::new();
    let mut k = 0usize;
    loop {
        let iso = boundary_off + (k as f64 + 0.5) * w0;
        if iso >= d_max - 0.20 * w0 {
            break;
        }
        let raw_loops = extract_marching_squares_loops(grid, d_geo, iso, 2.5 * w0);
        let cleaned: Vec<Vec<Vec2>> = raw_loops
            .into_iter()
            .map(|r| smooth_and_resample_loop(&r, grid, z_printable, max_seg_len))
            .filter(|r| r.len() >= 4)
            .collect();
        if cleaned.is_empty() {
            break;
        }
        levels.push(cleaned);
        k += 1;
        if k > 256 {
            break;
        }
    }
    if levels.is_empty() {
        return Vec::new();
    }

    let jump_is_valid = |a: Vec2, b: Vec2| -> bool {
        let len = dist2(a, b);
        if len > 3.5 * w0 {
            return false;
        }
        let steps = ((len / (0.5 * grid.step)).ceil() as usize).max(1);
        for s in 0..=steps {
            let t = s as f64 / steps as f64;
            let x = a[0] + t * (b[0] - a[0]);
            let y = a[1] + t * (b[1] - a[1]);
            let inside = grid
                .xy_to_cell(x, y)
                .is_some_and(|(ix, iy)| interior_mask[iy * grid.nx + ix]);
            if !inside {
                return false;
            }
        }
        true
    };

    let min_ring_dist = |a: &[Vec2], b: &[Vec2]| -> f64 {
        let mut best = f64::INFINITY;
        for &pa in a {
            for &pb in b {
                let d = dist2(pa, pb);
                if d < best {
                    best = d;
                }
            }
        }
        best
    };

    // Build parent -> children links across consecutive geodesic levels.
    // Only chain outer contours (negative signed area / CW in our Marching Squares convention)
    // with matching winding and bounded inter-ring distance so bolt-hole contours are never
    // chained onto outer contours.
    let mut used: Vec<Vec<bool>> = levels.iter().map(|lv| vec![false; lv.len()]).collect();
    let mut spirals: Vec<Vec<Vec2>> = Vec::new();

    for l0 in 0..levels.len() {
        for r0 in 0..levels[l0].len() {
            if used[l0][r0] {
                continue;
            }
            used[l0][r0] = true;
            let mut chain: Vec<&[Vec2]> = vec![&levels[l0][r0]];
            let mut cur_l = l0;
            let mut cur_ring = &levels[l0][r0];
            let is_outer_contour = polygon_signed_area(cur_ring) < 0.0;

            if is_outer_contour {
                while cur_l + 1 < levels.len() {
                    let next_r = (0..levels[cur_l + 1].len()).find(|&idx| {
                        if used[cur_l + 1][idx] {
                            return false;
                        }
                        let cand = &levels[cur_l + 1][idx];
                        polygon_signed_area(cand) < 0.0
                            && point_in_polygon(cand[0], cur_ring)
                            && min_ring_dist(cur_ring, cand) <= 2.5 * w0
                    });
                    let Some(nr) = next_r else {
                        break;
                    };
                    used[cur_l + 1][nr] = true;
                    cur_l += 1;
                    cur_ring = &levels[cur_l][nr];
                    chain.push(cur_ring);
                }
            }

            if chain.len() == 1 {
                let mut closed = chain[0].to_vec();
                closed.push(closed[0]);
                spirals.push(closed);
                continue;
            }

            // Pick a consistent seam ray from the innermost ring's centroid toward +X
            let inner = chain.last().unwrap();
            let cx = inner.iter().map(|p| p[0]).sum::<f64>() / inner.len() as f64;
            let cy = inner.iter().map(|p| p[1]).sum::<f64>() / inner.len() as f64;
            let seam_target = [cx + 100.0, cy];

            let mut even_arcs: Vec<Vec<Vec2>> = Vec::new();
            let mut odd_arcs: Vec<Vec<Vec2>> = Vec::new();
            for (ci, ring) in chain.iter().enumerate() {
                let gap = if ci % 2 == 0 { 1.0 * w0 } else { 2.2 * w0 };
                if let Some(arc) = open_ring_with_gap(ring, seam_target, gap) {
                    if ci % 2 == 0 {
                        even_arcs.push(arc);
                    } else {
                        odd_arcs.push(arc);
                    }
                } else {
                    // Tiny innermost ring: emit as closed loop
                    let mut closed = ring.to_vec();
                    closed.push(closed[0]);
                    spirals.push(closed);
                }
            }

            // Stitch inward along even arcs (CCW) then outward along odd arcs (CW),
            // verifying every jump segment stays inside `interior_mask` and <= 3.5 * w0.
            let mut ordered_arcs: Vec<Vec<Vec2>> = Vec::with_capacity(even_arcs.len() + odd_arcs.len());
            ordered_arcs.extend(even_arcs);
            for mut arc in odd_arcs.into_iter().rev() {
                arc.reverse();
                ordered_arcs.push(arc);
            }

            let mut poly: Vec<Vec2> = Vec::new();
            for arc in ordered_arcs {
                if arc.is_empty() {
                    continue;
                }
                if let Some(&prev_end) = poly.last() {
                    if !jump_is_valid(prev_end, arc[0]) {
                        if poly.len() >= 2 {
                            spirals.push(std::mem::take(&mut poly));
                        } else {
                            poly.clear();
                        }
                    }
                }
                poly.extend(arc);
            }
            if poly.len() >= 2 {
                spirals.push(poly);
            }
        }
    }

    spirals
}

/// Build one or more verification-safe conformal `ExtrudePath`s from an arbitrary 2D polyline
/// (open or closed), preserving closed loops when Z variation fits in one Z-band and splitting
/// at Z-band boundaries of width `band_h` otherwise.
#[allow(clippy::too_many_arguments)]
fn build_conformal_polyline_banded<F>(
    poly_xy: &[Vec2],
    closed: bool,
    width_overrides: Option<&[f64]>,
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
    if poly_xy.len() < 2 {
        return Vec::new();
    }

    // Subdivide edges to `<= max_seg_len_mm` and project onto `z_printable`.
    let max_seg = options.max_seg_len_mm.max(0.15);
    let mut raw_pts: Vec<Vec3> = Vec::new();
    let mut raw_grads: Vec<(f64, f64)> = Vec::new();
    let mut raw_lhs: Vec<f64> = Vec::new();
    let mut raw_w_ovr: Option<Vec<f64>> = width_overrides.map(|_| Vec::new());

    let n_edges = if closed { poly_xy.len() } else { poly_xy.len() - 1 };
    for e in 0..n_edges {
        let a = poly_xy[e];
        let b = poly_xy[(e + 1) % poly_xy.len()];
        let seg_l = dist2(a, b);
        if seg_l < 1e-6 {
            continue;
        }
        let n_sub = ((seg_l / max_seg).ceil() as usize).max(1);
        let wa = width_overrides.map(|w| w[e.min(w.len() - 1)]);
        let wb = width_overrides.map(|w| w[((e + 1) % poly_xy.len()).min(w.len() - 1)]);
        let start_k = if raw_pts.is_empty() { 0 } else { 1 };
        for k in start_k..=n_sub {
            let t = k as f64 / n_sub as f64;
            let x = a[0] + t * (b[0] - a[0]);
            let y = a[1] + t * (b[1] - a[1]);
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
            if let (Some(wv), Some(w0_e), Some(w1_e)) = (raw_w_ovr.as_mut(), wa, wb) {
                wv.push(w0_e + t * (w1_e - w0_e));
            }
        }
    }

    if raw_pts.len() < 2 {
        return Vec::new();
    }

    let z_lo = raw_pts.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min);
    let z_hi = raw_pts.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
    let band_of = |z: f64| -> i64 { ((z - z_band_origin) / band_h).floor() as i64 };

    // Each run: `(band_id, is_closed, pts, grads, lhs, optional_w_ovr)`.
    let mut runs: Vec<(i64, bool, Vec<Vec3>, Vec<(f64, f64)>, Vec<f64>, Option<Vec<f64>>)> =
        Vec::new();

    if closed && (z_hi - z_lo) <= band_h {
        let b = band_of(0.5 * (z_lo + z_hi));
        runs.push((b, true, raw_pts, raw_grads, raw_lhs, raw_w_ovr));
    } else {
        let mut cur_band = band_of(raw_pts[0][2]);
        let mut cur_pts = vec![raw_pts[0]];
        let mut cur_grads = vec![raw_grads[0]];
        let mut cur_lhs = vec![raw_lhs[0]];
        let mut cur_w = raw_w_ovr.as_ref().map(|w| vec![w[0]]);

        for i in 0..(raw_pts.len() - 1) {
            let p0 = raw_pts[i];
            let p1 = raw_pts[i + 1];
            let g0 = raw_grads[i];
            let g1 = raw_grads[i + 1];
            let l0 = raw_lhs[i];
            let l1 = raw_lhs[i + 1];
            let w0_v = raw_w_ovr.as_ref().map(|w| w[i]);
            let w1_v = raw_w_ovr.as_ref().map(|w| w[i + 1]);
            let b1 = band_of(p1[2]);

            if b1 == cur_band {
                cur_pts.push(p1);
                cur_grads.push(g1);
                cur_lhs.push(l1);
                if let (Some(cw), Some(wv)) = (cur_w.as_mut(), w1_v) {
                    cw.push(wv);
                }
            } else {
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
                    let wc = w0_v.zip(w1_v).map(|(a, b)| a + t * (b - a));

                    if cur_pts.last().map_or(true, |&prev| dist3(prev, pc) > 0.03) {
                        cur_pts.push(pc);
                        cur_grads.push(gc);
                        cur_lhs.push(lc);
                        if let (Some(cw), Some(wcv)) = (cur_w.as_mut(), wc) {
                            cw.push(wcv);
                        }
                    }
                    if cur_pts.len() >= 2 {
                        let taken_w = cur_w.as_mut().map(std::mem::take);
                        runs.push((
                            cur_band,
                            false,
                            std::mem::take(&mut cur_pts),
                            std::mem::take(&mut cur_grads),
                            std::mem::take(&mut cur_lhs),
                            taken_w,
                        ));
                    } else {
                        cur_pts.clear();
                        cur_grads.clear();
                        cur_lhs.clear();
                        if let Some(cw) = cur_w.as_mut() {
                            cw.clear();
                        }
                    }
                    cur_band += step_dir;
                    cur_pts.push(pc);
                    cur_grads.push(gc);
                    cur_lhs.push(lc);
                    if let (Some(cw), Some(wcv)) = (cur_w.as_mut(), wc) {
                        cw.push(wcv);
                    }
                }
                if cur_pts.last().map_or(true, |&prev| dist3(prev, p1) > 0.03) {
                    cur_pts.push(p1);
                    cur_grads.push(g1);
                    cur_lhs.push(l1);
                    if let (Some(cw), Some(wv)) = (cur_w.as_mut(), w1_v) {
                        cw.push(wv);
                    }
                }
            }
        }
        if cur_pts.len() >= 2 {
            runs.push((cur_band, false, cur_pts, cur_grads, cur_lhs, cur_w));
        }
    }

    let d = machine.nozzle_diameter;
    let ext = &machine.extruder;
    let lw_lo = (0.85 * d).max(ext.min_line_width_ratio * d);
    let lw_hi = (1.55 * d).min(ext.max_line_width_ratio * d);
    let w0_default = base_recipe.line_width.mean().clamp(0.95 * d, 1.25 * d);
    let flow_ratio = base_recipe.flow_ratio.clamp(0.5, 1.5);
    let max_q = 0.85 * machine.max_volumetric_flow;
    let min_v = machine.min_print_speed.max(5.0);
    let max_slew = 0.35 * ext.max_flow_slew_rate.max(10.0);

    let mut out = Vec::with_capacity(runs.len());
    for (band_id, is_closed, pts, grads, lhs_v, w_ovr) in runs {
        // Also eliminate any micro-segments (< 0.05 mm) inside `pts` before computing flow.
        let mut clean_pts = vec![pts[0]];
        let mut clean_grads = vec![grads[0]];
        let mut clean_lhs = vec![lhs_v[0]];
        let mut clean_w = w_ovr.as_ref().map(|w| vec![w[0]]);
        for i in 1..pts.len() {
            let is_last = i + 1 == pts.len();
            if is_last || dist3(*clean_pts.last().unwrap(), pts[i]) >= 0.05 {
                if is_last && clean_pts.len() >= 2 && dist3(*clean_pts.last().unwrap(), pts[i]) < 0.05 {
                    *clean_pts.last_mut().unwrap() = pts[i];
                    *clean_grads.last_mut().unwrap() = grads[i];
                    *clean_lhs.last_mut().unwrap() = lhs_v[i];
                    if let (Some(cw), Some(wo)) = (clean_w.as_mut(), w_ovr.as_ref()) {
                        *cw.last_mut().unwrap() = wo[i];
                    }
                } else {
                    clean_pts.push(pts[i]);
                    clean_grads.push(grads[i]);
                    clean_lhs.push(lhs_v[i]);
                    if let (Some(cw), Some(wo)) = (clean_w.as_mut(), w_ovr.as_ref()) {
                        cw.push(wo[i]);
                    }
                }
            }
        }
        let pts = clean_pts;
        let grads = clean_grads;
        let lhs_v = clean_lhs;
        let w_ovr = clean_w;

        let m_sub = pts.len().saturating_sub(1);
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

            let gx = 0.5 * (grads[k].0 + grads[k + 1].0);
            let gy = 0.5 * (grads[k].1 + grads[k + 1].1);
            let nx_t = -dy / ds_xy;
            let ny_t = dx / ds_xy;
            let g_cross = gx * nx_t + gy * ny_t;
            let cos_cross = (1.0 / (1.0 + g_cross * g_cross).sqrt()).clamp(0.5, 1.0);

            let w_base = w_ovr
                .as_ref()
                .map(|w| 0.5 * (w[k] + w[k + 1]))
                .unwrap_or(w0_default);
            let dz_nom = (0.5 * (lhs_v[k] + lhs_v[k + 1])).clamp(h_min, h_max);
            let lw_raw = (w_base / cos_cross).clamp(lw_lo, lw_hi);
            let lh = (dz_nom * (ds_xy / ds) * (w_base / lw_raw)).clamp(h_min, h_max);
            let min_aspect_lw = lh * ext.min_width_to_height_ratio * 1.05;
            let lw = lw_raw.max(min_aspect_lw).clamp(lw_lo, lw_hi);

            per_lw.push(lw);
            per_lh.push(lh);
            seg_lens.push(ds);
        }

        // Smooth per-segment width/height transitions across short segments to prevent flow-slew spikes.
        if m_sub >= 3 {
            let lw_orig = per_lw.clone();
            let lh_orig = per_lh.clone();
            for k in 1..(m_sub - 1) {
                per_lh[k] = (0.25 * lh_orig[k - 1] + 0.5 * lh_orig[k] + 0.25 * lh_orig[k + 1])
                    .clamp(h_min, h_max);
                let min_aspect_lw = per_lh[k] * ext.min_width_to_height_ratio * 1.05;
                per_lw[k] = (0.25 * lw_orig[k - 1] + 0.5 * lw_orig[k] + 0.25 * lw_orig[k + 1])
                    .max(min_aspect_lw)
                    .clamp(lw_lo, lw_hi);
            }
        }

        for k in 0..m_sub {
            let ds = seg_lens[k];
            let abs_dz = (pts[k + 1][2] - pts[k][2]).abs();
            let area = stadium_area_mm2(per_lw[k], per_lh[k]) * flow_ratio;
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
            per_spd.push(spd);
            seg_areas.push(area);
        }

        for _ in 0..4 {
            for k in 1..m_sub {
                let q_prev = seg_areas[k - 1] * per_spd[k - 1];
                let q_cur = seg_areas[k] * per_spd[k];
                let dt_prev = seg_lens[k - 1] / per_spd[k - 1].max(min_v);
                let dt_cur = seg_lens[k] / per_spd[k].max(min_v);
                let dt = (0.5 * (dt_prev + dt_cur)).max(1e-4);
                if q_cur - q_prev > max_slew * dt && seg_areas[k] > 1e-6 {
                    let q_cap = q_prev + max_slew * dt;
                    per_spd[k] = (q_cap / seg_areas[k]).clamp(min_v, per_spd[k]);
                }
            }
            for k in (0..(m_sub - 1)).rev() {
                let q_next = seg_areas[k + 1] * per_spd[k + 1];
                let q_cur = seg_areas[k] * per_spd[k];
                let dt_next = seg_lens[k + 1] / per_spd[k + 1].max(min_v);
                let dt_cur = seg_lens[k] / per_spd[k].max(min_v);
                let dt = (0.5 * (dt_next + dt_cur)).max(1e-4);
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
                is_closed,
            ),
        ));
    }

    out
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
    if dist2(seg_xy[0], seg_xy[1]) < 0.2 {
        return Vec::new();
    }
    build_conformal_polyline_banded(
        &seg_xy,
        false,
        None,
        grid,
        z_printable,
        z_and_lh_at,
        z_band_origin,
        band_h,
        base_recipe,
        machine,
        options,
        role,
        feature_id,
        layer_index,
        target_speed,
        h_min,
        h_max,
    )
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
    // Rasterize all upward-facing triangles (up to ~81 deg, unit_nz >= 0.15) so displaced
    // textures with 40-75 deg micro-facets do not get Swiss-cheesed into holes; the
    // morphological nozzle-envelope filter then smoothly dilates steep micro-cliffs to
    // <= max_slope_deg and printhead cone clearance.
    let min_upward_nz = 0.15;

    // Primitive 2: Multi-hit spatial heightfield + morphological nozzle-envelope filter.
    let mut grid = HeightfieldGrid::new(am_min, am_max, step);
    grid.rasterize_mesh(&aligned_mesh, min_upward_nz);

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

        // Precompute 2D signed distance field (mm inward from region boundary / holes) so
        // terrace removal can distinguish true exterior/hole boundary walls from interior
        // terraced wall islands sitting on top of a raised bump.
        let w0 = base_recipe.line_width.mean().clamp(0.95 * d, 1.25 * d);
        let valid_mask: Vec<bool> = region.z_printable.iter().map(|z| z.is_finite()).collect();
        let sdf_2d = compute_distance_field(&grid, &valid_mask, None);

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
            let mut near_boundary = 0usize;
            let mut interior_terrace = 0usize;
            let mut total_pts = 0usize;
            for &p in &path.points {
                total_pts += 1;
                if let Some((ix, iy)) = grid.xy_to_cell(p[0], p[1]) {
                    let c_self = iy * grid.nx + ix;
                    let cell_sdf = sdf_2d[c_self];
                    if !valid_mask[c_self] || cell_sdf <= 1.5 * w0 {
                        near_boundary += 1;
                    }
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
                        if valid_mask[c_self]
                            && cell_sdf > 1.5 * w0
                            && p[2] > region.z_min + 0.05
                        {
                            interior_terrace += 1;
                        }
                    }
                } else {
                    near_boundary += 1;
                }
            }
            // Preserve true exterior/hole boundary walls (`sdf_2d <= 1.5 * w0` or
            // `z <= region.z_min + 0.05`) that lie strictly below the local core surface
            // `z_printable - eff_skin_thickness`; replace horizontal infill, stepped walls
            // protruding above the local core, and interior terraced wall islands sitting
            // strictly inside the displaced region (`sdf_2d > 1.5 * w0`, `z > region.z_min + 0.05`).
            let is_interior_terrace_wall =
                near_boundary == 0 && interior_terrace * 2 >= total_pts;
            let should_replace = if is_wall {
                total_pts > 0
                    && near_tall_rim == 0
                    && in_region * 2 >= total_pts
                    && (above_local_core > 0 || is_interior_terrace_wall)
            } else {
                total_pts > 0 && near_tall_rim == 0 && in_region * 2 >= total_pts
            };
            if should_replace {
                removed_mask[n_idx] = true;
                replaced_count += 1;
            }
        }

        let is_wipe_passthrough = |node: &IRNode| -> bool {
            matches!(
                node,
                IRNode::RawPassthrough { label, .. }
                    if label.to_ascii_lowercase().contains("wipe")
            )
        };
        let is_unretract_passthrough = |node: &IRNode| -> bool {
            matches!(
                node,
                IRNode::RawPassthrough { label, .. }
                    if label.to_ascii_lowercase().contains("unretract")
            )
        };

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

        // Remove orphaned `RawPassthrough` ("wipe" / "unretract") nodes whose adjacent
        // extrude or travel was removed, preventing double retracts/unretracts.
        for n_idx in 0..program.nodes.len() {
            if is_wipe_passthrough(&program.nodes[n_idx]) {
                let prev_ext_kept = program.nodes[..n_idx]
                    .iter()
                    .enumerate()
                    .rev()
                    .find_map(|(i, n)| match n {
                        IRNode::Extrude(_) => Some(!removed_mask[i]),
                        IRNode::Travel(_) => Some(false),
                        _ if is_wipe_passthrough(n) => Some(false),
                        _ => None,
                    })
                    .unwrap_or(false);
                let next_travel_or_ext_removed = program.nodes[(n_idx + 1)..]
                    .iter()
                    .enumerate()
                    .find_map(|(off, n)| match n {
                        IRNode::Travel(_) | IRNode::Extrude(_) => {
                            Some(removed_mask[n_idx + 1 + off])
                        }
                        _ => None,
                    })
                    .unwrap_or(false);
                if !prev_ext_kept || next_travel_or_ext_removed {
                    removed_mask[n_idx] = true;
                }
            }
        }
        for n_idx in 0..program.nodes.len() {
            if is_unretract_passthrough(&program.nodes[n_idx]) {
                let next_ext_kept = program.nodes[(n_idx + 1)..]
                    .iter()
                    .enumerate()
                    .find_map(|(off, n)| match n {
                        IRNode::Extrude(_) => Some(!removed_mask[n_idx + 1 + off]),
                        _ => None,
                    })
                    .unwrap_or(false);
                let prev_travel_or_wipe_removed = program.nodes[..n_idx]
                    .iter()
                    .enumerate()
                    .rev()
                    .find_map(|(i, n)| match n {
                        IRNode::Travel(_) => Some(removed_mask[i]),
                        _ if is_wipe_passthrough(n) => Some(removed_mask[i]),
                        IRNode::Extrude(_) => Some(false),
                        _ => None,
                    })
                    .unwrap_or(false);
                let prev_wipe_removed = program.nodes[..n_idx]
                    .iter()
                    .enumerate()
                    .rev()
                    .find_map(|(i, n)| match n {
                        _ if is_wipe_passthrough(n) => Some(removed_mask[i]),
                        IRNode::Extrude(_) => Some(false),
                        _ => None,
                    })
                    .unwrap_or(false);
                if !next_ext_kept || prev_travel_or_wipe_removed || prev_wipe_removed {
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
        // Whenever a travel is rebuilt via `build_safe_travel` (which handles its own
        // retract/unretract), also drop any immediately adjacent `RawPassthrough("wipe")`
        // before it or `RawPassthrough("unretract")` after it.
        {
            let mut prev_end: Option<Vec3> = None;
            let mut max_z_so_far = 0.0_f64;
            let mut rebuilt_indices: Vec<usize> = Vec::new();
            for (idx, node) in retained.iter_mut().enumerate() {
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
                                rebuilt_indices.push(idx);
                            }
                        }
                        prev_end = Some(dest);
                    }
                    _ => {}
                }
            }
            if !rebuilt_indices.is_empty() {
                let mut drop_mask = vec![false; retained.len()];
                for &idx in &rebuilt_indices {
                    let mut j = idx;
                    while j > 0 {
                        j -= 1;
                        if matches!(retained[j], IRNode::Extrude(_) | IRNode::Travel(_)) {
                            break;
                        }
                        if is_wipe_passthrough(&retained[j]) {
                            drop_mask[j] = true;
                        }
                    }
                    for j in (idx + 1)..retained.len() {
                        if matches!(retained[j], IRNode::Extrude(_) | IRNode::Travel(_)) {
                            break;
                        }
                        if is_unretract_passthrough(&retained[j]) {
                            drop_mask[j] = true;
                        }
                    }
                }
                if drop_mask.iter().any(|&d| d) {
                    let mut idx = 0usize;
                    retained.retain(|_| {
                        let keep = !drop_mask[idx];
                        idx += 1;
                        keep
                    });
                }
            }
        }

        // Helper to splice Z-banded ExtrudePaths into `retained` at each band's exact Z-monotone
        // position (interleaving cleanly with tall rims and kept vertical exterior/hole walls,
        // and ALWAYS strictly before any trailing End G-code macros).
        let splice_banded_paths =
            |retained: &mut Vec<IRNode>,
             by_band: BTreeMap<i64, Vec<ExtrudePath>>,
             layer_idx: usize|
             -> usize {
                if by_band.is_empty() {
                    return 0;
                }
                let mut total_added = 0usize;
                for (_band_id, mut band_paths) in by_band {
                    // All paths inside one Z-band lie within `band_h` of each other in Z.
                    // Order them by greedy nearest-neighbor (reversing open paths when end is closer)
                    // to eliminate cross-part zigzag travel while keeping strict band-by-band Z safety.
                    if band_paths.len() > 2 {
                        let mut ordered: Vec<ExtrudePath> = Vec::with_capacity(band_paths.len());
                        let mut used = vec![false; band_paths.len()];
                        // Start with the path having the lowest starting Z
                        let first_idx = band_paths
                            .iter()
                            .enumerate()
                            .min_by(|(_, a), (_, b)| {
                                let za = a.points.first().map_or(0.0, |p| p[2]);
                                let zb = b.points.first().map_or(0.0, |p| p[2]);
                                za.total_cmp(&zb)
                            })
                            .map(|(i, _)| i)
                            .unwrap_or(0);
                        used[first_idx] = true;
                        let mut cur_end = band_paths[first_idx].end();
                        ordered.push(band_paths[first_idx].clone());
                        for _ in 1..band_paths.len() {
                            // Never visit a path whose mean Z is > 0.015 mm above the lowest remaining
                            // path in this band, preventing flat-nozzle-tip scraping (0.02 mm) while
                            // keeping greedy nearest-neighbor travel order across the plate.
                            let min_rem_z = band_paths
                                .iter()
                                .enumerate()
                                .filter(|(i, ep)| !used[*i] && !ep.points.is_empty())
                                .map(|(_, ep)| {
                                    ep.points.iter().map(|p| p[2]).sum::<f64>()
                                        / ep.points.len() as f64
                                })
                                .fold(f64::INFINITY, f64::min);
                            let mut best_i = None;
                            let mut best_d = f64::INFINITY;
                            let mut best_rev = false;
                            for (i, ep) in band_paths.iter().enumerate() {
                                if used[i] || ep.points.is_empty() {
                                    continue;
                                }
                                let z_mean = ep.points.iter().map(|p| p[2]).sum::<f64>()
                                    / ep.points.len() as f64;
                                if z_mean > min_rem_z + 0.015 {
                                    continue;
                                }
                                let d_fwd = dist2([cur_end[0], cur_end[1]], [ep.start()[0], ep.start()[1]]);
                                if d_fwd < best_d {
                                    best_d = d_fwd;
                                    best_i = Some(i);
                                    best_rev = false;
                                }
                                if !ep.closed {
                                    let d_rev = dist2([cur_end[0], cur_end[1]], [ep.end()[0], ep.end()[1]]);
                                    if d_rev < best_d {
                                        best_d = d_rev;
                                        best_i = Some(i);
                                        best_rev = true;
                                    }
                                }
                            }
                            if let Some(bi) = best_i {
                                used[bi] = true;
                                let mut ep = band_paths[bi].clone();
                                if best_rev && !ep.closed {
                                    ep.points.reverse();
                                    if let SegmentValue::PerSegment(ref mut v) = ep.recipe.line_width {
                                        v.reverse();
                                    }
                                    if let SegmentValue::PerSegment(ref mut v) = ep.recipe.layer_height {
                                        v.reverse();
                                    }
                                    if let SegmentValue::PerSegment(ref mut v) = ep.recipe.print_speed {
                                        v.reverse();
                                    }
                                    if let Some(ref mut fs) = ep.segment_flow_scale {
                                        fs.reverse();
                                    }
                                }
                                cur_end = ep.end();
                                ordered.push(ep);
                            }
                        }
                        band_paths = ordered;
                    }
                    let band_z_peak = band_paths
                        .iter()
                        .flat_map(|ep| ep.points.iter().map(|p| p[2]))
                        .fold(0.0_f64, f64::max);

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
                    let mut trim_start = ins_idx;
                    while trim_start > 0
                        && (matches!(retained[trim_start - 1], IRNode::Travel(_))
                            || is_wipe_passthrough(&retained[trim_start - 1])
                            || is_unretract_passthrough(&retained[trim_start - 1]))
                    {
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
                            IRNode::Extrude(p) => p.points.iter().map(|pt| pt[2]).fold(
                                None,
                                |acc: Option<f64>, z| Some(acc.map_or(z, |a| a.max(z))),
                            ),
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

                    let has_later_extrude = retained[ins_idx..]
                        .iter()
                        .any(|n| matches!(n, IRNode::Extrude(_)));
                    if let Some(prev) = last_pos {
                        let next_target = retained[ins_idx..].iter().find_map(|n| match n {
                            IRNode::Extrude(p) if !p.points.is_empty() => Some(p.start()),
                            IRNode::Travel(t) if !t.points.is_empty() => t.points.first().copied(),
                            IRNode::Macro(_) | IRNode::RawPassthrough { .. } => None,
                            _ => None,
                        });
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

                    let mut tail = retained.split_off(ins_idx);
                    if !has_later_extrude {
                        // Drop any orphaned wipe/unretract passthroughs left after the final
                        // spliced conformal paths (even if separated by `; stop printing object`
                        // or other metadata comments).
                        tail.retain(|n| !is_wipe_passthrough(n) && !is_unretract_passthrough(n));
                    } else {
                        let mut tail_skip = 0usize;
                        while tail_skip < tail.len() && is_unretract_passthrough(&tail[tail_skip]) {
                            tail_skip += 1;
                        }
                        if tail_skip > 0 {
                            tail.drain(0..tail_skip);
                        }
                    }
                    retained.extend(band_nodes);
                    retained.extend(tail);
                }

                total_added
            };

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
            splice_banded_paths(retained, by_band, layer_idx)
        };

        // 1. Progressive morphing layers `k = 1..=morph_layers`.
        // Morph layers always use orthogonal rectilinear cross-bridging for solid mechanical support.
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

        // 2. Select optimal conformal top-skin pattern and precompute perimeters + fill geometry.
        let selected_pattern =
            select_conformal_pattern(&grid, &region.z_printable, anisotropy, options.pattern);
        if r_idx == primary_idx || report.pattern_selected.is_empty() {
            report.pattern_selected = selected_pattern.as_str().to_string();
        }

        let perim_count = options.conformal_perimeters.min(3);

        // Extract conformal boundary & hole perimeter loops at `d = (0.5 + p) * w0` inward from
        // the true boundary (which sits at `sdf_2d == 0.5 * grid.step` between invalid and valid cell centers).
        let boundary_off = 0.5 * grid.step;
        let mut perim_rings: Vec<(usize, Vec<Vec2>)> = Vec::new();
        for p in 0..perim_count {
            let iso = boundary_off + (0.5 + p as f64) * w0;
            let raw_loops = extract_marching_squares_loops(&grid, &sdf_2d, iso, 2.5 * w0);
            for ring in raw_loops {
                let clean = smooth_and_resample_loop(
                    &ring,
                    &grid,
                    &region.z_printable,
                    options.max_seg_len_mm,
                );
                if clean.len() >= 3 {
                    perim_rings.push((p, clean));
                }
            }
        }

        let fill_inset = if perim_count > 0 && !perim_rings.is_empty() {
            (perim_count as f64) * w0
        } else {
            inset_mm
        };
        let interior_mask: Vec<bool> = (0..valid_mask.len())
            .map(|i| valid_mask[i] && sdf_2d[i] >= boundary_off + fill_inset)
            .collect();

        // Precompute top-skin interior fill geometry for the selected pattern.
        let top_aligned_segs: Vec<[Vec2; 2]> = if selected_pattern == ConformalPattern::Aligned {
            generate_clipped_scanlines(
                &grid,
                &region.z_printable,
                dom_rad,
                line_spacing,
                fill_inset + 0.35 * w0,
                min_run_len,
            )
        } else {
            Vec::new()
        };
        let sub_skin_segs: Vec<[Vec2; 2]> = if eff_skin_layers > 1 {
            generate_clipped_scanlines(
                &grid,
                &region.z_printable,
                cross_rad,
                line_spacing,
                fill_inset + 0.35 * w0,
                min_run_len,
            )
        } else {
            Vec::new()
        };
        let top_contour_loops: Vec<Vec<Vec2>> = if selected_pattern == ConformalPattern::Contour {
            let d_geo = compute_distance_field(&grid, &interior_mask, Some(&region.z_printable));
            generate_contour_loops(&grid, &region.z_printable, &d_geo, w0, options.max_seg_len_mm)
        } else {
            Vec::new()
        };
        let top_streamlines: Vec<(Vec<Vec2>, Vec<f64>)> =
            if selected_pattern == ConformalPattern::Streamline {
                generate_streamline_paths(&grid, &region.z_printable, &interior_mask, w0, dom_rad, d)
            } else {
                Vec::new()
            };
        let top_fermat_spirals: Vec<Vec<Vec2>> = if selected_pattern == ConformalPattern::Fermat {
            let d_geo = compute_distance_field(&grid, &interior_mask, Some(&region.z_printable));
            generate_fermat_spiral_paths(
                &grid,
                &region.z_printable,
                &interior_mask,
                &d_geo,
                w0,
                options.max_seg_len_mm,
            )
        } else {
            Vec::new()
        };

        // 3. Conformal top skin layers `s = 1..=eff_skin_layers`.
        // Scale Z-band height to the minimum slope-compressed `lh` (`h_min`) so even steep
        // 50-75 deg deep-ridge textures (like Bark) never exceed `0.5 * lh_k` nozzle-tip clearance.
        let skin_band_h = (0.45 * h_min.min(h_skin)).clamp(0.038, 0.060);
        for s in 1..=eff_skin_layers {
            max_layer_index += 1;
            let is_topmost = s == eff_skin_layers;
            let z_off = (eff_skin_layers - s) as f64 * h_skin;
            let z_fn = |_x: f64, _y: f64, z_top: f64| -> (f64, f64) { (z_top - z_off, h_skin) };
            let skin_speed = if is_topmost { 42.0 } else { 52.0 };

            let mut by_band: BTreeMap<i64, Vec<ExtrudePath>> = BTreeMap::new();

            // Emit conformal boundary & hole perimeters on this skin layer.
            for (p_idx, ring) in &perim_rings {
                let role = if *p_idx == 0 {
                    Role::OuterWall
                } else {
                    Role::InnerWall
                };
                let banded = build_conformal_polyline_banded(
                    ring,
                    true,
                    None,
                    &grid,
                    &region.z_printable,
                    &z_fn,
                    z_start,
                    skin_band_h,
                    &base_recipe,
                    &machine,
                    options,
                    role,
                    "conformal_perimeter",
                    max_layer_index,
                    skin_speed,
                    h_min,
                    h_max,
                );
                report.conformal_perimeters_added += banded.len();
                for (band_id, ep) in banded {
                    by_band.entry(band_id).or_default().push(ep);
                }
            }

            // Emit interior skin fill.
            if !is_topmost {
                for &seg in &sub_skin_segs {
                    let banded = build_conformal_paths_banded(
                        seg,
                        &grid,
                        &region.z_printable,
                        &z_fn,
                        z_start,
                        skin_band_h,
                        &base_recipe,
                        &machine,
                        options,
                        Role::Infill,
                        "conformal_sub_skin",
                        max_layer_index,
                        skin_speed,
                        h_min,
                        h_max,
                    );
                    for (band_id, ep) in banded {
                        by_band.entry(band_id).or_default().push(ep);
                    }
                }
            } else {
                // `Role::Optical` maps to `;TYPE:Top surface` in OrcaSlicer Preview while
                // preserving `is_visible_surface() == true` and `feature_id == "conformal_top_skin"`.
                match selected_pattern {
                    ConformalPattern::Aligned | ConformalPattern::Auto => {
                        for &seg in &top_aligned_segs {
                            let banded = build_conformal_paths_banded(
                                seg,
                                &grid,
                                &region.z_printable,
                                &z_fn,
                                z_start,
                                skin_band_h,
                                &base_recipe,
                                &machine,
                                options,
                                Role::Optical,
                                "conformal_top_skin",
                                max_layer_index,
                                skin_speed,
                                h_min,
                                h_max,
                            );
                            for (band_id, ep) in banded {
                                by_band.entry(band_id).or_default().push(ep);
                            }
                        }
                    }
                    ConformalPattern::Contour => {
                        for ring in &top_contour_loops {
                            let banded = build_conformal_polyline_banded(
                                ring,
                                true,
                                None,
                                &grid,
                                &region.z_printable,
                                &z_fn,
                                z_start,
                                skin_band_h,
                                &base_recipe,
                                &machine,
                                options,
                                Role::Optical,
                                "conformal_top_skin",
                                max_layer_index,
                                skin_speed,
                                h_min,
                                h_max,
                            );
                            for (band_id, ep) in banded {
                                by_band.entry(band_id).or_default().push(ep);
                            }
                        }
                    }
                    ConformalPattern::Streamline => {
                        for (poly, widths) in &top_streamlines {
                            let banded = build_conformal_polyline_banded(
                                poly,
                                false,
                                Some(widths.as_slice()),
                                &grid,
                                &region.z_printable,
                                &z_fn,
                                z_start,
                                skin_band_h,
                                &base_recipe,
                                &machine,
                                options,
                                Role::Optical,
                                "conformal_top_skin",
                                max_layer_index,
                                skin_speed,
                                h_min,
                                h_max,
                            );
                            for (band_id, ep) in banded {
                                by_band.entry(band_id).or_default().push(ep);
                            }
                        }
                    }
                    ConformalPattern::Fermat => {
                        for poly in &top_fermat_spirals {
                            let banded = build_conformal_polyline_banded(
                                poly,
                                false,
                                None,
                                &grid,
                                &region.z_printable,
                                &z_fn,
                                z_start,
                                skin_band_h,
                                &base_recipe,
                                &machine,
                                options,
                                Role::Optical,
                                "conformal_top_skin",
                                max_layer_index,
                                skin_speed,
                                h_min,
                                h_max,
                            );
                            for (band_id, ep) in banded {
                                by_band.entry(band_id).or_default().push(ep);
                            }
                        }
                    }
                }
            }

            let added = splice_banded_paths(&mut retained, by_band, max_layer_index);
            report.conformal_paths_added += added;
        }

        program.nodes = retained;
    }

    Ok(report)
}
