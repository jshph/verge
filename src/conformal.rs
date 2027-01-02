//! Non-planar conformal top-skin engine for curved and displaced 3D meshes.
//!
//! Turns OrcaSlicer/PrusaSlicer's planar-terraced top layers over curved or displaced
//! 3D surfaces into physically verified, nozzle-envelope-safe, structure-tensor-aligned
//! conformal toolpaths.
//!
//! Four-primitive architecture (pure Rust, zero new external dependencies):
//! 1. Pure-Rust 3MF Production Extension & binary/ASCII STL mesh loader.
//! 2. Multi-hit upward-facing spatial heightfield + morphological nozzle-envelope filter.
//! 3. Exact 3D planar-core clipping + direct 2-layer adaptive conformal bridge & top-skin
//!    shell (with automatic multi-pass local sub-bridges on steep slopes).
//! 4. Unified valley-to-peak uphill stroke scheduling with continuous serpentine stitching,
//!    slope-compensated bead geometry, and volumetric-flow / flow-slew-safe speed scheduling.

use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BinaryHeap, HashMap, VecDeque};
use std::f64::consts::PI;

use crate::compiler::stadium_area_mm2;
use crate::conformal_patterns::{
    AutoPatternChoice, PatternGrid, choose_auto_pattern, generate_serpentine_ribbons,
    generate_t_field_ribbons, generate_topo_contours, generate_uphill_streamlines,
    preferred_serpentine_angle,
};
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

/// Build one continuous, verification-safe conformal `ExtrudePath` from an arbitrary 2D polyline
/// (open or closed), with slope-compensated bead geometry and flow-slew-safe speed scheduling.
/// Compute perpendicular distance from 3D point `p` to segment `[a, b]` and parameter `t in [0, 1]`.
#[inline]
fn point_to_segment_dist_3d(p: Vec3, a: Vec3, b: Vec3) -> (f64, f64) {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let len2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
    if len2 <= 1e-12 {
        return (dist3(p, a), 0.0);
    }
    let ap = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
    let t = ((ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / len2).clamp(0.0, 1.0);
    let proj = [a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2]];
    (dist3(p, proj), t)
}

/// 3D Ramer-Douglas-Peucker simplification that collapses redundant micro-segments on flat
/// and gently curved conformal spans while preserving XY geometry (`<= eps_xy_mm`), tight Z
/// fidelity (`<= eps_z_mm`), layer-height transitions (`<= 0.015 mm`), adaptive width
/// transitions (`<= 0.025 mm`), and `<= max_len_mm`.
fn simplify_conformal_indices(
    pts: &[Vec3],
    lhs: &[f64],
    w_ovr: Option<&[f64]>,
    closed: bool,
    eps_xy_mm: f64,
    eps_z_mm: f64,
    max_len_mm: f64,
) -> Vec<usize> {
    let n = pts.len();
    if n <= 2 {
        return (0..n).collect();
    }
    let mut keep = vec![false; n];
    keep[0] = true;
    keep[n - 1] = true;

    let mut stack: Vec<(usize, usize)> = Vec::with_capacity(64);
    if closed && n >= 4 && dist3(pts[0], pts[n - 1]) < 1e-2 {
        let mid = n / 2;
        keep[mid] = true;
        stack.push((0, mid));
        stack.push((mid, n - 1));
    } else {
        stack.push((0, n - 1));
    }

    while let Some((lo, hi)) = stack.pop() {
        if hi <= lo + 1 {
            continue;
        }
        let a = pts[lo];
        let b = pts[hi];
        let chord_len = dist3(a, b);
        let mut best_idx = (lo + hi) / 2;
        let mut best_score = 0.0_f64;
        let mut exceeds = chord_len > max_len_mm;

        for i in (lo + 1)..hi {
            let (d_geom, t) = point_to_segment_dist_3d(pts[i], a, b);
            let z_interp = a[2] + t * (b[2] - a[2]);
            let d_z = (pts[i][2] - z_interp).abs();
            let lh_interp = lhs[lo] + t * (lhs[hi] - lhs[lo]);
            let d_lh = (lhs[i] - lh_interp).abs();
            let d_w = w_ovr.map_or(0.0, |w| {
                let w_interp = w[lo] + t * (w[hi] - w[lo]);
                (w[i] - w_interp).abs()
            });
            let score = (d_geom / eps_xy_mm)
                .max(d_z / eps_z_mm)
                .max(d_lh / 0.015)
                .max(d_w / 0.025);
            if d_geom > eps_xy_mm || d_z > eps_z_mm || d_lh > 0.015 || d_w > 0.025 {
                exceeds = true;
            }
            if score > best_score {
                best_score = score;
                best_idx = i;
            }
        }

        if exceeds {
            keep[best_idx] = true;
            stack.push((lo, best_idx));
            stack.push((best_idx, hi));
        }
    }

    keep.into_iter()
        .enumerate()
        .filter_map(|(i, k)| k.then_some(i))
        .collect()
}

/// Build a continuous 3D conformal `ExtrudePath` along `poly_xy` (open or closed),
/// sampling `z_and_lh_at` at `<= max_seg_len_mm`, applying slope-compensated bead width/height,
/// volumetric-flow + Z-velocity clamping, and PA flow-slew limiting.
#[allow(clippy::too_many_arguments)]
fn build_conformal_polyline_continuous<F>(
    poly_xy: &[Vec2],
    closed: bool,
    width_overrides: Option<&[f64]>,
    grid: &HeightfieldGrid,
    z_printable: &[f64],
    z_and_lh_at: F,
    base_recipe: &ProcessRecipe,
    machine: &MachineProfile,
    options: &ConformalOptions,
    role: Role,
    feature_id: &str,
    layer_index: usize,
    target_speed: f64,
    h_min: f64,
    h_max: f64,
) -> Option<ExtrudePath>
where
    F: Fn(f64, f64, f64) -> (f64, f64),
{
    if poly_xy.len() < 2 {
        return None;
    }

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
            let (z_top, gx, gy) = sample_surface_and_grad(grid, z_printable, x, y)?;
            let (z_cur, lh_cur) = z_and_lh_at(x, y, z_top);
            if !z_cur.is_finite() || z_cur <= 0.05 {
                return None;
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
        return None;
    }

    // Eliminate micro-segments (< 0.05 mm) before computing flow.
    let mut pts = vec![raw_pts[0]];
    let mut grads = vec![raw_grads[0]];
    let mut lhs_v = vec![raw_lhs[0]];
    let mut w_ovr = raw_w_ovr.as_ref().map(|w| vec![w[0]]);
    for i in 1..raw_pts.len() {
        let is_last = i + 1 == raw_pts.len();
        if is_last || dist3(*pts.last().unwrap(), raw_pts[i]) >= 0.05 {
            if is_last && pts.len() >= 2 && dist3(*pts.last().unwrap(), raw_pts[i]) < 0.05 {
                *pts.last_mut().unwrap() = raw_pts[i];
                *grads.last_mut().unwrap() = raw_grads[i];
                *lhs_v.last_mut().unwrap() = raw_lhs[i];
                if let (Some(cw), Some(wo)) = (w_ovr.as_mut(), raw_w_ovr.as_ref()) {
                    *cw.last_mut().unwrap() = wo[i];
                }
            } else {
                pts.push(raw_pts[i]);
                grads.push(raw_grads[i]);
                lhs_v.push(raw_lhs[i]);
                if let (Some(cw), Some(wo)) = (w_ovr.as_mut(), raw_w_ovr.as_ref()) {
                    cw.push(wo[i]);
                }
            }
        }
    }

    // Simplify redundant collinear / gently curved 3D micro-segments (<= 0.018 mm XY error,
    // <= 0.005 mm Z error, <= 2.5 mm max segment length) to eliminate firmware & kinematic stutter.
    if pts.len() >= 4 {
        let keep_idx = simplify_conformal_indices(
            &pts,
            &lhs_v,
            w_ovr.as_deref(),
            closed,
            0.018,
            0.005,
            2.5,
        );
        if keep_idx.len() >= 2 && keep_idx.len() < pts.len() {
            pts = keep_idx.iter().map(|&i| pts[i]).collect();
            grads = keep_idx.iter().map(|&i| grads[i]).collect();
            lhs_v = keep_idx.iter().map(|&i| lhs_v[i]).collect();
            if let Some(wo) = w_ovr.as_mut() {
                *wo = keep_idx.iter().map(|&i| wo[i]).collect();
            }
        }
    }

    let m_sub = pts.len().saturating_sub(1);
    let run_len: f64 = pts.windows(2).map(|w| dist3(w[0], w[1])).sum();
    if m_sub == 0 || run_len < 0.08 {
        return None;
    }

    let d = machine.nozzle_diameter;
    let ext = &machine.extruder;
    let lw_lo = (0.65 * d).max(ext.min_line_width_ratio * d);
    let lw_hi = (1.55 * d).min(ext.max_line_width_ratio * d);
    let w0_default = base_recipe.line_width.mean().clamp(0.95 * d, 1.25 * d);
    let flow_ratio = base_recipe.flow_ratio.clamp(0.5, 1.5);
    let max_q = 0.85 * machine.max_volumetric_flow;
    let min_v = machine.min_print_speed.max(5.0);
    let max_slew = 0.35 * ext.max_flow_slew_rate.max(10.0);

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

    Some(ExtrudePath::new(
        pts,
        role,
        recipe,
        Provenance::new(feature_id, Some(layer_index)).with_tag("conformal"),
        closed,
    ))
}

fn reverse_extrude_path(ep: &mut ExtrudePath) {
    if ep.closed || ep.points.len() < 2 {
        return;
    }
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
    ep.arcs.clear();
}

/// Result of clipping an existing planar `ExtrudePath` against the 3D `z_core(x, y)` ceiling.
enum PlanarClipResult {
    KeepAll,
    DropAll,
    Clipped(Vec<ExtrudePath>),
}

/// Extract per-segment `(lw, lh, spd, flow_scale)` for edge `e` of `path`.
#[inline]
fn seg_meta_at(path: &ExtrudePath, e: usize) -> (f64, f64, f64, Option<f64>) {
    let lw = path.recipe.line_width.at(e);
    let lh = path.recipe.layer_height.at(e);
    let spd = path.recipe.print_speed.at(e);
    let fs = path
        .segment_flow_scale
        .as_ref()
        .and_then(|v| v.get(e).or_else(|| v.last()).copied());
    (lw, lh, spd, fs)
}

/// Build an open clipped sub-run `ExtrudePath` from points and per-segment metadata, preserving
/// scalar vs `PerSegment` structure and `provenance` from `orig`.
fn build_clipped_subpath(
    orig: &ExtrudePath,
    pts: Vec<Vec3>,
    lws: Vec<f64>,
    lhs: Vec<f64>,
    spds: Vec<f64>,
    fss: Option<Vec<f64>>,
    min_len: f64,
) -> Option<ExtrudePath> {
    if pts.len() < 2 || lws.len() != pts.len() - 1 {
        return None;
    }
    let len: f64 = pts.windows(2).map(|w| dist3(w[0], w[1])).sum();
    if len < min_len {
        return None;
    }
    let mut recipe = orig.recipe.clone();
    if matches!(orig.recipe.line_width, SegmentValue::PerSegment(_)) {
        recipe.line_width = SegmentValue::PerSegment(lws);
    }
    if matches!(orig.recipe.layer_height, SegmentValue::PerSegment(_)) {
        recipe.layer_height = SegmentValue::PerSegment(lhs);
    }
    if matches!(orig.recipe.print_speed, SegmentValue::PerSegment(_)) {
        recipe.print_speed = SegmentValue::PerSegment(spds);
    }
    let mut ep = ExtrudePath::new(pts, orig.role, recipe, orig.provenance.clone(), false);
    ep.contracts = orig.contracts.clone();
    ep.segment_flow_scale = fss;
    Some(ep)
}

/// Clip a planar `ExtrudePath` to keep only portions where `p[2] <= z_limit(p[0], p[1])`.
/// Points outside `region` (where `z_limit` returns `None`) are kept untouched.
fn clip_planar_path_to_z_limit<F>(
    path: &ExtrudePath,
    step_mm: f64,
    min_run_len: f64,
    z_limit: F,
) -> PlanarClipResult
where
    F: Fn(f64, f64) -> Option<f64>,
{
    if path.points.len() < 2 {
        return PlanarClipResult::KeepAll;
    }

    let mut any_dropped = false;
    let mut any_kept = false;

    let n_pts = path.points.len();
    let wrap_close = path.closed && dist3(path.points[0], path.points[n_pts - 1]) > 0.05;
    let n_edges = if wrap_close { n_pts } else { n_pts - 1 };

    let excess_at = |p: Vec3| -> f64 {
        match z_limit(p[0], p[1]) {
            Some(lim) => p[2] - lim,
            None => -1.0, // Outside region -> keep
        }
    };

    let has_fs = path
        .segment_flow_scale
        .as_ref()
        .is_some_and(|v| !v.is_empty());
    let mut runs: Vec<ExtrudePath> = Vec::new();
    let mut cur_pts: Vec<Vec3> = Vec::new();
    let mut cur_lw: Vec<f64> = Vec::new();
    let mut cur_lh: Vec<f64> = Vec::new();
    let mut cur_spd: Vec<f64> = Vec::new();
    let mut cur_fs: Option<Vec<f64>> = if has_fs { Some(Vec::new()) } else { None };

    let flush_run = |runs: &mut Vec<ExtrudePath>,
                     cur_pts: &mut Vec<Vec3>,
                     cur_lw: &mut Vec<f64>,
                     cur_lh: &mut Vec<f64>,
                     cur_spd: &mut Vec<f64>,
                     cur_fs: &mut Option<Vec<f64>>| {
        if cur_pts.len() >= 2 {
            let pts = std::mem::take(cur_pts);
            let lws = std::mem::take(cur_lw);
            let lhs = std::mem::take(cur_lh);
            let spds = std::mem::take(cur_spd);
            let fss = cur_fs.as_mut().map(std::mem::take);
            if let Some(ep) = build_clipped_subpath(path, pts, lws, lhs, spds, fss, min_run_len) {
                runs.push(ep);
            }
        } else {
            cur_pts.clear();
            cur_lw.clear();
            cur_lh.clear();
            cur_spd.clear();
            if let Some(fs) = cur_fs.as_mut() {
                fs.clear();
            }
        }
    };

    let sample_step = (0.5 * step_mm).clamp(0.12, 0.25);

    // For closed planar loops, rotate iteration to start at a dropped vertex so a kept arc
    // wrapping across vertex 0 is never artificially split into two separate sub-runs.
    let start_edge = if path.closed {
        (0..n_edges)
            .find(|&i| excess_at(path.points[i]) > 0.0)
            .unwrap_or(0)
    } else {
        0
    };

    for step_i in 0..n_edges {
        let e = (start_edge + step_i) % n_edges;
        let a = path.points[e];
        let b = path.points[(e + 1) % n_pts];
        let seg_l = dist2([a[0], a[1]], [b[0], b[1]]);
        let n_sub = ((seg_l / sample_step).ceil() as usize).max(1);
        let (lw, lh, spd, fs) = seg_meta_at(path, e);

        let mut prev_p = a;
        let mut prev_ex = excess_at(a);
        // Coalesce consecutive kept sub-samples along the same straight edge `a -> b`
        // so clipped planar paths never shatter into 0.15 mm micro-segments.
        let mut edge_kept_start: Option<Vec3> = None;
        let mut edge_kept_end: Vec3 = a;

        for s in 1..=n_sub {
            let t = s as f64 / n_sub as f64;
            let curr_p = [
                a[0] + t * (b[0] - a[0]),
                a[1] + t * (b[1] - a[1]),
                a[2] + t * (b[2] - a[2]),
            ];
            let curr_ex = excess_at(curr_p);

            let prev_in = prev_ex <= 0.0;
            let curr_in = curr_ex <= 0.0;

            if prev_in && curr_in {
                any_kept = true;
                if edge_kept_start.is_none() {
                    edge_kept_start = Some(prev_p);
                }
                edge_kept_end = curr_p;
            } else if prev_in && !curr_in {
                any_kept = true;
                any_dropped = true;
                let denom = curr_ex - prev_ex;
                let frac = if denom.abs() > 1e-9 {
                    (-prev_ex / denom).clamp(0.0, 1.0)
                } else {
                    0.5
                };
                let pc = [
                    prev_p[0] + frac * (curr_p[0] - prev_p[0]),
                    prev_p[1] + frac * (curr_p[1] - prev_p[1]),
                    prev_p[2] + frac * (curr_p[2] - prev_p[2]),
                ];
                let p_start = edge_kept_start.take().unwrap_or(prev_p);
                if cur_pts.is_empty() {
                    cur_pts.push(p_start);
                }
                if dist3(*cur_pts.last().unwrap(), pc) > 1e-4 {
                    cur_pts.push(pc);
                    cur_lw.push(lw);
                    cur_lh.push(lh);
                    cur_spd.push(spd);
                    if let (Some(cf), Some(fv)) = (cur_fs.as_mut(), fs) {
                        cf.push(fv);
                    }
                }
                flush_run(
                    &mut runs,
                    &mut cur_pts,
                    &mut cur_lw,
                    &mut cur_lh,
                    &mut cur_spd,
                    &mut cur_fs,
                );
            } else if !prev_in && curr_in {
                any_kept = true;
                any_dropped = true;
                let denom = curr_ex - prev_ex;
                let frac = if denom.abs() > 1e-9 {
                    (-prev_ex / denom).clamp(0.0, 1.0)
                } else {
                    0.5
                };
                let pc = [
                    prev_p[0] + frac * (curr_p[0] - prev_p[0]),
                    prev_p[1] + frac * (curr_p[1] - prev_p[1]),
                    prev_p[2] + frac * (curr_p[2] - prev_p[2]),
                ];
                edge_kept_start = Some(pc);
                edge_kept_end = curr_p;
            } else {
                any_dropped = true;
            }

            prev_p = curr_p;
            prev_ex = curr_ex;
        }

        if let Some(p_start) = edge_kept_start.take() {
            if cur_pts.is_empty() {
                cur_pts.push(p_start);
            }
            if dist3(*cur_pts.last().unwrap(), edge_kept_end) > 1e-4 {
                cur_pts.push(edge_kept_end);
                cur_lw.push(lw);
                cur_lh.push(lh);
                cur_spd.push(spd);
                if let (Some(cf), Some(fv)) = (cur_fs.as_mut(), fs) {
                    cf.push(fv);
                }
            }
        }
    }

    flush_run(
        &mut runs,
        &mut cur_pts,
        &mut cur_lw,
        &mut cur_lh,
        &mut cur_spd,
        &mut cur_fs,
    );

    if !any_dropped {
        PlanarClipResult::KeepAll
    } else if !any_kept || runs.is_empty() {
        PlanarClipResult::DropAll
    } else {
        PlanarClipResult::Clipped(runs)
    }
}

/// Split a conformal `ExtrudePath` at horizontal plane `z = z_cut` into `(below_or_eq, above)`.
fn split_extrude_path_at_z(ep: &ExtrudePath, z_cut: f64) -> (Vec<ExtrudePath>, Vec<ExtrudePath>) {
    if ep.points.len() < 2 {
        return (Vec::new(), Vec::new());
    }
    let z_lo = ep.points.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min);
    let z_hi = ep.points.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
    if z_hi <= z_cut + 1e-6 {
        return (vec![ep.clone()], Vec::new());
    }
    if z_lo > z_cut - 1e-6 {
        return (Vec::new(), vec![ep.clone()]);
    }

    let n_pts = ep.points.len();
    let wrap_close = ep.closed && dist3(ep.points[0], ep.points[n_pts - 1]) > 0.05;
    let n_edges = if wrap_close { n_pts } else { n_pts - 1 };
    let has_fs = ep
        .segment_flow_scale
        .as_ref()
        .is_some_and(|v| !v.is_empty());

    let mut below_runs: Vec<ExtrudePath> = Vec::new();
    let mut above_runs: Vec<ExtrudePath> = Vec::new();

    let mut cur_is_below = ep.points[0][2] <= z_cut;
    let mut cur_pts: Vec<Vec3> = vec![ep.points[0]];
    let mut cur_lw: Vec<f64> = Vec::new();
    let mut cur_lh: Vec<f64> = Vec::new();
    let mut cur_spd: Vec<f64> = Vec::new();
    let mut cur_fs: Option<Vec<f64>> = if has_fs { Some(Vec::new()) } else { None };

    let min_sub_len = if ep.role.is_visible_surface()
        && matches!(
            ep.provenance.feature_id.as_str(),
            "conformal_top_skin" | "conformal_perimeter"
        )
    {
        1.0
    } else {
        0.08
    };

    let flush = |is_below: bool,
                 below_runs: &mut Vec<ExtrudePath>,
                 above_runs: &mut Vec<ExtrudePath>,
                 cur_pts: &mut Vec<Vec3>,
                 cur_lw: &mut Vec<f64>,
                 cur_lh: &mut Vec<f64>,
                 cur_spd: &mut Vec<f64>,
                 cur_fs: &mut Option<Vec<f64>>| {
        if cur_pts.len() >= 2 {
            let pts = std::mem::take(cur_pts);
            let lws = std::mem::take(cur_lw);
            let lhs = std::mem::take(cur_lh);
            let spds = std::mem::take(cur_spd);
            let fss = cur_fs.as_mut().map(std::mem::take);
            if let Some(sub) = build_clipped_subpath(ep, pts, lws, lhs, spds, fss, min_sub_len) {
                if is_below {
                    below_runs.push(sub);
                } else {
                    above_runs.push(sub);
                }
            }
        } else {
            cur_pts.clear();
            cur_lw.clear();
            cur_lh.clear();
            cur_spd.clear();
            if let Some(fs) = cur_fs.as_mut() {
                fs.clear();
            }
        }
    };

    for e in 0..n_edges {
        let p0 = ep.points[e];
        let p1 = ep.points[(e + 1) % n_pts];
        let (lw, lh, spd, fs) = seg_meta_at(ep, e);
        let b1 = p1[2] <= z_cut;

        if b1 == cur_is_below {
            if dist3(*cur_pts.last().unwrap(), p1) > 1e-4 {
                cur_pts.push(p1);
                cur_lw.push(lw);
                cur_lh.push(lh);
                cur_spd.push(spd);
                if let (Some(cf), Some(fv)) = (cur_fs.as_mut(), fs) {
                    cf.push(fv);
                }
            }
        } else {
            let dz = p1[2] - p0[2];
            let t = if dz.abs() > 1e-9 {
                ((z_cut - p0[2]) / dz).clamp(0.0, 1.0)
            } else {
                0.5
            };
            let pc = [
                p0[0] + t * (p1[0] - p0[0]),
                p0[1] + t * (p1[1] - p0[1]),
                z_cut,
            ];
            if dist3(*cur_pts.last().unwrap(), pc) > 1e-4 {
                cur_pts.push(pc);
                cur_lw.push(lw);
                cur_lh.push(lh);
                cur_spd.push(spd);
                if let (Some(cf), Some(fv)) = (cur_fs.as_mut(), fs) {
                    cf.push(fv);
                }
            }
            flush(
                cur_is_below,
                &mut below_runs,
                &mut above_runs,
                &mut cur_pts,
                &mut cur_lw,
                &mut cur_lh,
                &mut cur_spd,
                &mut cur_fs,
            );
            cur_is_below = b1;
            cur_pts.push(pc);
            if dist3(pc, p1) > 1e-4 {
                cur_pts.push(p1);
                cur_lw.push(lw);
                cur_lh.push(lh);
                cur_spd.push(spd);
                if let (Some(cf), Some(fv)) = (cur_fs.as_mut(), fs) {
                    cf.push(fv);
                }
            }
        }
    }

    flush(
        cur_is_below,
        &mut below_runs,
        &mut above_runs,
        &mut cur_pts,
        &mut cur_lw,
        &mut cur_lh,
        &mut cur_spd,
        &mut cur_fs,
    );

    (below_runs, above_runs)
}

/// 2D deposited-height grid (`cell = 0.25 mm`) used by the physics-aware continuous stroke
/// scheduler to guarantee zero nozzle-tip collisions against both the planar core and
/// already-printed conformal strokes.
struct DepGrid {
    x_min: f64,
    y_min: f64,
    cell: f64,
    nx: usize,
    ny: usize,
    z_dep: Vec<f64>,
    tip_offsets: Vec<(isize, isize)>,
    shroud_offsets: Vec<(isize, isize, f64)>,
    min_shroud_clear: f64,
    outside_max_z: f64,
    max_z: f64,
}

impl DepGrid {
    fn new(grid: &HeightfieldGrid, tip_r_eff: f64) -> Self {
        let cell = 0.25_f64;
        let x_max = grid.x_min + grid.nx as f64 * grid.step;
        let y_max = grid.y_min + grid.ny as f64 * grid.step;
        let nx = (((x_max - grid.x_min) / cell).ceil() as usize + 2).max(4);
        let ny = (((y_max - grid.y_min) / cell).ceil() as usize + 2).max(4);
        let r_cells = (tip_r_eff / cell).ceil() as isize;
        let mut tip_offsets = Vec::new();
        for dy in -r_cells..=r_cells {
            for dx in -r_cells..=r_cells {
                let d = ((dx * dx + dy * dy) as f64).sqrt() * cell;
                if d <= tip_r_eff + 1e-6 {
                    tip_offsets.push((dx, dy));
                }
            }
        }
        Self {
            x_min: grid.x_min,
            y_min: grid.y_min,
            cell,
            nx,
            ny,
            z_dep: vec![f64::NEG_INFINITY; nx * ny],
            tip_offsets,
            shroud_offsets: Vec::new(),
            min_shroud_clear: f64::INFINITY,
            outside_max_z: f64::NEG_INFINITY,
            max_z: f64::NEG_INFINITY,
        }
    }

    fn attach_shroud(&mut self, machine: &MachineProfile) {
        self.shroud_offsets.clear();
        let cell = self.cell;
        let ph = &machine.printhead;
        let tan_cone = ph.cone_angle_deg.to_radians().tan().max(1e-3);
        let cone_outer_r = ph.tip_radius + ph.shroud_clearance_z / tan_cone;
        let near_r = ph.shroud_radius.min((cone_outer_r + 1.5).max(6.0));

        let mut push_ring = |r_max: f64, r_min: f64, stride: isize| {
            let r_cells = (r_max / cell).ceil() as isize;
            let mut dy = -r_cells;
            while dy <= r_cells {
                let mut dx = -r_cells;
                while dx <= r_cells {
                    let r = ((dx * dx + dy * dy) as f64).sqrt() * cell;
                    if r > r_min && r <= r_max + 1e-6 {
                        // Conservative clearance vs verifier's `ph.clearance_z(r) + 0.25`.
                        let cz = ph.clearance_z((r - cell).max(0.0)) + 0.15;
                        self.shroud_offsets.push((dx, dy, cz));
                    }
                    dx += stride;
                }
                dy += stride;
            }
        };
        push_ring(near_r, ph.tip_radius, 1);
        if ph.shroud_radius > near_r + cell {
            let stride_far = (1.0 / cell).round().max(2.0) as isize;
            push_ring(ph.shroud_radius, near_r, stride_far);
        }
        self.min_shroud_clear = self
            .shroud_offsets
            .iter()
            .map(|&(_, _, cz)| cz)
            .fold(f64::INFINITY, f64::min);
    }

    fn with_shroud(grid: &HeightfieldGrid, tip_r_eff: f64, machine: &MachineProfile) -> Self {
        let travel_tip_r = (tip_r_eff - 0.15).max(machine.printhead.tip_radius + 0.45);
        let mut dep = Self::new(grid, travel_tip_r);
        dep.attach_shroud(machine);
        dep
    }

    #[inline]
    fn xy_to_cell(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        let fx = (x - self.x_min) / self.cell;
        let fy = (y - self.y_min) / self.cell;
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

    fn stamp_segment(&mut self, a: Vec3, b: Vec3) {
        let len = dist2([a[0], a[1]], [b[0], b[1]]);
        let steps = ((len / (0.5 * self.cell)).ceil() as usize).max(1);
        for s in 0..=steps {
            let t = s as f64 / steps as f64;
            let x = a[0] + t * (b[0] - a[0]);
            let y = a[1] + t * (b[1] - a[1]);
            let z = a[2] + t * (b[2] - a[2]);
            if z > self.max_z {
                self.max_z = z;
            }
            if let Some((ix, iy)) = self.xy_to_cell(x, y) {
                let idx = iy * self.nx + ix;
                if z > self.z_dep[idx] {
                    self.z_dep[idx] = z;
                }
            } else if z > self.outside_max_z {
                self.outside_max_z = z;
            }
        }
    }

    fn stamp_path(&mut self, ep: &ExtrudePath) {
        if ep.points.is_empty() {
            return;
        }
        if ep.points.len() == 1 {
            let p = ep.points[0];
            if p[2] > self.max_z {
                self.max_z = p[2];
            }
            if let Some((ix, iy)) = self.xy_to_cell(p[0], p[1]) {
                let idx = iy * self.nx + ix;
                if p[2] > self.z_dep[idx] {
                    self.z_dep[idx] = p[2];
                }
            } else if p[2] > self.outside_max_z {
                self.outside_max_z = p[2];
            }
            return;
        }
        for w in ep.points.windows(2) {
            self.stamp_segment(w[0], w[1]);
        }
        if ep.closed && dist3(ep.points[0], *ep.points.last().unwrap()) > 0.05 {
            self.stamp_segment(*ep.points.last().unwrap(), ep.points[0]);
        }
    }

    #[inline]
    fn max_z_in_tip(&self, x: f64, y: f64) -> f64 {
        let Some((ix, iy)) = self.xy_to_cell(x, y) else {
            return f64::NEG_INFINITY;
        };
        let mut z_max = f64::NEG_INFINITY;
        for &(dx, dy) in &self.tip_offsets {
            let nx_i = ix as isize + dx;
            let ny_i = iy as isize + dy;
            if nx_i >= 0
                && (nx_i as usize) < self.nx
                && ny_i >= 0
                && (ny_i as usize) < self.ny
            {
                let zv = self.z_dep[ny_i as usize * self.nx + nx_i as usize];
                if zv > z_max {
                    z_max = zv;
                }
            }
        }
        z_max
    }

    #[inline]
    fn min_shroud_safe_z(&self, x: f64, y: f64) -> f64 {
        if self.shroud_offsets.is_empty() {
            return f64::NEG_INFINITY;
        }
        let Some((ix, iy)) = self.xy_to_cell(x, y) else {
            return f64::INFINITY;
        };
        let mut req_z = f64::NEG_INFINITY;
        for &(dx, dy, cz) in &self.shroud_offsets {
            let nx_i = ix as isize + dx;
            let ny_i = iy as isize + dy;
            if nx_i >= 0
                && (nx_i as usize) < self.nx
                && ny_i >= 0
                && (ny_i as usize) < self.ny
            {
                let zv = self.z_dep[ny_i as usize * self.nx + nx_i as usize];
                if zv.is_finite() {
                    let needed = zv - cz;
                    if needed > req_z {
                        req_z = needed;
                    }
                }
            }
        }
        req_z
    }

    /// Check if a direct 3D travel segment `[a, b]` clears both nozzle tip and shroud/cone.
    fn is_direct_segment_clear(
        &self,
        a: Vec3,
        b: Vec3,
        default_lh: f64,
        running_max_z: f64,
    ) -> bool {
        let min_z = a[2].min(b[2]);
        if self.outside_max_z.is_finite() && self.outside_max_z > min_z + self.min_shroud_clear {
            return false;
        }
        let xy_len = dist2([a[0], a[1]], [b[0], b[1]]);
        let steps = ((xy_len / 0.15).ceil() as usize).max(2);
        let tip_margin = 0.5 * default_lh - 0.035;
        let check_shroud = running_max_z > min_z + self.min_shroud_clear;
        for s in 0..=steps {
            let t = s as f64 / steps as f64;
            let x = a[0] + t * (b[0] - a[0]);
            let y = a[1] + t * (b[1] - a[1]);
            let z = a[2] + t * (b[2] - a[2]);
            if self.xy_to_cell(x, y).is_none() {
                return false;
            }
            if self.max_z_in_tip(x, y) > z + tip_margin {
                return false;
            }
            if check_shroud && running_max_z > z + self.min_shroud_clear {
                if self.min_shroud_safe_z(x, y) > z - 0.04 {
                    return false;
                }
            }
        }
        true
    }

    /// Query `(max_tip_obs_z, max_shroud_req_z)` along the 2D line from `a` to `b`.
    fn query_segment_clearance(&self, a: Vec3, b: Vec3, running_max_z: f64) -> (f64, f64) {
        let min_z = a[2].min(b[2]);
        if self.outside_max_z.is_finite() && self.outside_max_z > min_z + self.min_shroud_clear {
            return (running_max_z, running_max_z);
        }
        let xy_len = dist2([a[0], a[1]], [b[0], b[1]]);
        let steps = ((xy_len / 0.25).ceil() as usize).max(1);
        let check_shroud = running_max_z > min_z + self.min_shroud_clear;
        let mut max_tip = f64::NEG_INFINITY;
        let mut max_shroud = f64::NEG_INFINITY;
        for s in 0..=steps {
            let t = s as f64 / steps as f64;
            let x = a[0] + t * (b[0] - a[0]);
            let y = a[1] + t * (b[1] - a[1]);
            if self.xy_to_cell(x, y).is_none() {
                return (running_max_z, running_max_z);
            }
            let zt = self.max_z_in_tip(x, y);
            if zt > max_tip {
                max_tip = zt;
            }
            if check_shroud {
                let zs = self.min_shroud_safe_z(x, y);
                if zs > max_shroud {
                    max_shroud = zs;
                }
            }
        }
        (max_tip, max_shroud)
    }
}

/// Sampled representation of a candidate stroke for fast O(1) collision & trapping queries.
struct SchedStroke {
    id: u32,
    ep: ExtrudePath,
    /// `(x, y, z, tip_ceil = z + tip_ceil_margin, arc_s)` sampled every `<= 0.30 mm`.
    samples: Vec<(f64, f64, f64, f64, f64)>,
    z_min: f64,
    z_max: f64,
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    lh_min: f64,
    /// Unique `(cell_idx, max_z_in_cell)` pairs touched in `rem_grid`.
    cell_max_z: Vec<(usize, f64)>,
    /// Precomputed self-trapping flags (O(M) spatial hash, computed once per stroke).
    self_traps_fwd: bool,
    self_traps_rev: bool,
}

/// Precompute `(self_traps_fwd, self_traps_rev)` in O(M) time using a 2D spatial cell hash
/// (cell size `0.25 mm`), searching only cells within `tip_r_eff`.
fn compute_stroke_self_traps(
    samples: &[(f64, f64, f64, f64, f64)],
    z_min: f64,
    z_max: f64,
    lh_min: f64,
    tip_r_eff: f64,
    closed: bool,
) -> (bool, bool) {
    let n = samples.len();
    if n < 2 || z_max - z_min <= 0.40 * lh_min {
        return (false, false);
    }
    let cell = 0.25_f64;
    let r2 = tip_r_eff * tip_r_eff;
    let r_cells = (tip_r_eff / cell).ceil() as i32;
    let mut offsets: Vec<(i32, i32)> = Vec::new();
    for dy in -r_cells..=r_cells {
        for dx in -r_cells..=r_cells {
            let min_dx = (dx.abs() - 1).max(0) as f64 * cell;
            let min_dy = (dy.abs() - 1).max(0) as f64 * cell;
            if min_dx * min_dx + min_dy * min_dy <= r2 + 1e-9 {
                offsets.push((dx, dy));
            }
        }
    }

    let mut buckets: HashMap<(i32, i32), Vec<usize>> = HashMap::with_capacity(n);
    for (i, &(x, y, _, _, _)) in samples.iter().enumerate() {
        let gx = (x / cell).floor() as i32;
        let gy = (y / cell).floor() as i32;
        buckets.entry((gx, gy)).or_default().push(i);
    }

    let mut self_traps_fwd = false;
    let mut self_traps_rev = closed;

    // 1. Check final endpoint trapping for forward traversal (`last_idx = n - 1`).
    {
        let (x_end, y_end, _, ceil_end, _) = samples[n - 1];
        let gx_e = (x_end / cell).floor() as i32;
        let gy_e = (y_end / cell).floor() as i32;
        'fwd_end: for &(dx, dy) in &offsets {
            if let Some(list) = buckets.get(&(gx_e + dx, gy_e + dy)) {
                for &i in list {
                    if i != n - 1 {
                        let (x_a, y_a, z_a, _, _) = samples[i];
                        let ddx = x_a - x_end;
                        let ddy = y_a - y_end;
                        if ddx * ddx + ddy * ddy <= r2 && z_a > ceil_end {
                            self_traps_fwd = true;
                            break 'fwd_end;
                        }
                    }
                }
            }
        }
    }

    // 2. Check final endpoint trapping for reverse traversal (`last_idx = 0`), if open.
    if !self_traps_rev {
        let (x_end, y_end, _, ceil_end, _) = samples[0];
        let gx_e = (x_end / cell).floor() as i32;
        let gy_e = (y_end / cell).floor() as i32;
        'rev_end: for &(dx, dy) in &offsets {
            if let Some(list) = buckets.get(&(gx_e + dx, gy_e + dy)) {
                for &i in list {
                    if i != 0 {
                        let (x_a, y_a, z_a, _, _) = samples[i];
                        let ddx = x_a - x_end;
                        let ddy = y_a - y_end;
                        if ddx * ddx + ddy * ddy <= r2 && z_a > ceil_end {
                            self_traps_rev = true;
                            break 'rev_end;
                        }
                    }
                }
            }
        }
    }

    // 3. Check earlier-point traps later-point (`> 1.8 mm` along arc) for fwd and rev.
    if !self_traps_fwd || !self_traps_rev {
        for (i, &(x_a, y_a, z_a, _, s_a)) in samples.iter().enumerate() {
            if self_traps_fwd && self_traps_rev {
                break;
            }
            let gx = (x_a / cell).floor() as i32;
            let gy = (y_a / cell).floor() as i32;
            for &(dx, dy) in &offsets {
                if let Some(list) = buckets.get(&(gx + dx, gy + dy)) {
                    for &j in list {
                        if i == j {
                            continue;
                        }
                        let (x_b, y_b, _, ceil_b, s_b) = samples[j];
                        if z_a <= ceil_b {
                            continue;
                        }
                        let ddx = x_a - x_b;
                        let ddy = y_a - y_b;
                        if ddx * ddx + ddy * ddy > r2 {
                            continue;
                        }
                        if !self_traps_fwd && s_b > s_a + 1.8 {
                            self_traps_fwd = true;
                        }
                        if !self_traps_rev && s_a > s_b + 1.8 {
                            self_traps_rev = true;
                        }
                        if self_traps_fwd && self_traps_rev {
                            break;
                        }
                    }
                }
            }
        }
    }

    (self_traps_fwd, self_traps_rev)
}

/// Safe Z-clearance margin above a conformal sample `(lh, default_lh)` matching both
/// extrusion (`+0.5*lh + 0.02`) and travel (`+0.5*default_lh`) verifier tolerances,
/// with ~22–25 microns of real-world extrusion-swell and Z-backlash buffer.
#[inline]
fn tip_ceil_margin(lh: f64, default_lh: f64) -> f64 {
    (0.5 * lh - 0.028).min(0.5 * default_lh - 0.028).max(0.018)
}

fn make_sched_stroke(
    id: u32,
    ep: ExtrudePath,
    dep: &DepGrid,
    default_lh: f64,
    tip_r_eff: f64,
) -> SchedStroke {
    let mut samples = Vec::with_capacity(ep.points.len() * 2);
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut lh_min = f64::INFINITY;
    let mut arc_s = 0.0_f64;

    if !ep.points.is_empty() {
        let lh0 = ep.recipe.layer_height.at(0);
        let m0 = tip_ceil_margin(lh0, default_lh);
        let p0 = ep.points[0];
        z_min = z_min.min(p0[2]);
        z_max = z_max.max(p0[2]);
        min_x = min_x.min(p0[0]);
        max_x = max_x.max(p0[0]);
        min_y = min_y.min(p0[1]);
        max_y = max_y.max(p0[1]);
        lh_min = lh_min.min(m0);
        samples.push((p0[0], p0[1], p0[2], p0[2] + m0, 0.0));

        for e in 0..ep.points.len().saturating_sub(1) {
            let a = ep.points[e];
            let b = ep.points[e + 1];
            let lh = ep.recipe.layer_height.at(e);
            let m_e = tip_ceil_margin(lh, default_lh);
            lh_min = lh_min.min(m_e);
            let seg_l = dist3(a, b);
            let n_sub = ((seg_l / 0.30).ceil() as usize).max(1);
            for k in 1..=n_sub {
                let t = k as f64 / n_sub as f64;
                let x = a[0] + t * (b[0] - a[0]);
                let y = a[1] + t * (b[1] - a[1]);
                let z = a[2] + t * (b[2] - a[2]);
                let s = arc_s + t * seg_l;
                z_min = z_min.min(z);
                z_max = z_max.max(z);
                min_x = min_x.min(x);
                max_x = max_x.max(x);
                min_y = min_y.min(y);
                max_y = max_y.max(y);
                samples.push((x, y, z, z + m_e, s));
            }
            arc_s += seg_l;
        }
    }

    let mut cell_z_map: HashMap<usize, f64> = HashMap::new();
    for &(x, y, z, _, _) in &samples {
        if let Some((ix, iy)) = dep.xy_to_cell(x, y) {
            let cidx = iy * dep.nx + ix;
            cell_z_map
                .entry(cidx)
                .and_modify(|v| *v = v.max(z))
                .or_insert(z);
        }
    }
    let mut cell_max_z: Vec<(usize, f64)> = cell_z_map.into_iter().collect();
    cell_max_z.sort_unstable_by_key(|&(cidx, _)| cidx);

    let margin_min_clean = if lh_min.is_finite() { lh_min } else { 0.05 };
    let (self_traps_fwd, self_traps_rev) = compute_stroke_self_traps(
        &samples,
        z_min,
        z_max,
        2.0 * margin_min_clean,
        tip_r_eff,
        ep.closed,
    );

    SchedStroke {
        id,
        ep,
        samples,
        z_min,
        z_max,
        min_x,
        max_x,
        min_y,
        max_y,
        lh_min: margin_min_clean,
        cell_max_z,
        self_traps_fwd,
        self_traps_rev,
    }
}

/// Try to stitch `next` onto the end of `prev` via a short continuous serpentine bridge segment.
#[allow(clippy::too_many_arguments)]
fn try_stitch_serpentine(
    prev: &mut ExtrudePath,
    next: &ExtrudePath,
    grid: &HeightfieldGrid,
    z_printable: &[f64],
    fill_inset: f64,
    dep: &DepGrid,
    rem_grid: &[Vec<(u32, f64, f64)>],
    machine: &MachineProfile,
    w0: f64,
    h_min: f64,
    h_max: f64,
    default_lh: f64,
    min_v: f64,
) -> bool {
    if prev.closed || next.closed {
        return false;
    }
    if prev.role != next.role || prev.provenance.feature_id != next.provenance.feature_id {
        return false;
    }
    if prev
        .segment_flow_scale
        .as_ref()
        .is_some_and(|v| !v.is_empty())
        || next
            .segment_flow_scale
            .as_ref()
            .is_some_and(|v| !v.is_empty())
    {
        return false;
    }
    let a = prev.end();
    let b = next.start();
    let d_xy = dist2([a[0], a[1]], [b[0], b[1]]);
    let max_stitch_xy = if !prev.role.is_visible_surface() {
        2.8 * w0
    } else {
        2.2 * w0
    };
    if d_xy > max_stitch_xy || (b[2] - a[2]).abs() > 0.5 * h_max {
        return false;
    }

    let ds = dist3(a, b);
    let prev_n_seg = prev.points.len().saturating_sub(1);
    let lh_bridge = (0.5
        * (prev.recipe.layer_height.at(prev_n_seg.saturating_sub(1))
            + next.recipe.layer_height.at(0)))
    .clamp(h_min, h_max);
    // Verify bridge segment stays inside valid surface (`fill_inset` so turnarounds never
    // cross conformal perimeter rings) and collision-free against dep & rem_grid.
    if ds >= 0.05 {
        let steps = ((d_xy / (0.5 * grid.step)).ceil() as usize).max(2);
        let bridge_margin = tip_ceil_margin(lh_bridge, default_lh);
        for s in 1..steps {
            let t = s as f64 / steps as f64;
            let x = a[0] + t * (b[0] - a[0]);
            let y = a[1] + t * (b[1] - a[1]);
            let z = a[2] + t * (b[2] - a[2]);
            let inside = is_inside_inset_mask(grid, z_printable, x, y, fill_inset);
            if !inside {
                return false;
            }
            if dep.max_z_in_tip(x, y) > z + bridge_margin {
                return false;
            }
            if let Some((ix, iy)) = dep.xy_to_cell(x, y) {
                for &(dx, dy) in &dep.tip_offsets {
                    let nx_i = ix as isize + dx;
                    let ny_i = iy as isize + dy;
                    if nx_i >= 0
                        && (nx_i as usize) < dep.nx
                        && ny_i >= 0
                        && (ny_i as usize) < dep.ny
                    {
                        let cidx = ny_i as usize * dep.nx + nx_i as usize;
                        for &(_, q_ceil, _) in &rem_grid[cidx] {
                            if z > q_ceil {
                                return false;
                            }
                        }
                    }
                }
            }
        }
    }

    // Perform the stitch: preserve exact PerSegment arrays and enforce Z-velocity + flow-slew limits.
    let (
        SegmentValue::PerSegment(prev_lw),
        SegmentValue::PerSegment(prev_lh),
        SegmentValue::PerSegment(prev_spd),
        SegmentValue::PerSegment(next_lw),
        SegmentValue::PerSegment(next_lh),
        SegmentValue::PerSegment(next_spd),
    ) = (
        &mut prev.recipe.line_width,
        &mut prev.recipe.layer_height,
        &mut prev.recipe.print_speed,
        &next.recipe.line_width,
        &next.recipe.layer_height,
        &next.recipe.print_speed,
    )
    else {
        return false;
    };

    let flow_ratio_prev = prev.recipe.flow_ratio.clamp(0.5, 1.5);
    let flow_ratio_next = next.recipe.flow_ratio.clamp(0.5, 1.5);
    let prev_lw_last = prev_lw.last().copied().unwrap_or(w0);
    let prev_lh_last = prev_lh.last().copied().unwrap_or(lh_bridge);
    let prev_spd_last = prev_spd.last().copied().unwrap_or(min_v);
    let q_prev = stadium_area_mm2(prev_lw_last, prev_lh_last) * flow_ratio_prev * prev_spd_last;

    let next_lw_first = next_lw.first().copied().unwrap_or(w0);
    let next_lh_first = next_lh.first().copied().unwrap_or(lh_bridge);
    let next_spd_first = next_spd.first().copied().unwrap_or(min_v);
    let q_next = stadium_area_mm2(next_lw_first, next_lh_first) * flow_ratio_next * next_spd_first;

    let max_slew = 1.8 * machine.extruder.max_flow_slew_rate;

    if ds < 0.05 {
        let dt = machine.flow_slew_time_constant_s().max(1e-3);
        if (q_next - q_prev).abs() / dt > max_slew {
            return false;
        }
        prev.points.extend_from_slice(&next.points[1..]);
        prev_lw.extend_from_slice(next_lw);
        prev_lh.extend_from_slice(next_lh);
        prev_spd.extend_from_slice(next_spd);
    } else {
        let lw_bridge = 0.5 * (prev_lw_last + next_lw_first);
        let area_bridge = stadium_area_mm2(lw_bridge, lh_bridge) * flow_ratio_prev;
        let max_q = 0.88 * machine.max_volumetric_flow;
        let v_flow = if area_bridge > 1e-6 {
            max_q / area_bridge
        } else {
            machine.max_velocity
        };
        let abs_dz = (b[2] - a[2]).abs();
        let v_z = if abs_dz > 1e-6 {
            0.85 * machine.max_z_velocity * (ds / abs_dz)
        } else {
            f64::INFINITY
        };
        if v_z < min_v {
            return false;
        }
        let spd_bridge = prev_spd_last
            .min(next_spd_first)
            .min(v_flow)
            .min(v_z)
            .min(machine.max_velocity)
            .max(min_v);
        let q_bridge = area_bridge * spd_bridge;
        let dt = (ds / spd_bridge).max(machine.flow_slew_time_constant_s());
        if (q_bridge - q_prev).abs() / dt > max_slew || (q_next - q_bridge).abs() / dt > max_slew {
            return false;
        }

        prev.points.push(b);
        prev_lw.push(lw_bridge);
        prev_lh.push(lh_bridge);
        prev_spd.push(spd_bridge);

        prev.points.extend_from_slice(&next.points[1..]);
        prev_lw.extend_from_slice(next_lw);
        prev_lh.extend_from_slice(next_lh);
        prev_spd.extend_from_slice(next_spd);
    }
    prev.arcs.clear();
    true
}

/// Physics-aware continuous uphill stroke scheduler.
///
/// Orders a conformal layer's continuous 3D strokes in valley-to-peak collision-free order,
/// stitching adjacent open strokes into continuous serpentine paths when safe, and splitting
/// ONLY strokes that participate in a mutual uphill/downhill cycle on steep cliffs.
#[allow(clippy::too_many_arguments)]
fn schedule_conformal_layer(
    candidates: Vec<ExtrudePath>,
    dep: &mut DepGrid,
    grid: &HeightfieldGrid,
    z_printable: &[f64],
    fill_inset: f64,
    tip_r_eff: f64,
    machine: &MachineProfile,
    w0: f64,
    h_min: f64,
    h_max: f64,
    default_lh: f64,
    min_v: f64,
    kept_interleave_zs: &[f64],
) -> Vec<ExtrudePath> {
    if candidates.is_empty() {
        return Vec::new();
    }

    let dep_nx = dep.nx;
    let dep_ny = dep.ny;
    let n_cells = dep_nx * dep_ny;
    let mut rem_grid: Vec<Vec<(u32, f64, f64)>> = vec![Vec::new(); n_cells];
    let mut active: Vec<Option<SchedStroke>> = Vec::with_capacity(candidates.len());
    let mut next_id: u32 = 1;

    // Two-tier 0.50 mm coarse grid (2x2 fine cells) for fast O(1) cone & shroud clearance checks.
    let c_nx = (dep_nx + 1) / 2;
    let c_ny = (dep_ny + 1) / 2;
    let c_step = dep.cell * 2.0; // 0.50 mm
    let mut rem_coarse_min_z: Vec<f64> = vec![f64::INFINITY; c_nx * c_ny];
    let mut dep_coarse_max_z: Vec<f64> = vec![f64::NEG_INFINITY; c_nx * c_ny];
    for iy in 0..dep_ny {
        let cy = iy / 2;
        for ix in 0..dep_nx {
            let zv = dep.z_dep[iy * dep_nx + ix];
            if zv.is_finite() {
                let cidx = cy * c_nx + (ix / 2);
                if zv > dep_coarse_max_z[cidx] {
                    dep_coarse_max_z[cidx] = zv;
                }
            }
        }
    }

    let ph = &machine.printhead;
    let tan_cone = ph.cone_angle_deg.to_radians().tan().max(1e-3);
    let cone_outer_r = (ph.tip_radius + ph.shroud_clearance_z / tan_cone).min(ph.shroud_radius);
    let cone_r_min = (tip_r_eff - c_step).max(ph.tip_radius);
    let cone_r_max = (cone_outer_r + c_step).min(ph.shroud_radius);
    let mut cone_offsets: Vec<(isize, isize, f64)> = Vec::new();
    {
        let r_cells = (cone_r_max / c_step).ceil() as isize;
        for dy in -r_cells..=r_cells {
            for dx in -r_cells..=r_cells {
                let r = ((dx * dx + dy * dy) as f64).sqrt() * c_step;
                if r > cone_r_min && r <= cone_r_max + 1e-6 {
                    let cz = ph.clearance_z((r - c_step).max(0.0)) + 0.15;
                    cone_offsets.push((dx, dy, cz));
                }
            }
        }
        cone_offsets.sort_by(|a, b| a.2.total_cmp(&b.2));
    }
    let min_cone_clear = cone_offsets
        .first()
        .map(|&(_, _, cz)| cz)
        .unwrap_or(f64::INFINITY);

    let mut shroud_flat_offsets: Vec<(isize, isize)> = Vec::new();
    let shroud_flat_clear = ph.shroud_clearance_z + 0.15;
    if ph.shroud_radius > cone_r_max + c_step {
        let stride = (1.5 / c_step).round().max(2.0) as isize;
        let r_cells = (ph.shroud_radius / c_step).ceil() as isize;
        let mut dy = -r_cells;
        while dy <= r_cells {
            let mut dx = -r_cells;
            while dx <= r_cells {
                let r = ((dx * dx + dy * dy) as f64).sqrt() * c_step;
                if r > cone_r_max && r <= ph.shroud_radius + 1e-6 {
                    shroud_flat_offsets.push((dx, dy));
                }
                dx += stride;
            }
            dy += stride;
        }
    }

    let refresh_coarse_rem =
        |c_ix: usize, c_iy: usize, rem_grid: &[Vec<(u32, f64, f64)>], rem_coarse_min_z: &mut [f64]| {
            let mut mz = f64::INFINITY;
            let fx0 = c_ix * 2;
            let fy0 = c_iy * 2;
            for fy in fy0..(fy0 + 2).min(dep_ny) {
                for fx in fx0..(fx0 + 2).min(dep_nx) {
                    for &(_, _, z) in &rem_grid[fy * dep_nx + fx] {
                        if z < mz {
                            mz = z;
                        }
                    }
                }
            }
            rem_coarse_min_z[c_iy * c_nx + c_ix] = mz;
        };

    let stamp_coarse_dep = |ep: &ExtrudePath, dep: &DepGrid, dep_coarse_max_z: &mut [f64]| {
        for &p in &ep.points {
            if let Some((ix, iy)) = dep.xy_to_cell(p[0], p[1]) {
                let cc = (iy / 2) * c_nx + (ix / 2);
                if p[2] > dep_coarse_max_z[cc] {
                    dep_coarse_max_z[cc] = p[2];
                }
            }
        }
        for w in ep.points.windows(2) {
            let len = dist2([w[0][0], w[0][1]], [w[1][0], w[1][1]]);
            let steps = ((len / c_step).ceil() as usize).max(1);
            for s in 1..steps {
                let t = s as f64 / steps as f64;
                let x = w[0][0] + t * (w[1][0] - w[0][0]);
                let y = w[0][1] + t * (w[1][1] - w[0][1]);
                let z = w[0][2] + t * (w[1][2] - w[0][2]);
                if let Some((ix, iy)) = dep.xy_to_cell(x, y) {
                    let cc = (iy / 2) * c_nx + (ix / 2);
                    if z > dep_coarse_max_z[cc] {
                        dep_coarse_max_z[cc] = z;
                    }
                }
            }
        }
    };

    let insert_rem = |st: &SchedStroke,
                      dep: &DepGrid,
                      rem_grid: &mut [Vec<(u32, f64, f64)>],
                      rem_coarse_min_z: &mut [f64]| {
        // Compute minimum (tip_ceil, z) per cell for this stroke so rem_grid stays compact.
        let mut cell_min: HashMap<usize, (f64, f64)> = HashMap::new();
        for &(x, y, z, ceil, _) in &st.samples {
            if let Some((ix, iy)) = dep.xy_to_cell(x, y) {
                let cidx = iy * dep_nx + ix;
                cell_min
                    .entry(cidx)
                    .and_modify(|v| {
                        v.0 = v.0.min(ceil);
                        v.1 = v.1.min(z);
                    })
                    .or_insert((ceil, z));
            }
        }
        for (cidx, (min_c, min_z)) in cell_min {
            rem_grid[cidx].push((st.id, min_c, min_z));
            let c_ix = (cidx % dep_nx) / 2;
            let c_iy = (cidx / dep_nx) / 2;
            let cc = c_iy * c_nx + c_ix;
            if min_z < rem_coarse_min_z[cc] {
                rem_coarse_min_z[cc] = min_z;
            }
        }
    };

    let remove_rem = |st: &SchedStroke,
                      rem_grid: &mut [Vec<(u32, f64, f64)>],
                      rem_coarse_min_z: &mut [f64]| {
        for &(cidx, _) in &st.cell_max_z {
            rem_grid[cidx].retain(|&(sid, _, _)| sid != st.id);
        }
        for &(cidx, _) in &st.cell_max_z {
            let c_ix = (cidx % dep_nx) / 2;
            let c_iy = (cidx / dep_nx) / 2;
            refresh_coarse_rem(c_ix, c_iy, rem_grid, rem_coarse_min_z);
        }
    };

    let stroke_within_radius = |st: &SchedStroke, center: [f64; 2], radius: f64| -> bool {
        let cx = center[0].clamp(st.min_x, st.max_x);
        let cy = center[1].clamp(st.min_y, st.max_y);
        let dx = center[0] - cx;
        let dy = center[1] - cy;
        dx * dx + dy * dy <= radius * radius
    };

    for ep in candidates {
        let st = make_sched_stroke(next_id, ep, dep, default_lh, tip_r_eff);
        next_id += 1;
        insert_rem(&st, dep, &mut rem_grid, &mut rem_coarse_min_z);
        active.push(Some(st));
    }

    let mut remaining_count = active.len();
    let mut ordered: Vec<ExtrudePath> = Vec::with_capacity(remaining_count);
    let mut cur_pos: Option<Vec3> = None;
    let mut local_split_guard = 0usize;
    let mut global_split_guard = 0usize;
    let mut consec_local_splits = 0usize;

    const LOCAL_CLUSTER_JUMP_MM: f64 = 8.0;
    const LOCAL_SPLIT_RADIUS_MM: f64 = 9.0;
    const DEADLOCK_LOCAL_RADIUS_MM: f64 = 12.0;

    while remaining_count > 0 {
        // Pure fast-path lower bounds on remaining strokes (NOT global Z gating!).
        let mut global_min_ceil = f64::INFINITY;
        let mut global_min_z = f64::INFINITY;
        for st in active.iter().flatten() {
            global_min_ceil = global_min_ceil.min(st.z_min + st.lh_min);
            global_min_z = global_min_z.min(st.z_min);
        }

        // Find the best unblocked stroke using strong XY locality so the head calmly finishes
        // each local ridge/valley cluster bottom-to-top before moving to the next cluster.
        let last_feat = ordered.last().map(|ep| ep.provenance.feature_id.as_str());
        let mut best_idx: Option<usize> = None;
        let mut best_rev = false;
        let mut best_score = f64::INFINITY;
        let mut best_xy_dist = f64::INFINITY;

        for (idx, opt_st) in active.iter().enumerate() {
            let Some(st) = opt_st else {
                continue;
            };

            // 1. O(1) precomputed self-trapping + score pruning BEFORE expensive dep/rem_grid checks.
            let fwd_ok = !st.self_traps_fwd;
            let rev_ok = !st.ep.closed && !st.self_traps_rev;
            if !fwd_ok && !rev_ok {
                continue;
            }

            let feat_penalty = if last_feat == Some(st.ep.provenance.feature_id.as_str()) {
                0.0
            } else {
                2.0
            };
            let (cand_score, cand_rev, cand_xy) = if let Some(cp) = cur_pos {
                let mut s_best = f64::INFINITY;
                let mut r_best = false;
                let mut xy_best = f64::INFINITY;
                if fwd_ok {
                    let s_pt = st.ep.start();
                    let xy = dist2([cp[0], cp[1]], [s_pt[0], s_pt[1]]);
                    let score = xy + 0.5 * (s_pt[2] - cp[2]).abs() + feat_penalty;
                    if score < s_best {
                        s_best = score;
                        r_best = false;
                        xy_best = xy;
                    }
                }
                if rev_ok {
                    let e_pt = st.ep.end();
                    let xy = dist2([cp[0], cp[1]], [e_pt[0], e_pt[1]]);
                    let score = xy + 0.5 * (e_pt[2] - cp[2]).abs() + feat_penalty;
                    if score < s_best {
                        s_best = score;
                        r_best = true;
                        xy_best = xy;
                    }
                }
                (s_best, r_best, xy_best)
            } else {
                (st.z_min, !fwd_ok && rev_ok, 0.0)
            };
            if cand_score >= best_score {
                continue;
            }

            // 2. Check collision against already-deposited material (`dep.z_dep`: tip + two-tier cone/shroud).
            let mut dep_ok = true;
            for &(x, y, _, ceil, _) in &st.samples {
                if dep.max_z_in_tip(x, y) > ceil {
                    dep_ok = false;
                    break;
                }
            }
            if !dep_ok {
                continue;
            }
            let check_dep_cone = dep.max_z > st.z_min + min_cone_clear - 0.04;
            let check_dep_shroud = dep.max_z > st.z_min + shroud_flat_clear - 0.04;
            if check_dep_cone || check_dep_shroud {
                'dep_shroud: for &(cidx_s, z_s) in &st.cell_max_z {
                    let c_ix = ((cidx_s % dep.nx) / 2) as isize;
                    let c_iy = ((cidx_s / dep.nx) / 2) as isize;
                    if check_dep_cone && dep.max_z > z_s + min_cone_clear - 0.04 {
                        for &(dx, dy, cz) in &cone_offsets {
                            let nx_i = c_ix + dx;
                            let ny_i = c_iy + dy;
                            if nx_i >= 0
                                && (nx_i as usize) < c_nx
                                && ny_i >= 0
                                && (ny_i as usize) < c_ny
                            {
                                let zv = dep_coarse_max_z[ny_i as usize * c_nx + nx_i as usize];
                                if zv > z_s + cz - 0.04 {
                                    dep_ok = false;
                                    break 'dep_shroud;
                                }
                            }
                        }
                    }
                    if check_dep_shroud && dep.max_z > z_s + shroud_flat_clear - 0.04 {
                        let z_lim = z_s + shroud_flat_clear - 0.04;
                        for &(dx, dy) in &shroud_flat_offsets {
                            let nx_i = c_ix + dx;
                            let ny_i = c_iy + dy;
                            if nx_i >= 0
                                && (nx_i as usize) < c_nx
                                && ny_i >= 0
                                && (ny_i as usize) < c_ny
                            {
                                if dep_coarse_max_z[ny_i as usize * c_nx + nx_i as usize] > z_lim {
                                    dep_ok = false;
                                    break 'dep_shroud;
                                }
                            }
                        }
                    }
                }
            }
            if !dep_ok {
                continue;
            }

            // 3. Check local trapping of any other remaining stroke in `rem_grid` (tip + two-tier cone/shroud).
            // Two clusters > `shroud_radius` apart never block each other.
            let mut traps_other = false;
            if st.z_max > global_min_ceil {
                'tip_loop: for &(x, y, z, _, _) in &st.samples {
                    if z <= global_min_ceil {
                        continue;
                    }
                    if let Some((ix, iy)) = dep.xy_to_cell(x, y) {
                        for &(dx, dy) in &dep.tip_offsets {
                            let nx_i = ix as isize + dx;
                            let ny_i = iy as isize + dy;
                            if nx_i >= 0
                                && (nx_i as usize) < dep.nx
                                && ny_i >= 0
                                && (ny_i as usize) < dep.ny
                            {
                                let cidx = ny_i as usize * dep.nx + nx_i as usize;
                                for &(sid, q_ceil, _) in &rem_grid[cidx] {
                                    if sid != st.id && z > q_ceil {
                                        traps_other = true;
                                        break 'tip_loop;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if !traps_other {
                let check_rem_cone = st.z_max > global_min_z + min_cone_clear - 0.04;
                let check_rem_shroud = st.z_max > global_min_z + shroud_flat_clear - 0.04;
                if check_rem_cone || check_rem_shroud {
                    'shroud_loop: for &(cidx_s, z_s) in &st.cell_max_z {
                        let c_ix = ((cidx_s % dep.nx) / 2) as isize;
                        let c_iy = ((cidx_s / dep.nx) / 2) as isize;
                        if check_rem_cone && z_s > global_min_z + min_cone_clear - 0.04 {
                            for &(dx, dy, cz) in &cone_offsets {
                                let nx_i = c_ix + dx;
                                let ny_i = c_iy + dy;
                                if nx_i >= 0
                                    && (nx_i as usize) < c_nx
                                    && ny_i >= 0
                                    && (ny_i as usize) < c_ny
                                {
                                    let cc = ny_i as usize * c_nx + nx_i as usize;
                                    if z_s > rem_coarse_min_z[cc] + cz - 0.04 {
                                        let fx0 = nx_i as usize * 2;
                                        let fy0 = ny_i as usize * 2;
                                        for fy in fy0..(fy0 + 2).min(dep.ny) {
                                            for fx in fx0..(fx0 + 2).min(dep.nx) {
                                                for &(sid, _, q_z) in &rem_grid[fy * dep.nx + fx] {
                                                    if sid != st.id && z_s > q_z + cz - 0.04 {
                                                        traps_other = true;
                                                        break 'shroud_loop;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                        if check_rem_shroud && z_s > global_min_z + shroud_flat_clear - 0.04 {
                            let req_z = z_s - shroud_flat_clear + 0.04;
                            for &(dx, dy) in &shroud_flat_offsets {
                                let nx_i = c_ix + dx;
                                let ny_i = c_iy + dy;
                                if nx_i >= 0
                                    && (nx_i as usize) < c_nx
                                    && ny_i >= 0
                                    && (ny_i as usize) < c_ny
                                {
                                    let cc = ny_i as usize * c_nx + nx_i as usize;
                                    if rem_coarse_min_z[cc] < req_z {
                                        let fx0 = nx_i as usize * 2;
                                        let fy0 = ny_i as usize * 2;
                                        for fy in fy0..(fy0 + 2).min(dep.ny) {
                                            for fx in fx0..(fx0 + 2).min(dep.nx) {
                                                for &(sid, _, q_z) in &rem_grid[fy * dep.nx + fx] {
                                                    if sid != st.id && q_z < req_z {
                                                        traps_other = true;
                                                        break 'shroud_loop;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if traps_other {
                continue;
            }

            best_score = cand_score;
            best_idx = Some(idx);
            best_rev = cand_rev;
            best_xy_dist = cand_xy;
        }

        // Local-cluster focus: before jumping across the plate (> 8 mm) to another cluster,
        // check if the current local cluster merely needs a local steep-flank Z-cut to keep
        // climbing smoothly bottom-to-top.
        if best_idx.is_some()
            && consec_local_splits < 2
            && local_split_guard < 4096
            && best_xy_dist > LOCAL_CLUSTER_JUMP_MM
        {
            if let Some(cp) = cur_pos {
                let center = [cp[0], cp[1]];
                let mut local_z_floor = f64::INFINITY;
                for st in active.iter().flatten() {
                    if stroke_within_radius(st, center, LOCAL_SPLIT_RADIUS_MM)
                        && st.z_min < local_z_floor
                    {
                        local_z_floor = st.z_min;
                    }
                }
                if local_z_floor.is_finite() {
                    let mut margin_floor = f64::INFINITY;
                    for st in active.iter().flatten() {
                        if stroke_within_radius(st, center, LOCAL_SPLIT_RADIUS_MM)
                            && st.z_min <= local_z_floor + 0.10
                        {
                            for &(_, _, z, ceil, _) in &st.samples {
                                if z <= local_z_floor + 0.10 {
                                    margin_floor = margin_floor.min(ceil - z);
                                }
                            }
                        }
                    }
                    let adaptive_band = if margin_floor.is_finite() {
                        (margin_floor - 0.004).clamp(0.018, 0.080)
                    } else {
                        0.050
                    };
                    let z_cut = local_z_floor + adaptive_band;
                    let min_split_layer = active
                        .iter()
                        .flatten()
                        .filter(|st| {
                            stroke_within_radius(st, center, LOCAL_SPLIT_RADIUS_MM)
                                && st.z_min < z_cut - 1e-4
                                && st.z_max > z_cut + 1e-4
                        })
                        .map(|st| st.ep.provenance.layer_index.unwrap_or(0))
                        .min();
                    let mut did_local_split = false;
                    let mut newly_added: Vec<SchedStroke> = Vec::new();
                    for slot in &mut active {
                        let needs_split = slot.as_ref().is_some_and(|st| {
                            stroke_within_radius(st, center, LOCAL_SPLIT_RADIUS_MM)
                                && st.z_min < z_cut - 1e-4
                                && st.z_max > z_cut + 1e-4
                                && min_split_layer
                                    .is_none_or(|ml| st.ep.provenance.layer_index.unwrap_or(0) <= ml)
                        });
                        if needs_split {
                            let st = slot.take().unwrap();
                            remaining_count -= 1;
                            remove_rem(&st, &mut rem_grid, &mut rem_coarse_min_z);
                            let (below, above) = split_extrude_path_at_z(&st.ep, z_cut);
                            did_local_split = true;
                            for sub in below.into_iter().chain(above.into_iter()) {
                                let nst =
                                    make_sched_stroke(next_id, sub, dep, default_lh, tip_r_eff);
                                next_id += 1;
                                insert_rem(&nst, dep, &mut rem_grid, &mut rem_coarse_min_z);
                                newly_added.push(nst);
                                remaining_count += 1;
                            }
                        }
                    }
                    for nst in newly_added {
                        active.push(Some(nst));
                    }
                    if did_local_split {
                        local_split_guard += 1;
                        consec_local_splits += 1;
                        continue;
                    }
                }
            }
        }

        if let Some(bi) = best_idx {
            consec_local_splits = 0;
            let mut st = active[bi].take().unwrap();
            remaining_count -= 1;
            remove_rem(&st, &mut rem_grid, &mut rem_coarse_min_z);

            if best_rev && !st.ep.closed {
                reverse_extrude_path(&mut st.ep);
            }

            // Try continuous serpentine stitching with the previous emitted stroke,
            // unless a kept planar exterior/rim wall must interleave between their Z peaks.
            let can_stitch_z = ordered.last().is_some_and(|prev| {
                let prev_peak = prev
                    .points
                    .iter()
                    .map(|p| p[2])
                    .fold(f64::NEG_INFINITY, f64::max);
                let next_peak = st.z_max;
                let lo = prev_peak.min(next_peak);
                let hi = prev_peak.max(next_peak);
                !kept_interleave_zs
                    .iter()
                    .any(|&kz| kz > lo - 0.02 && kz <= hi - 0.02)
            });

            let stitched = if can_stitch_z {
                if let Some(prev) = ordered.last_mut() {
                    try_stitch_serpentine(
                        prev,
                        &st.ep,
                        grid,
                        z_printable,
                        fill_inset,
                        dep,
                        &rem_grid,
                        machine,
                        w0,
                        h_min,
                        h_max,
                        default_lh,
                        min_v,
                    )
                } else {
                    false
                }
            } else {
                false
            };

            if stitched {
                // Stamp the bridge segment + newly appended stroke into `dep`.
                dep.stamp_path(&st.ep);
                stamp_coarse_dep(&st.ep, dep, &mut dep_coarse_max_z);
                if let Some(prev) = ordered.last() {
                    let n = prev.points.len();
                    if n >= 2 {
                        let back_idx = n.saturating_sub(st.ep.points.len() + 1);
                        if back_idx + 1 < n {
                            dep.stamp_segment(prev.points[back_idx], prev.points[back_idx + 1]);
                        }
                    }
                    cur_pos = Some(prev.end());
                }
            } else {
                dep.stamp_path(&st.ep);
                stamp_coarse_dep(&st.ep, dep, &mut dep_coarse_max_z);
                cur_pos = Some(st.ep.end());
                ordered.push(st.ep);
            }
            continue;
        }

        // Cycle-breaking path: all remaining strokes are mutually blocked.
        // First try splitting ONLY the local cluster around `cur_pos` (or the lowest-Z seed)
        // so we don't slice unrelated clusters across the whole plate into thin Z-bands.
        let mut did_split = false;
        if consec_local_splits < 2 && local_split_guard < 4096 {
            let seed_xy = cur_pos.map(|cp| [cp[0], cp[1]]).or_else(|| {
                active
                    .iter()
                    .flatten()
                    .min_by(|a, b| a.z_min.total_cmp(&b.z_min))
                    .map(|st| {
                        let p = st.ep.start();
                        [p[0], p[1]]
                    })
            });
            if let Some(center) = seed_xy {
                let mut local_z_floor = f64::INFINITY;
                for st in active.iter().flatten() {
                    if stroke_within_radius(st, center, DEADLOCK_LOCAL_RADIUS_MM)
                        && st.z_min < local_z_floor
                    {
                        local_z_floor = st.z_min;
                    }
                }
                if local_z_floor.is_finite() {
                    let mut margin_floor = f64::INFINITY;
                    for st in active.iter().flatten() {
                        if stroke_within_radius(st, center, DEADLOCK_LOCAL_RADIUS_MM)
                            && st.z_min <= local_z_floor + 0.10
                        {
                            for &(_, _, z, ceil, _) in &st.samples {
                                if z <= local_z_floor + 0.10 {
                                    margin_floor = margin_floor.min(ceil - z);
                                }
                            }
                        }
                    }
                    let adaptive_band = if margin_floor.is_finite() {
                        (margin_floor - 0.004).clamp(0.018, 0.080)
                    } else {
                        0.050
                    };
                    let z_cut = local_z_floor + adaptive_band;
                    let min_split_layer = active
                        .iter()
                        .flatten()
                        .filter(|st| {
                            stroke_within_radius(st, center, DEADLOCK_LOCAL_RADIUS_MM)
                                && st.z_min < z_cut - 1e-4
                                && st.z_max > z_cut + 1e-4
                        })
                        .map(|st| st.ep.provenance.layer_index.unwrap_or(0))
                        .min();
                    let mut newly_added: Vec<SchedStroke> = Vec::new();
                    for slot in &mut active {
                        let needs_split = slot.as_ref().is_some_and(|st| {
                            stroke_within_radius(st, center, DEADLOCK_LOCAL_RADIUS_MM)
                                && st.z_min < z_cut - 1e-4
                                && st.z_max > z_cut + 1e-4
                                && min_split_layer
                                    .is_none_or(|ml| st.ep.provenance.layer_index.unwrap_or(0) <= ml)
                        });
                        if needs_split {
                            let st = slot.take().unwrap();
                            remaining_count -= 1;
                            remove_rem(&st, &mut rem_grid, &mut rem_coarse_min_z);
                            let (below, above) = split_extrude_path_at_z(&st.ep, z_cut);
                            did_split = true;
                            for sub in below.into_iter().chain(above.into_iter()) {
                                let nst =
                                    make_sched_stroke(next_id, sub, dep, default_lh, tip_r_eff);
                                next_id += 1;
                                insert_rem(&nst, dep, &mut rem_grid, &mut rem_coarse_min_z);
                                newly_added.push(nst);
                                remaining_count += 1;
                            }
                        }
                    }
                    for nst in newly_added {
                        active.push(Some(nst));
                    }
                    if did_split {
                        local_split_guard += 1;
                        consec_local_splits += 1;
                        continue;
                    }
                }
            }
        }

        // Global cycle-breaking fallback if local cluster splitting couldn't unblock anything.
        consec_local_splits = 0;
        let mut z_floor = f64::INFINITY;
        for st in active.iter().flatten() {
            if st.z_min < z_floor {
                z_floor = st.z_min;
            }
        }
        let mut margin_floor = f64::INFINITY;
        for st in active.iter().flatten() {
            if st.z_min <= z_floor + 0.10 {
                for &(_, _, z, ceil, _) in &st.samples {
                    if z <= z_floor + 0.10 {
                        margin_floor = margin_floor.min(ceil - z);
                    }
                }
            }
        }
        let adaptive_band = if margin_floor.is_finite() {
            (margin_floor - 0.004).clamp(0.018, 0.080)
        } else {
            0.050
        };
        let z_cut = z_floor + adaptive_band;

        let mut newly_added: Vec<SchedStroke> = Vec::new();
        if global_split_guard < 512 {
            global_split_guard += 1;
            let min_split_layer = active
                .iter()
                .flatten()
                .filter(|st| st.z_min < z_cut - 1e-4 && st.z_max > z_cut + 1e-4)
                .map(|st| st.ep.provenance.layer_index.unwrap_or(0))
                .min();
            for slot in &mut active {
                let needs_split = slot.as_ref().is_some_and(|st| {
                    st.z_min < z_cut - 1e-4
                        && st.z_max > z_cut + 1e-4
                        && min_split_layer
                            .is_none_or(|ml| st.ep.provenance.layer_index.unwrap_or(0) <= ml)
                });
                if needs_split {
                    let st = slot.take().unwrap();
                    remaining_count -= 1;
                    remove_rem(&st, &mut rem_grid, &mut rem_coarse_min_z);
                    let (below, above) = split_extrude_path_at_z(&st.ep, z_cut);
                    did_split = true;
                    for sub in below.into_iter().chain(above.into_iter()) {
                        let nst = make_sched_stroke(next_id, sub, dep, default_lh, tip_r_eff);
                        next_id += 1;
                        insert_rem(&nst, dep, &mut rem_grid, &mut rem_coarse_min_z);
                        newly_added.push(nst);
                        remaining_count += 1;
                    }
                }
            }
        }
        for nst in newly_added {
            active.push(Some(nst));
        }

        if !did_split {
            // Guaranteed termination fallback: emit the lowest-Z remaining stroke.
            let fallback_idx = active
                .iter()
                .enumerate()
                .filter_map(|(i, o)| o.as_ref().map(|st| (i, st.z_min)))
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|(i, _)| i);
            let Some(fi) = fallback_idx else {
                break;
            };
            let st = active[fi].take().unwrap();
            remaining_count -= 1;
            remove_rem(&st, &mut rem_grid, &mut rem_coarse_min_z);
            dep.stamp_path(&st.ep);
            stamp_coarse_dep(&st.ep, dep, &mut dep_coarse_max_z);
            cur_pos = Some(st.ep.end());
            ordered.push(st.ep);
        }
    }

    ordered
}

/// Build `z_planar_core` on `HeightfieldGrid` from kept planar extrusions, with 2-pass local
/// support dilation clamped to `z_printable - eff_skin_thickness + 0.05`.
fn build_planar_core_z_grid(
    grid: &HeightfieldGrid,
    region: &SurfaceRegion,
    retained: &[IRNode],
    eff_skin_thickness: f64,
    min_base_z: f64,
) -> Vec<f64> {
    let n = grid.nx * grid.ny;
    let mut z_core_grid = vec![f64::NEG_INFINITY; n];

    for node in retained {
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
        if pz_min > region.z_max + 0.25 {
            continue;
        }

        let n_pts = path.points.len();
        let wrap_close = path.closed && dist3(path.points[0], path.points[n_pts - 1]) > 0.05;
        let n_edges = if wrap_close { n_pts } else { n_pts.saturating_sub(1) };

        for e in 0..n_edges {
            let a = path.points[e];
            let b = path.points[(e + 1) % n_pts];
            let len = dist2([a[0], a[1]], [b[0], b[1]]);
            let steps = ((len / (0.5 * grid.step)).ceil() as usize).max(1);
            for s in 0..=steps {
                let t = s as f64 / steps as f64;
                let x = a[0] + t * (b[0] - a[0]);
                let y = a[1] + t * (b[1] - a[1]);
                let z = a[2] + t * (b[2] - a[2]);
                if let Some((ix, iy)) = grid.xy_to_cell(x, y) {
                    let idx = iy * grid.nx + ix;
                    let zp = region.z_printable[idx];
                    if zp.is_finite() && z <= zp - eff_skin_thickness + 0.12 {
                        if z > z_core_grid[idx] {
                            z_core_grid[idx] = z;
                        }
                    }
                }
            }
        }
    }

    // 2-pass 8-neighbor support dilation to bridge small gaps between planar infill lines,
    // strictly clamped to `z_printable[idx] - eff_skin_thickness + 0.05`.
    for _pass in 0..2 {
        let prev = z_core_grid.clone();
        for iy in 0..grid.ny {
            for ix in 0..grid.nx {
                let idx = iy * grid.nx + ix;
                let zp = region.z_printable[idx];
                if !zp.is_finite() {
                    continue;
                }
                let cap = zp - eff_skin_thickness + 0.05;
                if prev[idx].is_finite() && prev[idx] >= cap - 0.35 {
                    continue;
                }
                let mut best = prev[idx];
                for dy in -1isize..=1 {
                    let ny_i = iy as isize + dy;
                    if ny_i < 0 || ny_i >= grid.ny as isize {
                        continue;
                    }
                    for dx in -1isize..=1 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let nx_i = ix as isize + dx;
                        if nx_i < 0 || nx_i >= grid.nx as isize {
                            continue;
                        }
                        let nv = prev[ny_i as usize * grid.nx + nx_i as usize];
                        if nv.is_finite() {
                            best = best.max(nv.min(cap));
                        }
                    }
                }
                z_core_grid[idx] = best;
            }
        }
    }

    for idx in 0..n {
        let zp = region.z_printable[idx];
        if zp.is_finite() && !z_core_grid[idx].is_finite() {
            z_core_grid[idx] = (zp - eff_skin_thickness).max(min_base_z);
        }
    }

    z_core_grid
}

/// Bilinearly sample a scalar field (like `z_planar_core`) on `HeightfieldGrid`.
fn sample_scalar_grid(grid: &HeightfieldGrid, field: &[f64], x: f64, y: f64) -> Option<f64> {
    let fx = (x - grid.x_min) / grid.step - 0.5;
    let fy = (y - grid.y_min) / grid.step - 0.5;
    let ix0 = fx.floor() as isize;
    let iy0 = fy.floor() as isize;
    let tx = (fx - ix0 as f64).clamp(0.0, 1.0);
    let ty = (fy - iy0 as f64).clamp(0.0, 1.0);

    let get_v = |ix: isize, iy: isize| -> Option<f64> {
        if ix >= 0 && (ix as usize) < grid.nx && iy >= 0 && (iy as usize) < grid.ny {
            let v = field[iy as usize * grid.nx + ix as usize];
            if v.is_finite() { Some(v) } else { None }
        } else {
            None
        }
    };

    let v00 = get_v(ix0, iy0);
    let v10 = get_v(ix0 + 1, iy0);
    let v01 = get_v(ix0, iy0 + 1);
    let v11 = get_v(ix0 + 1, iy0 + 1);

    match (v00, v10, v01, v11) {
        (Some(a), Some(b), Some(c), Some(d)) => {
            let z0 = a * (1.0 - tx) + b * tx;
            let z1 = c * (1.0 - tx) + d * tx;
            Some(z0 * (1.0 - ty) + z1 * ty)
        }
        _ => [
            (v00, tx * tx + ty * ty),
            (v10, (1.0 - tx).powi(2) + ty * ty),
            (v01, tx * tx + (1.0 - ty).powi(2)),
            (v11, (1.0 - tx).powi(2) + (1.0 - ty).powi(2)),
        ]
        .into_iter()
        .filter_map(|(v, d2)| v.map(|val| (val, d2)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(val, _)| val),
    }
}


/// Build a lifted collision-free travel move between `from` and `to` clearing `safe_z`.
#[allow(clippy::too_many_arguments)]
fn build_safe_travel(
    from: Vec3,
    to: Vec3,
    safe_z: f64,
    prev_path: Option<&ExtrudePath>,
    recipe: &ProcessRecipe,
    machine: &MachineProfile,
    layer_index: usize,
    tip_r_eff: f64,
    default_lh: f64,
) -> TravelMove {
    let lift_z = safe_z
        .max(from[2])
        .max(to[2])
        .min(machine.printable_height);
    let xy_dist = (to[0] - from[0]).hypot(to[1] - from[1]);
    let retract = xy_dist >= recipe.min_travel_for_retract.min(0.38) && recipe.retract_distance > 0.0;
    let wipe_points: Option<Vec<Vec3>> = None;
    let _ = (prev_path, tip_r_eff, default_lh);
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

/// Build a collision-free conformal travel move using local `DepGrid` obstacle heights.
///
/// - For short hops (`<= 2.5 mm` hidden, `<= 1.2 mm` visible) whose direct 3D line clears both
///   nozzle tip and shroud/cone in `travel_dep`, emits a direct zero-Z-hop, zero-retract move.
/// - Otherwise computes the exact local obstacle-clearing Z along `[start_pt, to]` instead of
///   lifting to the global print `running_max_z`, eliminating meters of redundant Z-axis travel.
#[allow(clippy::too_many_arguments)]
fn build_local_safe_travel(
    from: Vec3,
    to: Vec3,
    running_max_z: f64,
    prev_path: Option<&ExtrudePath>,
    next_path: &ExtrudePath,
    travel_dep: &DepGrid,
    recipe: &ProcessRecipe,
    machine: &MachineProfile,
    layer_index: usize,
    tip_r_eff: f64,
    default_lh: f64,
) -> TravelMove {
    let prev_vis = prev_path.is_some_and(|p| p.role.is_visible_surface());
    let next_vis = next_path.role.is_visible_surface();
    let is_hidden = !prev_vis && !next_vis;
    let xy_dist = (to[0] - from[0]).hypot(to[1] - from[1]);

    // Build a fast +0.20 mm ramped 3D micro-arch (3-point for 0.35 < d_xy <= 1.2 mm,
    // 4-point trapezoid with 0.5 mm ramps for d_xy > 1.2 mm) so the nozzle NEVER drags
    // horizontally at 0.00 mm across fresh PLA ridges while avoiding pure-vertical Z stalls.
    let try_micro_arch = |a: Vec3, b: Vec3| -> Option<Vec<Vec3>> {
        let d_xy = (b[0] - a[0]).hypot(b[1] - a[1]);
        if d_xy <= 0.35 {
            return if travel_dep.is_direct_segment_clear(a, b, default_lh, running_max_z) {
                Some(vec![a, b])
            } else {
                None
            };
        }
        let z_hop = (a[2].max(b[2]) + 0.20).min(machine.printable_height);
        if d_xy <= 1.2 {
            let mid = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), z_hop];
            if travel_dep.is_direct_segment_clear(a, mid, default_lh, running_max_z)
                && travel_dep.is_direct_segment_clear(mid, b, default_lh, running_max_z)
            {
                return Some(vec![a, mid, b]);
            }
        } else {
            let frac = (0.5 / d_xy).clamp(0.0, 0.45);
            let p_up = [
                a[0] + frac * (b[0] - a[0]),
                a[1] + frac * (b[1] - a[1]),
                z_hop,
            ];
            let p_dn = [
                b[0] - frac * (b[0] - a[0]),
                b[1] - frac * (b[1] - a[1]),
                z_hop,
            ];
            if travel_dep.is_direct_segment_clear(a, p_up, default_lh, running_max_z)
                && travel_dep.is_direct_segment_clear(p_up, p_dn, default_lh, running_max_z)
                && travel_dep.is_direct_segment_clear(p_dn, b, default_lh, running_max_z)
            {
                return Some(vec![a, p_up, p_dn, b]);
            }
        }
        None
    };

    // Short hop (zero-retract) using a smooth +0.20 mm ramped micro-arch when collision-free.
    // On visible layers, ALWAYS retract whenever xy_dist > 0.38 mm so molten wisps never drag
    // across the top surface; only allow no-retract micro-arches on hidden hops <= 1.5 mm.
    let is_visible = !is_hidden;
    let short_hop_max_xy = if is_hidden { 1.5 } else { 0.38 };
    if xy_dist <= short_hop_max_xy {
        if let Some(arch_pts) = try_micro_arch(from, to) {
            return TravelMove {
                points: arch_pts,
                role: Role::Travel,
                speed: recipe.travel_speed.clamp(30.0, machine.max_velocity),
                retract: false,
                retract_distance: 0.0,
                retract_speed: recipe
                    .retract_speed
                    .clamp(10.0, machine.max_retract_speed),
                unretract_speed: recipe
                    .unretract_speed
                    .clamp(10.0, machine.max_retract_speed),
                unretract_extra: 0.0,
                wipe_points: None,
                wipe_while_retracting: false,
                provenance: Provenance::new("conformal_travel", Some(layer_index))
                    .with_tag("conformal"),
            };
        }
    }

    // For longer moves or moves crossing an obstacle, compute retract + wipe first,
    // then lift only to the local obstacle-clearing Z along `[start_pt, to]`.
    // On visible conformal surfaces, skip backward wipe-while-retracting so the nozzle
    // retracts cleanly before lifting instead of smearing across curved top-skin beads.
    let retract = if is_visible {
        xy_dist > 0.38 && recipe.retract_distance > 0.0
    } else {
        let retract_thresh = recipe.min_travel_for_retract.max(1.5);
        xy_dist > retract_thresh && recipe.retract_distance > 0.0
    };
    let wipe_points = if !is_visible && retract && xy_dist > 2.0 {
        let wipe_d = if recipe.wipe_distance > 0.0 {
            recipe.wipe_distance
        } else {
            1.2
        };
        let r2 = tip_r_eff * tip_r_eff;
        let z_tol = 0.5 * default_lh - 0.02;
        prev_path
            .filter(|p| p.length() >= wipe_d.max(1.2))
            .and_then(|p| {
                let w = compute_wipe_points(p, wipe_d)?;
                let safe = w.iter().all(|pt| {
                    if pt[2] < from[2] - 0.005 {
                        return false;
                    }
                    let ceil = pt[2] + z_tol;
                    p.points.iter().all(|ep_pt| {
                        let dx = ep_pt[0] - pt[0];
                        let dy = ep_pt[1] - pt[1];
                        dx * dx + dy * dy > r2 || ep_pt[2] <= ceil
                    })
                });
                if safe { Some(w) } else { None }
            })
    } else {
        None
    };
    let start_pt = wipe_points
        .as_ref()
        .and_then(|w| w.last().copied())
        .unwrap_or(from);

    // Use a fast +0.20 mm ramped micro-arch whenever clear on hidden layers or short retracted
    // visible hops (<= 1.2 mm), keeping retract/wipe active.
    if is_hidden || xy_dist <= 1.2 {
        if let Some(arch_pts) = try_micro_arch(start_pt, to) {
            return TravelMove {
                points: arch_pts,
                role: Role::Travel,
                speed: recipe.travel_speed.clamp(30.0, machine.max_velocity),
                retract,
                retract_distance: if retract {
                    recipe
                        .retract_distance
                        .clamp(0.0, machine.extruder.max_retract_distance)
                } else {
                    0.0
                },
                retract_speed: recipe
                    .retract_speed
                    .clamp(10.0, machine.max_retract_speed),
                unretract_speed: recipe
                    .unretract_speed
                    .clamp(10.0, machine.max_retract_speed),
                unretract_extra: recipe.unretract_extra,
                wipe_points,
                wipe_while_retracting: recipe.wipe_while_retracting,
                provenance: Provenance::new("conformal_travel", Some(layer_index))
                    .with_tag("conformal"),
            };
        }
    }

    let (max_tip_z, max_shroud_req_z) =
        travel_dep.query_segment_clearance(start_pt, to, running_max_z);
    let z_base = start_pt[2].max(to[2]);
    let tip_clear = if is_hidden { 0.18 } else { 0.35 };
    let min_hop = if is_hidden { 0.18 } else { 0.30 };
    let z_obs = (max_tip_z + tip_clear).max(max_shroud_req_z + 0.06);
    let global_cap = running_max_z.max(z_base) + 0.45;
    let lift_z = z_obs
        .max(z_base + min_hop)
        .min(global_cap)
        .min(machine.printable_height);

    let mut pts = Vec::with_capacity(4);
    let seg_xy = (to[0] - start_pt[0]).hypot(to[1] - start_pt[1]);
    // Try a ramped 3D trapezoid/arch travel that climbs and descends while moving in XY,
    // avoiding slow pure-vertical Z stop-starts whenever both ramp legs clear `travel_dep`.
    let mut used_ramp = false;
    if seg_xy >= 0.6 && lift_z > start_pt[2].min(to[2]) + 1e-4 {
        let ramp_d = (seg_xy * 0.45).min(2.0);
        let frac = (ramp_d / seg_xy).clamp(0.0, 0.5);
        let p_up = [
            start_pt[0] + frac * (to[0] - start_pt[0]),
            start_pt[1] + frac * (to[1] - start_pt[1]),
            lift_z,
        ];
        let p_dn = [
            to[0] - frac * (to[0] - start_pt[0]),
            to[1] - frac * (to[1] - start_pt[1]),
            lift_z,
        ];
        if travel_dep.is_direct_segment_clear(start_pt, p_up, default_lh, running_max_z)
            && travel_dep.is_direct_segment_clear(p_dn, to, default_lh, running_max_z)
        {
            pts.push(start_pt);
            if dist3(start_pt, p_up) > 1e-4 {
                pts.push(p_up);
            }
            if dist3(*pts.last().unwrap(), p_dn) > 1e-4 {
                pts.push(p_dn);
            }
            if dist3(*pts.last().unwrap(), to) > 1e-4 {
                pts.push(to);
            }
            used_ramp = true;
        }
    }
    if !used_ramp {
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

struct ProgramAnalysis {
    min_xyz: Vec3,
    max_xyz: Vec3,
    layer_zs: Vec<f64>,
    base_recipe: ProcessRecipe,
    planar_infill_speed: f64,
    planar_top_speed: f64,
}

fn median_f64(vals: &mut [f64]) -> Option<f64> {
    if vals.is_empty() {
        return None;
    }
    vals.sort_by(|a, b| a.total_cmp(b));
    Some(vals[vals.len() / 2])
}

/// Extract the part's extrusion bounding box, distinct planar layer Zs, representative
/// `ProcessRecipe`, and median planar infill / top-surface / travel speeds from `program`.
fn analyze_program(program: &Program) -> Result<ProgramAnalysis, String> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    let mut any_part = false;
    let mut layer_zs: Vec<f64> = Vec::new();
    let mut normal_recipe: Option<ProcessRecipe> = None;
    let mut fallback_recipe: Option<ProcessRecipe> = None;
    let mut infill_speeds: Vec<f64> = Vec::new();
    let mut top_speeds: Vec<f64> = Vec::new();
    let mut outer_wall_speeds: Vec<f64> = Vec::new();
    let mut travel_speeds: Vec<f64> = Vec::new();
    let min_lw = 0.5 * program.machine.nozzle_diameter;

    for node in &program.nodes {
        match node {
            IRNode::Travel(t) => {
                if t.speed.is_finite() && t.speed >= 20.0 {
                    travel_speeds.push(t.speed);
                }
                continue;
            }
            IRNode::Extrude(path) => {
                if path.points.is_empty()
                    || matches!(path.role, Role::Skirt | Role::Brim | Role::Wipe)
                {
                    continue;
                }
                any_part = true;
                fallback_recipe = Some(path.recipe.clone());
                let feat_lower = path.provenance.feature_id.to_ascii_lowercase();
                let is_non_first = path.provenance.layer_index != Some(0);
                let is_ironing = feat_lower.contains("ironing");
                let spd = path.recipe.print_speed.mean();
                let is_normal_body =
                    matches!(path.role, Role::Infill | Role::OuterWall | Role::InnerWall)
                        && is_non_first
                        && !is_ironing
                        && path.recipe.flow_ratio >= 0.5
                        && path.recipe.line_width.mean() >= min_lw;
                if is_normal_body {
                    normal_recipe = Some(path.recipe.clone());
                }
                if is_non_first && !is_ironing && spd.is_finite() && spd >= 5.0 {
                    if path.role == Role::Optical || feat_lower.contains("top") {
                        top_speeds.push(spd);
                    } else if path.role == Role::Infill {
                        infill_speeds.push(spd);
                    } else if path.role == Role::OuterWall {
                        outer_wall_speeds.push(spd);
                    }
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
            _ => continue,
        }
    }

    if !any_part {
        return Err("Program contains no part extrusion paths".into());
    }

    layer_zs.sort_by(|a, b| a.total_cmp(b));
    let mut recipe = normal_recipe
        .or(fallback_recipe)
        .unwrap_or_else(|| ProcessRecipe::for_material(&program.machine.material));
    if let Some(med_travel) = median_f64(&mut travel_speeds) {
        recipe.travel_speed = med_travel.clamp(30.0, program.machine.max_velocity);
    }
    let planar_infill_speed =
        median_f64(&mut infill_speeds).unwrap_or_else(|| recipe.print_speed.mean());
    let planar_top_speed = median_f64(&mut top_speeds)
        .or_else(|| median_f64(&mut outer_wall_speeds))
        .unwrap_or(planar_infill_speed);

    Ok(ProgramAnalysis {
        min_xyz: lo,
        max_xyz: hi,
        layer_zs,
        base_recipe: recipe,
        planar_infill_speed,
        planar_top_speed,
    })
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
    let analysis = analyze_program(program)?;
    let (p_min, p_max, layer_zs, base_recipe) = (
        analysis.min_xyz,
        analysis.max_xyz,
        analysis.layer_zs,
        analysis.base_recipe,
    );
    let min_conformal_speed = program.machine.min_print_speed.max(15.0);
    let bridge_speed = (analysis.planar_infill_speed * 0.85).clamp(min_conformal_speed, 180.0);
    let skin_speed = (analysis.planar_top_speed * 0.55).clamp(min_conformal_speed, 65.0);
    let bridge_perim_speed = (analysis.planar_top_speed * 0.75).clamp(min_conformal_speed, 80.0);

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
    let min_v = machine.min_print_speed.max(5.0);
    // Nozzle-tip clearance radius covering verifier's 0.45 mm cell quantization +
    // DepGrid's 0.25 mm cell quantization (0.50 + 0.55 = 1.05 mm, includes (4,1) = 1.031 mm).
    let tip_r_eff = machine.printhead.tip_radius.max(d * 1.1) + 0.55;

    // Process each conformal region bottom-up.
    for (r_idx, region) in regions.iter().enumerate() {
        // Thin-part guard: 2-layer direct shell (1 adaptive bridge + 1 top skin), or 1-layer
        // top skin on very thin parts.
        let has_bridge =
            skin_layers >= 2 && region.z_min >= min_base_z + 2.0 * h_skin + h_min;
        if !has_bridge && region.z_min < min_base_z + h_skin + h_min {
            continue;
        }
        let eff_skin_thickness = if has_bridge { 2.0 * h_skin } else { h_skin };

        let (dominant_angle_deg, anisotropy) =
            compute_structure_tensor(&grid, &region.z_printable);

        // Precompute 2D signed distance field (mm inward from region boundary / holes) so
        // planar-core clipping distinguishes true exterior/hole boundary walls from interior
        // terraced wall islands sitting on top of raised ridges, and verify the region has
        // printable interior area before modifying `program`.
        let w0 = base_recipe.line_width.mean().clamp(0.95 * d, 1.25 * d);
        let valid_mask: Vec<bool> = region.z_printable.iter().map(|z| z.is_finite()).collect();
        let sdf_2d = compute_distance_field(&grid, &valid_mask, None);
        let boundary_off = 0.5 * grid.step;
        let has_printable_interior = valid_mask
            .iter()
            .zip(sdf_2d.iter())
            .any(|(&v, &s)| v && s >= boundary_off + 0.5 * inset_mm);
        if !has_printable_interior {
            continue;
        }

        if r_idx == primary_idx {
            report.relief_depth_mm = region.relief;
            report.dominant_angle_deg = dominant_angle_deg;
            report.anisotropy = anisotropy;
        } else {
            report.relief_depth_mm = report.relief_depth_mm.max(region.relief);
        }
        report.nozzle_clipped_cells += region.nozzle_clipped_cells;

        // Precompute nozzle-safe planar core ceiling `z_core_safe[idx]` so no kept planar
        // core bead can ever collide with the adaptive conformal bridge or travel moves on
        // steep slopes (even across verifier's tip_radius + cell quantization).
        let mut z_core_safe = vec![f64::NAN; region.z_printable.len()];
        let tip_grid_r = (tip_r_eff / grid.step).ceil() as isize;
        let mut tip_disk_offsets: Vec<(isize, isize)> = Vec::new();
        for dy in -tip_grid_r..=tip_grid_r {
            for dx in -tip_grid_r..=tip_grid_r {
                if ((dx * dx + dy * dy) as f64).sqrt() * grid.step <= tip_r_eff + 1e-6 {
                    tip_disk_offsets.push((dx, dy));
                }
            }
        }
        let bridge_off = if has_bridge { h_skin } else { 0.0 };
        for iy in 0..grid.ny {
            for ix in 0..grid.nx {
                let idx = iy * grid.nx + ix;
                let zp = region.z_printable[idx];
                if !zp.is_finite() {
                    continue;
                }
                let mut min_nbr_zp = zp;
                for &(dx, dy) in &tip_disk_offsets {
                    let nx_i = ix as isize + dx;
                    let ny_i = iy as isize + dy;
                    if nx_i >= 0
                        && nx_i < grid.nx as isize
                        && ny_i >= 0
                        && ny_i < grid.ny as isize
                    {
                        let nzp = region.z_printable[ny_i as usize * grid.nx + nx_i as usize];
                        if nzp.is_finite() && nzp < min_nbr_zp {
                            min_nbr_zp = nzp;
                        }
                    }
                }
                z_core_safe[idx] =
                    (zp - eff_skin_thickness + 0.01).min(min_nbr_zp - bridge_off - 0.02);
            }
        }

        // Primitive 3: Exact 3D Planar-Core Clipping.
        // Keep OrcaSlicer's fast planar core & sparse infill everywhere `z <= z_core_safe(x, y)`,
        // preserve skirts, brims, wipes, tall rims, and exterior boundary walls up to `z_core_safe`,
        // and clip/drop only terrace material protruding into the 2-layer conformal shell.
        let z_clip_lo = region.z_min - eff_skin_thickness - 0.35;
        let z_clip_hi = region.z_max + 0.6 * default_lh;
        let min_clip_len = (1.2 * d).max(0.45);
        let mut removed_mask = vec![false; program.nodes.len()];
        let mut clipped_end_shifted = vec![false; program.nodes.len()];
        let mut clipped_replacements: HashMap<usize, Vec<ExtrudePath>> = HashMap::new();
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
            if pz_max <= z_clip_lo || pz_min > z_clip_hi {
                continue;
            }

            let mut in_region = 0usize;
            let mut near_tall_rim = 0usize;
            let mut total_pts = 0usize;
            for &p in &path.points {
                total_pts += 1;
                if let Some((ix, iy)) = grid.xy_to_cell(p[0], p[1]) {
                    let mut adj_region = false;
                    let mut adj_tall_rim = false;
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
                    }
                }
            }

            if total_pts == 0 || near_tall_rim > 0 || in_region == 0 {
                continue;
            }

            // Clip planar paths (walls, infill, top surfaces, interior terrace wall islands)
            // against `z_core_safe(x, y)`.
            let clip_res =
                clip_planar_path_to_z_limit(path, grid.step, min_clip_len, |x, y| {
                    sample_scalar_grid(&grid, &z_core_safe, x, y)
                });
            match clip_res {
                PlanarClipResult::KeepAll => {}
                PlanarClipResult::DropAll => {
                    removed_mask[n_idx] = true;
                    replaced_count += 1;
                }
                PlanarClipResult::Clipped(subs) => {
                    let end_shifted = subs
                        .last()
                        .is_none_or(|last| dist3(last.end(), path.end()) > 1e-4);
                    if end_shifted {
                        clipped_end_shifted[n_idx] = true;
                    }
                    clipped_replacements.insert(n_idx, subs);
                    replaced_count += 1;
                }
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

        // Also remove travel moves immediately preceding a fully removed extrude node.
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
                        IRNode::Extrude(_) => Some(!removed_mask[i] && !clipped_end_shifted[i]),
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
        let mut max_z_so_far_clip = 0.0_f64;
        for (n_idx, node) in program.nodes.drain(..).enumerate() {
            if removed_mask[n_idx] {
                continue;
            }
            if let Some(subs) = clipped_replacements.remove(&n_idx) {
                let mut prev_ep: Option<ExtrudePath> = None;
                for sub in subs {
                    if let Some(ref prev) = prev_ep {
                        if dist3(prev.end(), sub.start()) > 1e-4 {
                            let safe_z = max_z_so_far_clip
                                .max(prev.end()[2])
                                .max(sub.start()[2])
                                + 0.45;
                            let tr = build_safe_travel(
                                prev.end(),
                                sub.start(),
                                safe_z,
                                Some(prev),
                                &base_recipe,
                                &machine,
                                sub.provenance.layer_index.unwrap_or(0),
                                tip_r_eff,
                                default_lh,
                            );
                            retained.push(IRNode::Travel(tr));
                        }
                    }
                    for &pt in &sub.points {
                        max_z_so_far_clip = max_z_so_far_clip.max(pt[2]);
                    }
                    prev_ep = Some(sub.clone());
                    retained.push(IRNode::Extrude(sub));
                }
            } else {
                if let IRNode::Extrude(ref p) = node {
                    for &pt in &p.points {
                        max_z_so_far_clip = max_z_so_far_clip.max(pt[2]);
                    }
                }
                retained.push(node);
            }
        }

        // Repair any kept TravelMove whose origin or destination shifted due to removed/clipped nodes.
        {
            let mut prev_end: Option<Vec3> = None;
            let mut max_z_so_far = 0.0_f64;
            let mut rebuilt_indices: Vec<usize> = Vec::new();
            let n_ret = retained.len();
            let next_ext_starts: Vec<Option<Vec3>> = {
                let mut v = vec![None; n_ret];
                let mut next_s: Option<Vec3> = None;
                for i in (0..n_ret).rev() {
                    v[i] = next_s;
                    if let IRNode::Extrude(ref p) = retained[i] {
                        if !p.points.is_empty() {
                            next_s = Some(p.start());
                        }
                    }
                }
                v
            };

            for (idx, node) in retained.iter_mut().enumerate() {
                match node {
                    IRNode::Extrude(p) if !p.points.is_empty() => {
                        for &pt in &p.points {
                            max_z_so_far = max_z_so_far.max(pt[2]);
                        }
                        prev_end = Some(p.end());
                    }
                    IRNode::Travel(t) if !t.points.is_empty() => {
                        let orig_dest = *t.points.last().unwrap();
                        let dest = next_ext_starts[idx].unwrap_or(orig_dest);
                        if let Some(pe) = prev_end {
                            if dist3(pe, t.points[0]) > 1e-4 || dist3(orig_dest, dest) > 1e-4 {
                                let safe_z = max_z_so_far.max(pe[2]).max(dest[2]) + 0.45;
                                *t = build_safe_travel(
                                    pe,
                                    dest,
                                    safe_z,
                                    None,
                                    &base_recipe,
                                    &machine,
                                    t.provenance.layer_index.unwrap_or(0),
                                    tip_r_eff,
                                    default_lh,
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

        // Reclassify buried planar `top_surface` / `Role::Optical` strokes underneath the
        // conformal shell as `internal_solid_infill` (they are no longer exposed top surfaces),
        // and ensure any kept visible planar travel in the conformal Z-range > 0.38 mm retracts.
        {
            let is_planar_vis = |p: &ExtrudePath| -> bool {
                p.role.is_visible_surface() || p.provenance.feature_id == "top_surface"
            };
            for node in retained.iter_mut() {
                if let IRNode::Extrude(p) = node {
                    if !p.points.is_empty()
                        && p.provenance.source_tag != "conformal"
                        && (p.role == Role::Optical || p.provenance.feature_id == "top_surface")
                    {
                        let buried = p.points.iter().all(|pt| {
                            sample_scalar_grid(&grid, &region.z_printable, pt[0], pt[1])
                                .is_some_and(|zp| pt[2] < zp - 0.5 * h_skin)
                        });
                        if buried {
                            p.role = Role::Infill;
                            p.provenance.feature_id = "internal_solid_infill".to_string();
                        }
                    }
                }
            }
            let mut prev_vis = false;
            let n_ret = retained.len();
            let next_vis_vec: Vec<bool> = {
                let mut v = vec![false; n_ret];
                let mut nv = false;
                for i in (0..n_ret).rev() {
                    v[i] = nv;
                    if let IRNode::Extrude(ref p) = retained[i] {
                        if !p.points.is_empty() {
                            nv = is_planar_vis(p);
                        }
                    }
                }
                v
            };
            for (idx, node) in retained.iter_mut().enumerate() {
                match node {
                    IRNode::Extrude(p) if !p.points.is_empty() => {
                        prev_vis = is_planar_vis(p);
                    }
                    IRNode::Travel(t) if !t.points.is_empty() => {
                        let z_hi = t.points.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
                        let p0 = t.points[0];
                        let p1 = *t.points.last().unwrap();
                        let dxy = (p1[0] - p0[0]).hypot(p1[1] - p0[1]);
                        if z_hi >= z_clip_lo - 0.45
                            && (prev_vis || next_vis_vec[idx])
                            && dxy > 0.38
                            && !t.retract
                            && base_recipe.retract_distance > 0.0
                        {
                            t.retract = true;
                            t.retract_distance = base_recipe
                                .retract_distance
                                .clamp(0.0, machine.extruder.max_retract_distance);
                            t.retract_speed = base_recipe
                                .retract_speed
                                .clamp(10.0, machine.max_retract_speed);
                            t.unretract_speed = base_recipe
                                .unretract_speed
                                .clamp(10.0, machine.max_retract_speed);
                        }
                    }
                    _ => {}
                }
            }
        }

        // Build `z_planar_core` on `HeightfieldGrid` from the kept planar extrusions.
        let mut z_sub_grid = build_planar_core_z_grid(
            &grid,
            region,
            &retained,
            eff_skin_thickness,
            min_base_z,
        );

        // Initialize `DepGrid` empty for conformal shell scheduling: kept planar layers at higher
        // Z are interleaved by `splice_ordered_paths` AFTER lower conformal strokes, so only
        // conformal strokes emitted so far belong in `dep_grid`.
        let mut dep_grid = DepGrid::new(&grid, tip_r_eff);

        // Identify kept non-conformal extrudes that are external tall rims or upper structures
        // strictly above `region.z_max - 0.02`; kept planar core inside the region is already
        // bounded by `z_core_safe` so it prints completely before the conformal shell!
        let is_external_barrier = |path: &ExtrudePath| -> Option<f64> {
            if path.points.is_empty() || path.provenance.source_tag == "conformal" {
                return None;
            }
            let pz_min = path.points.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min);
            if pz_min > region.z_max - 0.02 {
                return Some(pz_min);
            }
            if pz_min > z_clip_lo {
                let touches_tall_rim = path.points.iter().any(|&p| {
                    grid.xy_to_cell(p[0], p[1]).is_some_and(|(ix, iy)| {
                        let cidx = iy * grid.nx + ix;
                        !valid_mask[cidx] && grid.obstacle_max_z[cidx] > region.z_max + 0.5
                    })
                });
                if touches_tall_rim {
                    return Some(pz_min);
                }
            }
            None
        };

        let mut kept_interleave_zs: Vec<f64> = Vec::new();
        for node in &retained {
            if let IRNode::Extrude(ep) = node {
                if let Some(pz_min) = is_external_barrier(ep) {
                    if pz_min <= region.z_max + 0.5
                        && !kept_interleave_zs.iter().any(|&z| (z - pz_min).abs() < 0.03)
                    {
                        kept_interleave_zs.push(pz_min);
                    }
                }
            }
        }
        kept_interleave_zs.sort_by(|a, b| a.total_cmp(b));

        // Helper: splice an ordered sequence of conformal `ExtrudePath`s into `retained` at
        // Z-monotone positions relative to external tall-rim/upper barriers, never splicing
        // before `min_ins_idx` (so top skin always prints after bridge!).
        let splice_ordered_paths = |retained: &mut Vec<IRNode>,
                                    ordered_paths: Vec<ExtrudePath>,
                                    layer_idx: usize,
                                    min_ins_idx: &mut usize|
         -> usize {
            if ordered_paths.is_empty() {
                return 0;
            }
            let total_added = ordered_paths.len();

            // Group consecutive paths that target the same external barrier Z cutoff so
            // uninterrupted conformal waves stay together in a single splice block.
            let mut groups: Vec<(f64, Vec<ExtrudePath>)> = Vec::new();
            for ep in ordered_paths {
                let ep_peak = ep
                    .points
                    .iter()
                    .map(|p| p[2])
                    .fold(0.0_f64, f64::max);
                let next_kept_z = retained
                    .iter()
                    .skip(*min_ins_idx)
                    .find_map(|node| match node {
                        IRNode::Extrude(path) => {
                            let pz_min = is_external_barrier(path)?;
                            if pz_min > ep_peak - 0.02 {
                                Some(pz_min)
                            } else {
                                None
                            }
                        }
                        _ => None,
                    })
                    .unwrap_or(f64::INFINITY);

                let same_group = groups.last().is_some_and(|(gz, _)| {
                    (*gz == next_kept_z) || (!gz.is_finite() && !next_kept_z.is_finite())
                });
                if same_group {
                    groups.last_mut().unwrap().1.push(ep);
                } else {
                    groups.push((next_kept_z, vec![ep]));
                }
            }

            for (target_kept_z, group_paths) in groups {
                let group_z_peak = group_paths
                    .iter()
                    .flat_map(|ep| ep.points.iter().map(|p| p[2]))
                    .fold(0.0_f64, f64::max);

                let mut ins_idx = if target_kept_z.is_finite() {
                    retained
                        .iter()
                        .enumerate()
                        .skip(*min_ins_idx)
                        .find_map(|(i, node)| match node {
                            IRNode::Extrude(path) => {
                                let pz_min = is_external_barrier(path)?;
                                if pz_min >= target_kept_z - 1e-4 {
                                    Some(i)
                                } else {
                                    None
                                }
                            }
                            _ => None,
                        })
                        .unwrap_or_else(|| {
                            retained
                                .iter()
                                .rposition(|n| matches!(n, IRNode::Extrude(_)))
                                .map(|i| i + 1)
                                .unwrap_or(*min_ins_idx)
                        })
                } else {
                    retained
                        .iter()
                        .rposition(|n| matches!(n, IRNode::Extrude(_)))
                        .map(|i| i + 1)
                        .unwrap_or(*min_ins_idx)
                };
                if ins_idx < *min_ins_idx {
                    ins_idx = *min_ins_idx;
                }

                let mut trim_start = ins_idx;
                while trim_start > *min_ins_idx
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

                let mut running_max_z = max_z_prefix;
                let mut travel_dep = DepGrid::with_shroud(&grid, tip_r_eff, &machine);
                for node in &retained[..ins_idx] {
                    if let IRNode::Extrude(p) = node {
                        if !p.points.is_empty()
                            && !matches!(p.role, Role::Skirt | Role::Brim | Role::Wipe)
                        {
                            travel_dep.stamp_path(p);
                        }
                    }
                }
                let mut block_nodes: Vec<IRNode> = Vec::with_capacity(group_paths.len() * 2 + 2);

                for ep in group_paths {
                    if let Some(prev) = last_pos {
                        if dist3(prev, ep.start()) > 1e-4 {
                            let travel = build_local_safe_travel(
                                prev,
                                ep.start(),
                                running_max_z,
                                last_extrude.as_ref(),
                                &ep,
                                &travel_dep,
                                &base_recipe,
                                &machine,
                                layer_idx,
                                tip_r_eff,
                                default_lh,
                            );
                            block_nodes.push(IRNode::Travel(travel));
                        }
                    }
                    for &pt in &ep.points {
                        running_max_z = running_max_z.max(pt[2]);
                    }
                    travel_dep.stamp_path(&ep);
                    last_pos = Some(ep.end());
                    last_extrude = Some(ep.clone());
                    block_nodes.push(IRNode::Extrude(ep));
                }

                let safe_z = running_max_z.max(group_z_peak) + 0.45;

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
                                    tip_r_eff,
                                    default_lh,
                                );
                                block_nodes.push(IRNode::Travel(travel));
                            }
                        }
                    }
                }

                let block_len = block_nodes.len();
                let mut tail = retained.split_off(ins_idx);
                if !has_later_extrude {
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
                retained.extend(block_nodes);
                retained.extend(tail);
                *min_ins_idx = ins_idx + block_len;
            }

            total_added
        };

        let mut min_conformal_ins_idx = 0usize;

        // Precompute conformal boundary/hole perimeters and interior fill mask.
        let perim_count = options.conformal_perimeters.min(3);
        let mut perim_rings: Vec<(usize, Vec<Vec2>)> = Vec::new();
        for p in 0..perim_count {
            let iso = boundary_off + (0.80 + p as f64) * w0;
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
            (perim_count as f64 + 0.30) * w0
        } else {
            inset_mm
        };
        let mut interior_mask: Vec<bool> = (0..valid_mask.len())
            .map(|i| valid_mask[i] && sdf_2d[i] >= boundary_off + fill_inset)
            .collect();
        if !interior_mask.iter().any(|&b| b) {
            interior_mask = (0..valid_mask.len())
                .map(|i| valid_mask[i] && sdf_2d[i] >= boundary_off + 0.5 * inset_mm)
                .collect();
        }

        let pgrid = PatternGrid {
            nx: grid.nx,
            ny: grid.ny,
            step: grid.step,
            min_x: grid.x_min,
            min_y: grid.y_min,
            z_printable: &region.z_printable,
            interior_mask: &interior_mask,
        };

        // Select optimal conformal top-skin pattern from `conformal_patterns::choose_auto_pattern`.
        let selected_pattern = match options.pattern {
            ConformalPattern::Auto => match choose_auto_pattern(&pgrid) {
                AutoPatternChoice::Serpentine => ConformalPattern::Aligned,
                AutoPatternChoice::Topo => ConformalPattern::Contour,
                AutoPatternChoice::Flow => ConformalPattern::Streamline,
            },
            explicit => explicit,
        };
        if r_idx == primary_idx || report.pattern_selected.is_empty() {
            report.pattern_selected = selected_pattern.as_str().to_string();
        }

        // Direct 2-Layer Conformal Shell:
        // 1. Optional local sub-bridge (ONLY if coarse planar step leaves gap > 1.95 * h_max)
        // 2. Layer 1: Adaptive Conformal Bridge at `z_printable - h_skin`
        // 3. Layer 2: Final Conformal Top Skin at `z_printable`
        // All shell candidates are scheduled together in ONE unified valley-to-peak uphill pass
        // so deep steep valleys receive both bridge and top-skin before higher surrounding cliffs
        // print (preventing cross-layer nozzle-tip collisions on steep 3D relief!).
        let mut region_morph_layers = 0usize;
        let mut all_shell_cands: Vec<ExtrudePath> = Vec::new();

        if has_bridge {
            // Check if any local spot needs a sub-bridge (`z_bridge - z_sub > 1.95 * h_max`).
            let mut max_gap = 0.0_f64;
            for idx in 0..region.z_printable.len() {
                let zp = region.z_printable[idx];
                if zp.is_finite() && z_sub_grid[idx].is_finite() {
                    let gap = (zp - h_skin) - z_sub_grid[idx];
                    if gap > max_gap {
                        max_gap = gap;
                    }
                }
            }

            if max_gap > 1.95 * h_max {
                let n_sub = ((max_gap / h_max - 0.75).floor() as usize).clamp(1, 5);
                // Stamp kept planar core into a temporary DepGrid so no sub-bridge point
                // ever dips below already-printed planar core within `tip_r_eff`.
                let mut planar_dep = DepGrid::new(&grid, tip_r_eff);
                for node in &retained {
                    if let IRNode::Extrude(path) = node {
                        if path.points.is_empty()
                            || matches!(path.role, Role::Skirt | Role::Brim | Role::Wipe)
                            || path.provenance.source_tag == "conformal"
                        {
                            continue;
                        }
                        let pz_max = path
                            .points
                            .iter()
                            .map(|p| p[2])
                            .fold(f64::NEG_INFINITY, f64::max);
                        if pz_max > z_clip_lo && pz_max <= region.z_max + 0.25 {
                            planar_dep.stamp_path(path);
                        }
                    }
                }

                // Emit local sub-bridge passes from bottom (`rem_layers = n_sub`) up to
                // top (`rem_layers = 1`). Only cells whose remaining gap exceeds
                // `(rem_layers + 0.75) * h_max` participate in pass `rem_layers`, so shallow
                // gaps get 1 sub-bridge while steep 30-deg flanks get 2..5 evenly spaced passes.
                let sub_inset = boundary_off + fill_inset;
                for rem_layers in (1..=n_sub).rev() {
                    let gap_thresh = (rem_layers as f64 + 0.75) * h_max;
                    let mut need_mask = vec![false; region.z_printable.len()];
                    let mut any_need = false;
                    for idx in 0..region.z_printable.len() {
                        let zp = region.z_printable[idx];
                        if zp.is_finite() && z_sub_grid[idx].is_finite() {
                            let gap = (zp - h_skin) - z_sub_grid[idx];
                            if gap > gap_thresh {
                                need_mask[idx] = true;
                                any_need = true;
                            }
                        }
                    }
                    if !any_need {
                        continue;
                    }

                    // 1-cell dilation inside valid surface (without extra `+ 0.35 * w0` inset)
                    // so local sub-bridge patches anchor cleanly right up to the perimeter zone.
                    let mut sub_bridge_mask = vec![false; region.z_printable.len()];
                    let mut dilated_need_all = vec![false; region.z_printable.len()];
                    for iy in 0..grid.ny {
                        for ix in 0..grid.nx {
                            let idx = iy * grid.nx + ix;
                            if !region.z_printable[idx].is_finite() {
                                continue;
                            }
                            let mut active_nb = need_mask[idx];
                            if !active_nb {
                                'nb: for dy in -1isize..=1 {
                                    let ny_i = iy as isize + dy;
                                    if ny_i < 0 || ny_i >= grid.ny as isize {
                                        continue;
                                    }
                                    for dx in -1isize..=1 {
                                        let nx_i = ix as isize + dx;
                                        if nx_i < 0 || nx_i >= grid.nx as isize {
                                            continue;
                                        }
                                        if need_mask[ny_i as usize * grid.nx + nx_i as usize] {
                                            active_nb = true;
                                            break 'nb;
                                        }
                                    }
                                }
                            }
                            if active_nb {
                                dilated_need_all[idx] = true;
                                if sdf_2d[idx] >= sub_inset {
                                    sub_bridge_mask[idx] = true;
                                }
                            }
                        }
                    }

                    let sub_pgrid = pgrid.with_mask(&sub_bridge_mask);
                    let sub_bridge_spacing = 1.05 * w0;
                    let sub_polylines: Vec<(Vec<[f64; 2]>, bool)> = if region.relief > 0.45 {
                        generate_topo_contours(
                            &sub_pgrid,
                            sub_bridge_spacing,
                            options.max_seg_len_mm,
                            h_skin,
                        )
                    } else {
                        generate_serpentine_ribbons(&sub_pgrid, sub_bridge_spacing, None, h_skin)
                            .into_iter()
                            .map(|r| (r, false))
                            .collect()
                    };

                    // Also extract perimeter sub-runs where bridge perimeters would otherwise
                    // float in air (`zb - zs > gap_thresh`) on steep flanks.
                    let mut sub_perim_runs: Vec<(Vec<[f64; 2]>, bool)> = Vec::new();
                    for (_, ring) in &perim_rings {
                        let m = ring.len();
                        if m < 3 {
                            continue;
                        }
                        let mut pt_needs = vec![false; m];
                        for (i, &p) in ring.iter().enumerate() {
                            if let (Some(zp), Some(zs)) = (
                                sample_scalar_grid(&grid, &region.z_printable, p[0], p[1]),
                                sample_scalar_grid(&grid, &z_sub_grid, p[0], p[1]),
                            ) {
                                if (zp - h_skin) - zs > gap_thresh {
                                    pt_needs[i] = true;
                                }
                            }
                        }
                        if !pt_needs.iter().any(|&b| b) {
                            continue;
                        }
                        if pt_needs.iter().all(|&b| b) {
                            sub_perim_runs.push((ring.clone(), true));
                            continue;
                        }
                        // Dilate by 1 vertex along the closed ring for clean overlap with supported zones.
                        let mut ext_needs = pt_needs.clone();
                        for i in 0..m {
                            if pt_needs[i] {
                                ext_needs[(i + m - 1) % m] = true;
                                ext_needs[(i + 1) % m] = true;
                            }
                        }
                        if ext_needs.iter().all(|&b| b) {
                            sub_perim_runs.push((ring.clone(), true));
                            continue;
                        }
                        // Rotate to a false vertex so contiguous true runs aren't split at index 0.
                        let start_i = ext_needs.iter().position(|&b| !b).unwrap_or(0);
                        let mut cur: Vec<[f64; 2]> = Vec::new();
                        for step_k in 0..m {
                            let idx_k = (start_i + step_k) % m;
                            if ext_needs[idx_k] {
                                cur.push(ring[idx_k]);
                            } else if cur.len() >= 2 {
                                sub_perim_runs.push((std::mem::take(&mut cur), false));
                            } else {
                                cur.clear();
                            }
                        }
                        if cur.len() >= 2 {
                            sub_perim_runs.push((cur, false));
                        }
                    }

                    if sub_polylines.is_empty() && sub_perim_runs.is_empty() {
                        continue;
                    }

                    max_layer_index += 1;
                    let z_sub_snapshot = z_sub_grid.clone();
                    let step_div = (rem_layers + 1) as f64;
                    let rem_f = rem_layers as f64;
                    let sub_z_fn = |x: f64, y: f64, z_top: f64| -> (f64, f64) {
                        let zb = z_top - h_skin;
                        let zs = sample_scalar_grid(&grid, &z_sub_snapshot, x, y)
                            .unwrap_or(zb - h_max);
                        let mut z_sb =
                            (zs + (zb - zs) / step_div).max(zb - rem_f * h_max);
                        let planar_max = planar_dep.max_z_in_tip(x, y);
                        if planar_max.is_finite() {
                            let lh_est = (z_sb - zs).clamp(h_min, h_max).min(default_lh);
                            let min_clear_z = planar_max - 0.5 * lh_est + 0.025;
                            z_sb = z_sb.max(min_clear_z).min(zb - 0.5 * h_min);
                        }
                        let cos_slope = sample_surface_and_grad(&grid, &region.z_printable, x, y)
                            .map_or(1.0, |(_, gx, gy)| 1.0 / (1.0 + gx * gx + gy * gy).sqrt());
                        let lh = ((z_sb - zs) * cos_slope).clamp(h_min, h_max);
                        (z_sb, lh)
                    };
                    let mut sub_bridge_recipe = base_recipe.clone();
                    sub_bridge_recipe.flow_ratio = (base_recipe.flow_ratio * 0.92).clamp(0.5, 1.5);
                    let mut sub_added = 0usize;
                    for (poly, is_closed) in &sub_perim_runs {
                        if let Some(ep) = build_conformal_polyline_continuous(
                            poly,
                            *is_closed,
                            None,
                            &grid,
                            &region.z_printable,
                            &sub_z_fn,
                            &sub_bridge_recipe,
                            &machine,
                            options,
                            Role::InnerWall,
                            "conformal_sub_bridge",
                            max_layer_index,
                            bridge_perim_speed,
                            h_min,
                            h_max,
                        ) {
                            all_shell_cands.push(ep);
                            sub_added += 1;
                        }
                    }
                    for (poly, is_closed) in &sub_polylines {
                        if let Some(ep) = build_conformal_polyline_continuous(
                            poly,
                            *is_closed,
                            None,
                            &grid,
                            &region.z_printable,
                            &sub_z_fn,
                            &sub_bridge_recipe,
                            &machine,
                            options,
                            Role::Infill,
                            "conformal_sub_bridge",
                            max_layer_index,
                            bridge_speed,
                            h_min,
                            h_max,
                        ) {
                            all_shell_cands.push(ep);
                            sub_added += 1;
                        }
                    }
                    if sub_added > 0 {
                        region_morph_layers += 1;
                        for idx in 0..dilated_need_all.len() {
                            if dilated_need_all[idx] && z_sub_snapshot[idx].is_finite() {
                                let zb = region.z_printable[idx] - h_skin;
                                let zs = z_sub_snapshot[idx];
                                let z_sb = (zs + (zb - zs) / step_div).max(zb - rem_f * h_max);
                                z_sub_grid[idx] = z_sb;
                            }
                        }
                    }
                }
            }

            // Layer 1: Adaptive Conformal Bridge at `z_bridge(x, y) = z_printable(x, y) - h_skin`.
            // Use crest-aware uphill 3D serpentine ribbons (cross-hatched 90° from the top skin)
            // for smooth domes/waves/Aligned skins and shallow reliefs; keep topo contours for
            // deep multi-ridge Streamline/Contour reliefs (e.g. deep bark, woven scales) where
            // steep bidirectional ridges need constant-Z bridge support.
            max_layer_index += 1;
            let bridge_mask: Vec<bool> = (0..valid_mask.len())
                .map(|i| {
                    valid_mask[i]
                        && sdf_2d[i] >= boundary_off + fill_inset + 0.45 * w0
                        && (!z_sub_grid[i].is_finite()
                            || (region.z_printable[i] - h_skin) - z_sub_grid[i] >= 0.04)
                })
                .collect();
            let bridge_pgrid = if bridge_mask.iter().any(|&b| b) {
                pgrid.with_mask(&bridge_mask)
            } else {
                pgrid
            };
            let bridge_spacing = 0.98 * w0;
            let bridge_polylines: Vec<(Vec<[f64; 2]>, bool)> =
                if selected_pattern != ConformalPattern::Aligned && region.relief > 0.45 {
                    generate_topo_contours(
                        &bridge_pgrid,
                        bridge_spacing,
                        options.max_seg_len_mm,
                        h_skin,
                    )
                } else {
                    let bridge_angle = preferred_serpentine_angle(&bridge_pgrid) + 0.5 * PI;
                    generate_serpentine_ribbons(
                        &bridge_pgrid,
                        bridge_spacing,
                        Some(bridge_angle),
                        h_skin,
                    )
                    .into_iter()
                    .map(|r| (r, false))
                    .collect()
                };
            let z_sub_ref = &z_sub_grid;
            let bridge_z_fn = |x: f64, y: f64, z_top: f64| -> (f64, f64) {
                let zb = z_top - h_skin;
                let zs = sample_scalar_grid(&grid, z_sub_ref, x, y).unwrap_or(zb - h_skin);
                let cos_slope = sample_surface_and_grad(&grid, &region.z_printable, x, y)
                    .map_or(1.0, |(_, gx, gy)| 1.0 / (1.0 + gx * gx + gy * gy).sqrt());
                let lh = ((zb - zs) * cos_slope).clamp(h_min, h_max);
                (zb, lh)
            };

            let mut bridge_recipe = base_recipe.clone();
            bridge_recipe.flow_ratio = (base_recipe.flow_ratio * 0.98).clamp(0.5, 1.5);
            let mut bridge_added = 0usize;
            for (p_idx, ring) in &perim_rings {
                let role = if *p_idx == 0 {
                    Role::OuterWall
                } else {
                    Role::InnerWall
                };
                if let Some(ep) = build_conformal_polyline_continuous(
                    ring,
                    true,
                    None,
                    &grid,
                    &region.z_printable,
                    &bridge_z_fn,
                    &bridge_recipe,
                    &machine,
                    options,
                    role,
                    "conformal_perimeter",
                    max_layer_index,
                    bridge_perim_speed,
                    h_min,
                    h_max,
                ) {
                    report.conformal_perimeters_added += 1;
                    all_shell_cands.push(ep);
                    bridge_added += 1;
                }
            }
            for (poly, is_closed) in &bridge_polylines {
                if let Some(ep) = build_conformal_polyline_continuous(
                    poly,
                    *is_closed,
                    None,
                    &grid,
                    &region.z_printable,
                    &bridge_z_fn,
                    &bridge_recipe,
                    &machine,
                    options,
                    Role::Infill,
                    "conformal_bridge",
                    max_layer_index,
                    bridge_speed,
                    h_min,
                    h_max,
                ) {
                    all_shell_cands.push(ep);
                    bridge_added += 1;
                }
            }
            if bridge_added > 0 {
                region_morph_layers += 1;
            }
        }

        if r_idx == primary_idx {
            report.morph_layers = region_morph_layers;
        } else {
            report.morph_layers = report.morph_layers.max(region_morph_layers);
        }

        // Precompute top-skin interior fill geometry for the selected pattern.
        let top_serpentine_ribbons: Vec<Vec<[f64; 2]>> =
            if matches!(selected_pattern, ConformalPattern::Aligned | ConformalPattern::Auto) {
                generate_serpentine_ribbons(&pgrid, line_spacing, None, h_skin)
            } else {
                Vec::new()
            };
        let top_topo_contours: Vec<(Vec<[f64; 2]>, bool, Vec<f64>)> =
            if selected_pattern == ConformalPattern::Contour {
                generate_t_field_ribbons(&pgrid, w0, options.max_seg_len_mm, h_skin)
            } else {
                Vec::new()
            };
        let top_streamlines: Vec<(Vec<[f64; 2]>, Vec<f64>)> =
            if selected_pattern == ConformalPattern::Streamline {
                generate_uphill_streamlines(&pgrid, w0, options.max_seg_len_mm)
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

        // Layer 2: Final Conformal Top Skin at `z_printable(x, y)`.
        max_layer_index += 1;
        let z_sub_ref = &z_sub_grid;
        let top_z_fn = |x: f64, y: f64, z_top: f64| -> (f64, f64) {
            if has_bridge {
                (z_top, h_skin)
            } else {
                let zs = sample_scalar_grid(&grid, z_sub_ref, x, y).unwrap_or(z_top - h_skin);
                (z_top, (z_top - zs).clamp(h_min, h_max))
            }
        };
        let mut top_cands: Vec<ExtrudePath> = Vec::new();

        for (p_idx, ring) in &perim_rings {
            let role = if *p_idx == 0 {
                Role::OuterWall
            } else {
                Role::InnerWall
            };
            if let Some(ep) = build_conformal_polyline_continuous(
                ring,
                true,
                None,
                &grid,
                &region.z_printable,
                &top_z_fn,
                &base_recipe,
                &machine,
                options,
                role,
                "conformal_perimeter",
                max_layer_index,
                skin_speed,
                h_min,
                h_max,
            ) {
                report.conformal_perimeters_added += 1;
                top_cands.push(ep);
            }
        }

        // `Role::Optical` maps to `; FEATURE: Top surface` / `;TYPE:Top surface` in OrcaSlicer Preview
        // while preserving `is_visible_surface() == true` and `feature_id == "conformal_top_skin"`.
        match selected_pattern {
            ConformalPattern::Aligned | ConformalPattern::Auto => {
                for ribbon in &top_serpentine_ribbons {
                    if let Some(ep) = build_conformal_polyline_continuous(
                        ribbon,
                        false,
                        None,
                        &grid,
                        &region.z_printable,
                        &top_z_fn,
                        &base_recipe,
                        &machine,
                        options,
                        Role::Optical,
                        "conformal_top_skin",
                        max_layer_index,
                        skin_speed,
                        h_min,
                        h_max,
                    ) {
                        top_cands.push(ep);
                    }
                }
            }
            ConformalPattern::Contour => {
                for (poly, is_closed, widths) in &top_topo_contours {
                    if let Some(ep) = build_conformal_polyline_continuous(
                        poly,
                        *is_closed,
                        Some(widths.as_slice()),
                        &grid,
                        &region.z_printable,
                        &top_z_fn,
                        &base_recipe,
                        &machine,
                        options,
                        Role::Optical,
                        "conformal_top_skin",
                        max_layer_index,
                        skin_speed,
                        h_min,
                        h_max,
                    ) {
                        top_cands.push(ep);
                    }
                }
            }
            ConformalPattern::Streamline => {
                for (poly, widths) in &top_streamlines {
                    if let Some(ep) = build_conformal_polyline_continuous(
                        poly,
                        false,
                        Some(widths.as_slice()),
                        &grid,
                        &region.z_printable,
                        &top_z_fn,
                        &base_recipe,
                        &machine,
                        options,
                        Role::Optical,
                        "conformal_top_skin",
                        max_layer_index,
                        skin_speed,
                        h_min,
                        h_max,
                    ) {
                        top_cands.push(ep);
                    }
                }
            }
            ConformalPattern::Fermat => {
                for poly in &top_fermat_spirals {
                    if let Some(ep) = build_conformal_polyline_continuous(
                        poly,
                        false,
                        None,
                        &grid,
                        &region.z_printable,
                        &top_z_fn,
                        &base_recipe,
                        &machine,
                        options,
                        Role::Optical,
                        "conformal_top_skin",
                        max_layer_index,
                        skin_speed,
                        h_min,
                        h_max,
                    ) {
                        top_cands.push(ep);
                    }
                }
            }
        }

        // Compute maximum smoothed local surface slope (central difference over 2*step) to
        // decide whether bridge and top-skin can be scheduled sequentially (smooth domes/waves
        // where `bridge` at `z_top - h_skin` clears `top_skin`'s nozzle tip) or must be
        // scheduled together in one unified valley-to-peak pass (steep cliffs / deep bark).
        let mut max_local_slope = 0.0_f64;
        if grid.nx >= 3 && grid.ny >= 3 && grid.step > 0.0 {
            let two_step = 2.0 * grid.step;
            for iy in 1..(grid.ny - 1) {
                for ix in 1..(grid.nx - 1) {
                    let idx = iy * grid.nx + ix;
                    if !interior_mask[idx] || !region.z_printable[idx].is_finite() {
                        continue;
                    }
                    let gx = if interior_mask[idx - 1]
                        && interior_mask[idx + 1]
                        && region.z_printable[idx - 1].is_finite()
                        && region.z_printable[idx + 1].is_finite()
                    {
                        (region.z_printable[idx + 1] - region.z_printable[idx - 1]) / two_step
                    } else {
                        0.0
                    };
                    let gy = if interior_mask[idx - grid.nx]
                        && interior_mask[idx + grid.nx]
                        && region.z_printable[idx - grid.nx].is_finite()
                        && region.z_printable[idx + grid.nx].is_finite()
                    {
                        (region.z_printable[idx + grid.nx] - region.z_printable[idx - grid.nx])
                            / two_step
                    } else {
                        0.0
                    };
                    max_local_slope = max_local_slope.max(gx.hypot(gy));
                }
            }
        }
        // Safe sequential threshold: within physical tip+bead reach (`tip_radius + 0.35 mm`),
        // `bridge` at `z_top - h_skin` stays below `top_skin`'s tip clearance ceiling.
        let phys_tip_r = machine.printhead.tip_radius.max(d * 1.1) + 0.35;
        let safe_seq_slope = ((1.5 * h_skin - 0.02) / phys_tip_r).max(0.0);
        let schedule_sequentially =
            selected_pattern == ConformalPattern::Aligned && max_local_slope <= safe_seq_slope;

        if schedule_sequentially {
            if !all_shell_cands.is_empty() {
                let scheduled_bridge = schedule_conformal_layer(
                    all_shell_cands,
                    &mut dep_grid,
                    &grid,
                    &region.z_printable,
                    fill_inset,
                    tip_r_eff,
                    &machine,
                    w0,
                    h_min,
                    h_max,
                    default_lh,
                    min_v,
                    &kept_interleave_zs,
                );
                let added_bridge = splice_ordered_paths(
                    &mut retained,
                    scheduled_bridge,
                    max_layer_index,
                    &mut min_conformal_ins_idx,
                );
                report.conformal_paths_added += added_bridge;
            }
            let scheduled_top = schedule_conformal_layer(
                top_cands,
                &mut dep_grid,
                &grid,
                &region.z_printable,
                fill_inset,
                tip_r_eff,
                &machine,
                w0,
                h_min,
                h_max,
                default_lh,
                min_v,
                &kept_interleave_zs,
            );
            let added_top = splice_ordered_paths(
                &mut retained,
                scheduled_top,
                max_layer_index,
                &mut min_conformal_ins_idx,
            );
            report.conformal_paths_added += added_top;
        } else {
            all_shell_cands.extend(top_cands);
            let scheduled_shell = schedule_conformal_layer(
                all_shell_cands,
                &mut dep_grid,
                &grid,
                &region.z_printable,
                fill_inset,
                tip_r_eff,
                &machine,
                w0,
                h_min,
                h_max,
                default_lh,
                min_v,
                &kept_interleave_zs,
            );
            let added_shell = splice_ordered_paths(
                &mut retained,
                scheduled_shell,
                max_layer_index,
                &mut min_conformal_ins_idx,
            );
            report.conformal_paths_added += added_shell;
        }

        program.nodes = retained;
    }

    Ok(report)
}
