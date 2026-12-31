"""Verge — Programmable & hybrid 3D printing toolpaths and physical verifier.

Dead-simple, zero-ceremony Python API backed by the native Rust ``verge`` engine.
Works with plain Python lists/tuples or NumPy arrays without requiring NumPy.
"""

from __future__ import annotations

import copy
import json
import math
import zipfile
from dataclasses import dataclass, replace as _dc_replace
from pathlib import Path as _FsPath
from typing import Any, Callable, Iterable, Sequence

from . import _native

__version__: str = _native.version() if hasattr(_native, "version") else "0.0.0"

__all__ = [
    "__version__",
    "Machine",
    "Recipe",
    "Contract",
    "Path",
    "Region",
    "Pause",
    "ToolChange",
    "Macro",
    "KeepOut",
    "StressField",
    "TargetGeometry",
    "Program",
    "Compiled",
    "Report",
    "StepResult",
    "Env",
    "check_gcode",
]

# ---------------------------------------------------------------------------
# Internal conversion helpers (NumPy-friendly without importing NumPy)
# ---------------------------------------------------------------------------

_MATERIALS: dict[str, dict[str, Any]] = {
    "pla": {
        "name": "PLA",
        "t_glass_c": 60.0,
        "t_slump_c": 165.0,
        "tau_cool_s": 12.0,
        "t_ambient_c": 40.0,
        "default_nozzle_temp_c": 215.0,
        "default_bed_temp_c": 60.0,
        "max_fan_speed_pct": 100.0,
        "layer0_fan_speed_pct": 0.0,
    },
    "petg": {
        "name": "PETG",
        "t_glass_c": 80.0,
        "t_slump_c": 185.0,
        "tau_cool_s": 14.0,
        "t_ambient_c": 45.0,
        "default_nozzle_temp_c": 245.0,
        "default_bed_temp_c": 80.0,
        "max_fan_speed_pct": 50.0,
        "layer0_fan_speed_pct": 0.0,
    },
    "abs": {
        "name": "ABS",
        "t_glass_c": 105.0,
        "t_slump_c": 200.0,
        "tau_cool_s": 18.0,
        "t_ambient_c": 60.0,
        "default_nozzle_temp_c": 260.0,
        "default_bed_temp_c": 105.0,
        "max_fan_speed_pct": 30.0,
        "layer0_fan_speed_pct": 0.0,
    },
    "tpu": {
        "name": "TPU",
        "t_glass_c": 45.0,
        "t_slump_c": 155.0,
        "tau_cool_s": 13.0,
        "t_ambient_c": 38.0,
        "default_nozzle_temp_c": 225.0,
        "default_bed_temp_c": 50.0,
        "max_fan_speed_pct": 80.0,
        "layer0_fan_speed_pct": 0.0,
    },
}

_MATERIAL_RECIPE_DEFAULTS: dict[str, dict[str, float]] = {
    "pla": {"nozzle_temp": 215.0, "bed_temp": 60.0, "fan_speed": 100.0},
    "petg": {"nozzle_temp": 245.0, "bed_temp": 80.0, "fan_speed": 50.0},
    "abs": {"nozzle_temp": 260.0, "bed_temp": 105.0, "fan_speed": 30.0},
    "tpu": {"nozzle_temp": 225.0, "bed_temp": 50.0, "fan_speed": 80.0},
}

_CONTRACT_ALIASES: dict[str, Any] = {
    "airtight": "Airtight",
    "Airtight": "Airtight",
    "conductive_trace": "ConductiveTrace",
    "ConductiveTrace": "ConductiveTrace",
    "stress_aligned": "StressAligned",
    "StressAligned": "StressAligned",
    "interlocking_interface": "InterlockingInterface",
    "InterlockingInterface": "InterlockingInterface",
    "intentional_under_extrusion": {"IntentionalUnderExtrusion": {"min_flow_ratio": 0.3}},
}

_DEFAULT_ENV_WEIGHTS: dict[str, float] = {
    "safety": 0.22,
    "printability": 0.20,
    "travel_efficiency": 0.12,
    "stringing": 0.10,
    "thermal": 0.10,
    "stress_alignment": 0.08,
    "geometry_fidelity": 0.10,
    "process_compliance": 0.08,
}

_DEFAULT_COMPILE_OPTIONS: dict[str, Any] = {
    "enable_island_ordering": True,
    "enable_cooling_pass": True,
    "enable_fan_lookahead": True,
    "enable_parametric_fan": False,
    "enable_combing": True,
    "enable_wipe": True,
    "enable_scarf_seam": True,
    "enable_safc": True,
    "enable_bricklayers": False,
    "bricklayers_flow_boost": 1.05,
    "enable_reverse_overhangs": False,
    "spiral_z_hop": False,
}

_COMPILE_OPTION_ALIASES: dict[str, str] = {
    "bricklayers": "enable_bricklayers",
    "reverse_overhangs": "enable_reverse_overhangs",
    "auto_fan": "enable_parametric_fan",
}


def _deep_merge_dicts(base: dict[str, Any], overrides: dict[str, Any]) -> dict[str, Any]:
    """Recursively merge ``overrides`` into a deep copy of ``base``."""
    out = copy.deepcopy(base)
    for k, v in overrides.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _deep_merge_dicts(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def _to_float_list(seq: Any) -> list[float]:
    if hasattr(seq, "tolist"):
        seq = seq.tolist()
    return [float(x) for x in seq]


def _to_vec2(pt: Any) -> list[float]:
    if hasattr(pt, "tolist"):
        pt = pt.tolist()
    return [float(pt[0]), float(pt[1])]


def _to_vec3(pt: Any, default_z: float | None = None) -> list[float]:
    if hasattr(pt, "tolist"):
        pt = pt.tolist()
    if len(pt) == 2 and default_z is not None:
        return [float(pt[0]), float(pt[1]), float(default_z)]
    return [float(pt[0]), float(pt[1]), float(pt[2])]


def _to_points2(pts: Any) -> list[list[float]]:
    if isinstance(pts, Region):
        return [list(p) for p in pts.points]
    if hasattr(pts, "tolist"):
        pts = pts.tolist()
    return [[float(p[0]), float(p[1])] for p in pts]


def _to_points3(pts: Any, default_z: float | None = None) -> list[list[float]]:
    if isinstance(pts, Region):
        if default_z is None:
            raise ValueError("Passing a 2D Region to Path requires z=<float>")
        return [[float(p[0]), float(p[1]), float(default_z)] for p in pts.points]
    if hasattr(pts, "tolist"):
        pts = pts.tolist()
    return [_to_vec3(p, default_z=default_z) for p in pts]


def _dist3(a: Sequence[float], b: Sequence[float]) -> float:
    return math.sqrt(
        (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2
    )


def _segment_value_to_json(val: Any) -> dict[str, Any]:
    if isinstance(val, dict) and ("Scalar" in val or "PerSegment" in val):
        return val
    if isinstance(val, (int, float)):
        return {"Scalar": float(val)}
    if hasattr(val, "tolist"):
        val = val.tolist()
    if isinstance(val, (list, tuple)):
        return {"PerSegment": [float(x) for x in val]}
    return {"Scalar": float(val)}


def _segment_value_at(val: Any, seg_idx: int) -> float:
    if isinstance(val, dict):
        if "Scalar" in val:
            return float(val["Scalar"])
        arr = val.get("PerSegment", [])
        if not arr:
            return 0.0
        return float(arr[min(seg_idx, len(arr) - 1)])
    if isinstance(val, (int, float)):
        return float(val)
    if hasattr(val, "tolist"):
        val = val.tolist()
    if not val:
        return 0.0
    return float(val[min(seg_idx, len(val) - 1)])


def _normalize_contract(c: Any) -> Any:
    if isinstance(c, dict):
        return c
    if isinstance(c, str):
        if c in _CONTRACT_ALIASES:
            return copy.deepcopy(_CONTRACT_ALIASES[c])
        key = c.strip().lower()
        if key in _CONTRACT_ALIASES:
            return copy.deepcopy(_CONTRACT_ALIASES[key])
        return c
    raise TypeError(f"Unsupported FunctionalContract value: {c!r}")


_DEFECT_ALIASES: dict[str, str] = {
    "overhang": "overhang",
    "overhang_curl": "overhang",
    "curling": "overhang",
    "stringing": "stringing",
    "oozing": "stringing",
    "ooze": "stringing",
    "wisps": "stringing",
    "seam": "seam",
    "z_seam": "seam",
    "zseam": "seam",
    "scarf": "seam",
    "bridge": "bridge",
    "bridge_sag": "bridge",
    "bridging": "bridge",
    "ringing": "ringing",
    "ghosting": "ringing",
    "echo": "ringing",
    "vfa": "ringing",
    "weak_layer": "weak_layer",
    "delamination": "weak_layer",
    "layer_adhesion": "weak_layer",
    "weak": "weak_layer",
    "under_extrusion": "under_extrusion",
    "underextrusion": "under_extrusion",
    "gaps": "under_extrusion",
    "over_extrusion": "over_extrusion",
    "overextrusion": "over_extrusion",
    "blobs": "over_extrusion",
    "bulging": "over_extrusion",
}


def _build_patch_spec_dict(
    fix: str | None = None,
    *,
    speed_scale: float | None = None,
    fan_speed: float | None = None,
    fan_lead_time: float | None = None,
    flow_scale: float | None = None,
    wipe_distance: float | None = None,
    scarf_seam_length: float | None = None,
    z_hop: float | None = None,
    accel: float | None = None,
    nozzle_temp_delta: float | None = None,
) -> dict[str, Any]:
    spec: dict[str, Any] = {}
    if fix is not None:
        key = str(fix).strip().lower().replace("-", "_")
        if key not in _DEFECT_ALIASES:
            raise ValueError(
                f"Unknown defect kind {fix!r}. Expected one of: overhang, stringing, seam, "
                "bridge, ringing, weak-layer, under-extrusion, over-extrusion"
            )
        spec["fix"] = _DEFECT_ALIASES[key]
    if speed_scale is not None:
        spec["speed_scale"] = float(speed_scale)
    if fan_speed is not None:
        spec["fan_speed"] = float(fan_speed)
    if fan_lead_time is not None:
        spec["fan_lead_time"] = float(fan_lead_time)
    if flow_scale is not None:
        spec["flow_scale"] = float(flow_scale)
    if wipe_distance is not None:
        spec["wipe_distance"] = float(wipe_distance)
    if scarf_seam_length is not None:
        spec["scarf_seam_length"] = float(scarf_seam_length)
    if z_hop is not None:
        spec["z_hop"] = float(z_hop)
    if accel is not None:
        spec["accel"] = float(accel)
    if nozzle_temp_delta is not None:
        spec["nozzle_temp_delta"] = float(nozzle_temp_delta)
    return spec


def _build_compile_options_json(options: dict[str, Any]) -> str | None:
    if not options:
        return None
    opts = dict(_DEFAULT_COMPILE_OPTIONS)
    for k, v in options.items():
        key = _COMPILE_OPTION_ALIASES.get(k, k)
        if key not in opts:
            valid = sorted(set(opts) | set(_COMPILE_OPTION_ALIASES))
            raise TypeError(
                f"Unknown compile option {k!r}. Valid options: {valid}"
            )
        if key == "bricklayers_flow_boost":
            opts[key] = float(v)
        else:
            opts[key] = bool(v)
    return json.dumps(opts)


# ---------------------------------------------------------------------------
# Machine
# ---------------------------------------------------------------------------


class Machine:
    """3D printer kinematic, thermal, and printhead-clearance profile."""

    _OVERLAY_META_KEYS = frozenset(
        {"recipe_defaults", "preamble", "epilogue", "preamble_raw", "epilogue_raw"}
    )

    def __init__(
        self,
        data: dict[str, Any],
        *,
        _overlay_recipe_defaults: dict[str, Any] | None = None,
        _overlay_preamble: str | None = None,
        _overlay_epilogue: str | None = None,
    ) -> None:
        self._data: dict[str, Any] = copy.deepcopy(data)
        self._overlay_recipe_defaults: dict[str, Any] = (
            copy.deepcopy(_overlay_recipe_defaults) if _overlay_recipe_defaults else {}
        )
        self._overlay_preamble: str | None = _overlay_preamble
        self._overlay_epilogue: str | None = _overlay_epilogue

    def _clone(self, data: dict[str, Any] | None = None) -> Machine:
        return Machine(
            self._data if data is None else data,
            _overlay_recipe_defaults=self._overlay_recipe_defaults,
            _overlay_preamble=self._overlay_preamble,
            _overlay_epilogue=self._overlay_epilogue,
        )

    @classmethod
    def preset(cls, name: str) -> Machine:
        return cls(json.loads(_native.machine_preset_json(name)))

    @classmethod
    def a1_mini(cls) -> Machine:
        return cls.preset("a1-mini")

    @classmethod
    def p1s(cls) -> Machine:
        return cls.preset("p1s")

    @classmethod
    def voron(cls) -> Machine:
        return cls.preset("voron")

    @classmethod
    def prusa_mk4(cls) -> Machine:
        return cls.preset("prusa-mk4")

    @classmethod
    def cc2_cosmos(cls) -> Machine:
        return cls.preset("cc2-cosmos")

    def with_overrides(self, overrides: dict[str, Any]) -> Machine:
        """Return a new ``Machine`` with ``overrides`` deep-merged into its profile."""
        merged = _deep_merge_dicts(self._data, overrides)
        return self._clone(merged)

    def with_overlay(self, path: str | _FsPath) -> Machine:
        """Layer a JSON calibration/filament overlay file on top of this ``Machine``.

        Supports either ``{"machine": {...}, "recipe_defaults": {...}, "preamble": ..., "epilogue": ...}``
        or top-level machine override keys alongside optional overlay metadata.
        """
        raw = json.loads(_FsPath(path).read_text(encoding="utf-8"))
        if not isinstance(raw, dict):
            raise ValueError(f"Overlay JSON must be an object: {path}")

        if isinstance(raw.get("machine"), dict):
            machine_overrides = raw["machine"]
        else:
            machine_overrides = {
                k: v for k, v in raw.items() if k not in self._OVERLAY_META_KEYS
            }

        merged_data = _deep_merge_dicts(self._data, machine_overrides)

        recipe_defaults = copy.deepcopy(self._overlay_recipe_defaults)
        if isinstance(raw.get("recipe_defaults"), dict):
            recipe_defaults.update(copy.deepcopy(raw["recipe_defaults"]))

        def _extract_gcode(val: Any) -> str | None:
            if val is None:
                return None
            if isinstance(val, list):
                return "\n".join(str(line) for line in val)
            return str(val)

        preamble = self._overlay_preamble
        if "preamble" in raw or "preamble_raw" in raw:
            preamble = _extract_gcode(
                raw["preamble"] if "preamble" in raw else raw["preamble_raw"]
            )

        epilogue = self._overlay_epilogue
        if "epilogue" in raw or "epilogue_raw" in raw:
            epilogue = _extract_gcode(
                raw["epilogue"] if "epilogue" in raw else raw["epilogue_raw"]
            )

        return Machine(
            merged_data,
            _overlay_recipe_defaults=recipe_defaults,
            _overlay_preamble=preamble,
            _overlay_epilogue=epilogue,
        )

    def default_recipe(self, **overrides: Any) -> Recipe:
        """Return a ``Recipe`` populated with this machine material's real temps, fan speed, and any overlay defaults."""
        mat = self._data.get("material", {})
        mat_key = str(mat.get("name", "pla")).strip().lower()
        base = _MATERIAL_RECIPE_DEFAULTS.get(mat_key, _MATERIAL_RECIPE_DEFAULTS["pla"])
        kwargs: dict[str, Any] = {
            "nozzle_temp": float(mat.get("default_nozzle_temp_c", base["nozzle_temp"])),
            "bed_temp": float(mat.get("default_bed_temp_c", base["bed_temp"])),
            "fan_speed": float(mat.get("max_fan_speed_pct", base["fan_speed"])),
        }
        if self._overlay_recipe_defaults:
            kwargs.update(copy.deepcopy(self._overlay_recipe_defaults))
        kwargs.update(overrides)
        return Recipe(**kwargs)

    @classmethod
    def from_json(cls, path: str | _FsPath) -> Machine:
        text = _FsPath(path).read_text(encoding="utf-8")
        return cls(json.loads(text))

    def with_material(self, name: str) -> Machine:
        key = name.strip().lower()
        if key not in _MATERIALS:
            raise ValueError(
                f"Unknown material {name!r}; expected one of {sorted(_MATERIALS)}"
            )
        out = copy.deepcopy(self._data)
        out["material"] = copy.deepcopy(_MATERIALS[key])
        return self._clone(out)

    def with_5axis(self, max_tilt_deg: float) -> Machine:
        out = copy.deepcopy(self._data)
        out["max_tilt_deg"] = max(0.0, float(max_tilt_deg))
        return self._clone(out)

    @property
    def name(self) -> str:
        return str(self._data.get("name", ""))

    @property
    def nozzle_diameter(self) -> float:
        return float(self._data.get("nozzle_diameter", 0.4))

    @property
    def bed_size(self) -> tuple[float, float]:
        b = self._data["bed_size"]
        return (float(b[0]), float(b[1]))

    @property
    def printable_height(self) -> float:
        return float(self._data.get("printable_height", 180.0))

    @property
    def max_tilt_deg(self) -> float:
        return float(self._data.get("max_tilt_deg", 0.0))

    @property
    def max_volumetric_flow(self) -> float:
        return float(self._data.get("max_volumetric_flow", 21.0))

    @property
    def extruder(self) -> dict[str, Any]:
        return copy.deepcopy(self._data.get("extruder", {}))

    @property
    def material(self) -> dict[str, Any]:
        return copy.deepcopy(self._data.get("material", _MATERIALS["pla"]))

    @property
    def fans(self) -> dict[str, Any]:
        return copy.deepcopy(self._data.get("fans", {}))

    def to_dict(self) -> dict[str, Any]:
        return copy.deepcopy(self._data)

    def to_json(self, indent: int | None = None) -> str:
        return json.dumps(self._data, indent=indent)

    def __repr__(self) -> str:
        mat = self._data.get("material", {}).get("name", "PLA")
        return f"Machine({self.name!r}, material={mat!r}, max_tilt_deg={self.max_tilt_deg})"


# ---------------------------------------------------------------------------
# Recipe & Functional Contracts
# ---------------------------------------------------------------------------


class Contract:
    """Factory helpers for Rust ``FunctionalContract`` enum values."""

    @staticmethod
    def airtight() -> str:
        return "Airtight"

    @staticmethod
    def conductive_trace() -> str:
        return "ConductiveTrace"

    @staticmethod
    def intentional_under_extrusion(min_flow_ratio: float = 0.3) -> dict[str, Any]:
        return {"IntentionalUnderExtrusion": {"min_flow_ratio": float(min_flow_ratio)}}

    @staticmethod
    def stress_aligned() -> str:
        return "StressAligned"

    @staticmethod
    def interlocking_interface() -> str:
        return "InterlockingInterface"


@dataclass
class Recipe:
    """Per-path or per-segment physical process parameters (maps 1:1 to Rust ``ProcessRecipe``)."""

    line_width: float | Sequence[float] = 0.42
    layer_height: float | Sequence[float] = 0.20
    print_speed: float | Sequence[float] = 60.0
    travel_speed: float = 180.0
    retract_distance: float = 0.8
    retract_speed: float = 35.0
    unretract_speed: float = 30.0
    unretract_extra: float = 0.0
    min_travel_for_retract: float = 1.5
    wipe_distance: float = 0.0
    wipe_while_retracting: bool = True
    z_hop: float = 0.0
    fan_speed: float = 100.0
    aux_fan_speed: float | None = None
    chamber_fan_speed: float | None = None
    fan_lead_time: float = 0.0
    nozzle_temp: float = 215.0
    bed_temp: float = 60.0
    flow_ratio: float = 1.0
    accel: float | None = None
    pressure_advance: float | None = None
    scarf_seam_length: float = 0.0

    @classmethod
    def for_material(cls, material: str, **overrides: Any) -> Recipe:
        """Return a ``Recipe`` with realistic defaults for ``material`` (pla, petg, abs, tpu)."""
        key = material.strip().lower()
        if key not in _MATERIAL_RECIPE_DEFAULTS:
            raise ValueError(
                f"Unknown material {material!r}; expected one of {sorted(_MATERIAL_RECIPE_DEFAULTS)}"
            )
        kwargs: dict[str, Any] = dict(_MATERIAL_RECIPE_DEFAULTS[key])
        kwargs.update(overrides)
        return cls(**kwargs)

    @classmethod
    def _from_dict(cls, data: dict[str, Any]) -> Recipe:
        def _unpack_seg(val: Any, default: float) -> float | list[float]:
            if isinstance(val, dict):
                if "Scalar" in val:
                    return float(val["Scalar"])
                if "PerSegment" in val:
                    return [float(x) for x in val["PerSegment"]]
            if isinstance(val, (int, float)):
                return float(val)
            if isinstance(val, (list, tuple)):
                return [float(x) for x in val]
            return default

        return cls(
            line_width=_unpack_seg(data.get("line_width"), 0.42),
            layer_height=_unpack_seg(data.get("layer_height"), 0.20),
            print_speed=_unpack_seg(data.get("print_speed"), 60.0),
            travel_speed=float(data.get("travel_speed", 180.0)),
            retract_distance=float(data.get("retract_distance", 0.8)),
            retract_speed=float(data.get("retract_speed", 35.0)),
            unretract_speed=float(data.get("unretract_speed", 30.0)),
            unretract_extra=float(data.get("unretract_extra", 0.0)),
            min_travel_for_retract=float(data.get("min_travel_for_retract", 1.5)),
            wipe_distance=float(data.get("wipe_distance", 0.0)),
            wipe_while_retracting=bool(data.get("wipe_while_retracting", True)),
            z_hop=float(data.get("z_hop", 0.0)),
            fan_speed=float(data.get("fan_speed", 100.0)),
            aux_fan_speed=(
                None
                if data.get("aux_fan_speed") is None
                else float(data["aux_fan_speed"])
            ),
            chamber_fan_speed=(
                None
                if data.get("chamber_fan_speed") is None
                else float(data["chamber_fan_speed"])
            ),
            fan_lead_time=float(data.get("fan_lead_time", 0.0)),
            nozzle_temp=float(data.get("nozzle_temp", 215.0)),
            bed_temp=float(data.get("bed_temp", 60.0)),
            flow_ratio=float(data.get("flow_ratio", 1.0)),
            accel=None if data.get("accel") is None else float(data["accel"]),
            pressure_advance=(
                None
                if data.get("pressure_advance") is None
                else float(data["pressure_advance"])
            ),
            scarf_seam_length=float(data.get("scarf_seam_length", 0.0)),
        )

    def replace(self, **kwargs: Any) -> Recipe:
        return _dc_replace(self, **kwargs)

    def to_dict(self) -> dict[str, Any]:
        out: dict[str, Any] = {
            "line_width": _segment_value_to_json(self.line_width),
            "layer_height": _segment_value_to_json(self.layer_height),
            "print_speed": _segment_value_to_json(self.print_speed),
            "travel_speed": float(self.travel_speed),
            "retract_distance": float(self.retract_distance),
            "retract_speed": float(self.retract_speed),
            "unretract_speed": float(self.unretract_speed),
            "unretract_extra": float(self.unretract_extra),
            "min_travel_for_retract": float(self.min_travel_for_retract),
            "wipe_distance": float(self.wipe_distance),
            "wipe_while_retracting": bool(self.wipe_while_retracting),
            "z_hop": float(self.z_hop),
            "fan_speed": float(self.fan_speed),
            "fan_lead_time": float(self.fan_lead_time),
            "nozzle_temp": float(self.nozzle_temp),
            "bed_temp": float(self.bed_temp),
            "flow_ratio": float(self.flow_ratio),
            "accel": None if self.accel is None else float(self.accel),
            "scarf_seam_length": float(self.scarf_seam_length),
        }
        if self.aux_fan_speed is not None:
            out["aux_fan_speed"] = float(self.aux_fan_speed)
        if self.chamber_fan_speed is not None:
            out["chamber_fan_speed"] = float(self.chamber_fan_speed)
        if self.pressure_advance is not None:
            out["pressure_advance"] = float(self.pressure_advance)
        return out


# ---------------------------------------------------------------------------
# IR Nodes: Path, Pause, ToolChange, Macro, KeepOut
# ---------------------------------------------------------------------------


class Path:
    """A 3D extruded polyline with semantic role, process recipe, contracts, and combinators."""

    def __init__(
        self,
        points: Any,
        role: str = "outer_wall",
        recipe: Recipe | None = None,
        feature_id: str = "default",
        layer: int | None = None,
        closed: bool = False,
        contracts: Iterable[Any] | None = None,
        normals: Any | None = None,
        *,
        z: float | None = None,
        stress_direction: Any | None = None,
        segment_flow_scale: Any | None = None,
        source_tag: str = "",
        notes: str = "",
    ) -> None:
        pts = _to_points3(points, default_z=z)
        appended_close = False
        if closed and len(pts) >= 2 and _dist3(pts[0], pts[-1]) > 0.05:
            pts.append(list(pts[0]))
            appended_close = True
        self.points: list[list[float]] = pts
        self.role: str = str(role)
        self.recipe: Recipe = copy.deepcopy(recipe) if recipe is not None else Recipe()
        if appended_close:
            n_segs = len(self.points) - 1
            for attr in ("line_width", "layer_height", "print_speed"):
                val = getattr(self.recipe, attr, None)
                if isinstance(val, list) and len(val) == n_segs - 1 and val:
                    val.append(val[-1])
        self.feature_id: str = str(feature_id)
        self.layer: int | None = None if layer is None else int(layer)
        self.closed: bool = bool(closed)
        self.contracts: list[Any] = (
            [_normalize_contract(c) for c in contracts] if contracts is not None else []
        )
        self.normals: list[list[float]] | None = (
            None if normals is None else _to_points3(normals)
        )
        self.stress_direction: list[list[float]] | None = (
            None if stress_direction is None else _to_points3(stress_direction)
        )
        self.segment_flow_scale: list[float] | None = (
            None if segment_flow_scale is None else _to_float_list(segment_flow_scale)
        )
        self.source_tag: str = str(source_tag)
        self.notes: str = str(notes)

    def _clone(self, **overrides: Any) -> Path:
        kwargs: dict[str, Any] = {
            "points": [list(p) for p in self.points],
            "role": self.role,
            "recipe": copy.deepcopy(self.recipe),
            "feature_id": self.feature_id,
            "layer": self.layer,
            "closed": self.closed,
            "contracts": copy.deepcopy(self.contracts),
            "normals": None if self.normals is None else [list(n) for n in self.normals],
            "stress_direction": (
                None
                if self.stress_direction is None
                else [list(s) for s in self.stress_direction]
            ),
            "segment_flow_scale": (
                None
                if self.segment_flow_scale is None
                else list(self.segment_flow_scale)
            ),
            "source_tag": self.source_tag,
            "notes": self.notes,
        }
        kwargs.update(overrides)
        return Path(**kwargs)

    def _segment_midpoints(self) -> list[tuple[float, float, float]]:
        return [
            (
                0.5 * (self.points[i][0] + self.points[i + 1][0]),
                0.5 * (self.points[i][1] + self.points[i + 1][1]),
                0.5 * (self.points[i][2] + self.points[i + 1][2]),
            )
            for i in range(max(0, len(self.points) - 1))
        ]

    def subdivide(self, max_seg_len: float) -> Path:
        """Return a new ``Path`` with any segment longer than ``max_seg_len`` mm subdivided."""
        if max_seg_len <= 0.0 or len(self.points) < 2:
            return self._clone()

        n_segs = len(self.points) - 1
        counts: list[int] = []
        needs_split = False
        for i in range(n_segs):
            d = _dist3(self.points[i], self.points[i + 1])
            if d > max_seg_len + 1e-9:
                k = max(2, math.ceil(d / max_seg_len))
                counts.append(k)
                needs_split = True
            else:
                counts.append(1)

        if not needs_split:
            return self._clone()

        new_pts: list[list[float]] = [list(self.points[0])]
        new_normals: list[list[float]] | None = (
            [list(self.normals[0])] if (self.normals is not None and len(self.normals) == len(self.points)) else None
        )
        new_stress: list[list[float]] | None = None
        if self.stress_direction is not None:
            if len(self.stress_direction) == len(self.points):
                new_stress = [list(self.stress_direction[0])]
            elif len(self.stress_direction) == n_segs:
                new_stress = []

        for i, k in enumerate(counts):
            p0 = self.points[i]
            p1 = self.points[i + 1]
            for j in range(1, k + 1):
                t = j / k
                new_pts.append(
                    [
                        p0[0] + t * (p1[0] - p0[0]),
                        p0[1] + t * (p1[1] - p0[1]),
                        p0[2] + t * (p1[2] - p0[2]),
                    ]
                )
                if new_normals is not None and self.normals is not None:
                    n0 = self.normals[i]
                    n1 = self.normals[i + 1]
                    nx = n0[0] + t * (n1[0] - n0[0])
                    ny = n0[1] + t * (n1[1] - n0[1])
                    nz = n0[2] + t * (n1[2] - n0[2])
                    nl = math.sqrt(nx * nx + ny * ny + nz * nz)
                    if nl > 1e-12:
                        new_normals.append([nx / nl, ny / nl, nz / nl])
                    else:
                        new_normals.append(list(n0))
                if new_stress is not None and self.stress_direction is not None:
                    if len(self.stress_direction) == len(self.points):
                        s0 = self.stress_direction[i]
                        s1 = self.stress_direction[i + 1]
                        new_stress.append(
                            [
                                s0[0] + t * (s1[0] - s0[0]),
                                s0[1] + t * (s1[1] - s0[1]),
                                s0[2] + t * (s1[2] - s0[2]),
                            ]
                        )
                    else:
                        new_stress.append(list(self.stress_direction[i]))

        def _expand_per_seg(val: Any) -> Any:
            if isinstance(val, (int, float)):
                return val
            if isinstance(val, dict):
                if "Scalar" in val:
                    return val
                if "PerSegment" in val:
                    return {"PerSegment": _expand_per_seg(val["PerSegment"])}
                return val
            if hasattr(val, "tolist"):
                val = val.tolist()
            if isinstance(val, (list, tuple)):
                if not val:
                    return []
                vals = [_segment_value_at(val, i) for i in range(n_segs)]
                out: list[float] = []
                for i, k in enumerate(counts):
                    v_i = vals[i]
                    if k <= 1:
                        out.append(v_i)
                        continue
                    v_prev = vals[i - 1] if i > 0 else v_i
                    v_next = vals[i + 1] if i + 1 < n_segs else v_i
                    for j in range(k):
                        u = (j + 0.5) / k
                        if u < 0.5:
                            out.append(v_i + (0.5 - u) * (v_prev - v_i))
                        elif u > 0.5:
                            out.append(v_i + (u - 0.5) * (v_next - v_i))
                        else:
                            out.append(v_i)
                return out
            return val

        new_recipe = self.recipe.replace(
            line_width=_expand_per_seg(self.recipe.line_width),
            layer_height=_expand_per_seg(self.recipe.layer_height),
            print_speed=_expand_per_seg(self.recipe.print_speed),
        )
        new_flow_scale = (
            _expand_per_seg(self.segment_flow_scale)
            if self.segment_flow_scale is not None
            else None
        )
        return self._clone(
            points=new_pts,
            recipe=new_recipe,
            normals=new_normals if new_normals is not None else self.normals,
            stress_direction=new_stress if new_stress is not None else self.stress_direction,
            segment_flow_scale=new_flow_scale,
        )

    def deform_z(self, fn: Callable[[float, float, float], float]) -> Path:
        """Return a new ``Path`` with each vertex Z replaced by ``fn(x, y, z)``."""
        new_pts = [[p[0], p[1], float(fn(p[0], p[1], p[2]))] for p in self.points]
        return self._clone(points=new_pts)

    def modulate_width(self, fn: Callable[[float, float, float], float]) -> Path:
        """Return a new ``Path`` with per-segment ``line_width`` set via ``fn(x, y, z)``."""
        widths = [float(fn(x, y, z)) for (x, y, z) in self._segment_midpoints()]
        return self._clone(recipe=self.recipe.replace(line_width=widths))

    def modulate_flow(self, fn: Callable[[float, float, float], float]) -> Path:
        """Return a new ``Path`` with per-segment ``segment_flow_scale`` set via ``fn(x, y, z)``."""
        scales = [float(fn(x, y, z)) for (x, y, z) in self._segment_midpoints()]
        return self._clone(segment_flow_scale=scales)

    def modulate_speed(self, fn: Callable[[float, float, float], float]) -> Path:
        """Return a new ``Path`` with per-segment ``print_speed`` set via ``fn(x, y, z)``."""
        speeds = [float(fn(x, y, z)) for (x, y, z) in self._segment_midpoints()]
        return self._clone(recipe=self.recipe.replace(print_speed=speeds))

    @classmethod
    def _from_ir_dict(cls, data: dict[str, Any]) -> Path:
        prov = data.get("provenance") or {}
        return cls(
            points=data.get("points", []),
            role=str(data.get("role", "outer_wall")),
            recipe=Recipe._from_dict(data.get("recipe") or {}),
            feature_id=str(prov.get("feature_id", "default")),
            layer=prov.get("layer_index"),
            closed=bool(data.get("closed", False)),
            contracts=data.get("contracts") or [],
            normals=data.get("tool_normals"),
            stress_direction=data.get("stress_direction"),
            segment_flow_scale=data.get("segment_flow_scale"),
            source_tag=str(prov.get("source_tag", "")),
            notes=str(prov.get("notes", "")),
        )

    def to_ir_node(self) -> dict[str, Any]:
        return {
            "Extrude": {
                "points": [list(p) for p in self.points],
                "role": self.role,
                "recipe": self.recipe.to_dict(),
                "provenance": {
                    "feature_id": self.feature_id,
                    "layer_index": self.layer,
                    "source_tag": self.source_tag,
                    "notes": self.notes,
                },
                "closed": self.closed,
                "stress_direction": self.stress_direction,
                "contracts": copy.deepcopy(self.contracts),
                "tool_normals": self.normals,
                "segment_flow_scale": self.segment_flow_scale,
            }
        }

    def __len__(self) -> int:
        return len(self.points)

    def __repr__(self) -> str:
        return (
            f"Path(n={len(self.points)}, role={self.role!r}, "
            f"feature_id={self.feature_id!r}, layer={self.layer}, closed={self.closed})"
        )


@dataclass
class Pause:
    """Mid-print pause event (e.g., insert captive nuts, magnets, or electronics)."""

    reason: str
    park_xy: tuple[float, float] = (-75.0, 75.0)
    park_z_lift: float = 15.0
    message: str = "Resume"
    feature_id: str = "pause"
    layer: int | None = None

    def to_ir_node(self) -> dict[str, Any]:
        return {
            "Pause": {
                "reason": str(self.reason),
                "park_xy": _to_vec2(self.park_xy),
                "park_z_lift": float(self.park_z_lift),
                "message": str(self.message),
                "provenance": {
                    "feature_id": str(self.feature_id),
                    "layer_index": None if self.layer is None else int(self.layer),
                    "source_tag": "",
                    "notes": "",
                },
            }
        }


@dataclass
class ToolChange:
    """Multi-material / AMS tool change event."""

    tool_index: int
    purge_length_mm: float = 15.0
    new_nozzle_temp: float | None = None
    feature_id: str = "tool_change"
    layer: int | None = None

    def to_ir_node(self) -> dict[str, Any]:
        return {
            "ToolChange": {
                "tool_index": int(self.tool_index),
                "purge_length_mm": float(self.purge_length_mm),
                "new_nozzle_temp": (
                    None if self.new_nozzle_temp is None else float(self.new_nozzle_temp)
                ),
                "provenance": {
                    "feature_id": str(self.feature_id),
                    "layer_index": None if self.layer is None else int(self.layer),
                    "source_tag": "",
                    "notes": "",
                },
            }
        }


@dataclass
class Macro:
    """Raw firmware G-code / macro escape hatch."""

    gcode: str
    comment: str = ""
    feature_id: str = "macro"
    layer: int | None = None

    def to_ir_node(self) -> dict[str, Any]:
        return {
            "Macro": {
                "gcode": str(self.gcode),
                "comment": str(self.comment),
                "provenance": {
                    "feature_id": str(self.feature_id),
                    "layer_index": None if self.layer is None else int(self.layer),
                    "source_tag": "",
                    "notes": "",
                },
            }
        }


@dataclass
class KeepOut:
    """XY polygon + Z range that non-extruding travels must route around."""

    name: str
    polygon_xy: Any
    z_min: float = 0.0
    z_max: float = 100.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": str(self.name),
            "polygon_xy": _to_points2(self.polygon_xy),
            "z_min": float(self.z_min),
            "z_max": float(self.z_max),
        }


# ---------------------------------------------------------------------------
# Region (2D geometry + Rust native offsetting / scanline fill / Fermat spiral)
# ---------------------------------------------------------------------------


class Region:
    """Thin 2D polygon / geometry helper backed by Verge's Rust geometry kernel."""

    def __init__(self, points: Any) -> None:
        self.points: list[tuple[float, float]] = [
            (p[0], p[1]) for p in _to_points2(points)
        ]

    @classmethod
    def rect(cls, w: float, h: float, cx: float = 0.0, cy: float = 0.0) -> Region:
        hw = 0.5 * float(w)
        hh = 0.5 * float(h)
        cx = float(cx)
        cy = float(cy)
        return cls(
            [
                (cx - hw, cy - hh),
                (cx + hw, cy - hh),
                (cx + hw, cy + hh),
                (cx - hw, cy + hh),
                (cx - hw, cy - hh),
            ]
        )

    @classmethod
    def circle(cls, r: float, n: int = 48, cx: float = 0.0, cy: float = 0.0) -> Region:
        n = int(n)
        if n <= 0:
            return cls([])
        r = float(r)
        cx = float(cx)
        cy = float(cy)
        step = 2.0 * math.pi / n
        pts = [
            (cx + r * math.cos(i * step), cy + r * math.sin(i * step)) for i in range(n)
        ]
        pts.append(pts[0])
        return cls(pts)

    @classmethod
    def polyhole(cls, r: float, cx: float = 0.0, cy: float = 0.0) -> Region:
        """Nophead polyhole with inscribed clearance radius ``r``."""
        raw = _native.polyhole_native(float(cx), float(cy), float(r))
        return cls(raw)

    @staticmethod
    def fermat_spiral(
        r: float, spacing: float, z: float, cx: float = 0.0, cy: float = 0.0
    ) -> list[tuple[float, float, float]]:
        """Continuous zero-travel 3D Fermat spiral filling a disk of radius ``r`` at height ``z``."""
        raw = _native.fermat_spiral_native(
            float(cx), float(cy), float(r), float(spacing), float(z)
        )
        return [(float(p[0]), float(p[1]), float(p[2])) for p in raw]

    def offset(self, d: float, mitre_limit: float = 2.0) -> list[Region]:
        """Offset polygon by ``d`` mm (negative = inset, positive = outset); handles island splitting."""
        raw = _native.offset_polygon_native(
            [(p[0], p[1]) for p in self.points], float(d), float(mitre_limit)
        )
        return [Region(island) for island in raw]

    def fill(
        self,
        holes: Iterable[Any] = (),
        spacing: float = 0.8,
        angle: float = 0.0,
        monotonic: bool = False,
    ) -> list[list[tuple[float, float]]]:
        """Scanline infill polylines inside this region, excluding any ``holes``."""
        hole_polys = [
            [(p[0], p[1]) for p in _to_points2(h)] for h in holes
        ]
        raw = _native.fill_polygon_native(
            [(p[0], p[1]) for p in self.points],
            hole_polys,
            float(spacing),
            float(angle),
            bool(monotonic),
        )
        return [[(float(p[0]), float(p[1])) for p in line] for line in raw]

    def at_z(self, z: float) -> list[tuple[float, float, float]]:
        zf = float(z)
        return [(p[0], p[1], zf) for p in self.points]

    def to_path(
        self,
        z: float,
        role: str = "outer_wall",
        recipe: Recipe | None = None,
        feature_id: str = "default",
        layer: int | None = None,
        closed: bool = True,
        contracts: Iterable[Any] | None = None,
        normals: Any | None = None,
    ) -> Path:
        return Path(
            self.at_z(z),
            role=role,
            recipe=recipe,
            feature_id=feature_id,
            layer=layer,
            closed=closed,
            contracts=contracts,
            normals=normals,
        )

    def __len__(self) -> int:
        return len(self.points)

    def __iter__(self):
        return iter(self.points)

    def __repr__(self) -> str:
        return f"Region(n={len(self.points)})"


# ---------------------------------------------------------------------------
# StressField & TargetGeometry
# ---------------------------------------------------------------------------


class StressField:
    """Factory helpers for Rust ``StressField`` enum values."""

    @staticmethod
    def uniform(x: float, y: float, z: float) -> dict[str, Any]:
        return {"Uniform": [float(x), float(y), float(z)]}

    @staticmethod
    def cantilever_arch(length: float, height: float, amp: float) -> dict[str, Any]:
        return {
            "CantileverArch": {
                "length": float(length),
                "height": float(height),
                "amp": float(amp),
            }
        }


@dataclass
class TargetGeometry:
    """Target geometric specification for fidelity verification and anti-reward-hacking."""

    bbox_min: Sequence[float]
    bbox_max: Sequence[float]
    min_extrude_length_mm: float = 0.0
    target_points: Sequence[Sequence[float]] = ()
    coverage_radius_mm: float = 1.0
    required_features: Sequence[str] = ()
    forbidden_points: Sequence[Sequence[float]] = ()

    def to_dict(self) -> dict[str, Any]:
        return {
            "bbox_min": _to_vec3(self.bbox_min),
            "bbox_max": _to_vec3(self.bbox_max),
            "min_extrude_length_mm": float(self.min_extrude_length_mm),
            "target_points": _to_points3(self.target_points),
            "coverage_radius_mm": float(self.coverage_radius_mm),
            "required_features": [str(f) for f in self.required_features],
            "forbidden_points": _to_points3(self.forbidden_points),
        }


def _target_to_json(target: TargetGeometry | dict[str, Any] | None) -> str | None:
    if target is None:
        return None
    if isinstance(target, TargetGeometry):
        return json.dumps(target.to_dict())
    return json.dumps(target)


def _stress_to_json(stress_field: dict[str, Any] | None) -> str | None:
    if stress_field is None:
        return None
    return json.dumps(stress_field)


# ---------------------------------------------------------------------------
# Compiled & Report & StepResult
# ---------------------------------------------------------------------------


class Compiled:
    """Result of compiling a ``Program`` into modal-safe G-code."""

    def __init__(
        self,
        data: dict[str, Any],
        raw_json: str,
        *,
        program: Program | None = None,
        report: Report | None = None,
    ) -> None:
        self._data = data
        self._raw_json = raw_json
        self._program = program
        self._report = report

    @property
    def gcode(self) -> str:
        return str(self._data.get("gcode", ""))

    @property
    def lines(self) -> list[str]:
        return list(self._data.get("lines", []))

    @property
    def stats(self) -> dict[str, Any]:
        return dict(self._data.get("stats", {}))

    @property
    def provenance_map(self) -> dict[str, Any]:
        return dict(self._data.get("provenance_map", {}))

    @property
    def resolved_nodes(self) -> list[dict[str, Any]]:
        return list(self._data.get("resolved_nodes", []))

    def to_dict(self) -> dict[str, Any]:
        return copy.deepcopy(self._data)

    def to_json(self) -> str:
        return self._raw_json

    def save(self, path: str | _FsPath) -> _FsPath:
        p = _FsPath(path)
        p.write_text(self.gcode, encoding="utf-8")
        return p

    def __repr__(self) -> str:
        return (
            f"Compiled(lines={len(self.lines)}, "
            f"extrude_moves={self.stats.get('extrude_moves', 0)}, "
            f"travel_moves={self.stats.get('travel_moves', 0)})"
        )


class Report:
    """Physical, geometric, kinematic, thermal, and G-code verification report."""

    def __init__(self, data: dict[str, Any]) -> None:
        self._data = data

    @property
    def ok(self) -> bool:
        return bool(self._data.get("ok", False))

    @property
    def errors(self) -> list[dict[str, Any]]:
        return list(self._data.get("errors", []))

    @property
    def warnings(self) -> list[dict[str, Any]]:
        return list(self._data.get("warnings", []))

    @property
    def metrics(self) -> dict[str, Any]:
        return dict(self._data.get("metrics", {}))

    @property
    def kinematics(self) -> dict[str, Any]:
        return dict(self._data.get("kinematics", {}))

    def to_dict(self) -> dict[str, Any]:
        return copy.deepcopy(self._data)

    def summary(self) -> str:
        status = "PASS" if self.ok else "FAIL"
        kin = self.kinematics
        m = self.metrics
        lines = [
            f"Verification: {status} ({len(self.errors)} errors, {len(self.warnings)} warnings)",
            (
                f"  Time: {kin.get('total_time_s', 0.0):.1f}s "
                f"(extrude {kin.get('extrude_time_s', 0.0):.1f}s, "
                f"travel {kin.get('travel_time_s', 0.0):.1f}s)"
            ),
            (
                f"  Peak flow: {kin.get('peak_volumetric_flow', 0.0):.2f} mm^3/s | "
                f"Travels: {m.get('travel_count', 0)} ({m.get('travel_length_mm', 0.0):.1f} mm) | "
                f"Unwiped visible: {m.get('unwiped_visible_travels', 0)}"
            ),
        ]
        if self.errors:
            lines.append("  Errors:")
            for err in self.errors[:10]:
                lines.append(
                    f"    [{err.get('code')}] (node={err.get('node_index')}) {err.get('message')}"
                )
        if self.warnings:
            lines.append("  Warnings:")
            for warn in self.warnings[:10]:
                lines.append(
                    f"    [{warn.get('code')}] (node={warn.get('node_index')}) {warn.get('message')}"
                )
        return "\n".join(lines)

    def __bool__(self) -> bool:
        return self.ok

    def __repr__(self) -> str:
        return f"Report(ok={self.ok}, errors={len(self.errors)}, warnings={len(self.warnings)})"


@dataclass
class StepResult:
    """Result of evaluating a ``Program`` inside a Verge ``Env``."""

    reward: float
    breakdown: dict[str, float]
    report: Report
    compiled: Compiled

    def to_dict(self) -> dict[str, Any]:
        return {
            "reward": self.reward,
            "breakdown": dict(self.breakdown),
            "report": self.report.to_dict(),
            "compiled": self.compiled.to_dict(),
        }


# ---------------------------------------------------------------------------
# Program
# ---------------------------------------------------------------------------


class Program:
    """A complete semantic toolpath program targeting a ``Machine``."""

    def __init__(
        self,
        nodes: Iterable[Any],
        machine: Machine | None = None,
        keepouts: Iterable[KeepOut | dict[str, Any]] | None = None,
        metadata: dict[str, str] | None = None,
        preamble_raw: str | None = None,
        epilogue_raw: str | None = None,
    ) -> None:
        self.nodes: list[Any] = list(nodes)
        self.machine: Machine = machine if machine is not None else Machine.a1_mini()
        self.keepouts: list[KeepOut | dict[str, Any]] = (
            list(keepouts) if keepouts is not None else []
        )
        self.metadata: dict[str, str] = dict(metadata) if metadata is not None else {}
        self.preamble_raw: str | None = (
            preamble_raw if preamble_raw is not None else self.machine._overlay_preamble
        )
        self.epilogue_raw: str | None = (
            epilogue_raw if epilogue_raw is not None else self.machine._overlay_epilogue
        )
        self.inferred_notes: list[str] = []

    @classmethod
    def _from_dict(cls, data: dict[str, Any]) -> Program:
        nodes: list[Any] = []
        for raw in data.get("nodes", []):
            if not isinstance(raw, dict):
                nodes.append(raw)
                continue
            if "Extrude" in raw:
                nodes.append(Path._from_ir_dict(raw["Extrude"]))
            elif "Pause" in raw:
                p = raw["Pause"]
                prov = p.get("provenance") or {}
                xy = p.get("park_xy", [-75.0, 75.0])
                nodes.append(
                    Pause(
                        reason=str(p.get("reason", "")),
                        park_xy=(float(xy[0]), float(xy[1])),
                        park_z_lift=float(p.get("park_z_lift", 15.0)),
                        message=str(p.get("message", "Resume")),
                        feature_id=str(prov.get("feature_id", "pause")),
                        layer=prov.get("layer_index"),
                    )
                )
            elif "ToolChange" in raw:
                tc = raw["ToolChange"]
                prov = tc.get("provenance") or {}
                nodes.append(
                    ToolChange(
                        tool_index=int(tc.get("tool_index", 0)),
                        purge_length_mm=float(tc.get("purge_length_mm", 15.0)),
                        new_nozzle_temp=(
                            None
                            if tc.get("new_nozzle_temp") is None
                            else float(tc["new_nozzle_temp"])
                        ),
                        feature_id=str(prov.get("feature_id", "tool_change")),
                        layer=prov.get("layer_index"),
                    )
                )
            elif "Macro" in raw:
                m = raw["Macro"]
                prov = m.get("provenance") or {}
                nodes.append(
                    Macro(
                        gcode=str(m.get("gcode", "")),
                        comment=str(m.get("comment", "")),
                        feature_id=str(prov.get("feature_id", "macro")),
                        layer=prov.get("layer_index"),
                    )
                )
            else:
                # Travel and RawPassthrough nodes round-trip cleanly as raw IR dicts
                nodes.append(copy.deepcopy(raw))

        keepouts = [
            KeepOut(
                name=str(k.get("name", "")),
                polygon_xy=k.get("polygon_xy", []),
                z_min=float(k.get("z_min", 0.0)),
                z_max=float(k.get("z_max", 100.0)),
            )
            for k in data.get("keepout_zones", [])
        ]
        machine = (
            Machine(data["machine"])
            if isinstance(data.get("machine"), dict)
            else Machine.a1_mini()
        )
        return cls(
            nodes=nodes,
            machine=machine,
            keepouts=keepouts,
            metadata={str(k): str(v) for k, v in (data.get("metadata") or {}).items()},
            preamble_raw=data.get("preamble_raw"),
            epilogue_raw=data.get("epilogue_raw"),
        )

    @classmethod
    def from_gcode(
        cls, gcode: str, machine: Machine | None = None
    ) -> Program:
        """Lift OrcaSlicer/Bambu/Prusa/Klipper G-code into a semantic ``Program``.

        When ``machine`` is omitted, the machine profile is auto-inferred from G-code
        comments/metadata. Preserves ``preamble_raw``, ``epilogue_raw``, and any
        ``RawPassthrough`` nodes.
        """
        machine_json = None if machine is None else machine.to_json()
        prog_json, _inferred_machine_json, notes = _native.lift_gcode_json(
            str(gcode), machine_json
        )
        prog = cls._from_dict(json.loads(prog_json))
        prog.inferred_notes = list(notes)
        return prog

    @classmethod
    def load(
        cls, path: str | _FsPath, machine: Machine | None = None
    ) -> Program:
        """Load a ``.gcode`` or ``.gcode.3mf`` file into a semantic ``Program``.

        For ``.gcode.3mf`` archives, extracts ``Metadata/plate_1.gcode`` (or the first
        ``Metadata/plate_*.gcode`` entry) using Python's stdlib ``zipfile`` module.
        """
        p = _FsPath(path)
        if p.suffix.lower() == ".3mf":
            with zipfile.ZipFile(str(p), "r") as zf:
                names = zf.namelist()
                if "Metadata/plate_1.gcode" in names:
                    member = "Metadata/plate_1.gcode"
                else:
                    plate_candidates = sorted(
                        n
                        for n in names
                        if n.startswith("Metadata/plate_") and n.endswith(".gcode")
                    )
                    if not plate_candidates:
                        raise ValueError(
                            f"No Metadata/plate_*.gcode entry found in 3MF archive: {p}"
                        )
                    member = plate_candidates[0]
                gcode = zf.read(member).decode("utf-8", errors="replace")
        else:
            with open(str(p), "r", encoding="utf-8") as fh:
                gcode = fh.read()
        return cls.from_gcode(gcode, machine=machine)

    @classmethod
    def apply_painted(
        cls,
        source: str | _FsPath,
        machine: Machine | None = None,
        material: str | None = None,
    ) -> tuple[Program, dict[str, Any]]:
        """Lift a painted OrcaSlicer ``.gcode``, ``.gcode.3mf``, or G-code string and apply painted Verge directives.

        Detects virtual Verge filaments (e.g. ``Verge: Oak``, ``Verge: Knurl``,
        ``Verge: Scales``, ``Verge: Ripple``, ``Verge: Fix Overhang``, ``Verge: Airtight``
        or inline ``; VERGE:TEXTURE=...`` / ``; VERGE:FIX=...`` comments), strips virtual
        toolchanges back to the active real filament, and transforms painted segments.

        Returns ``(program, paint_report_dict)``.
        """
        if isinstance(source, _FsPath) or (
            isinstance(source, str) and "\n" not in source and _FsPath(source).is_file()
        ):
            p = _FsPath(source)
            if p.suffix.lower() == ".3mf":
                with zipfile.ZipFile(str(p), "r") as zf:
                    names = zf.namelist()
                    if "Metadata/plate_1.gcode" in names:
                        member = "Metadata/plate_1.gcode"
                    else:
                        plate_candidates = sorted(
                            n
                            for n in names
                            if n.startswith("Metadata/plate_") and n.endswith(".gcode")
                        )
                        if not plate_candidates:
                            raise ValueError(
                                f"No Metadata/plate_*.gcode entry found in 3MF archive: {p}"
                            )
                        member = plate_candidates[0]
                    gcode = zf.read(member).decode("utf-8", errors="replace")
            else:
                with open(str(p), "r", encoding="utf-8") as fh:
                    gcode = fh.read()
        else:
            gcode = str(source)

        machine_json = None if machine is None else machine.to_json()
        prog_json, report_json = _native.apply_painted_gcode_json(
            gcode, machine_json, material
        )
        return cls._from_dict(json.loads(prog_json)), json.loads(report_json)

    def apply_texture(
        self,
        kind: str,
        *,
        surface: str = "all",
        z_band: tuple[float, float] | None = None,
    ) -> tuple[Program, int]:
        """Apply a built-in texture (``oak``, ``knurl``, ``scales``, ``ripple``) directly to this ``Program``.

        ``surface`` can be ``"all"``, ``"walls"``, or ``"top"``.
        ``z_band`` optionally restricts the texture to ``(z_min_mm, z_max_mm)``.
        Returns ``(textured_program, modified_path_count)`` without mutating ``self``.
        """
        z_min = None if z_band is None else float(z_band[0])
        z_max = None if z_band is None else float(z_band[1])
        out_json, count = _native.apply_texture_program_json(
            self.to_json(), str(kind), str(surface), z_min, z_max
        )
        return Program._from_dict(json.loads(out_json)), int(count)

    def apply_spec(
        self,
        spec: dict[str, Any] | str,
    ) -> tuple[Program, dict[str, Any]]:
        """Apply a composable JSON ``PostProcessSpec`` (dict or JSON string) to this ``Program``.

        Supports multi-region textures, defect fixes, airtight sealing, spatial selectors
        (``surface``, ``z_band``, ``facing``, ``angle_deg``, ``box``, ``at``, ``object``,
        ``feature``), and ``keep_smooth`` masks (``holes``, ``overhangs_deg``, ``exclude_box``).

        Returns ``(modified_program, spec_report_dict)`` without mutating ``self``.
        """
        spec_json = spec if isinstance(spec, str) else json.dumps(spec)
        out_json, rep_json = _native.apply_spec_program_json(self.to_json(), spec_json)
        return Program._from_dict(json.loads(out_json)), json.loads(rep_json)

    def conformal_top(
        self,
        mesh_path: str | _FsPath | bytes | bytearray | memoryview,
        *,
        max_slope_deg: float = 35.0,
        max_relief_mm: float = 4.0,
        skin_layers: int = 2,
        pattern: str = "auto",
        conformal_perimeters: int = 1,
    ) -> tuple[Program, dict[str, Any]]:
        """Replace planar-terraced top layers over curved/displaced surfaces with conformal toolpaths.

        Reads the 3D surface mesh from a ``.3mf`` / ``.gcode.3mf`` archive (extracting
        ``3D/3dmodel.model`` and any ``3D/Objects/*.model`` entries via stdlib ``zipfile``),
        a binary/ASCII ``.stl`` file, or raw binary/ASCII STL ``bytes``, then applies
        Verge's non-planar conformal top-skin engine.

        ``pattern`` selects the top-skin fill strategy: ``"auto"``, ``"aligned"``,
        ``"contour"``, ``"streamline"``, or ``"fermat"``.
        ``conformal_perimeters`` sets the number of conformal boundary/hole perimeter loops
        on top skin layers (clamped ``0..=3``).

        Returns ``(new_program, report_dict)`` without mutating ``self``.
        """
        options_json = json.dumps(
            {
                "max_slope_deg": float(max_slope_deg),
                "max_relief_mm": float(max_relief_mm),
                "skin_layers": int(skin_layers),
                "pattern": str(pattern).strip().lower(),
                "conformal_perimeters": int(conformal_perimeters),
            }
        )
        if isinstance(mesh_path, (bytes, bytearray, memoryview)):
            new_prog_json, report_json = _native.conformal_top_stl_json(
                self.to_json(),
                bytes(mesh_path),
                options_json,
            )
            return Program._from_dict(json.loads(new_prog_json)), json.loads(report_json)

        p = _FsPath(mesh_path)
        if not p.is_file():
            raise FileNotFoundError(f"Mesh file not found: {p}")

        suffix = p.suffix.lower()
        if suffix == ".3mf":
            with zipfile.ZipFile(str(p), "r") as zf:
                names = zf.namelist()
                root_member: str | None = None
                for n in names:
                    if n.lstrip("/").lower() == "3d/3dmodel.model":
                        root_member = n
                        break
                if root_member is None:
                    raise ValueError(
                        f"No 3D/3dmodel.model entry found in 3MF archive: {p}"
                    )
                root_model_xml = zf.read(root_member).decode("utf-8", errors="replace")
                object_models: dict[str, str] = {}
                for n in names:
                    norm = n.lstrip("/")
                    norm_lower = norm.lower()
                    if norm_lower.startswith("3d/objects/") and norm_lower.endswith(".model"):
                        object_models[norm] = zf.read(n).decode("utf-8", errors="replace")
            new_prog_json, report_json = _native.conformal_top_3mf_json(
                self.to_json(),
                root_model_xml,
                json.dumps(object_models),
                options_json,
            )
        elif suffix == ".stl":
            with open(str(p), "rb") as fh:
                stl_bytes = fh.read()
            new_prog_json, report_json = _native.conformal_top_stl_json(
                self.to_json(),
                stl_bytes,
                options_json,
            )
        else:
            raise ValueError(
                f"Unsupported mesh format {p.suffix!r} for {p} (expected .3mf, .gcode.3mf, or .stl)"
            )
        return Program._from_dict(json.loads(new_prog_json)), json.loads(report_json)

    @property
    def bounds(self) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
        """Axis-aligned 3D bounding box ``((min_x, min_y, min_z), (max_x, max_y, max_z))``."""
        min_x = math.inf
        min_y = math.inf
        min_z = math.inf
        max_x = -math.inf
        max_y = -math.inf
        max_z = -math.inf
        found = False

        for node in self.nodes:
            pts: list[Any] | None = None
            if isinstance(node, Path):
                pts = node.points
            elif isinstance(node, dict) and "Extrude" in node:
                pts = node["Extrude"].get("points", [])
            if not pts:
                continue
            for pt in pts:
                x, y, z = float(pt[0]), float(pt[1]), float(pt[2])
                if x < min_x:
                    min_x = x
                if y < min_y:
                    min_y = y
                if z < min_z:
                    min_z = z
                if x > max_x:
                    max_x = x
                if y > max_y:
                    max_y = y
                if z > max_z:
                    max_z = z
                found = True

        if not found:
            return ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        return ((min_x, min_y, min_z), (max_x, max_y, max_z))

    @property
    def center_xy(self) -> tuple[float, float]:
        """XY center ``(cx, cy)`` of this program's bounding box."""
        (min_x, min_y, _), (max_x, max_y, _) = self.bounds
        return (0.5 * (min_x + max_x), 0.5 * (min_y + max_y))

    @property
    def z_range(self) -> tuple[float, float]:
        """Minimum and maximum Z coordinates ``(min_z, max_z)`` of this program."""
        (_, _, min_z), (_, _, max_z) = self.bounds
        return (min_z, max_z)

    def splice_z(
        self,
        z_min: float,
        z_max: float,
        replacement: Program | Iterable[Path],
    ) -> Program:
        """Surgically replace the Z band ``[z_min, z_max]`` with ``replacement``.

        ``replacement`` may be a ``Program`` or any iterable of ``Path`` (or IR) nodes.
        Preserves ``preamble_raw``, ``epilogue_raw``, machine profile, and all layers
        outside ``[z_min, z_max]``.
        """
        rep_prog = (
            replacement
            if isinstance(replacement, Program)
            else Program(list(replacement), machine=self.machine)
        )
        spliced_json = _native.splice_region_json(
            self.to_json(), float(z_min), float(z_max), rep_prog.to_json()
        )
        return Program._from_dict(json.loads(spliced_json))

    def patch_at(
        self,
        x: float,
        y: float,
        z: float,
        radius: float = 10.0,
        fix: str | None = None,
        *,
        speed_scale: float | None = None,
        fan_speed: float | None = None,
        fan_lead_time: float | None = None,
        flow_scale: float | None = None,
        wipe_distance: float | None = None,
        scarf_seam_length: float | None = None,
        z_hop: float | None = None,
        accel: float | None = None,
        nozzle_temp_delta: float | None = None,
    ) -> tuple[Program, dict[str, Any]]:
        """Surgically patch nodes within ``radius`` mm of 3D point ``(x, y, z)``.

        Returns ``(patched_program, patch_report_dict)`` without mutating ``self``.
        """
        selector = {
            "AtPoint": {
                "xyz": [float(x), float(y), float(z)],
                "radius_mm": float(radius),
            }
        }
        spec = _build_patch_spec_dict(
            fix=fix,
            speed_scale=speed_scale,
            fan_speed=fan_speed,
            fan_lead_time=fan_lead_time,
            flow_scale=flow_scale,
            wipe_distance=wipe_distance,
            scarf_seam_length=scarf_seam_length,
            z_hop=z_hop,
            accel=accel,
            nozzle_temp_delta=nozzle_temp_delta,
        )
        patched_json, report_json = _native.patch_program_json(
            self.to_json(), json.dumps(selector), json.dumps(spec)
        )
        return Program._from_dict(json.loads(patched_json)), json.loads(report_json)

    def patch_z(
        self,
        z_min: float,
        z_max: float,
        fix: str | None = None,
        *,
        speed_scale: float | None = None,
        fan_speed: float | None = None,
        fan_lead_time: float | None = None,
        flow_scale: float | None = None,
        wipe_distance: float | None = None,
        scarf_seam_length: float | None = None,
        z_hop: float | None = None,
        accel: float | None = None,
        nozzle_temp_delta: float | None = None,
    ) -> tuple[Program, dict[str, Any]]:
        """Surgically patch nodes intersecting the Z band ``[z_min, z_max]``.

        Returns ``(patched_program, patch_report_dict)`` without mutating ``self``.
        """
        selector = {
            "ZBand": {
                "z_min": float(z_min),
                "z_max": float(z_max),
            }
        }
        spec = _build_patch_spec_dict(
            fix=fix,
            speed_scale=speed_scale,
            fan_speed=fan_speed,
            fan_lead_time=fan_lead_time,
            flow_scale=flow_scale,
            wipe_distance=wipe_distance,
            scarf_seam_length=scarf_seam_length,
            z_hop=z_hop,
            accel=accel,
            nozzle_temp_delta=nozzle_temp_delta,
        )
        patched_json, report_json = _native.patch_program_json(
            self.to_json(), json.dumps(selector), json.dumps(spec)
        )
        return Program._from_dict(json.loads(patched_json)), json.loads(report_json)

    def deform_z(
        self,
        fn: Callable[[float, float, float], float],
        auto_layer_height: bool = True,
        max_seg_len: float | None = 1.0,
    ) -> Program:
        """Deform Z across all ``Path``s via ``fn(x, y, z) -> new_z``.

        Before evaluating ``fn``, if ``max_seg_len`` is set (> 0), any segment longer
        than ``max_seg_len`` mm is subdivided so straight edges smoothly follow
        non-planar surfaces instead of remaining straight chords.

        When ``auto_layer_height=True`` (the default), per-segment ``layer_height`` is
        automatically recomputed from the vertical spacing to the previous layer
        (clamped to the machine's safe nozzle envelope).
        """
        extruder = self.machine._data.get("extruder", {})
        nozzle = self.machine.nozzle_diameter
        lh_min = max(0.05, nozzle * float(extruder.get("min_layer_height_ratio", 0.15)))
        lh_max = nozzle * float(extruder.get("max_layer_height_ratio", 0.85))

        new_nodes: list[Any] = []
        for node in self.nodes:
            if not isinstance(node, Path):
                new_nodes.append(copy.deepcopy(node))
                continue

            work_node = (
                node.subdivide(float(max_seg_len))
                if (max_seg_len is not None and max_seg_len > 0.0)
                else node
            )
            deformed = work_node.deform_z(fn)
            if auto_layer_height and len(work_node.points) >= 2:
                n_segs = len(work_node.points) - 1
                new_lhs: list[float] = []
                for i in range(n_segs):
                    p0 = work_node.points[i]
                    p1 = work_node.points[i + 1]
                    mx = 0.5 * (p0[0] + p1[0])
                    my = 0.5 * (p0[1] + p1[1])
                    mz_orig = 0.5 * (p0[2] + p1[2])
                    orig_lh = _segment_value_at(work_node.recipe.layer_height, i)
                    z_top = float(fn(mx, my, mz_orig))
                    z_prev_orig = mz_orig - orig_lh
                    z_bot = 0.0 if z_prev_orig <= 1e-9 else float(fn(mx, my, z_prev_orig))
                    dz = max(lh_min, min(lh_max, z_top - z_bot))
                    new_lhs.append(dz)
                deformed = deformed._clone(
                    recipe=deformed.recipe.replace(layer_height=new_lhs)
                )
            new_nodes.append(deformed)

        return Program(
            nodes=new_nodes,
            machine=self.machine._clone(),
            keepouts=copy.deepcopy(self.keepouts),
            metadata=dict(self.metadata),
            preamble_raw=self.preamble_raw,
            epilogue_raw=self.epilogue_raw,
        )

    def modulate_width(
        self,
        fn: Callable[[float, float, float], float],
        *,
        max_seg_len: float | None = None,
        clamp_to_nozzle: bool = False,
        adapt_speed: bool = False,
        roles: Sequence[str] | None = None,
    ) -> Program:
        """Modulate per-segment ``line_width`` across ``Path``s via ``fn(x, y, z) -> width_mm``.

        If ``max_seg_len`` is set (> 0), each matching ``Path`` is subdivided *before*
        evaluating ``fn`` at segment midpoints so width variations smoothly follow the
        spatial field.

        When ``clamp_to_nozzle=True``, widths are clamped to the machine's extruder
        nozzle-ratio envelope (and at least ``min_width_to_height_ratio * layer_height``).

        When ``adapt_speed=True``, per-segment ``print_speed`` is capped so the exact
        stadium volumetric flow never exceeds ``self.machine.max_volumetric_flow``.
        """
        extruder = self.machine._data.get("extruder", {})
        nozzle = self.machine.nozzle_diameter
        w_min_nozzle = nozzle * float(extruder.get("min_line_width_ratio", 0.6))
        w_max_nozzle = nozzle * float(extruder.get("max_line_width_ratio", 2.2))
        min_wh_ratio = float(extruder.get("min_width_to_height_ratio", 1.05))
        max_flow = self.machine.max_volumetric_flow
        role_filter = (
            {str(r).strip().lower() for r in roles} if roles is not None else None
        )

        def _stadium_area(w: float, h: float) -> float:
            if w <= 0.0 or h <= 0.0:
                return 0.0
            if w >= h:
                return (w - h) * h + math.pi * (0.5 * h) ** 2
            return math.pi * (0.5 * w) * (0.5 * h)

        new_nodes: list[Any] = []
        for node in self.nodes:
            if not isinstance(node, Path):
                new_nodes.append(copy.deepcopy(node))
                continue
            if role_filter is not None and node.role.strip().lower() not in role_filter:
                new_nodes.append(node._clone())
                continue

            work_node = (
                node.subdivide(float(max_seg_len))
                if (max_seg_len is not None and max_seg_len > 0.0)
                else node
            )
            if len(work_node.points) < 2:
                new_nodes.append(work_node._clone())
                continue

            midpoints = work_node._segment_midpoints()
            flow_ratio = float(work_node.recipe.flow_ratio)
            widths: list[float] = []
            new_speeds: list[float] | None = [] if adapt_speed else None

            for i, (mx, my, mz) in enumerate(midpoints):
                w = float(fn(mx, my, mz))
                seg_lh = _segment_value_at(work_node.recipe.layer_height, i)
                if clamp_to_nozzle:
                    lo = min(w_max_nozzle, max(w_min_nozzle, min_wh_ratio * seg_lh))
                    w = max(lo, min(w_max_nozzle, w))
                widths.append(w)

                if new_speeds is not None:
                    seg_speed = _segment_value_at(work_node.recipe.print_speed, i)
                    denom = _stadium_area(w, seg_lh) * flow_ratio
                    if denom > 1e-12 and max_flow > 0.0:
                        seg_speed = min(seg_speed, max_flow / denom)
                    new_speeds.append(seg_speed)

            if new_speeds is not None:
                new_recipe = work_node.recipe.replace(
                    line_width=widths, print_speed=new_speeds
                )
            else:
                new_recipe = work_node.recipe.replace(line_width=widths)
            new_nodes.append(work_node._clone(recipe=new_recipe))

        return Program(
            nodes=new_nodes,
            machine=self.machine._clone(),
            keepouts=copy.deepcopy(self.keepouts),
            metadata=dict(self.metadata),
            preamble_raw=self.preamble_raw,
            epilogue_raw=self.epilogue_raw,
        )

    def adapt_width_to_spacing(
        self,
        *,
        roles: Sequence[str] | None = None,
        overlap: float = 1.05,
        max_search_dist: float | None = None,
        clamp_to_nozzle: bool = True,
        adapt_speed: bool = True,
        fill_gaps: bool = False,
        min_gap_length: float = 1.5,
    ) -> Program:
        """Adapt per-segment ``line_width`` to match local perpendicular spacing between same-layer strands.

        Measures perpendicular distance to the nearest parallel/anti-parallel neighboring
        strand on the same layer, smoothly sets ``line_width ≈ local_spacing * overlap``
        (clamped to the machine's safe nozzle envelope when ``clamp_to_nozzle=True``), and
        optionally throttles per-segment speed to stay within ``max_volumetric_flow``.

        When ``fill_gaps=True``, also traces medial centerlines wherever adjacent strands
        diverge past ``max_line_width`` and inserts tapered fill strands to close wide gaps.
        """
        extruder = self.machine._data.get("extruder", {})
        nozzle = self.machine.nozzle_diameter
        w_min_nozzle = nozzle * float(extruder.get("min_line_width_ratio", 0.6))
        w_max_nozzle = nozzle * float(extruder.get("max_line_width_ratio", 2.2))
        min_wh_ratio = float(extruder.get("min_width_to_height_ratio", 1.05))
        max_vflow = self.machine.max_volumetric_flow
        role_filter = {r.lower() for r in roles} if roles is not None else None
        search_r = (
            float(max_search_dist)
            if max_search_dist is not None and max_search_dist > 0.0
            else max(2.0, 3.0 * w_max_nozzle)
        )
        inv_cell = 1.0 / max(search_r * 0.5, 0.25)

        def _layer_key(node: Path) -> int:
            if node.layer is not None:
                return int(node.layer)
            if node.points:
                mz = sum(p[2] for p in node.points) / len(node.points)
                return int(round(mz / 0.2))
            return 0

        # Group matching Path indices by layer
        layer_groups: dict[int, list[int]] = {}
        for idx, node in enumerate(self.nodes):
            if not isinstance(node, Path) or len(node.points) < 2:
                continue
            if role_filter is not None and node.role.lower() not in role_filter:
                continue
            layer_groups.setdefault(_layer_key(node), []).append(idx)

        updated_nodes: dict[int, Path] = {}
        inserted_after: dict[int, list[Path]] = {}

        for _lk, node_indices in layer_groups.items():
            # Build segment records + 2D spatial hash for this layer
            # Record: (node_idx, seg_idx, mx, my, mz, tx, ty, orig_w)
            seg_records: list[tuple[int, int, float, float, float, float, float, float]] = []
            grid: dict[tuple[int, int], list[int]] = {}
            node_seg_offsets: dict[int, int] = {}

            for n_idx in node_indices:
                path = self.nodes[n_idx]
                assert isinstance(path, Path)
                node_seg_offsets[n_idx] = len(seg_records)
                pts = path.points
                for s_i in range(len(pts) - 1):
                    p0, p1 = pts[s_i], pts[s_i + 1]
                    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
                    hlen = math.hypot(dx, dy)
                    if hlen < 1e-6:
                        tx, ty = 1.0, 0.0
                    else:
                        tx, ty = dx / hlen, dy / hlen
                    mx = 0.5 * (p0[0] + p1[0])
                    my = 0.5 * (p0[1] + p1[1])
                    mz = 0.5 * (p0[2] + p1[2])
                    orig_w = _segment_value_at(path.recipe.line_width, s_i)
                    rec_id = len(seg_records)
                    seg_records.append((n_idx, s_i, mx, my, mz, tx, ty, orig_w))
                    gx, gy = int(math.floor(mx * inv_cell)), int(math.floor(my * inv_cell))
                    grid.setdefault((gx, gy), []).append(rec_id)

            r_cells = int(math.ceil(search_r * inv_cell))
            # Store final widths per record id so gap-fill knows neighbor widths
            solved_widths: dict[int, float] = {}
            # Candidate one-sided wide-gap observations per node:
            # list of (mx_mid, my_mid, mz_mid, gap_w, neighbor_rec_id)
            gap_candidates: dict[int, list[tuple[float, float, float, float, int]]] = {}

            for n_idx in node_indices:
                path = self.nodes[n_idx]
                assert isinstance(path, Path)
                n_segs = len(path.points) - 1
                base_off = node_seg_offsets[n_idx]
                raw_widths: list[float] = []
                side_matches: list[tuple[float, int] | None] = []

                for s_i in range(n_segs):
                    rec_id = base_off + s_i
                    _, _, mx, my, mz, tx, ty, orig_w = seg_records[rec_id]
                    nx_v, ny_v = -ty, tx
                    gx, gy = int(math.floor(mx * inv_cell)), int(math.floor(my * inv_cell))

                    best_pos_d = search_r + 1.0
                    best_pos_id = -1
                    best_neg_d = search_r + 1.0

                    for cx in range(gx - r_cells, gx + r_cells + 1):
                        for cy in range(gy - r_cells, gy + r_cells + 1):
                            bucket = grid.get((cx, cy))
                            if not bucket:
                                continue
                            for o_id in bucket:
                                o_n, o_s, omx, omy, _omz, otx, oty, _ow = seg_records[o_id]
                                if o_n == n_idx and abs(o_s - s_i) <= 4:
                                    continue
                                # Require roughly parallel/anti-parallel tangent
                                if abs(tx * otx + ty * oty) < 0.70:
                                    continue
                                vx, vy = omx - mx, omy - my
                                d = math.hypot(vx, vy)
                                if d < 1e-4 or d > search_r:
                                    continue
                                perp = vx * nx_v + vy * ny_v
                                if abs(perp) < 0.65 * d:
                                    continue
                                if perp > 0.0:
                                    if d < best_pos_d:
                                        best_pos_d = d
                                        best_pos_id = o_id
                                else:
                                    if d < best_neg_d:
                                        best_neg_d = d

                    has_pos = best_pos_d <= search_r
                    has_neg = best_neg_d <= search_r
                    if has_pos and has_neg:
                        spacing = 0.5 * (best_pos_d + best_neg_d)
                        w_target = spacing * float(overlap)
                    elif has_pos:
                        w_target = best_pos_d * float(overlap)
                    elif has_neg:
                        w_target = best_neg_d * float(overlap)
                    else:
                        w_target = orig_w
                    raw_widths.append(w_target)
                    side_matches.append((best_pos_d, best_pos_id) if has_pos else None)

                # 3-point smoothing pass along path to prevent flow-slew spikes
                smooth_widths: list[float] = []
                for s_i in range(n_segs):
                    if n_segs >= 3:
                        w_prev = raw_widths[max(0, s_i - 1)]
                        w_cur = raw_widths[s_i]
                        w_next = raw_widths[min(n_segs - 1, s_i + 1)]
                        w_val = 0.25 * w_prev + 0.50 * w_cur + 0.25 * w_next
                    else:
                        w_val = raw_widths[s_i]
                    if clamp_to_nozzle:
                        seg_lh = _segment_value_at(path.recipe.layer_height, s_i)
                        lo = min(w_max_nozzle, max(w_min_nozzle, min_wh_ratio * seg_lh))
                        w_val = max(lo, min(w_max_nozzle, w_val))
                    smooth_widths.append(w_val)
                    solved_widths[base_off + s_i] = w_val

                new_speed: float | Sequence[float] = path.recipe.print_speed
                if adapt_speed and max_vflow > 0.0:
                    flow_ratio = float(path.recipe.flow_ratio)
                    new_speeds: list[float] = []
                    for s_i in range(n_segs):
                        w_s = smooth_widths[s_i]
                        h_s = _segment_value_at(path.recipe.layer_height, s_i)
                        spd_s = _segment_value_at(path.recipe.print_speed, s_i)
                        if w_s >= h_s:
                            area = (w_s - h_s) * h_s + math.pi * (0.5 * h_s) ** 2
                        else:
                            area = math.pi * (0.5 * w_s) * (0.5 * h_s)
                        eff_area = area * flow_ratio
                        if eff_area > 1e-9:
                            spd_s = min(spd_s, max_vflow / eff_area)
                        new_speeds.append(max(1.0, spd_s))
                    new_speed = new_speeds

                updated_nodes[n_idx] = path._clone(
                    recipe=path.recipe.replace(line_width=smooth_widths, print_speed=new_speed)
                )

                if fill_gaps:
                    gap_list: list[tuple[float, float, float, float, int]] = []
                    for s_i, match in enumerate(side_matches):
                        if match is None:
                            continue
                        d_side, o_id = match
                        rec_id = base_off + s_i
                        # Canonical deduplication so each gap between two strands is filled once
                        if o_id < rec_id:
                            continue
                        w_a = smooth_widths[s_i]
                        w_b = solved_widths.get(o_id, seg_records[o_id][7])
                        residual = d_side - 0.5 * (w_a + w_b)
                        if residual >= w_min_nozzle * 0.90:
                            _, _, mx, my, mz, _, _, _ = seg_records[rec_id]
                            _, _, omx, omy, omz, _, _, _ = seg_records[o_id]
                            gap_list.append(
                                (
                                    0.5 * (mx + omx),
                                    0.5 * (my + omy),
                                    0.5 * (mz + omz),
                                    residual * float(overlap),
                                    o_id,
                                )
                            )
                    if gap_list:
                        gap_candidates[n_idx] = gap_list

            # Build tapered medial fill strands for any wide gaps
            if fill_gaps and gap_candidates:
                for n_idx, pts_info in gap_candidates.items():
                    parent = updated_nodes[n_idx]
                    runs: list[list[tuple[float, float, float, float]]] = []
                    cur_run: list[tuple[float, float, float, float]] = []
                    for gx_m, gy_m, gz_m, gw, _oid in pts_info:
                        if not cur_run:
                            cur_run.append((gx_m, gy_m, gz_m, gw))
                        else:
                            px, py, _pz, _pw = cur_run[-1]
                            if math.hypot(gx_m - px, gy_m - py) <= max(1.6, 2.0 * w_max_nozzle):
                                cur_run.append((gx_m, gy_m, gz_m, gw))
                            else:
                                runs.append(cur_run)
                                cur_run = [(gx_m, gy_m, gz_m, gw)]
                    if cur_run:
                        runs.append(cur_run)

                    fill_paths: list[Path] = []
                    base_lh = (
                        sum(parent.recipe.layer_height) / len(parent.recipe.layer_height)
                        if isinstance(parent.recipe.layer_height, (list, tuple))
                        and parent.recipe.layer_height
                        else float(parent.recipe.layer_height)
                    )
                    base_spd = (
                        sum(parent.recipe.print_speed) / len(parent.recipe.print_speed)
                        if isinstance(parent.recipe.print_speed, (list, tuple))
                        and parent.recipe.print_speed
                        else float(parent.recipe.print_speed)
                    )
                    for g_i, run in enumerate(runs):
                        if len(run) < 2:
                            continue
                        arc_len = sum(
                            math.hypot(run[k + 1][0] - run[k][0], run[k + 1][1] - run[k][1])
                            for k in range(len(run) - 1)
                        )
                        if arc_len < float(min_gap_length):
                            continue
                        pts_3d = [[p[0], p[1], p[2]] for p in run]
                        seg_ws: list[float] = []
                        n_rsegs = len(run) - 1
                        for k in range(n_rsegs):
                            w_mid = 0.5 * (run[k][3] + run[k + 1][3])
                            # Taper first and last segments smoothly into the pinch points
                            if n_rsegs >= 3 and (k == 0 or k == n_rsegs - 1):
                                w_mid = 0.5 * (w_mid + w_min_nozzle)
                            if clamp_to_nozzle:
                                lo = min(w_max_nozzle, max(w_min_nozzle, min_wh_ratio * base_lh))
                                w_mid = max(lo, min(w_max_nozzle, w_mid))
                            seg_ws.append(w_mid)
                        fill_rec = parent.recipe.replace(
                            line_width=seg_ws,
                            layer_height=base_lh,
                            print_speed=base_spd,
                        )
                        fill_paths.append(
                            Path(
                                pts_3d,
                                role=parent.role,
                                recipe=fill_rec,
                                feature_id=f"{parent.feature_id}_gapfill_{g_i}",
                                layer=parent.layer,
                                closed=False,
                            )
                        )
                    if fill_paths:
                        inserted_after[n_idx] = fill_paths

        new_nodes: list[Any] = []
        for idx, node in enumerate(self.nodes):
            if idx in updated_nodes:
                new_nodes.append(updated_nodes[idx])
                if idx in inserted_after:
                    new_nodes.extend(inserted_after[idx])
            else:
                new_nodes.append(copy.deepcopy(node))

        return Program(
            nodes=new_nodes,
            machine=self.machine._clone(),
            keepouts=copy.deepcopy(self.keepouts),
            metadata=dict(self.metadata),
            preamble_raw=self.preamble_raw,
            epilogue_raw=self.epilogue_raw,
        )

    def to_dict(self) -> dict[str, Any]:
        ir_nodes: list[dict[str, Any]] = []
        for node in self.nodes:
            if hasattr(node, "to_ir_node"):
                ir_nodes.append(node.to_ir_node())
            elif isinstance(node, dict):
                ir_nodes.append(node)
            else:
                raise TypeError(f"Unsupported IR node in Program: {node!r}")

        keepout_dicts = [
            k.to_dict() if isinstance(k, KeepOut) else copy.deepcopy(k)
            for k in self.keepouts
        ]
        out: dict[str, Any] = {
            "nodes": ir_nodes,
            "machine": self.machine.to_dict(),
            "keepout_zones": keepout_dicts,
            "metadata": dict(self.metadata),
        }
        if self.preamble_raw is not None:
            out["preamble_raw"] = self.preamble_raw
        if self.epilogue_raw is not None:
            out["epilogue_raw"] = self.epilogue_raw
        return out

    def to_json(self, indent: int | None = None) -> str:
        return json.dumps(self.to_dict(), indent=indent)

    def insert_pause(self, z: float, message: str | None = None) -> Program:
        """Insert a verified mid-print pause at the first layer transition with Z >= ``z`` mm."""
        paused_json, _idx = _native.insert_pause_at_z_json(
            self.to_json(), float(z), message
        )
        return Program._from_dict(json.loads(paused_json))

    def compile(
        self,
        *,
        bricklayers: bool = False,
        reverse_overhangs: bool = False,
        spiral_z_hop: bool = False,
        auto_fan: bool = False,
        **options: Any,
    ) -> Compiled:
        merged = dict(options)
        if bricklayers:
            merged["enable_bricklayers"] = True
        if reverse_overhangs:
            merged["enable_reverse_overhangs"] = True
        if spiral_z_hop:
            merged["spiral_z_hop"] = True
        if auto_fan:
            merged["enable_parametric_fan"] = True
        opts_json = _build_compile_options_json(merged)
        raw = _native.compile_program_json(self.to_json(), opts_json)
        return Compiled(json.loads(raw), raw, program=self)

    def verify(
        self,
        compiled: Compiled | None = None,
        target: TargetGeometry | dict[str, Any] | None = None,
        stress_field: dict[str, Any] | None = None,
    ) -> Report:
        compiled_json = None if compiled is None else compiled.to_json()
        raw = _native.verify_program_json(
            self.to_json(),
            compiled_json,
            _target_to_json(target),
            _stress_to_json(stress_field),
        )
        return Report(json.loads(raw))

    def __repr__(self) -> str:
        return f"Program(nodes={len(self.nodes)}, machine={self.machine.name!r})"


# ---------------------------------------------------------------------------
# Raw G-code checker
# ---------------------------------------------------------------------------


def check_gcode(gcode_text: str, machine: Machine | None = None) -> dict[str, Any]:
    """Lift, physically verify, and raw-audit any G-code string in milliseconds."""
    m = machine if machine is not None else Machine.a1_mini()
    data = json.loads(_native.check_gcode_json(str(gcode_text), m.to_json()))
    if isinstance(data, dict) and "report" in data and "ok" not in data:
        rep = data["report"]
        if isinstance(rep, dict):
            data.setdefault("ok", rep.get("ok"))
            data.setdefault("errors", rep.get("errors", []))
            data.setdefault("warnings", rep.get("warnings", []))
            data.setdefault("metrics", rep.get("metrics", {}))
            data.setdefault("kinematics", rep.get("kinematics", {}))
    return data


# ---------------------------------------------------------------------------
# Gym-style Evaluation & Defect Attribution Environment
# ---------------------------------------------------------------------------


class Env:
    """Gym-style verification, reward shaping, and 3D defect attribution environment."""

    def __init__(
        self,
        name: str,
        description: str = "",
        weights: dict[str, float] | None = None,
        require_zero_travels: bool = False,
        require_keepout_clean: bool = True,
        require_pause: bool = False,
        target: TargetGeometry | dict[str, Any] | None = None,
        stress_field: dict[str, Any] | None = None,
    ) -> None:
        self.name = str(name)
        self.description = str(description)
        self.weights = (
            dict(_DEFAULT_ENV_WEIGHTS)
            if weights is None
            else {str(k): float(v) for k, v in weights.items()}
        )
        self.require_zero_travels = bool(require_zero_travels)
        self.require_keepout_clean = bool(require_keepout_clean)
        self.require_pause = bool(require_pause)
        self.target = target
        self.stress_field = stress_field

    def to_spec_dict(self) -> dict[str, Any]:
        target_dict = (
            self.target.to_dict()
            if isinstance(self.target, TargetGeometry)
            else copy.deepcopy(self.target)
        )
        return {
            "name": self.name,
            "description": self.description,
            "weights": dict(self.weights),
            "require_zero_travels": self.require_zero_travels,
            "require_keepout_clean": self.require_keepout_clean,
            "require_pause": self.require_pause,
            "target_geometry": target_dict,
            "stress_field": copy.deepcopy(self.stress_field),
        }

    def to_spec_json(self) -> str:
        return json.dumps(self.to_spec_dict())

    def evaluate(self, program: Program, **compile_options: Any) -> StepResult:
        opts_json = _build_compile_options_json(compile_options)
        raw = _native.evaluate_env_json(
            self.to_spec_json(), program.to_json(), opts_json
        )
        data = json.loads(raw)
        compiled_dict = data["compiled"]
        rep = Report(data["report"])
        return StepResult(
            reward=float(data["reward"]),
            breakdown={str(k): float(v) for k, v in data["breakdown"].items()},
            report=rep,
            compiled=Compiled(
                compiled_dict,
                json.dumps(compiled_dict),
                program=program,
                report=rep,
            ),
        )

    def attribute_defect(
        self,
        program: Program,
        xyz: Sequence[float],
        defect_type: str,
        compiled: Compiled | None = None,
        description: str = "",
    ) -> dict[str, Any]:
        defect = {
            "location_xyz": _to_vec3(xyz),
            "defect_type": str(defect_type),
            "description": str(description),
        }
        compiled_json = None if compiled is None else compiled.to_json()
        raw = _native.attribute_defect_json(
            self.to_spec_json(),
            program.to_json(),
            json.dumps(defect),
            compiled_json,
        )
        return json.loads(raw)
