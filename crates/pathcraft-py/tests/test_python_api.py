"""End-to-end tests for PathCraft's Python API backed by the native Rust kernel."""

from __future__ import annotations

import math
from pathlib import Path as FsPath

import pytest

import pathcraft as pc


def test_agent_invents_twisted_defextiles_airtight_vase_in_15_lines() -> None:
    """An agent invents a 12-layer twisted vase: airtight scarfed lower half,
    DefeXtiles under-extruded middle band, and normal top lip — compiled & verified in ms.
    """
    nodes = []
    for layer in range(12):
        z = (layer + 1) * 0.20
        twist = layer * 0.08
        pts = [
            (
                (18.0 + 1.5 * math.cos(5 * (a + twist))) * math.cos(a),
                (18.0 + 1.5 * math.cos(5 * (a + twist))) * math.sin(a),
                z,
            )
            for a in (2.0 * math.pi * i / 60 for i in range(60))
        ]
        if layer < 6:
            recipe = pc.Recipe(scarf_seam_length=4.0, wipe_distance=1.5, print_speed=45.0)
            contracts = [pc.Contract.airtight()]
        elif layer < 9:
            recipe = pc.Recipe(flow_ratio=0.35, line_width=0.22, print_speed=50.0)
            contracts = [pc.Contract.intentional_under_extrusion(min_flow_ratio=0.30)]
        else:
            recipe = pc.Recipe(scarf_seam_length=3.0, print_speed=45.0)
            contracts = []
        nodes.append(
            pc.Path(
                pts,
                role="outer_wall",
                recipe=recipe,
                feature_id=f"vase_band_{layer // 3}",
                layer=layer,
                closed=True,
                contracts=contracts,
            )
        )

    prog = pc.Program(nodes, machine=pc.Machine.a1_mini())
    compiled = prog.compile()
    report = prog.verify(compiled)

    assert report.ok, report.summary()
    assert len(report.errors) == 0
    assert compiled.stats["scarf_seams"] >= 6
    assert "G90" in compiled.gcode and "M83" in compiled.gcode


def test_auto_layer_height_nonplanar_deform_z() -> None:
    """Flat multi-layer stack deformed by a smooth non-planar cosine wave with
    automatic per-segment layer_height recomputation and zero shroud collisions.
    """
    nodes = []
    xs = [-20.0 + 40.0 * i / 40 for i in range(41)]
    for layer in range(8):
        z = (layer + 1) * 0.20
        for row_idx, y in enumerate((-4.0, -3.58, -3.16, -2.74)):
            row_xs = xs if row_idx % 2 == 0 else list(reversed(xs))
            pts = [(x, y, z) for x in row_xs]
            nodes.append(
                pc.Path(
                    pts,
                    role="outer_wall" if row_idx in (0, 3) else "infill",
                    recipe=pc.Recipe(line_width=0.42, layer_height=0.20, print_speed=45.0),
                    feature_id="nonplanar_beam",
                    layer=layer,
                )
            )

    flat = pc.Program(nodes, machine=pc.Machine.a1_mini())
    curved = flat.deform_z(
        lambda x, y, z: z + 0.9 * (z / 1.6) * math.cos(x / 20.0),
        auto_layer_height=True,
    )

    # Confirm per-segment layer heights were automatically recomputed and vary spatially
    first_lh = curved.nodes[0].recipe.layer_height
    assert isinstance(first_lh, list)
    assert max(first_lh) > min(first_lh) + 0.01

    compiled = curved.compile()
    report = curved.verify(compiled)

    assert report.ok, report.summary()
    assert report.metrics["collision_count"] == 0


def test_concave_dumbbell_and_fermat_spiral_from_python() -> None:
    """Concave dumbbell offset splits cleanly into 2 islands; Fermat spiral prints with 0 travels."""
    dumbbell = pc.Region(
        [
            (-20.0, -6.0),
            (-6.0, -6.0),
            (-6.0, -1.5),
            (6.0, -1.5),
            (6.0, -6.0),
            (20.0, -6.0),
            (20.0, 6.0),
            (6.0, 6.0),
            (6.0, 1.5),
            (-6.0, 1.5),
            (-6.0, 6.0),
            (-20.0, 6.0),
            (-20.0, -6.0),
        ]
    )
    islands = dumbbell.offset(-2.5)
    assert len(islands) == 2

    spiral_pts = pc.Region.fermat_spiral(r=12.0, spacing=0.45, z=0.20)
    assert len(spiral_pts) > 20

    prog = pc.Program(
        [
            pc.Path(
                spiral_pts,
                role="infill",
                recipe=pc.Recipe(line_width=0.45, layer_height=0.20, print_speed=50.0),
                feature_id="fermat_disk",
                layer=0,
            )
        ],
        machine=pc.Machine.a1_mini(),
    )
    compiled = prog.compile()
    report = prog.verify(compiled)

    assert report.ok, report.summary()
    assert report.metrics["travel_count"] == 0


def test_check_real_gcoordinator_gcode_from_python() -> None:
    """Lifts + verifies real G-code (if present) and catches M82 retraction feedrate bugs."""
    machine = pc.Machine.a1_mini()

    # 1. Valid M82 G-code passes (centered on A1 mini bed at X90 Y90, clear of front-left cutter)
    valid_m82 = "\n".join(
        [
            "G90",
            "M82",
            "G92 E0",
            "G0 X70.0 Y90.0 Z0.2 F3000",
            "G1 X90.0 Y90.0 E1.0 F1800",
            "G1 E0.2 F1800",
            "G0 X95.0 Y90.0 F6000",
            "G1 E1.0 F1800",
            "G1 X115.0 Y90.0 E2.0 F1800",
        ]
    )
    valid_res = pc.check_gcode(valid_m82, machine=machine)
    assert valid_res["ok"] is True, valid_res

    # 2. Broken M82 G-code with F15000 retraction feedrate bug fails
    broken_m82 = "\n".join(
        [
            "G90",
            "M82",
            "G92 E0",
            "G0 X0.0 Y0.0 Z0.2 F3000",
            "G1 X20.0 Y0.0 E1.0 F1800",
            "G1 E0.2 F15000",
        ]
    )
    broken_res = pc.check_gcode(broken_m82, machine=machine)
    assert broken_res["ok"] is False
    assert any(
        err.get("code") == "retraction_feedrate_bug" for err in broken_res["errors"]
    )

    # 3. Real gcoordinator golden G-code (skip if absent in standalone checkouts)
    here = FsPath(__file__).resolve()
    golden = next(
        (
            base / "gcoordinator" / "tests" / "golden" / "plate_with_hole.gcode"
            for base in (here.parents[4], here.parents[3])
            if (base / "gcoordinator" / "tests" / "golden" / "plate_with_hole.gcode").is_file()
        ),
        None,
    )
    if golden is not None:
        golden_res = pc.check_gcode(golden.read_text(encoding="utf-8"), machine=pc.Machine.p1s())
        assert "ok" in golden_res
        assert "metrics" in golden_res


def test_env_evaluate_and_defect_attribution_from_python() -> None:
    """Runs Env.evaluate and Env.attribute_defect end-to-end from Python."""
    box = pc.Region.rect(24.0, 24.0)
    nodes = [
        box.to_path(
            z=(layer + 1) * 0.20,
            role="outer_wall",
            recipe=pc.Recipe(wipe_distance=1.5, scarf_seam_length=3.0, print_speed=50.0),
            feature_id="outer_shell",
            layer=layer,
            closed=True,
        )
        for layer in range(4)
    ]
    prog = pc.Program(nodes, machine=pc.Machine.a1_mini())

    env = pc.Env(
        name="python_api_smoke",
        description="Evaluate a clean 4-layer shell and attribute a seam defect.",
        stress_field=pc.StressField.uniform(1.0, 0.0, 0.0),
    )

    step = env.evaluate(prog)
    assert step.report.ok, step.report.summary()
    assert step.reward > 50.0
    assert "safety" in step.breakdown and step.breakdown["safety"] == pytest.approx(100.0)

    attr = env.attribute_defect(
        prog,
        xyz=(12.0, -12.0, 0.60),
        defect_type="seam_blob",
        compiled=step.compiled,
        description="Visible seam blob on front-right corner",
    )
    assert attr["feature_id"] == "outer_shell"
    assert attr["role"] == "outer_wall"
    assert attr["distance_mm"] is not None and attr["distance_mm"] < 1.0
    assert len(attr["gcode_lines"]) > 0
    assert "scarf_seam_length" in attr["suggested_knobs"]
