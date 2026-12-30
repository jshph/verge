#!/usr/bin/env python3
"""Variable-width non-planar vase example using PathCraft.

Demonstrates per-segment line-width modulation (inspired by DefeXtiles / textured
extrusion), smooth non-planar Z deformation with automatic layer-height recomputation,
the ``Contract.airtight()`` verification contract, and offline 3D HTML preview.

Usage:
    python3 examples/python/02_variable_width_defextiles_vase.py
"""

from __future__ import annotations

import math
import tempfile
from pathlib import Path

import pathcraft as pc


def main() -> None:
    machine = pc.Machine.a1_mini()
    recipe = machine.default_recipe(
        line_width=0.44,
        layer_height=0.20,
        print_speed=45.0,
        scarf_seam_length=8.0,
    )

    n_layers = 30
    layer_h = 0.20
    paths: list[pc.Path] = []

    for layer in range(n_layers):
        z = (layer + 1) * layer_h
        t = layer / max(1, n_layers - 1)
        # Gentle organic vase radius profile (18 mm -> 23 mm -> 19 mm)
        radius = 20.0 + 3.0 * math.sin(math.pi * t) - 1.5 * math.cos(2.0 * math.pi * t)
        ring = pc.Region.circle(radius, n=72)

        path = ring.to_path(
            z=z,
            role="outer_wall",
            recipe=recipe,
            feature_id=f"vase_layer_{layer}",
            layer=layer,
            closed=True,
            contracts=[pc.Contract.airtight()],
        )

        # Modulate bead width around the circumference & height (staying within 0.4 mm nozzle limits)
        phase = 0.35 * layer
        path = path.modulate_width(
            lambda x, y, _z, ph=phase: 0.48 + 0.14 * math.sin(8.0 * math.atan2(y, x) + ph)
        )
        paths.append(path)

    # Apply a smooth non-planar wave that ramps in above layer 0 so bed adhesion stays flat
    vase = pc.Program(paths, machine=machine).deform_z(
        lambda x, y, z: z + 0.35 * min(1.0, max(0.0, (z - 0.20) / 1.60)) * math.sin(4.0 * math.atan2(y, x)),
        auto_layer_height=True,
        max_seg_len=1.0,
    )

    compiled = vase.compile()
    report = vase.verify(compiled)
    print(report.summary())
    assert report.ok, f"Verification failed: {report.errors}"

    out_dir = Path(tempfile.gettempdir()) / "pathcraft_examples"
    out_dir.mkdir(parents=True, exist_ok=True)
    out_gcode = out_dir / "02_variable_width_vase.gcode"
    out_html = out_dir / "02_variable_width_vase.html"
    compiled.save(out_gcode)
    compiled.preview(out_html, report=report, title="Variable-Width Non-Planar Vase")
    print(f"Wrote G-code:  {out_gcode}")
    print(f"Wrote preview: {out_html}")


if __name__ == "__main__":
    main()
