"""Coordinate Onshape parsing and MJCF writing."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

from .config import ExportConfig
from .ir import write_ir
from .mjcf import validate_xml, write_mjcf
from .onshape import ExportError, ExportModel, MateType, parse_model


def export_model(
    assembly_path: Path,
    metadata_path: Path,
    geometry_zip: Path,
    output_xml: Path,
    mesh_scale: float = 1.0,
    config_path: Path | None = None,
    export_hidden: bool | None = None,
    root_bodies_static: bool | None = None,
    ir_path: Path | None = None,
) -> dict[str, Any]:
    """Convert Onshape files to an intermediate model, then write MJCF."""
    if not math.isfinite(mesh_scale) or mesh_scale <= 0:
        raise ExportError("Mesh scale must be a finite value greater than zero.")
    if config_path is not None and (
        export_hidden is None or root_bodies_static is None
    ):
        config = ExportConfig.load(config_path)
        if export_hidden is None:
            export_hidden = config.export_hidden
        if root_bodies_static is None:
            root_bodies_static = config.root_bodies_static
    if export_hidden is None:
        export_hidden = True
    if root_bodies_static is None:
        root_bodies_static = False
    model = parse_model(
        assembly_path,
        metadata_path,
        geometry_zip,
        export_hidden=export_hidden,
    )
    if ir_path is not None:
        write_ir(model, ir_path)
    report = write_mjcf(
        model,
        output_xml,
        mesh_scale,
        root_bodies_static=root_bodies_static,
    )
    report_path = output_xml.with_suffix(".report.json")
    report_path.write_text(
        json.dumps(report, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    return report


__all__ = [
    "ExportConfig",
    "ExportError",
    "ExportModel",
    "MateType",
    "export_model",
    "parse_model",
    "validate_xml",
    "write_ir",
    "write_mjcf",
]
