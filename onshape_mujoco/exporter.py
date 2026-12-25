"""Coordinate Onshape parsing and MJCF writing."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

from .mjcf import validate_xml, write_mjcf
from .onshape import ExportError, ExportModel, MateType, parse_model


def export_model(
    assembly_path: Path,
    metadata_path: Path,
    geometry_zip: Path,
    output_xml: Path,
    mesh_scale: float = 1.0,
) -> dict[str, Any]:
    """Convert Onshape files to an intermediate model, then write MJCF."""
    if not math.isfinite(mesh_scale) or mesh_scale <= 0:
        raise ExportError("Mesh scale must be a finite value greater than zero.")
    model = parse_model(assembly_path, metadata_path, geometry_zip)
    report = write_mjcf(model, output_xml, mesh_scale)
    report_path = output_xml.with_suffix(".report.json")
    report_path.write_text(
        json.dumps(report, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    return report


__all__ = [
    "ExportError",
    "ExportModel",
    "MateType",
    "export_model",
    "parse_model",
    "validate_xml",
    "write_mjcf",
]
