"""Write the intermediate model as MuJoCo MJCF."""

from __future__ import annotations

import math
import re
import shutil
import zipfile
from collections import defaultdict
from pathlib import Path
from typing import Any
from xml.etree import ElementTree as ET

import numpy as np

from .mathhelpers import inverse_rigid_transform, quaternion_from_matrix
from .onshape import Asset, ExportError, ExportModel, Mate, MateType


def _fmt(values: tuple[float, ...] | list[float] | np.ndarray) -> str:
    return " ".join(f"{value:.12g}" for value in values)


def _safe_token(value: str) -> str:
    token = re.sub(r"[^A-Za-z0-9_]+", "_", value).strip("_")
    return token or "item"


def _joint_attributes(mate: Mate, occurrence_key: str) -> dict[str, str] | None:
    if mate.mate_type is MateType.FASTENED or mate.joint is None:
        return None
    joint = mate.joint
    attributes = {
        "name": f"joint_{_safe_token(mate.name)}_{occurrence_key}",
        "type": joint.joint_type,
        "pos": _fmt(joint.position),
        "axis": _fmt(joint.axis),
    }
    if joint.limits is not None:
        attributes["limited"] = "true"
        attributes["range"] = _fmt(joint.limits)
    else:
        attributes["limited"] = "false"
    return attributes


def write_mjcf(
    model_data: ExportModel,
    output_xml: Path,
    mesh_scale: float = 1.0,
) -> dict[str, Any]:
    """Write MJCF and copy its mesh assets from the source geometry ZIP."""
    if not math.isfinite(mesh_scale) or mesh_scale <= 0:
        raise ExportError("Mesh scale must be a finite value greater than zero.")

    occurrences = model_data.occurrences
    model = ET.Element("mujoco", {"model": "onshape_export"})
    ET.SubElement(model, "compiler", {"angle": "radian", "meshdir": "."})
    ET.SubElement(model, "option", {"gravity": "0 0 -9.81"})
    asset_element = ET.SubElement(model, "asset")
    material_names: dict[str, tuple[float, float, float, float]] = {}
    inertia_warnings: set[str] = set()
    used_assets: dict[str, Asset] = {}
    for occurrence in occurrences:
        if occurrence.asset:
            used_assets[occurrence.asset.mesh_name] = occurrence.asset
            entry = occurrence.asset
            if entry.material_name and entry.rgba is not None:
                material_names[entry.material_name] = entry.rgba

    for mesh_name in sorted(used_assets):
        ET.SubElement(
            asset_element,
            "mesh",
            {
                "name": mesh_name,
                "file": f"assets/{mesh_name}.stl",
                "scale": _fmt((mesh_scale, mesh_scale, mesh_scale)),
            },
        )

    for material_name in sorted(material_names):
        ET.SubElement(
            asset_element,
            "material",
            {
                "name": material_name,
                "rgba": _fmt(material_names[material_name]),
                "specular": "0.2",
                "shininess": "0.2",
            },
        )

    worldbody = ET.SubElement(model, "worldbody")
    occurrence_map = {item.key: item for item in occurrences}
    children: dict[str | None, list[str]] = defaultdict(list)
    for occurrence in occurrences:
        parent_key = model_data.parent_of.get(occurrence.key)
        if parent_key not in occurrence_map:
            parent_key = None
        children[parent_key].append(occurrence.key)
    for values in children.values():
        values.sort()

    def add_body(parent_xml: ET.Element, key: str, parent_transform: np.ndarray | None) -> None:
        occurrence = occurrence_map[key]
        global_transform = occurrence.transform
        local_transform = (
            inverse_rigid_transform(parent_transform) @ global_transform
            if parent_transform is not None
            else global_transform
        )
        body = ET.SubElement(
            parent_xml,
            "body",
            {
                "name": key,
                "pos": _fmt(local_transform[:3, 3]),
                "quat": _fmt(quaternion_from_matrix(local_transform)),
            },
        )
        mate = model_data.mate_for_child.get(key)
        if mate is not None and mate.mate_type is not MateType.FASTENED:
            joint_attributes = _joint_attributes(mate, key)
            if joint_attributes is not None:
                ET.SubElement(body, "joint", joint_attributes)
            else:
                model_data.warnings.append(
                    f"Mate '{mate.name}' was exported as a fixed attachment because "
                    "the part has no usable mass or connector data."
                )
        asset = occurrence.asset
        if asset is not None:
            attributes = {
                "name": "geom_" + key,
                "type": "mesh",
                "mesh": asset.mesh_name,
                "contype": "0",
                "conaffinity": "0",
                "mass": f"{asset.mass:.12g}" if asset.mass is not None else "0",
                "density": "0",
            }
            if asset.material_name:
                attributes["material"] = asset.material_name
            ET.SubElement(body, "geom", attributes)
            if asset.mass is not None and asset.mesh_name not in inertia_warnings:
                inertia_warnings.add(asset.mesh_name)
                model_data.warnings.append(
                    f"Inertia for part '{asset.name}' uses MuJoCo's "
                    "uniform mesh density assumption with the source mass."
                )
        for child_key in children.get(key, []):
            add_body(body, child_key, global_transform)

    for root_key in children.get(None, []):
        add_body(worldbody, root_key, None)

    ET.indent(model, space="  ")
    output_xml.parent.mkdir(parents=True, exist_ok=True)
    assets_dir = output_xml.parent / "assets"
    assets_dir.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(model_data.geometry_zip) as archive:
        for mesh_name, asset in sorted(used_assets.items()):
            if asset.archive_member is None:
                continue
            destination = assets_dir / f"{mesh_name}.stl"
            with archive.open(asset.archive_member) as source, destination.open("wb") as target:
                shutil.copyfileobj(source, target)
    ET.ElementTree(model).write(output_xml, encoding="utf-8", xml_declaration=True)

    return {
        "model": output_xml.name,
        "occurrences_exported": len(occurrences),
        "unique_meshes": len(used_assets),
        "joints_exported": sum(1 for element in model.iter("joint")),
        "warnings": model_data.warnings,
    }


def validate_xml(xml_path: Path) -> None:
    """Check XML syntax and that every mesh reference has a local file."""
    try:
        root = ET.parse(xml_path).getroot()
    except (OSError, ET.ParseError) as exc:
        raise ExportError(f"Generated MJCF is not valid XML: {exc}") from exc
    if root.tag != "mujoco":
        raise ExportError("Generated XML root element is not mujoco.")
    for mesh in root.findall("./asset/mesh"):
        mesh_file = mesh.get("file")
        if not mesh_file:
            raise ExportError(f"Mesh '{mesh.get('name', '')}' has no file path.")
        path = (xml_path.parent / mesh_file).resolve()
        if not path.is_file():
            raise ExportError(f"Mesh file does not exist: '{path}'.")
    try:
        import mujoco  # type: ignore[import-not-found]
    except ImportError:
        return
    try:
        mujoco.MjModel.from_xml_path(str(xml_path))
    except Exception as exc:  # MuJoCo exposes several compile error types.
        raise ExportError(f"MuJoCo could not compile the model: {exc}") from exc
