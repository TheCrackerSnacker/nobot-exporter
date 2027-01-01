"""Write the intermediate model as MuJoCo MJCF."""

from __future__ import annotations

import math
import re
import shutil
import struct
import zipfile
from collections import defaultdict
from pathlib import Path
from typing import Any
from xml.etree import ElementTree as ET

import numpy as np

from .mathhelpers import inverse_rigid_transform, quaternion_from_matrix
from .onshape import Asset, ExportError, ExportModel, Mate, MateType, Occurrence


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
    root_bodies_static: bool = False,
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

    subtree_mass_memo: dict[str, bool] = {}

    def subtree_has_source_mass(key: str) -> bool:
        known = subtree_mass_memo.get(key)
        if known is not None:
            return known
        occurrence = occurrence_map[key]
        has_mass = occurrence.asset is not None and occurrence.asset.mass is not None
        if not has_mass:
            has_mass = any(subtree_has_source_mass(child) for child in children.get(key, []))
        subtree_mass_memo[key] = has_mass
        return has_mass

    missing_mass_assets: dict[str, dict[str, str]] = {}
    missing_inertia_assets: dict[str, dict[str, str]] = {}
    source_inertia_assets: dict[str, dict[str, str]] = {}
    static_roots_without_mass: list[str] = []

    for occurrence in occurrences:
        asset = occurrence.asset
        if asset is None:
            continue
        identity = (
            f"{asset.identity.document_id}/{asset.identity.element_id}/"
            f"{asset.identity.part_id}/{asset.identity.configuration}"
        )
        if asset.mass is None:
            missing_mass_assets[asset.mesh_name] = {
                "identity": identity,
                "part": asset.name,
            }
        if asset.inertia is None:
            missing_inertia_assets[asset.mesh_name] = {
                "identity": identity,
                "part": asset.name,
            }
        else:
            source_inertia_assets[asset.mesh_name] = {
                "identity": identity,
                "part": asset.name,
            }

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
        asset = occurrence.asset
        if parent_transform is None and not root_bodies_static:
            if subtree_has_source_mass(key):
                ET.SubElement(body, "freejoint")
            else:
                static_roots_without_mass.append(key)
                model_data.warnings.append(
                    f"Root body '{key}' has no source mass in its subtree; its free joint "
                    "was omitted and it is exported static instead of inventing mass."
                )
        mate = model_data.mate_for_child.get(key)
        if mate is not None and mate.mate_type is not MateType.FASTENED:
            if asset is not None and asset.mass is None:
                model_data.warnings.append(
                    f"Joint for mate '{mate.name}' on body '{key}' was omitted because "
                    f"part '{asset.name}' has no source mass; it is exported as a fixed attachment."
                )
            else:
                joint_attributes = _joint_attributes(mate, key)
                if joint_attributes is not None:
                    ET.SubElement(body, "joint", joint_attributes)
                else:
                    model_data.warnings.append(
                        f"Mate '{mate.name}' was exported as a fixed attachment because "
                        "the mate has no usable connector data."
                    )
        if asset is not None:
            if asset.inertia is not None and asset.mass is not None:
                ET.SubElement(
                    body,
                    "inertial",
                    {
                        "pos": _fmt(asset.center_of_mass or (0.0, 0.0, 0.0)),
                        "mass": f"{asset.mass:.12g}",
                        "fullinertia": _fmt(asset.inertia),
                    },
                )
                geom_mass = 0.0
            elif asset.mass is not None:
                geom_mass = asset.mass
            else:
                geom_mass = 0.0
            attributes = {
                "name": "geom_" + key,
                "type": "mesh",
                "mesh": asset.mesh_name,
                "contype": "0",
                "conaffinity": "0",
                "mass": f"{geom_mass:.12g}",
                "density": "0",
            }
            if asset.material_name:
                attributes["material"] = asset.material_name
            ET.SubElement(body, "geom", attributes)
            if asset.mesh_name not in inertia_warnings:
                inertia_warnings.add(asset.mesh_name)
                if asset.mass is None:
                    model_data.warnings.append(
                        f"Source mass is missing for part '{asset.name}'; "
                        "its geometry is exported massless."
                    )
                elif asset.inertia is None:
                    model_data.warnings.append(
                        f"Source inertia is missing for part '{asset.name}'; MuJoCo approximates "
                        "inertia from mesh geometry and the source mass."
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
    scene_path = write_scene(model_data, output_xml, mesh_scale)

    return {
        "model": output_xml.name,
        "scene": scene_path.name,
        "occurrences_exported": len(occurrences),
        "unique_meshes": len(used_assets),
        "joints_exported": sum(1 for element in model.iter("joint")),
        "missing_mass": [missing_mass_assets[key] for key in sorted(missing_mass_assets)],
        "missing_inertia": [missing_inertia_assets[key] for key in sorted(missing_inertia_assets)],
        "source_inertia": [source_inertia_assets[key] for key in sorted(source_inertia_assets)],
        "static_roots_without_mass": sorted(static_roots_without_mass),
        "warnings": model_data.warnings,
    }


def _stl_vertices(data: bytes, mesh_name: str) -> np.ndarray:
    if len(data) >= 84:
        triangle_count = struct.unpack_from("<I", data, 80)[0]
        if triangle_count and len(data) >= 84 + 50 * triangle_count:
            triangle_dtype = np.dtype(
                [
                    ("normal", "<f4", 3),
                    ("vertices", "<f4", (3, 3)),
                    ("attribute", "<u2"),
                ]
            )
            triangles = np.frombuffer(
                data,
                dtype=triangle_dtype,
                count=triangle_count,
                offset=84,
            )
            return triangles["vertices"].reshape(-1, 3).astype(np.float64)
    try:
        text = data.decode("utf-8")
    except UnicodeDecodeError as exc:
        raise ExportError(f"Mesh '{mesh_name}' is not a readable STL file.") from exc
    vertices: list[list[float]] = []
    for line in text.splitlines():
        fields = line.split()
        if len(fields) == 4 and fields[0] == "vertex":
            try:
                vertices.append([float(value) for value in fields[1:]])
            except ValueError as exc:
                raise ExportError(
                    f"Mesh '{mesh_name}' contains an invalid STL vertex."
                ) from exc
    if not vertices:
        raise ExportError(f"Mesh '{mesh_name}' contains no readable STL vertices.")
    return np.asarray(vertices, dtype=np.float64)


def _lowest_robot_z(model_data: ExportModel, mesh_scale: float) -> float:
    occurrences_by_member: dict[str, list[Occurrence]] = defaultdict(list)
    for occurrence in model_data.occurrences:
        if occurrence.asset is not None and occurrence.asset.archive_member is not None:
            occurrences_by_member[occurrence.asset.archive_member].append(occurrence)

    lowest_z: float | None = None
    with zipfile.ZipFile(model_data.geometry_zip) as archive:
        for member, occurrences in occurrences_by_member.items():
            mesh_name = str(occurrences[0].asset.mesh_name)
            vertices = _stl_vertices(archive.read(member), mesh_name)
            for occurrence in occurrences:
                coefficients = occurrence.transform[2, :3] * mesh_scale
                world_z = (
                    float(np.min(vertices @ coefficients)) + occurrence.transform[2, 3]
                )
                lowest_z = world_z if lowest_z is None else min(lowest_z, world_z)
    return 0.0 if lowest_z is None else lowest_z


def write_scene(
    model_data: ExportModel,
    model_xml: Path,
    mesh_scale: float = 1.0,
) -> Path:
    """Write a scene that includes the robot model and adds a supporting floor."""
    scene_name = (
        "scene.xml" if model_xml.name.lower() != "scene.xml" else "onshape_scene.xml"
    )
    scene_path = model_xml.with_name(scene_name)
    floor_z = _lowest_robot_z(model_data, mesh_scale)

    scene = ET.Element("mujoco", {"model": "onshape_scene"})
    ET.SubElement(scene, "include", {"file": model_xml.name})
    ET.SubElement(
        scene,
        "statistic",
        {"center": _fmt((0.0, 0.0, floor_z + 0.1)), "extent": "0.3"},
    )
    visual = ET.SubElement(scene, "visual")
    ET.SubElement(
        visual,
        "headlight",
        {
            "diffuse": "0.6 0.6 0.6",
            "ambient": "0.3 0.3 0.3",
            "specular": "0.1 0.1 0.1",
        },
    )
    ET.SubElement(visual, "rgba", {"haze": "0.15 0.25 0.35 1"})
    ET.SubElement(
        visual,
        "global",
        {"azimuth": "-130", "elevation": "-20", "offwidth": "1280", "offheight": "720"},
    )
    asset = ET.SubElement(scene, "asset")
    ET.SubElement(
        asset,
        "texture",
        {
            "type": "skybox",
            "builtin": "gradient",
            "rgb1": "0.3 0.5 0.7",
            "rgb2": "0 0 0",
            "width": "512",
            "height": "3072",
        },
    )
    ET.SubElement(
        asset,
        "texture",
        {
            "type": "2d",
            "name": "scene_groundplane",
            "builtin": "checker",
            "mark": "edge",
            "rgb1": "0.2 0.3 0.4",
            "rgb2": "0.1 0.2 0.3",
            "markrgb": "0.8 0.8 0.8",
            "width": "300",
            "height": "300",
        },
    )
    ET.SubElement(
        asset,
        "material",
        {
            "name": "scene_groundplane",
            "texture": "scene_groundplane",
            "texuniform": "true",
            "texrepeat": "5 5",
            "reflectance": "0.2",
        },
    )
    worldbody = ET.SubElement(scene, "worldbody")
    ET.SubElement(
        worldbody,
        "light",
        {
            "name": "scene_light",
            "pos": "0 0 1.5",
            "dir": "0 0 -1",
            "directional": "true",
        },
    )
    ET.SubElement(
        worldbody,
        "geom",
        {
            "name": "floor",
            "type": "plane",
            "size": "1.5 1.5 0.05",
            "pos": _fmt((0.0, 0.0, floor_z)),
            "material": "scene_groundplane",
        },
    )
    contact = ET.SubElement(scene, "contact")
    for occurrence in sorted(model_data.occurrences, key=lambda item: item.key):
        if occurrence.asset is not None:
            ET.SubElement(
                contact,
                "pair",
                {"geom1": "floor", "geom2": "geom_" + occurrence.key},
            )

    ET.indent(scene, space="  ")
    ET.ElementTree(scene).write(scene_path, encoding="utf-8", xml_declaration=True)
    return scene_path


def _validate_vector(element: ET.Element, attribute: str, size: int, label: str) -> None:
    raw = element.get(attribute)
    if raw is None:
        raise ExportError(f"{label} is missing attribute '{attribute}'.")
    try:
        values = [float(value) for value in raw.split()]
    except ValueError as exc:
        raise ExportError(f"{label} attribute '{attribute}' is not numeric.") from exc
    if len(values) != size or not all(math.isfinite(value) for value in values):
        raise ExportError(
            f"{label} attribute '{attribute}' must contain {size} finite numbers."
        )


def _validate_structure(root: ET.Element, xml_path: Path) -> None:
    mesh_names: set[str] = set()
    for mesh in root.findall("./asset/mesh"):
        name = str(mesh.get("name") or "")
        if not name:
            raise ExportError("A mesh asset has no name.")
        if name in mesh_names:
            raise ExportError(f"Duplicate mesh asset name: '{name}'.")
        mesh_names.add(name)
        mesh_file = mesh.get("file")
        if not mesh_file:
            raise ExportError(f"Mesh '{name}' has no file path.")
        path = (xml_path.parent / mesh_file).resolve()
        if not path.is_file():
            raise ExportError(f"Mesh file does not exist: '{path}'.")

    material_names: set[str] = set()
    for material in root.findall("./asset/material"):
        name = str(material.get("name") or "")
        if not name:
            raise ExportError("A material asset has no name.")
        if name in material_names:
            raise ExportError(f"Duplicate material asset name: '{name}'.")
        material_names.add(name)
        if material.get("rgba") is not None:
            _validate_vector(material, "rgba", 4, f"Material '{name}'")

    body_names: set[str] = set()
    for body in root.findall(".//body"):
        name = str(body.get("name") or "")
        if not name:
            continue
        if name in body_names:
            raise ExportError(f"Duplicate body name: '{name}'.")
        body_names.add(name)

    geom_names: set[str] = set()
    for geom in root.findall(".//geom"):
        name = str(geom.get("name") or "")
        if name:
            if name in geom_names:
                raise ExportError(f"Duplicate geom name: '{name}'.")
            geom_names.add(name)
        mesh_name = geom.get("mesh")
        if mesh_name is not None and mesh_name not in mesh_names:
            raise ExportError(
                f"Geom '{name}' references unknown mesh asset '{mesh_name}'."
            )
        if geom.get("mass") is not None:
            try:
                mass = float(str(geom.get("mass")))
            except ValueError as exc:
                raise ExportError(f"Geom '{name}' has a non-numeric mass.") from exc
            if not math.isfinite(mass) or mass < 0:
                raise ExportError(f"Geom '{name}' mass must be finite and non-negative.")

    for inertial in root.findall(".//inertial"):
        pos = inertial.get("pos")
        if pos is not None:
            _validate_vector(inertial, "pos", 3, "Inertial")
        mass_raw = inertial.get("mass")
        try:
            mass = float(str(mass_raw))
        except (TypeError, ValueError) as exc:
            raise ExportError("Inertial mass must be finite and positive.") from exc
        if not math.isfinite(mass) or mass <= 0:
            raise ExportError("Inertial mass must be finite and positive.")
        if inertial.get("fullinertia") is not None:
            _validate_vector(inertial, "fullinertia", 6, "Inertial")
            ixx, iyy, izz = (
                float(value) for value in str(inertial.get("fullinertia")).split()[:3]
            )
            if min(ixx, iyy, izz) <= 0:
                raise ExportError("Inertial fullinertia diagonal must be positive.")
            if ixx + iyy < izz or ixx + izz < iyy or iyy + izz < ixx:
                raise ExportError("Inertial fullinertia violates the triangle inequality.")
        elif inertial.get("diaginertia") is not None:
            _validate_vector(inertial, "diaginertia", 3, "Inertial")
            values = [float(value) for value in str(inertial.get("diaginertia")).split()]
            if min(values) <= 0:
                raise ExportError("Inertial diaginertia must be positive.")

    joint_names: set[str] = set()
    for joint in root.findall(".//joint"):
        name = str(joint.get("name") or "")
        if not name:
            raise ExportError("A joint has no name.")
        if name in joint_names:
            raise ExportError(f"Duplicate joint name: '{name}'.")
        joint_names.add(name)
        joint_type = joint.get("type")
        if joint_type not in {"hinge", "slide", "ball"}:
            raise ExportError(f"Joint '{name}' has unsupported type '{joint_type}'.")
        if joint_type in {"hinge", "slide"}:
            _validate_vector(joint, "axis", 3, f"Joint '{name}'")
            axis = [float(value) for value in str(joint.get("axis")).split()]
            if sum(value * value for value in axis) <= 1e-18:
                raise ExportError(f"Joint '{name}' has a zero axis.")
        if joint.get("pos") is not None:
            _validate_vector(joint, "pos", 3, f"Joint '{name}'")
        if joint.get("limited") == "true" or joint.get("range") is not None:
            _validate_vector(joint, "range", 2, f"Joint '{name}'")
            low, high = (float(value) for value in str(joint.get("range")).split())
            if low > high:
                raise ExportError(f"Joint '{name}' has a range with low > high.")
        elif joint.get("limited") not in (None, "false"):
            raise ExportError(f"Joint '{name}' has invalid 'limited' value.")

    for include in root.findall("./include"):
        include_file = include.get("file")
        if not include_file:
            raise ExportError("Scene include has no file path.")
        path = (xml_path.parent / include_file).resolve()
        if not path.is_file():
            raise ExportError(f"Included model does not exist: '{path}'.")


def validate_xml(xml_path: Path) -> None:
    """Check MJCF structure, assets, joints, limits, and that mesh files exist."""
    try:
        root = ET.parse(xml_path).getroot()
    except (OSError, ET.ParseError) as exc:
        raise ExportError(f"Generated MJCF is not valid XML: {exc}") from exc
    if root.tag != "mujoco":
        raise ExportError("Generated XML root element is not mujoco.")
    _validate_structure(root, xml_path)
    try:
        import mujoco  # type: ignore[import-not-found]
    except ImportError:
        return
    try:
        mujoco.MjModel.from_xml_path(str(xml_path))
    except Exception as exc:  # MuJoCo exposes several compile error types.
        raise ExportError(f"MuJoCo could not compile the model: {exc}") from exc
