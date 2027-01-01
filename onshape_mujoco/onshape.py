"""Convert Onshape data to an intermediate model."""

from __future__ import annotations

import hashlib
import json
import math
import re
import struct
import zipfile
from collections import defaultdict
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import Any

import numpy as np


NAME_PROPERTY = "57f3fb8efa3416c06701d60d"
MATERIAL_PROPERTY = "57f3fb8efa3416c06701d615"
COLOR_PROPERTY = "57f3fb8efa3416c06701d60c"
MASS_PROPERTY = "57f3fb8efa3416c06701d626"
CENTER_OF_MASS_PROPERTY = "57f3fb8efa3416c06701d627"
INERTIA_PROPERTY = "57f3fb8efa3416c06701d628"

STANDARD_CONTENT_RGBA = (137.0 / 255.0, 137.0 / 255.0, 137.0 / 255.0, 1.0)

class ExportError(Exception):
    """Raised when the input cannot produce a valid export."""


class MateType(str, Enum):
    FASTENED = "FASTENED"
    REVOLUTE = "REVOLUTE"
    SLIDER = "SLIDER"


@dataclass(frozen=True)
class Identity:
    document_id: str
    element_id: str
    part_id: str
    configuration: str
    microversion: str
    document_version: str = ""
    is_standard_content: bool = False

    @classmethod
    def from_data(cls, data: dict[str, Any]) -> "Identity":
        return cls(
            document_id=str(data.get("documentId") or ""),
            element_id=str(data.get("elementId") or ""),
            part_id=str(data.get("partId") or ""),
            configuration=str(data.get("fullConfiguration") or data.get("configuration") or "default"),
            microversion=str(data.get("documentMicroversion") or data.get("documentVersion") or ""),
            document_version=str(data.get("documentVersion") or ""),
            is_standard_content=bool(data.get("isStandardContent")),
        )

    def geometry_group(self) -> tuple[str, str, str]:
        return (self.document_id, self.element_id, self.part_id)


@dataclass
class Asset:
    identity: Identity
    name: str
    archive_member: str | None
    mesh_name: str
    material_name: str | None
    mass: float | None
    mass_source: str
    rgba: tuple[float, float, float, float] | None
    center_of_mass: tuple[float, float, float] | None = None
    inertia: tuple[float, float, float, float, float, float] | None = None
    inertia_source: str = "missing"
    geometry_sha256: str | None = None


@dataclass
class Occurrence:
    key: str
    transform: np.ndarray
    asset: Asset | None


@dataclass
class _SourceOccurrence:
    key: str
    path: tuple[str, ...]
    instance: dict[str, Any]
    transform: np.ndarray
    asset: Asset | None
    hidden: bool = False


@dataclass
class Joint:
    joint_type: str
    position: tuple[float, float, float]
    axis: tuple[float, float, float]
    limits: tuple[float, float] | None


@dataclass
class Mate:
    name: str
    mate_type: MateType
    parent: str
    child: str
    joint: Joint | None


@dataclass
class ExportModel:
    occurrences: list[Occurrence]
    parent_of: dict[str, str]
    mate_for_child: dict[str, Mate]
    geometry_zip: Path
    warnings: list[str]


def load_json(path: Path) -> dict[str, Any]:
    try:
        with path.open("r", encoding="utf-8") as stream:
            value = json.load(stream)
    except (OSError, json.JSONDecodeError) as exc:
        raise ExportError(f"Could not read JSON file '{path}': {exc}") from exc
    if not isinstance(value, dict):
        raise ExportError(f"Expected a JSON object in '{path}'.")
    return value


def _metadata_entries(metadata: dict[str, Any]) -> list[dict[str, Any]]:
    output: list[dict[str, Any]] = []

    def visit(entry: dict[str, Any]) -> None:
        output.append(entry)
        for child in entry.get("children", []):
            if isinstance(child, dict):
                visit(child)

    visit(metadata)
    return output


def _parse_json_value(value: Any) -> Any:
    if not isinstance(value, str):
        return value
    try:
        return json.loads(value)
    except json.JSONDecodeError:
        return value


def _property(metadata: dict[str, Any] | None, key: str) -> Any:
    if not metadata:
        return None
    return _parse_json_value(metadata.get("propertyIdToValue", {}).get(key))


def _mass(metadata: dict[str, Any] | None) -> float | None:
    value = _property(metadata, MASS_PROPERTY)
    if isinstance(value, dict):
        value = value.get("computed")
    try:
        mass = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(mass) or mass <= 0:
        return None
    return mass


def _property_override_vector(
    metadata: dict[str, Any] | None,
    key: str,
    count: int,
) -> tuple[float, ...] | None:
    """Read a numeric property from computed or override metadata payloads."""
    if not metadata:
        return None
    raw = metadata.get("propertyIdToValue", {}).get(key)
    value = _parse_json_value(raw)
    if isinstance(value, dict):
        if value.get("computed") is not None:
            value = value.get("computed")
        else:
            value = value.get("override")
    if not isinstance(value, (list, tuple)) or len(value) != count:
        return None
    try:
        values = tuple(float(item) for item in value)
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(item) for item in values):
        return None
    return values


def _source_inertia(
    metadata: dict[str, Any] | None,
) -> tuple[tuple[float, float, float] | None, tuple[float, float, float, float, float, float] | None]:
    """Return source COM and fullinertia components when metadata provides them."""
    if not metadata:
        return None, None
    raw = _property_override_vector(metadata, INERTIA_PROPERTY, 9)
    center = _property_override_vector(metadata, CENTER_OF_MASS_PROPERTY, 3)
    if raw is None or center is None:
        return None, None
    scale = max(abs(item) for item in raw)
    if scale <= 0:
        return None, None
    if (
        abs(raw[1] - raw[3]) > 1e-9 * scale
        or abs(raw[2] - raw[6]) > 1e-9 * scale
        or abs(raw[5] - raw[7]) > 1e-9 * scale
    ):
        return None, None
    ixx, iyy, izz = raw[0], raw[4], raw[8]
    if ixx <= 0 or iyy <= 0 or izz <= 0:
        return None, None
    tolerance = 1e-12 * scale
    if (
        ixx + iyy + tolerance < izz
        or ixx + izz + tolerance < iyy
        or iyy + izz + tolerance < ixx
    ):
        return None, None
    full_inertia = (ixx, iyy, izz, raw[1], raw[2], raw[5])
    return (center[0], center[1], center[2]), full_inertia


def _rgba(metadata: dict[str, Any] | None) -> tuple[float, float, float, float] | None:
    value = _property(metadata, COLOR_PROPERTY)
    if not isinstance(value, dict):
        return None
    color = value.get("color", value)
    if not isinstance(color, dict):
        return None
    try:
        return (
            float(color.get("red", 180)) / 255.0,
            float(color.get("green", 180)) / 255.0,
            float(color.get("blue", 180)) / 255.0,
            float(value.get("opacity", 255)) / 255.0,
        )
    except (TypeError, ValueError):
        return None


def _part_name(metadata: dict[str, Any] | None) -> str | None:
    value = _property(metadata, NAME_PROPERTY)
    return value.strip() if isinstance(value, str) and value.strip() else None


def _fmt(values: tuple[float, ...] | list[float]) -> str:
    return " ".join(f"{value:.12g}" for value in values)


def _instance_label(instance: dict[str, Any]) -> str:
    return re.sub(r"\s*<\d+>\s*$", "", str(instance.get("name") or "part"))


def _matrix(value: Any) -> np.ndarray:
    try:
        values = np.asarray(value, dtype=float)
    except (TypeError, ValueError):
        raise ExportError("An occurrence has an invalid transform.")
    if values.size != 16 or not np.isfinite(values).all():
        raise ExportError("An occurrence transform must contain 16 finite values.")
    matrix = values.reshape(4, 4)
    if np.any(np.abs(matrix[3] - (0, 0, 0, 1)) > 1e-7):
        raise ExportError("An occurrence transform has an invalid final row.")
    return matrix


def _archive_members(geometry_zip: Path) -> dict[str, str]:
    if not geometry_zip.is_file():
        raise ExportError(f"Geometry ZIP does not exist: '{geometry_zip}'.")
    try:
        with zipfile.ZipFile(geometry_zip) as archive:
            members: dict[str, str] = {}
            for name in archive.namelist():
                path = Path(name)
                if path.suffix.lower() != ".stl" or path.name.startswith("__MACOSX"):
                    continue
                if path.name in members:
                    raise ExportError(f"The ZIP has duplicate STL filenames: '{path.name}'.")
                members[path.name] = name
            return members
    except zipfile.BadZipFile as exc:
        raise ExportError(f"Geometry ZIP is not valid: '{geometry_zip}'.") from exc


def _validate_stl(member: str, payload: bytes) -> None:
    """Reject empty or structurally truncated STL members before matching them."""
    if not payload:
        raise ExportError(f"STL '{member}' in the geometry ZIP is empty.")
    if len(payload) >= 84:
        triangles = struct.unpack_from("<I", payload, 80)[0]
        if triangles > 0 and len(payload) == 84 + 50 * triangles:
            return
    stripped = payload.strip()
    if stripped[:5].lower() == b"solid" and b"endsolid" in stripped.lower():
        return
    raise ExportError(
        f"STL '{member}' in the geometry ZIP is not a valid binary or ASCII STL."
    )


def _identities(assembly: dict[str, Any]) -> list[Identity]:
    result: list[Identity] = []
    seen: set[Identity] = set()
    scopes = [assembly.get("rootAssembly", {})] + list(assembly.get("subAssemblies", []))
    for scope in scopes:
        for item in scope.get("instances", []):
            if item.get("type") != "Part" or item.get("suppressed"):
                continue
            identity = Identity.from_data(item)
            if identity.document_id and identity.element_id and identity not in seen:
                result.append(identity)
                seen.add(identity)
    return result


def _instance_numbers(assembly: dict[str, Any]) -> dict[Identity, int]:
    numbers: dict[Identity, int] = {}
    scopes = [assembly.get("rootAssembly", {})] + list(assembly.get("subAssemblies", []))
    for scope in scopes:
        for item in scope.get("instances", []):
            if item.get("type") != "Part" or item.get("suppressed"):
                continue
            match = re.search(r"<(\d+)>\s*$", str(item.get("name") or ""))
            if match is None:
                continue
            identity = Identity.from_data(item)
            number = int(match.group(1))
            if identity not in numbers or number < numbers[identity]:
                numbers[identity] = number
    return numbers


def _metadata_groups(metadata: dict[str, Any]) -> dict[tuple[str, str], list[dict[str, Any]]]:
    """Index part metadata globally by document/element, deduplicating identical entries."""
    groups: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
    seen: set[str] = set()
    for entry in _metadata_entries(metadata):
        info = entry.get("requestInfo", {})
        group = (
            str(info.get("documentId") or ""),
            str(info.get("elementId") or ""),
            str(info.get("partId") or ""),
        )
        if not all(group):
            continue
        canonical = json.dumps(entry, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
        if canonical in seen:
            continue
        seen.add(canonical)
        groups[(group[0], group[1])].append(entry)
    return groups


def _workspace_ids(assembly: dict[str, Any], metadata: dict[str, Any]) -> dict[str, str]:
    workspaces: dict[str, str] = {}
    scopes = [assembly.get("rootAssembly", {})] + list(assembly.get("subAssemblies", []))
    for scope in scopes:
        document_id = str(scope.get("documentId") or "")
        href = str(scope.get("metadataHref") or "")
        match = re.search(r"/w/([^/]+)/", href)
        if document_id and match:
            workspaces.setdefault(document_id, match.group(1))
    request_info = metadata.get("requestInfo", {})
    if request_info.get("wvmType") == "w" and request_info.get("wvmId"):
        document_id = str(request_info.get("documentId") or "")
        if document_id:
            workspaces.setdefault(document_id, str(request_info.get("wvmId")))
    return workspaces


def _metadata_version(entry: dict[str, Any]) -> tuple[str, str]:
    info = entry.get("requestInfo", {})
    return (str(info.get("wvmType") or ""), str(info.get("wvmId") or ""))


def _matches_identity_version(
    entry: dict[str, Any],
    identity: Identity,
    workspace_id: str | None,
) -> bool:
    wvm_type, wvm_id = _metadata_version(entry)
    if identity.document_version:
        return wvm_type == "v" and wvm_id == identity.document_version
    if wvm_type != "w":
        return False
    if workspace_id and wvm_id and wvm_id != workspace_id:
        return False
    return True


def _is_default_configuration(configuration: str) -> bool:
    if configuration.strip().lower() == "default":
        return True
    arguments = [part.strip() for part in configuration.split(";") if part.strip()]
    return len(arguments) == 1 and "=" in arguments[0] and (
        arguments[0].split("=", 1)[1].strip().lower() == "default"
    )


def _configuration_matches(identity_configuration: str, metadata_configuration: str) -> bool:
    if metadata_configuration == identity_configuration:
        return True
    return metadata_configuration == "default" and _is_default_configuration(identity_configuration)


def _select_metadata(
    candidates: list[dict[str, Any]],
    identity: Identity,
    workspace_id: str | None,
) -> tuple[dict[str, Any] | None, dict[str, Any] | None]:
    """Return entries for properties and mass, respecting version/config merging rules."""
    if not candidates:
        return None, None

    matching_part = [
        entry
        for entry in candidates
        if str(entry.get("requestInfo", {}).get("partId") or "") == identity.part_id
    ]
    pool = matching_part or candidates
    same_version = [
        entry
        for entry in pool
        if _matches_identity_version(entry, identity, workspace_id)
    ]
    if same_version:
        exact = [
            entry
            for entry in same_version
            if _configuration_matches(
                identity.configuration,
                str(entry.get("requestInfo", {}).get("apiConfig") or ""),
            )
        ]
        if exact:
            return exact[0], exact[0]
        # Missing configuration entries may share color/material with another
        # configuration of the same element and version, but not mass.
        return same_version[0], None

    # Keep older/exported metadata usable for color and material when there is
    # exactly one version available, while never borrowing its mass.
    versions = {_metadata_version(entry) for entry in pool}
    if len(versions) != 1:
        return None, None
    exact = [
        entry
        for entry in pool
        if _configuration_matches(
            identity.configuration,
            str(entry.get("requestInfo", {}).get("apiConfig") or ""),
        )
    ]
    return (exact[0] if exact else pool[0]), None


def _build_assets(
    assembly: dict[str, Any],
    metadata: dict[str, Any],
    geometry_zip: Path,
    warnings: list[str],
) -> tuple[dict[Identity, Asset], dict[str, str]]:
    members = _archive_members(geometry_zip)
    assembly_name = _part_name(metadata) or "Robot"
    metadata_groups = _metadata_groups(metadata)
    workspace_ids = _workspace_ids(assembly, metadata)

    scopes = [assembly.get("rootAssembly", {})] + list(assembly.get("subAssemblies", []))
    instance_labels: dict[Identity, str] = {}
    for scope in scopes:
        for instance in scope.get("instances", []):
            if instance.get("type") != "Part" or instance.get("suppressed"):
                continue
            identity = Identity.from_data(instance)
            instance_labels.setdefault(identity, _instance_label(instance))

    identities = _identities(assembly)
    instance_numbers = _instance_numbers(assembly)
    grouped: dict[str, list[Identity]] = defaultdict(list)
    property_metadata: dict[Identity, dict[str, Any] | None] = {}
    mass_metadata: dict[Identity, dict[str, Any] | None] = {}
    for identity in identities:
        candidates = metadata_groups.get((identity.document_id, identity.element_id), [])
        property_entry, mass_entry = _select_metadata(
            candidates,
            identity,
            workspace_ids.get(identity.document_id),
        )
        property_metadata[identity] = property_entry
        mass_metadata[identity] = mass_entry
        name = _part_name(property_entry)
        if not name:
            name = instance_labels.get(identity) or identity.element_id
            warnings.append(f"Part name for '{identity.element_id}' came from the assembly instance.")
        if property_entry is None and not identity.is_standard_content:
            warnings.append(
                f"No usable metadata was found for part '{name}' "
                f"({identity.document_id}/{identity.element_id}/{identity.configuration})."
            )
        grouped[name].append(identity)

    member_hashes: dict[str, str] = {}
    with zipfile.ZipFile(geometry_zip) as archive:
        for member_name, member_path in members.items():
            payload = archive.read(member_path)
            _validate_stl(member_name, payload)
            member_hashes[member_path] = hashlib.sha256(payload).hexdigest()

    assets: dict[Identity, Asset] = {}
    member_owners: dict[str, Identity] = {}
    for name, group in grouped.items():
        group.sort(
            key=lambda identity: (
                instance_numbers.get(identity, math.inf),
                identity.document_id,
                identity.element_id,
                identity.part_id,
                identity.configuration,
                identity.document_version,
                identity.microversion,
            )
        )
        # Onshape adds a numbered suffix when distinct geometry has the same name.
        for index, identity in enumerate(group):
            suffix = f" ({index})" if index else ""
            expected = f"{assembly_name} - {name}{suffix}.stl"
            archive_member = expected if expected in members else None
            if archive_member is None:
                # Some exports omit the assembly prefix. Accept that form only when exact.
                alternate = f"{name}{suffix}.stl"
                if alternate in members:
                    archive_member = alternate
            if archive_member is None:
                warnings.append(
                    f"No STL matched '{expected}' for part '{name}' "
                    f"with identity {identity.document_id}/{identity.element_id}/"
                    f"{identity.part_id}/{identity.configuration}."
                )
            else:
                owner = member_owners.get(archive_member)
                if owner is not None and owner != identity:
                    raise ExportError(
                        f"Geometry ZIP member '{archive_member}' was mapped to more than one "
                        f"part identity: '{owner.document_id}/{owner.element_id}/{owner.part_id}/"
                        f"{owner.configuration}' and '{identity.document_id}/{identity.element_id}/"
                        f"{identity.part_id}/{identity.configuration}'."
                    )
                member_owners[archive_member] = identity
            stable_id = hashlib.sha256(
                "\0".join(
                    (
                        identity.document_id,
                        identity.microversion,
                        identity.document_version,
                        identity.element_id,
                        identity.configuration,
                        identity.part_id,
                    )
                ).encode("utf-8")
            ).hexdigest()[:12]
            property_entry = property_metadata.get(identity)
            rgba = _rgba(property_entry)
            if rgba is None and identity.is_standard_content:
                rgba = STANDARD_CONTENT_RGBA
            material_name = None
            if rgba is not None:
                material_name = "mat_" + hashlib.sha256(_fmt(rgba).encode("ascii")).hexdigest()[:10]
            mass = _mass(mass_metadata.get(identity))
            if mass is None and archive_member is not None:
                warnings.append(
                    f"Part '{name}' ({identity.document_id}/{identity.element_id}/"
                    f"{identity.part_id}) has no usable source mass; it is exported "
                    "without mass instead of using a placeholder value."
                )
            center_of_mass, inertia = _source_inertia(mass_metadata.get(identity))
            if mass is None:
                center_of_mass, inertia = None, None
            elif _property(mass_metadata.get(identity), INERTIA_PROPERTY) is not None and inertia is None:
                warnings.append(
                    f"Part '{name}' ({identity.document_id}/{identity.element_id}/"
                    f"{identity.part_id}) has unusable source inertia metadata; "
                    "treating source inertia as missing."
                )
            member_path = members.get(archive_member) if archive_member else None
            assets[identity] = Asset(
                identity=identity,
                name=name,
                archive_member=member_path,
                mesh_name=f"mesh_{stable_id}",
                material_name=material_name,
                mass=mass,
                mass_source="metadata" if mass is not None else "missing",
                rgba=rgba,
                center_of_mass=center_of_mass,
                inertia=inertia,
                inertia_source="metadata" if inertia is not None else "missing",
                geometry_sha256=member_hashes.get(member_path) if member_path else None,
            )

    _validate_identity_mapping(assets)
    used_members = {
        asset.archive_member for asset in assets.values() if asset.archive_member
    }
    for member in sorted(members):
        if members[member] not in used_members:
            warnings.append(
                f"STL '{member}' in the geometry ZIP did not match any part identity."
            )

    return assets, members


def _validate_identity_mapping(assets: dict[Identity, Asset]) -> None:
    """Validate that identity keys map deterministically to unique mesh assets."""
    mesh_owners: dict[str, Identity] = {}
    member_owners: dict[str, Identity] = {}
    for identity, asset in assets.items():
        if not identity.document_id or not identity.element_id or not identity.part_id:
            raise ExportError(
                "Part identity is missing a required document, element, or part identifier."
            )
        previous_identity = mesh_owners.get(asset.mesh_name)
        if previous_identity is not None and previous_identity != identity:
            raise ExportError(
                f"Mesh name collision '{asset.mesh_name}' for distinct part identities."
            )
        mesh_owners[asset.mesh_name] = identity
        if asset.archive_member is not None:
            previous_member_owner = member_owners.get(asset.archive_member)
            if previous_member_owner is not None and previous_member_owner != identity:
                raise ExportError(
                    f"Geometry ZIP member '{asset.archive_member}' is assigned to multiple identities."
                )
            member_owners[asset.archive_member] = identity
            if not asset.geometry_sha256:
                raise ExportError(
                    f"Missing geometry hash for ZIP member '{asset.archive_member}'."
                )


def _occurrences(
    assembly: dict[str, Any],
    assets: dict[Identity, Asset],
    warnings: list[str],
) -> list[_SourceOccurrence]:
    root = assembly.get("rootAssembly", {})
    scopes = [root] + list(assembly.get("subAssemblies", []))
    instances: dict[str, dict[str, Any]] = {}
    for scope in scopes:
        for instance in scope.get("instances", []):
            instances.setdefault(str(instance.get("id") or ""), instance)
    occurrence_entries: dict[tuple[str, ...], dict[str, Any]] = {}
    for occurrence in root.get("occurrences", []):
        path = tuple(str(value) for value in occurrence.get("path", []))
        if path:
            occurrence_entries.setdefault(path, occurrence)

    output: list[_SourceOccurrence] = []
    for index, occurrence in enumerate(root.get("occurrences", []), start=1):
        path = tuple(str(value) for value in occurrence.get("path", []))
        if not path:
            warnings.append(f"Occurrence {index} has no path and was skipped.")
            continue
        hidden = bool(occurrence.get("hidden")) or any(
            bool(occurrence_entries.get(path[:prefix_length], {}).get("hidden"))
            for prefix_length in range(1, len(path) + 1)
        )
        instance = instances.get(path[-1])
        if instance is None:
            warnings.append(f"Occurrence path {'/'.join(path)} has no matching instance and was skipped.")
            continue
        if instance.get("suppressed") or instance.get("type") != "Part":
            continue
        identity = Identity.from_data(instance)
        asset = assets.get(identity)
        if asset is None or asset.archive_member is None:
            continue
        output.append(
            _SourceOccurrence(
                key=f"occ_{index:04d}",
                path=path,
                instance=instance,
                transform=_matrix(occurrence.get("transform")),
                asset=asset,
                hidden=hidden,
            )
        )
    return output


def _joint_from_data(
    mate_type: MateType,
    occurrence: _SourceOccurrence,
    connector: dict[str, Any],
    limits: dict[str, Any],
) -> Joint | None:
    if mate_type is MateType.FASTENED or occurrence.asset is None or occurrence.asset.mass is None:
        return None
    origin = connector.get("origin")
    axis = connector.get("zAxis")
    if not isinstance(origin, list) or len(origin) != 3 or not isinstance(axis, list) or len(axis) != 3:
        return None
    try:
        position = tuple(float(item) for item in origin)
        axis_values = [float(item) for item in axis]
    except (TypeError, ValueError):
        return None
    norm = math.sqrt(sum(item * item for item in axis_values))
    if norm <= 1e-12:
        return None
    normalized_axis = tuple(item / norm for item in axis_values)
    if mate_type is MateType.REVOLUTE:
        minimum = limits.get("limitAxialZMin")
        maximum = limits.get("limitAxialZMax")
        joint_type = "hinge"
    else:
        minimum = limits.get("limitZMin")
        maximum = limits.get("limitZMax")
        joint_type = "slide"
    joint_limits = (
        (float(minimum), float(maximum))
        if minimum is not None and maximum is not None
        else None
    )
    return Joint(
        joint_type=joint_type,
        position=position,
        axis=normalized_axis,
        limits=joint_limits,
    )


def _mate_occurrence_candidates(
    occurrence: _SourceOccurrence,
    ids: list[Any],
    scope_index: int,
    scope: dict[str, Any],
    instances_by_id: dict[str, dict[str, Any]],
) -> bool:
    id_path = tuple(str(value) for value in ids)
    if not id_path or occurrence.path[-1] != id_path[-1]:
        return False
    if scope_index == 0:
        return occurrence.path == id_path
    if occurrence.path[-len(id_path):] != id_path:
        return False
    scope_document = str(scope.get("documentId") or "")
    scope_element = str(scope.get("elementId") or "")
    for segment in occurrence.path[:-len(id_path)]:
        instance = instances_by_id.get(segment)
        if (
            instance
            and instance.get("type") == "Assembly"
            and str(instance.get("documentId") or "") == scope_document
            and str(instance.get("elementId") or "") == scope_element
        ):
            return True
    return False


def _mates(
    assembly: dict[str, Any],
    occurrences: list[_SourceOccurrence],
    warnings: list[str],
    export_hidden: bool,
) -> list[Mate]:
    scopes = [assembly.get("rootAssembly", {})] + list(assembly.get("subAssemblies", []))
    instances_by_id: dict[str, dict[str, Any]] = {}
    for scope in scopes:
        for instance in scope.get("instances", []):
            instances_by_id.setdefault(str(instance.get("id") or ""), instance)
    by_path_id: dict[str, list[_SourceOccurrence]] = defaultdict(list)
    for occurrence in occurrences:
        by_path_id[occurrence.path[-1]].append(occurrence)

    result: list[Mate] = []
    for scope_index, scope in enumerate(scopes):
        for feature in scope.get("features", []):
            if feature.get("suppressed"):
                continue
            feature_type = feature.get("featureType")
            if feature_type != "mate":
                if feature_type == "mateRelation":
                    data = feature.get("featureData", {}) or {}
                    relation_name = str(
                        data.get("name") or feature.get("name") or feature.get("id") or "relation"
                    )
                    relation_type = str(data.get("relationType") or "unknown")
                    warnings.append(
                        f"Unsupported mate relation '{relation_name}' of type "
                        f"'{relation_type}' was not converted."
                    )
                elif feature_type:
                    warnings.append(
                        f"Unsupported assembly feature '{feature_type}' "
                        f"'{feature.get('name', feature.get('id', 'unknown'))}' was not converted."
                    )
                continue
            data = feature.get("featureData", {})
            raw_mate_type = str(data.get("mateType") or "").upper()
            name = str(data.get("name") or feature.get("id") or "mate")
            entities = data.get("matedEntities", [])
            try:
                mate_type = MateType(raw_mate_type)
            except ValueError:
                warnings.append(f"Unsupported mate '{name}' of type '{raw_mate_type}' was not converted.")
                continue
            if len(entities) != 2:
                warnings.append(f"Mate '{name}' does not have two endpoints and was not converted.")
                continue

            entity_occurrences: list[_SourceOccurrence] = []
            valid = True
            for entity in entities:
                ids = entity.get("matedOccurrence", [])
                if not ids:
                    valid = False
                    break
                candidates = [
                    candidate
                    for candidate in by_path_id.get(str(ids[-1]), [])
                    if _mate_occurrence_candidates(
                        candidate,
                        ids,
                        scope_index,
                        scope,
                        instances_by_id,
                    )
                ]
                if not candidates:
                    valid = False
                    break
                entity_occurrences.append(candidates[0])
            if not valid or entity_occurrences[0].key == entity_occurrences[1].key:
                warnings.append(f"Mate '{name}' could not be mapped to two exported parts.")
                continue
            if not export_hidden and (
                entity_occurrences[0].hidden or entity_occurrences[1].hidden
            ):
                continue

            child_entity = entities[0]
            limits = data.get("mateLimits") or {}
            result.append(
                Mate(
                    name=name,
                    mate_type=mate_type,
                    parent=entity_occurrences[1].key,
                    child=entity_occurrences[0].key,
                    joint=_joint_from_data(
                        mate_type,
                        entity_occurrences[0],
                        child_entity.get("matedCS") or child_entity.get("mateConnectorCS") or {},
                        limits,
                    ),
                )
            )

    return result


def _build_tree(
    occurrences: list[_SourceOccurrence],
    mates: list[Mate],
    warnings: list[str],
) -> tuple[dict[str, str], dict[str, Mate], list[str]]:
    occurrence_map = {item.key: item for item in occurrences}
    parent_of: dict[str, str] = {}
    mate_for_child: dict[str, Mate] = {}
    accepted_edges: set[tuple[str, str]] = set()
    for mate in mates:
        if mate.parent not in occurrence_map or mate.child not in occurrence_map:
            continue
        edge = (mate.parent, mate.child)
        if edge in accepted_edges or mate.child in parent_of:
            warnings.append(f"Mate '{mate.name}' is an extra constraint and was not added to the body tree.")
            continue
        accepted_edges.add(edge)
        parent_of[mate.child] = mate.parent
        mate_for_child[mate.child] = mate

    # Break directed cycles in a stable way. The detached occurrence keeps its CAD pose.
    for key in sorted(parent_of):
        seen = {key}
        current = parent_of.get(key)
        while current is not None:
            if current in seen:
                del parent_of[key]
                mate_for_child.pop(key, None)
                warnings.append(f"A mate cycle at '{key}' was broken. The occurrence stays at its CAD pose.")
                break
            seen.add(current)
            current = parent_of.get(current)

    roots = [item.key for item in occurrences if item.key not in parent_of]
    return parent_of, mate_for_child, roots


def parse_model(
    assembly_path: Path,
    metadata_path: Path,
    geometry_zip: Path,
    export_hidden: bool = True,
) -> ExportModel:
    """Convert Onshape JSON and geometry references to the intermediate model."""
    assembly = load_json(assembly_path)
    metadata = load_json(metadata_path)
    if not isinstance(assembly.get("rootAssembly"), dict):
        raise ExportError("Assembly JSON has no rootAssembly object.")
    root_identity = assembly["rootAssembly"]
    metadata_identity = metadata.get("requestInfo", {})
    for field in ("documentId", "elementId"):
        assembly_value = str(root_identity.get(field) or "")
        metadata_value = str(metadata_identity.get(field) or "")
        if assembly_value and metadata_value and assembly_value != metadata_value:
            raise ExportError(
                f"Assembly and metadata inputs do not match: {field} "
                f"is '{assembly_value}' in assembly data and '{metadata_value}' in metadata."
            )
    warnings: list[str] = []
    assets, _members = _build_assets(assembly, metadata, geometry_zip, warnings)

    all_occurrences = _occurrences(assembly, assets, warnings)
    if not all_occurrences:
        raise ExportError("No assembly occurrences matched an STL file in the geometry ZIP.")
    mates = _mates(assembly, all_occurrences, warnings, export_hidden)
    occurrences = [
        occurrence
        for occurrence in all_occurrences
        if export_hidden or not occurrence.hidden
    ]
    if not occurrences:
        raise ExportError("No assembly occurrences remain after hidden filtering.")
    parent_of, mate_for_child, _roots = _build_tree(occurrences, mates, warnings)
    return ExportModel(
        occurrences=[
            Occurrence(key=item.key, transform=item.transform, asset=item.asset)
            for item in occurrences
        ],
        parent_of=parent_of,
        mate_for_child=mate_for_child,
        geometry_zip=geometry_zip,
        warnings=warnings,
    )
