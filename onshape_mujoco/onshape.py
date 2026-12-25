"""Convert cached Onshape data to an intermediate model."""

from __future__ import annotations

import hashlib
import json
import math
import re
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

    @classmethod
    def from_data(cls, data: dict[str, Any]) -> "Identity":
        return cls(
            document_id=str(data.get("documentId") or ""),
            element_id=str(data.get("elementId") or ""),
            part_id=str(data.get("partId") or ""),
            configuration=str(data.get("fullConfiguration") or data.get("configuration") or "default"),
            microversion=str(data.get("documentMicroversion") or data.get("documentVersion") or ""),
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
    rgba: tuple[float, float, float, float] | None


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


def _build_assets(
    assembly: dict[str, Any],
    metadata: dict[str, Any],
    geometry_zip: Path,
    warnings: list[str],
) -> tuple[dict[Identity, Asset], dict[str, str]]:
    members = _archive_members(geometry_zip)
    assembly_name = _part_name(metadata) or "Robot"
    metadata_groups: dict[tuple[str, str, str], list[dict[str, Any]]] = defaultdict(list)
    for entry in _metadata_entries(metadata):
        info = entry.get("requestInfo", {})
        identity_group = (
            str(info.get("documentId") or ""),
            str(info.get("elementId") or ""),
            str(info.get("partId") or ""),
        )
        if identity_group[0] and identity_group[1] and identity_group[2]:
            metadata_groups[identity_group].append(entry)

    identities = _identities(assembly)
    instance_numbers = _instance_numbers(assembly)
    variants_by_group: dict[tuple[str, str, str], list[Identity]] = defaultdict(list)
    for identity in identities:
        variants_by_group[identity.geometry_group()].append(identity)
    variant_indexes = {
        identity: index
        for variants in variants_by_group.values()
        for index, identity in enumerate(variants)
    }
    grouped: dict[str, list[Identity]] = defaultdict(list)
    metadata_for: dict[Identity, dict[str, Any] | None] = {}
    for identity in identities:
        candidates = metadata_groups.get(identity.geometry_group(), [])
        variant_index = variant_indexes[identity]
        entry = candidates[min(variant_index, len(candidates) - 1)] if candidates else None
        metadata_for[identity] = entry
        name = _part_name(entry)
        if not name:
            matching_instances = [
                instance
                for scope in [assembly.get("rootAssembly", {})] + list(assembly.get("subAssemblies", []))
                for instance in scope.get("instances", [])
                if Identity.from_data(instance) == identity
            ]
            name = _instance_label(matching_instances[0]) if matching_instances else identity.element_id
            warnings.append(f"Part name for '{identity.element_id}' came from the assembly instance.")
        grouped[name].append(identity)

    assets: dict[Identity, Asset] = {}
    for name, group in grouped.items():
        group.sort(key=lambda identity: instance_numbers.get(identity, math.inf))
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
            stable_id = hashlib.sha256(
                "\0".join(
                    (
                        identity.document_id,
                        identity.microversion,
                        identity.element_id,
                        identity.configuration,
                        identity.part_id,
                    )
                ).encode("utf-8")
            ).hexdigest()[:12]
            entry = metadata_for.get(identity)
            rgba = _rgba(entry)
            material_name = None
            if rgba is not None:
                material_name = "mat_" + hashlib.sha256(_fmt(rgba).encode("ascii")).hexdigest()[:10]
            assets[identity] = Asset(
                identity=identity,
                name=name,
                archive_member=members.get(archive_member) if archive_member else None,
                mesh_name=f"mesh_{stable_id}",
                material_name=material_name,
                mass=_mass(entry),
                rgba=rgba,
            )
            if archive_member is not None and assets[identity].mass is None:
                warnings.append(
                    f"No usable source mass was found for '{name}' "
                    f"({identity.document_id}/{identity.element_id})."
                )

    return assets, members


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

    output: list[_SourceOccurrence] = []
    for index, occurrence in enumerate(root.get("occurrences", []), start=1):
        path = tuple(str(value) for value in occurrence.get("path", []))
        if not path:
            warnings.append(f"Occurrence {index} has no path and was skipped.")
            continue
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
            )
        )
    return output


def _scope_prefixes(assembly: dict[str, Any]) -> dict[int, set[str]]:
    root_instances = assembly.get("rootAssembly", {}).get("instances", [])
    output: dict[int, set[str]] = {0: set()}
    for scope_index, scope in enumerate(assembly.get("subAssemblies", []), start=1):
        candidates = {
            str(instance.get("id"))
            for instance in root_instances
            if instance.get("type") == "Assembly"
            and instance.get("documentId") == scope.get("documentId")
            and instance.get("elementId") == scope.get("elementId")
        }
        output[scope_index] = candidates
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


def _mates(
    assembly: dict[str, Any],
    occurrences: list[_SourceOccurrence],
    warnings: list[str],
) -> list[Mate]:
    scopes = [assembly.get("rootAssembly", {})] + list(assembly.get("subAssemblies", []))
    prefixes = _scope_prefixes(assembly)
    by_path_id: dict[str, list[_SourceOccurrence]] = defaultdict(list)
    for occurrence in occurrences:
        by_path_id[occurrence.path[-1]].append(occurrence)

    result: list[Mate] = []
    for scope_index, scope in enumerate(scopes):
        for feature in scope.get("features", []):
            if feature.get("suppressed"):
                continue
            if feature.get("featureType") != "mate":
                if feature.get("featureType"):
                    warnings.append(
                        f"Unsupported assembly feature '{feature.get('featureType')}' "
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
                candidates = by_path_id.get(str(ids[-1]), [])
                if scope_index == 0:
                    candidates = [candidate for candidate in candidates if len(candidate.path) == 1]
                else:
                    candidates = [
                        candidate
                        for candidate in candidates
                        if candidate.path[0] in prefixes.get(scope_index, set())
                    ]
                if not candidates:
                    valid = False
                    break
                entity_occurrences.append(candidates[0])
            if not valid or entity_occurrences[0].key == entity_occurrences[1].key:
                warnings.append(f"Mate '{name}' could not be mapped to two exported parts.")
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

    occurrences = _occurrences(assembly, assets, warnings)
    if not occurrences:
        raise ExportError("No assembly occurrences matched an STL file in the geometry ZIP.")
    mates = _mates(assembly, occurrences, warnings)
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
