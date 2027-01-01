"""Deterministic serialization of the MuJoCo-independent intermediate representation."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from .onshape import ExportModel, Identity

IR_SCHEMA_VERSION = 1


def _identity_dict(identity: Identity) -> dict[str, Any]:
    return {
        "configuration": identity.configuration,
        "documentId": identity.document_id,
        "documentVersion": identity.document_version,
        "elementId": identity.element_id,
        "isStandardContent": identity.is_standard_content,
        "microversion": identity.microversion,
        "partId": identity.part_id,
    }


def model_to_dict(model: ExportModel) -> dict[str, Any]:
    """Return a deterministic, JSON-serializable intermediate representation."""
    assets_by_mesh: dict[str, Any] = {}
    for occurrence in model.occurrences:
        asset = occurrence.asset
        if asset is None:
            continue
        assets_by_mesh[asset.mesh_name] = {
            "archiveMember": asset.archive_member,
            "centerOfMassM": list(asset.center_of_mass) if asset.center_of_mass is not None else None,
            "geometrySha256": asset.geometry_sha256,
            "identity": _identity_dict(asset.identity),
            "inertiaFull": list(asset.inertia) if asset.inertia is not None else None,
            "inertiaSource": asset.inertia_source,
            "massKg": asset.mass,
            "massSource": asset.mass_source,
            "materialName": asset.material_name,
            "meshName": asset.mesh_name,
            "partName": asset.name,
            "rgba": list(asset.rgba) if asset.rgba is not None else None,
        }

    occurrences = []
    for occurrence in sorted(model.occurrences, key=lambda item: item.key):
        occurrences.append(
            {
                "asset": occurrence.asset.mesh_name if occurrence.asset is not None else None,
                "key": occurrence.key,
                "parent": model.parent_of.get(occurrence.key),
                "transform": [float(value) for value in occurrence.transform.reshape(-1)],
            }
        )

    mates = []
    for child_key in sorted(model.mate_for_child):
        mate = model.mate_for_child[child_key]
        joint = None
        if mate.joint is not None:
            joint = {
                "axis": list(mate.joint.axis),
                "jointType": mate.joint.joint_type,
                "limits": list(mate.joint.limits) if mate.joint.limits is not None else None,
                "position": list(mate.joint.position),
            }
        mates.append(
            {
                "child": mate.child,
                "joint": joint,
                "mateType": mate.mate_type.value,
                "name": mate.name,
                "parent": mate.parent,
            }
        )

    return {
        "assets": [assets_by_mesh[name] for name in sorted(assets_by_mesh)],
        "mates": mates,
        "occurrences": occurrences,
        "schemaVersion": IR_SCHEMA_VERSION,
        "warnings": list(model.warnings),
    }


def serialize_model(model: ExportModel) -> str:
    return json.dumps(model_to_dict(model), indent=2, sort_keys=True, allow_nan=False) + "\n"


def write_ir(model: ExportModel, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(serialize_model(model), encoding="utf-8", newline="\n")


__all__ = ["IR_SCHEMA_VERSION", "model_to_dict", "serialize_model", "write_ir"]
