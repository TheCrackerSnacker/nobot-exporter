from __future__ import annotations

import json
import zipfile
from pathlib import Path

import pytest

from onshape_mujoco.exporter import ExportError, validate_xml
from onshape_mujoco.onshape import parse_model

ROOT = Path(__file__).resolve().parents[1]
EXPORT = ROOT / "export"
ASSEMBLY = EXPORT / "assembly.json"
METADATA = EXPORT / "metadata.json"
GEOMETRY = EXPORT / "Robot.zip"


def _write_xml(path: Path, body: str) -> Path:
    path.write_text(
        "<mujoco model='test'>\n"
        "  <compiler angle='radian' meshdir='.'/>\n"
        + body
        + "\n</mujoco>\n",
        encoding="utf-8",
    )
    return path


def _mesh(path: Path) -> Path:
    (path / "part.stl").write_text("solid part\nendsolid part\n", encoding="utf-8")
    return path / "part.stl"


def test_validate_xml_rejects_bad_joint_range_and_axis(tmp_path: Path) -> None:
    _mesh(tmp_path)
    bad_range = _write_xml(
        tmp_path / "bad_range.xml",
        "<asset><mesh name='m' file='part.stl'/></asset>"
        "<worldbody><body name='b'><joint name='j' type='hinge' axis='0 0 1' "
        "limited='true' range='1 0'/><geom name='g' type='mesh' mesh='m'/></body></worldbody>",
    )
    with pytest.raises(ExportError, match="low > high"):
        validate_xml(bad_range)

    zero_axis = _write_xml(
        tmp_path / "zero_axis.xml",
        "<asset><mesh name='m' file='part.stl'/></asset>"
        "<worldbody><body name='b'><joint name='j' type='hinge' axis='0 0 0' "
        "limited='false'/><geom name='g' type='mesh' mesh='m'/></body></worldbody>",
    )
    with pytest.raises(ExportError, match="zero axis"):
        validate_xml(zero_axis)


def test_validate_xml_rejects_bad_assets_and_geometry(tmp_path: Path) -> None:
    duplicate_mesh = _write_xml(
        tmp_path / "duplicate.xml",
        "<asset><mesh name='m' file='part.stl'/><mesh name='m' file='part.stl'/></asset>"
        "<worldbody><body name='b'><geom name='g' type='mesh' mesh='m'/></body></worldbody>",
    )
    _mesh(tmp_path)
    with pytest.raises(ExportError, match="Duplicate mesh asset"):
        validate_xml(duplicate_mesh)

    unknown_mesh = _write_xml(
        tmp_path / "unknown_mesh.xml",
        "<worldbody><body name='b'><geom name='g' type='mesh' mesh='missing'/></body></worldbody>",
    )
    with pytest.raises(ExportError, match="unknown mesh asset"):
        validate_xml(unknown_mesh)

    negative_mass = _write_xml(
        tmp_path / "negative_mass.xml",
        "<worldbody><body name='b'><geom name='g' type='sphere' size='0.1' mass='-1'/></body></worldbody>",
    )
    with pytest.raises(ExportError, match="mass must be finite and non-negative"):
        validate_xml(negative_mass)

    massless_geom = _write_xml(
        tmp_path / "massless_geom.xml",
        "<worldbody><body name='b'><geom name='g' type='sphere' size='0.1' "
        "mass='0' density='0'/></body></worldbody>",
    )
    validate_xml(massless_geom)

    bad_inertial = _write_xml(
        tmp_path / "bad_inertial.xml",
        "<worldbody><body name='b'><inertial pos='0 0 0' mass='1' "
        "fullinertia='1 1 3 0 0 0'/></body></worldbody>",
    )
    with pytest.raises(ExportError, match="triangle inequality"):
        validate_xml(bad_inertial)

    zero_inertial_mass = _write_xml(
        tmp_path / "zero_inertial_mass.xml",
        "<worldbody><body name='b'><inertial pos='0 0 0' mass='0' "
        "fullinertia='1 1 1 0 0 0'/></body></worldbody>",
    )
    with pytest.raises(ExportError, match="Inertial mass must be finite and positive"):
        validate_xml(zero_inertial_mass)

    missing_include = _write_xml(
        tmp_path / "missing_include.xml",
        "<include file='not_there.xml'/>",
    )
    with pytest.raises(ExportError, match="Included model does not exist"):
        validate_xml(missing_include)


def test_fixture_geometry_zip_members_all_map_to_identities() -> None:
    model = parse_model(ASSEMBLY, METADATA, GEOMETRY, export_hidden=True)
    used = {
        occurrence.asset.archive_member
        for occurrence in model.occurrences
        if occurrence.asset and occurrence.asset.archive_member
    }
    with zipfile.ZipFile(GEOMETRY) as archive:
        members = {
            name
            for name in archive.namelist()
            if name.lower().endswith(".stl") and not name.startswith("__MACOSX")
        }
    assert used == members
    assert not [item for item in model.warnings if "did not match any part" in item]
    assert not [item for item in model.warnings if "No STL matched" in item]


def test_unused_stl_in_geometry_zip_warns(tmp_path: Path) -> None:
    extra_zip = tmp_path / "extra.zip"
    with zipfile.ZipFile(GEOMETRY) as source, zipfile.ZipFile(extra_zip, "w") as target:
        for info in source.infolist():
            target.writestr(info, source.read(info.filename))
        target.writestr("Robot - NotARealPart.stl", "solid extra\nendsolid extra\n")
    model = parse_model(ASSEMBLY, METADATA, extra_zip, export_hidden=False)
    assert any(
        "Robot - NotARealPart.stl" in item and "did not match any part" in item
        for item in model.warnings
    )


def _copy_zip_replacing(tmp_path: Path, member: str, payload: bytes) -> Path:
    target_path = tmp_path / "modified.zip"
    with zipfile.ZipFile(GEOMETRY) as source, zipfile.ZipFile(target_path, "w") as target:
        for info in source.infolist():
            if info.filename == member:
                target.writestr(info, payload)
            else:
                target.writestr(info, source.read(info.filename))
    return target_path


def test_geometry_mapping_rejects_empty_or_invalid_stl(tmp_path: Path) -> None:
    empty_zip = _copy_zip_replacing(tmp_path, "Robot - Body.stl", b"")
    with pytest.raises(ExportError, match="is empty"):
        parse_model(ASSEMBLY, METADATA, empty_zip, export_hidden=False)

    truncated_zip = _copy_zip_replacing(tmp_path, "Robot - Body.stl", b"not an stl")
    with pytest.raises(ExportError, match="not a valid binary or ASCII STL"):
        parse_model(ASSEMBLY, METADATA, truncated_zip, export_hidden=False)


def test_geometry_mapping_rejects_missing_part_identity(tmp_path: Path) -> None:
    assembly = json.loads(ASSEMBLY.read_text(encoding="utf-8"))
    body_instance = next(
        instance
        for instance in assembly["rootAssembly"]["instances"]
        if instance.get("type") == "Part"
        and instance.get("elementId") == "121b72b74aacbcffed4d1ab2"
    )
    body_instance["partId"] = ""
    broken_assembly = tmp_path / "assembly_missing_part.json"
    broken_assembly.write_text(json.dumps(assembly), encoding="utf-8")
    with pytest.raises(ExportError, match="Part identity is missing"):
        parse_model(broken_assembly, METADATA, GEOMETRY, export_hidden=False)


def test_duplicate_part_names_map_to_identities_in_instance_order(tmp_path: Path) -> None:
    def instance(instance_id: str, name: str, part_id: str) -> dict:
        return {
            "type": "Part",
            "id": instance_id,
            "name": name,
            "documentId": "doc",
            "elementId": "elem",
            "partId": part_id,
            "configuration": "default",
            "fullConfiguration": "default",
            "documentMicroversion": "micro",
            "documentVersion": "version",
            "suppressed": False,
        }

    def metadata_entry(part_id: str, mass: float) -> dict:
        return {
            "requestInfo": {
                "documentId": "doc",
                "elementId": "elem",
                "partId": part_id,
                "wvmType": "w",
                "wvmId": "ws",
                "apiConfig": "default",
            },
            "propertyIdToValue": {
                "57f3fb8efa3416c06701d60d": "Part",
                "57f3fb8efa3416c06701d626": json.dumps(
                    {"computed": mass, "useOverride": False}
                ),
            },
        }

    transform = [
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1,
    ]
    assembly = {
        "rootAssembly": {
            "documentId": "doc",
            "elementId": "elem",
            "configuration": "default",
            "fullConfiguration": "default",
            "metadataHref": "https://cad.onshape.com/api/metadata/d/doc/w/ws/e/elem",
            "instances": [
                instance("i2", "Part <2>", "P2"),
                instance("i1", "Part <1>", "P1"),
            ],
            "occurrences": [
                {"path": ["i1"], "transform": transform},
                {"path": ["i2"], "transform": transform},
            ],
            "features": [],
        },
        "subAssemblies": [],
    }
    metadata = {
        "requestInfo": {"documentId": "doc", "elementId": "elem"},
        "propertyIdToValue": {"57f3fb8efa3416c06701d60d": "Assembly"},
        "children": [metadata_entry("P1", 1.0), metadata_entry("P2", 2.0)],
    }
    assembly_path = tmp_path / "assembly.json"
    metadata_path = tmp_path / "metadata.json"
    assembly_path.write_text(json.dumps(assembly), encoding="utf-8")
    metadata_path.write_text(json.dumps(metadata), encoding="utf-8")
    geometry = tmp_path / "geometry.zip"
    with zipfile.ZipFile(geometry, "w") as archive:
        archive.writestr("Assembly - Part.stl", "solid p1\nendsolid p1\n")
        archive.writestr("Assembly - Part (1).stl", "solid p2\nendsolid p2\n")

    model = parse_model(assembly_path, metadata_path, geometry, export_hidden=True)
    by_key = {occurrence.key: occurrence for occurrence in model.occurrences}
    assert by_key["occ_0001"].asset.archive_member == "Assembly - Part.stl"
    assert by_key["occ_0001"].asset.identity.part_id == "P1"
    assert by_key["occ_0002"].asset.archive_member == "Assembly - Part (1).stl"
    assert by_key["occ_0002"].asset.identity.part_id == "P2"
    assert by_key["occ_0001"].asset.mesh_name != by_key["occ_0002"].asset.mesh_name
    assert not [item for item in model.warnings if "No STL matched" in item]
