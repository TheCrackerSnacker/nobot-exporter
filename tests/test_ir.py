from __future__ import annotations

import json
from pathlib import Path

import pytest

from onshape_mujoco.cli import main as cli_main
from onshape_mujoco.exporter import export_model
from onshape_mujoco.ir import IR_SCHEMA_VERSION, serialize_model
from onshape_mujoco.onshape import parse_model

ROOT = Path(__file__).resolve().parents[1]
EXPORT = ROOT / "export"
ASSEMBLY = EXPORT / "assembly.json"
METADATA = EXPORT / "metadata.json"
GEOMETRY = EXPORT / "Robot.zip"
CONFIG = EXPORT / "export_config.json"
EXPECTED_IR = EXPORT / "Robot.ir.json"


def test_expected_ir_fixture_matches_default_export() -> None:
    model = parse_model(ASSEMBLY, METADATA, GEOMETRY, export_hidden=False)
    assert EXPECTED_IR.is_file()
    assert EXPECTED_IR.read_bytes() == serialize_model(model).encode("utf-8")


def test_ir_serialization_is_stable_and_cli_can_write_it(tmp_path: Path) -> None:
    output = tmp_path / "Robot.xml"
    ir_path = tmp_path / "Robot.ir.json"
    report = export_model(
        ASSEMBLY,
        METADATA,
        GEOMETRY,
        output,
        config_path=CONFIG,
        ir_path=ir_path,
    )
    assert report["occurrences_exported"] == 13
    first = ir_path.read_bytes()
    assert first == EXPECTED_IR.read_bytes()

    second = tmp_path / "second" / "Robot.ir.json"
    export_model(
        ASSEMBLY,
        METADATA,
        GEOMETRY,
        output,
        config_path=CONFIG,
        ir_path=second,
    )
    assert first == second.read_bytes()

    cli_ir = tmp_path / "cli" / "Robot.ir.json"
    assert cli_main(["export", "--output", str(output), "--ir", str(cli_ir)]) == 0
    assert cli_ir.read_bytes() == first


def test_ir_reports_identity_mapping_and_physical_sources() -> None:
    data = json.loads(EXPECTED_IR.read_text(encoding="utf-8"))
    assert data["schemaVersion"] == IR_SCHEMA_VERSION
    assert len(data["assets"]) == 10
    assert len(data["occurrences"]) == 13

    for asset in data["assets"]:
        identity = asset["identity"]
        assert identity["documentId"]
        assert identity["elementId"]
        assert identity["partId"]
        assert identity["configuration"]
        assert asset["archiveMember"] is not None
        assert asset["geometrySha256"] is not None
        assert len(asset["geometrySha256"]) == 64

    # The display name TestComponent collides in the visible fixture, but the
    # identity keys and distinct suffix members remain separate.
    visible_components = [
        asset for asset in data["assets"] if asset["partName"] == "TestComponent"
    ]
    assert len(visible_components) == 2
    assert {asset["identity"]["configuration"] for asset in visible_components} == {
        "TestCheckbox=false",
        "TestCheckbox=true",
    }
    assert {asset["archiveMember"] for asset in visible_components} == {
        "Robot - TestComponent.stl",
        "Robot - TestComponent (2).stl",
    }
    assert len({asset["meshName"] for asset in visible_components}) == 2

    hidden = json.loads(
        serialize_model(
            parse_model(ASSEMBLY, METADATA, GEOMETRY, export_hidden=True)
        )
    )
    hidden_components = [
        asset for asset in hidden["assets"] if asset["partName"] == "TestComponent"
    ]
    assert len(hidden_components) == 3
    assert {asset["archiveMember"] for asset in hidden_components} == {
        "Robot - TestComponent.stl",
        "Robot - TestComponent (1).stl",
        "Robot - TestComponent (2).stl",
    }
    # Repeated occurrences of the same identity share one asset and one member.
    base_component = next(
        asset
        for asset in visible_components
        if asset["identity"]["configuration"] == "TestCheckbox=false"
    )
    occurrences = {item["key"]: item for item in data["occurrences"]}
    assert occurrences["occ_0022"]["asset"] == base_component["meshName"]
    assert occurrences["occ_0023"]["asset"] == base_component["meshName"]
    assert occurrences["occ_0022"]["parent"] == "occ_0023"
    assert len(occurrences["occ_0006"]["transform"]) == 16

    body = next(
        asset
        for asset in data["assets"]
        if asset["identity"]["elementId"] == "121b72b74aacbcffed4d1ab2"
    )
    assert body["massKg"] == pytest.approx(0.7160963112184602)
    assert body["massSource"] == "metadata"
    assert body["inertiaFull"] is None
    assert body["inertiaSource"] == "missing"

    pinion = next(
        asset
        for asset in data["assets"]
        if asset["identity"]["elementId"] == "751fd505884f0e10ec0376f3"
    )
    assert pinion["massSource"] == "metadata"
    assert pinion["inertiaSource"] == "metadata"
    assert pinion["inertiaFull"] is not None
    assert pinion["centerOfMassM"] is not None

    missing_mass = [asset for asset in data["assets"] if asset["massSource"] == "missing"]
    assert missing_mass
    for asset in missing_mass:
        assert asset["massKg"] is None
        assert asset["inertiaFull"] is None
        assert asset["inertiaSource"] == "missing"
        assert asset["rgba"] is not None  # color fallback is independent of mass
