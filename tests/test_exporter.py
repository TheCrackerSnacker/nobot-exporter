from __future__ import annotations

import zipfile
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest

from onshape_mujoco.exporter import ExportError, export_model, validate_xml


ROOT = Path(__file__).resolve().parents[1]


def test_baseline_exports_with_mesh_references(tmp_path: Path) -> None:
    output = tmp_path / "Robot.xml"
    report = export_model(
        ROOT / "export" / "assembly.json",
        ROOT / "export" / "metadata.json",
        ROOT / "export" / "Robot(24).zip",
        output,
    )
    validate_xml(output)
    assert report["occurrences_exported"] > 0
    assert report["unique_meshes"] > 0
    assert output.with_suffix(".report.json").is_file()
    assert (tmp_path / "assets").is_dir()
    model = ET.parse(output).getroot()
    mesh_names = [mesh.get("name") for mesh in model.findall("./asset/mesh")]
    used_mesh_names = [geom.get("mesh") for geom in model.findall(".//geom")]
    assert len(set(used_mesh_names)) < len(used_mesh_names)
    assert set(used_mesh_names) == set(mesh_names)


def test_baseline_export_is_deterministic(tmp_path: Path) -> None:
    first = tmp_path / "first" / "Robot.xml"
    second = tmp_path / "second" / "Robot.xml"
    inputs = (
        ROOT / "export" / "assembly.json",
        ROOT / "export" / "metadata.json",
        ROOT / "export" / "Robot(24).zip",
    )
    export_model(*inputs, first)
    export_model(*inputs, second)
    assert first.read_bytes() == second.read_bytes()


def test_invalid_scale_is_rejected(tmp_path: Path) -> None:
    with pytest.raises(ExportError):
        export_model(
            ROOT / "export" / "assembly.json",
            ROOT / "export" / "metadata.json",
            ROOT / "export" / "Robot(24).zip",
            tmp_path / "unused.xml",
            mesh_scale=0,
        )


def test_missing_geometry_fails_without_partial_model(tmp_path: Path) -> None:
    empty_zip = tmp_path / "empty.zip"
    with zipfile.ZipFile(empty_zip, "w"):
        pass
    output = tmp_path / "Robot.xml"
    with pytest.raises(ExportError):
        export_model(
            ROOT / "export" / "assembly.json",
            ROOT / "export" / "metadata.json",
            empty_zip,
            output,
        )
    assert not output.exists()
