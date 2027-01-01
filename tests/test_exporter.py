from __future__ import annotations

import copy
import json
import zipfile
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest

from onshape_mujoco.cli import main as cli_main
from onshape_mujoco.config import ExportConfig
from onshape_mujoco.exporter import ExportError, export_model, validate_xml


ROOT = Path(__file__).resolve().parents[1]
EXPORT = ROOT / "export"
ASSEMBLY = EXPORT / "assembly.json"
METADATA = EXPORT / "metadata.json"
GEOMETRY = EXPORT / "Robot.zip"
CONFIG = EXPORT / "export_config.json"


def _write_config(path: Path, value: object) -> Path:
    path.write_text(json.dumps(value), encoding="utf-8")
    return path


def _export(
    tmp_path: Path,
    name: str,
    *,
    export_hidden: bool | None = None,
    root_bodies_static: bool | None = None,
    metadata: Path = METADATA,
) -> tuple[Path, dict]:
    output = tmp_path / name / "Robot.xml"
    config_path = None
    config_values: dict[str, object] = {}
    if export_hidden is not None:
        config_values["export_hidden"] = export_hidden
    if root_bodies_static is not None:
        config_values["root_bodies_static"] = root_bodies_static
    if config_values:
        config_path = _write_config(
            tmp_path / f"{name}_config.json",
            config_values,
        )
    report = export_model(
        ASSEMBLY,
        metadata,
        GEOMETRY,
        output,
        config_path=config_path,
    )
    return output, report


def _body_geom(model: ET.Element, key: str) -> ET.Element:
    for body in model.findall(".//body"):
        if body.get("name") == key:
            geom = body.find("geom")
            assert geom is not None
            return geom
    raise AssertionError(f"Missing body {key}")


def _material_rgba(model: ET.Element, name: str) -> tuple[float, ...]:
    for material in model.findall("./asset/material"):
        if material.get("name") == name:
            return tuple(float(value) for value in str(material.get("rgba")).split())
    raise AssertionError(f"Missing material {name}")


def test_baseline_exports_with_mesh_references(tmp_path: Path) -> None:
    output = tmp_path / "Robot.xml"
    report = export_model(
        ASSEMBLY,
        METADATA,
        GEOMETRY,
        output,
        config_path=CONFIG,
    )
    validate_xml(output)
    assert report["occurrences_exported"] == 13
    assert report["unique_meshes"] == 10
    assert report["joints_exported"] == 6
    assert report["scene"] == "scene.xml"
    assert [item["part"] for item in report["missing_mass"]] == [
        "Stud",
        "TestComponent",
        "TestComponent",
    ]
    assert report["source_inertia"] == [
        {
            "identity": "e91e36c63cca54bfbdc0405b/751fd505884f0e10ec0376f3/JHD/default",
            "part": "Pinion",
        }
    ]
    assert output.with_suffix(".report.json").is_file()
    assert output.with_name("scene.xml").is_file()
    assert (tmp_path / "assets").is_dir()
    model = ET.parse(output).getroot()
    mesh_names = [mesh.get("name") for mesh in model.findall("./asset/mesh")]
    used_mesh_names = [geom.get("mesh") for geom in model.findall(".//geom")]
    assert len(set(used_mesh_names)) < len(used_mesh_names)
    assert set(used_mesh_names) == set(mesh_names)


def test_scene_adds_floor_and_floor_only_contacts(tmp_path: Path) -> None:
    output, report = _export(tmp_path, "scene", export_hidden=False)
    scene_path = output.with_name("scene.xml")
    assert report["scene"] == "scene.xml"
    validate_xml(scene_path)

    robot_model = ET.parse(output).getroot()
    scene = ET.parse(scene_path).getroot()
    include = scene.find("include")
    assert include is not None
    assert include.get("file") == output.name
    floor = scene.find("./worldbody/geom[@name='floor']")
    assert floor is not None
    assert floor.get("type") == "plane"
    assert float(str(floor.get("pos")).split()[2]) == pytest.approx(
        -0.0649692251069, abs=1e-9
    )

    pairs = scene.findall("./contact/pair")
    robot_geoms = {geom.get("name") for geom in robot_model.findall(".//geom")}
    assert {pair.get("geom1") for pair in pairs} == {"floor"}
    assert {pair.get("geom2") for pair in pairs} == robot_geoms


def test_scene_robot_rests_on_floor(tmp_path: Path) -> None:
    mujoco = pytest.importorskip("mujoco")
    output, _report = _export(tmp_path, "rest", export_hidden=False)
    model = mujoco.MjModel.from_xml_path(str(output.with_name("scene.xml")))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    root_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "occ_0010")
    initial_z = float(data.xpos[root_id][2])

    for _ in range(500):
        mujoco.mj_step(model, data)

    final_z = float(data.xpos[root_id][2])
    assert final_z > -0.0649692251069 + 0.02
    assert final_z == pytest.approx(initial_z, abs=0.01)


def test_baseline_export_is_deterministic(tmp_path: Path) -> None:
    inputs = (ASSEMBLY, METADATA, GEOMETRY)
    first = tmp_path / "first" / "Robot.xml"
    second = tmp_path / "second" / "Robot.xml"
    export_model(*inputs, first, config_path=CONFIG)
    export_model(*inputs, second, config_path=CONFIG)
    assert first.read_bytes() == second.read_bytes()


def test_invalid_scale_is_rejected(tmp_path: Path) -> None:
    with pytest.raises(ExportError):
        export_model(
            ASSEMBLY,
            METADATA,
            GEOMETRY,
            tmp_path / "unused.xml",
            mesh_scale=0,
        )


def test_missing_geometry_fails_without_partial_model(tmp_path: Path) -> None:
    empty_zip = tmp_path / "empty.zip"
    with zipfile.ZipFile(empty_zip, "w"):
        pass
    output = tmp_path / "Robot.xml"
    with pytest.raises(ExportError):
        export_model(ASSEMBLY, METADATA, empty_zip, output)
    assert not output.exists()


def test_export_config_requires_explicit_boolean(tmp_path: Path) -> None:
    missing = _write_config(tmp_path / "missing.json", {})
    wrong_type = _write_config(tmp_path / "wrong.json", {"export_hidden": "false"})
    wrong_root_type = _write_config(
        tmp_path / "wrong_root.json",
        {"export_hidden": False, "root_bodies_static": "true"},
    )
    default_root = _write_config(
        tmp_path / "default_root.json",
        {"export_hidden": False},
    )
    static_root = _write_config(
        tmp_path / "static_root.json",
        {"export_hidden": False, "root_bodies_static": True},
    )
    with pytest.raises(ExportError, match="export_hidden"):
        ExportConfig.load(missing)
    with pytest.raises(ExportError, match="export_hidden"):
        ExportConfig.load(wrong_type)
    with pytest.raises(ExportError, match="root_bodies_static"):
        ExportConfig.load(wrong_root_type)
    with pytest.raises(ExportError, match="does not exist"):
        ExportConfig.load(tmp_path / "absent.json")
    assert ExportConfig.load(default_root).root_bodies_static is False
    assert ExportConfig.load(static_root).root_bodies_static is True


def test_export_hidden_controls_occurrences_moves_and_relations(tmp_path: Path) -> None:
    visible_xml, visible_report = _export(tmp_path, "visible", export_hidden=False)
    hidden_xml, hidden_report = _export(tmp_path, "hidden", export_hidden=True)

    assert visible_report["occurrences_exported"] == 13
    assert visible_report["unique_meshes"] == 10
    assert visible_report["joints_exported"] == 6
    assert hidden_report["occurrences_exported"] == 21
    assert hidden_report["unique_meshes"] == 12
    assert hidden_report["joints_exported"] == 7

    visible_model = ET.parse(visible_xml).getroot()
    hidden_model = ET.parse(hidden_xml).getroot()
    assert len(visible_model.findall(".//body")) == 13
    assert len(hidden_model.findall(".//body")) == 21

    visible_keys = {body.get("name") for body in visible_model.findall(".//body")}
    hidden_keys = {body.get("name") for body in hidden_model.findall(".//body")}
    assert "occ_0005" not in visible_keys  # Hidden TestComponent in the root.
    assert "occ_0018" not in visible_keys  # Child of hidden Subassembly <1>.
    assert "occ_0021" not in visible_keys  # Standard bolt under that subassembly.
    assert "occ_0005" in hidden_keys
    assert "occ_0018" in hidden_keys
    assert "occ_0021" in hidden_keys

    for warnings in (visible_report["warnings"], hidden_report["warnings"]):
        assert any("Rack and pinion 1" in item and "RACK_AND_PINION" in item for item in warnings)
        assert any("Gear ratio" in item and "'GEAR'" in item for item in warnings)
        assert any("Linear 1" in item and "'LINEAR'" in item for item in warnings)

    visible_joints = {
        joint.get("name") for joint in visible_model.findall(".//joint")
    }
    hidden_joints = {
        joint.get("name") for joint in hidden_model.findall(".//joint")
    }
    # The Revolute 1 child has no source mass, so its joint is omitted rather
    # than fabricating mass to make MuJoCo accept it.
    assert "joint_Revolute_1_occ_0022" not in visible_joints
    assert "joint_Revolute_1_occ_0022" not in hidden_joints
    assert "joint_dof_supaslida_occ_0020" not in visible_joints
    assert "joint_dof_supaslida_occ_0020" in hidden_joints
    for warnings in (visible_report["warnings"], hidden_report["warnings"]):
        assert any(
            "Revolute 1" in item and "occ_0022" in item and "omitted" in item
            for item in warnings
        )


def test_root_bodies_are_dynamic_by_default_and_configurable(tmp_path: Path) -> None:
    dynamic_xml, _ = _export(tmp_path, "dynamic", export_hidden=False)
    explicit_dynamic_xml, _ = _export(
        tmp_path,
        "explicit_dynamic",
        export_hidden=False,
        root_bodies_static=False,
    )
    static_xml, _ = _export(
        tmp_path,
        "static",
        export_hidden=False,
        root_bodies_static=True,
    )

    dynamic_model = ET.parse(dynamic_xml).getroot()
    static_model = ET.parse(static_xml).getroot()
    dynamic_roots = {
        body.get("name"): body for body in dynamic_model.findall("./worldbody/body")
    }

    assert set(dynamic_roots) == {"occ_0010", "occ_0013", "occ_0023"}
    # Only the root with source mass receives a free joint. Massless roots stay
    # static instead of receiving fabricated mass.
    assert list(dynamic_roots["occ_0010"])[0].tag == "freejoint"
    assert dynamic_roots["occ_0013"].find("freejoint") is None
    assert dynamic_roots["occ_0023"].find("freejoint") is None
    assert all(
        nested.find("freejoint") is None
        for root in dynamic_roots.values()
        for nested in root.findall(".//body")
    )
    assert len(dynamic_model.findall(".//freejoint")) == 1
    assert explicit_dynamic_xml.read_bytes() == dynamic_xml.read_bytes()

    assert static_model.findall("./worldbody/body")
    assert not static_model.findall(".//freejoint")
    assert len(static_model.findall(".//body")) == len(dynamic_model.findall(".//body"))
    assert len(static_model.findall(".//geom")) == len(dynamic_model.findall(".//geom"))


def test_missing_mass_is_reported_and_never_fabricated(tmp_path: Path) -> None:
    xml_path, report = _export(tmp_path, "mass", export_hidden=True)
    mass_warnings = [
        item for item in report["warnings"] if "has no usable source mass" in item
    ]
    assert len(mass_warnings) == 5
    assert any("Stud" in item for item in mass_warnings)
    assert any("TestComponent" in item for item in mass_warnings)
    assert any("Countersunk Bolt" in item for item in mass_warnings)
    assert not any("0.0001" in item or "fallback" in item for item in report["warnings"])

    model = ET.parse(xml_path).getroot()
    for key in ("occ_0005", "occ_0013", "occ_0022", "occ_0023", "occ_0021"):
        assert _body_geom(model, key).get("mass") == "0"
    assert _body_geom(model, "occ_0010").get("mass") == "0.716096311218"
    missing_mass = {item["part"] for item in report["missing_mass"]}
    assert {"Stud", "TestComponent", "Countersunk Bolt #10-24 x 0.25"} <= missing_mass

    # Parts with source mass but no source inertia use MuJoCo's mesh-based
    # inertia approximation from the source mass, with an explicit warning.
    assert any(
        "Source inertia is missing for part 'Body'" in item
        and "mesh geometry and the source mass" in item
        for item in report["warnings"]
    )
    # The Pinion has a source inertia tensor; it is emitted explicitly.
    pinion_body = next(
        body for body in model.findall(".//body") if body.get("name") == "occ_0008"
    )
    inertial = pinion_body.find("inertial")
    assert inertial is not None
    assert float(str(inertial.get("mass"))) == pytest.approx(0.0907184736)
    assert [float(value) for value in str(inertial.get("fullinertia")).split()] == pytest.approx(
        [
            4.849589090565685e-6,
            7.330444349231575e-6,
            4.91951902648989e-6,
            0.0,
            6.215836475847608e-8,
            0.0,
        ]
    )
    assert _body_geom(model, "occ_0008").get("mass") == "0"


def test_standard_content_uses_medium_gray(tmp_path: Path) -> None:
    xml_path, _report = _export(tmp_path, "gray", export_hidden=True)
    model = ET.parse(xml_path).getroot()
    geom = _body_geom(model, "occ_0021")
    rgba = _material_rgba(model, str(geom.get("material")))
    assert rgba == pytest.approx((137 / 255, 137 / 255, 137 / 255, 1.0))


def test_metadata_fallback_resolves_root_and_subassembly_configs(tmp_path: Path) -> None:
    xml_path, _report = _export(tmp_path, "fallback", export_hidden=True)
    model = ET.parse(xml_path).getroot()

    blue = _material_rgba(model, str(_body_geom(model, "occ_0005").get("material")))
    yellow_root = _material_rgba(model, str(_body_geom(model, "occ_0013").get("material")))
    yellow_sub_1 = _material_rgba(model, str(_body_geom(model, "occ_0022").get("material")))
    yellow_sub_2 = _material_rgba(model, str(_body_geom(model, "occ_0023").get("material")))

    assert blue == pytest.approx((157 / 255, 207 / 255, 237 / 255, 1.0))
    assert yellow_root == pytest.approx((255 / 255, 193 / 255, 14 / 255, 1.0))
    assert yellow_sub_1 == pytest.approx(yellow_root)
    assert yellow_sub_2 == pytest.approx(yellow_root)


def test_metadata_is_version_preferred_without_borrowing_config_mass(tmp_path: Path) -> None:
    metadata = json.loads(METADATA.read_text(encoding="utf-8"))
    current = next(
        entry
        for entry in metadata["children"]
        if entry.get("requestInfo", {}).get("elementId") == "60bd3f1b85c8e35cc203f0be"
        and entry.get("requestInfo", {}).get("wvmId") == "1d26bec1e8e23ab57dc8f321"
    )
    current["propertyIdToValue"]["57f3fb8efa3416c06701d626"] = json.dumps(
        {"computed": 0.5, "useOverride": False}
    )
    older = copy.deepcopy(current)
    older["requestInfo"]["wvmId"] = "000000000000000000000000"
    older["propertyIdToValue"]["57f3fb8efa3416c06701d60c"] = json.dumps(
        {
            "color": {"red": 10, "green": 200, "blue": 30},
            "isGenerated": False,
            "opacity": 255,
        }
    )
    older["propertyIdToValue"]["57f3fb8efa3416c06701d626"] = json.dumps(
        {"computed": 2.0, "useOverride": False}
    )
    metadata["children"].append(older)
    updated_metadata = tmp_path / "metadata.json"
    updated_metadata.write_text(json.dumps(metadata), encoding="utf-8")

    xml_path, _report = _export(
        tmp_path,
        "versioned",
        export_hidden=True,
        metadata=updated_metadata,
    )
    model = ET.parse(xml_path).getroot()
    yellow = (255 / 255, 193 / 255, 14 / 255, 1.0)
    green = (10 / 255, 200 / 255, 30 / 255, 1.0)
    true_geom = _body_geom(model, "occ_0013")
    false_geom = _body_geom(model, "occ_0022")
    assert _material_rgba(model, str(true_geom.get("material"))) == pytest.approx(yellow)
    assert _material_rgba(model, str(false_geom.get("material"))) == pytest.approx(yellow)
    assert _material_rgba(model, str(true_geom.get("material"))) != pytest.approx(green)
    assert true_geom.get("mass") == "0.5"
    # The other configuration can share color/material, but not mass.
    assert false_geom.get("mass") == "0"


def test_duplicate_metadata_entries_are_supported(tmp_path: Path) -> None:
    baseline_xml, _ = _export(tmp_path, "single", export_hidden=True)
    metadata = json.loads(METADATA.read_text(encoding="utf-8"))
    metadata["children"] = metadata["children"] + copy.deepcopy(metadata["children"])
    duplicated_metadata = tmp_path / "metadata_duplicated.json"
    duplicated_metadata.write_text(json.dumps(metadata), encoding="utf-8")
    duplicated_xml, _ = _export(
        tmp_path,
        "duplicated",
        export_hidden=True,
        metadata=duplicated_metadata,
    )
    assert baseline_xml.read_bytes() == duplicated_xml.read_bytes()


def test_cli_uses_export_config_and_geometry_defaults(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.chdir(ROOT)
    output = tmp_path / "Robot.xml"
    assert cli_main(["export", "--output", str(output)]) == 0
    validate_xml(output)
    report = json.loads(output.with_suffix(".report.json").read_text(encoding="utf-8"))
    assert report["occurrences_exported"] == 13
