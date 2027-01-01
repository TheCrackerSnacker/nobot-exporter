from __future__ import annotations

import base64
import io
import json
import urllib.error
import zipfile
from pathlib import Path

import pytest

from onshape_mujoco import acquisition
from onshape_mujoco.cli import main as cli_main
from onshape_mujoco.onshape import ExportError

ROOT = Path(__file__).resolve().parents[1]
EXPORT = ROOT / "export"
ASSEMBLY = json.loads((EXPORT / "assembly.json").read_text(encoding="utf-8"))
METADATA = json.loads((EXPORT / "metadata.json").read_text(encoding="utf-8"))
TARGET_URL = (
    "https://cad.onshape.com/documents/e91e36c63cca54bfbdc0405b/"
    "w/75d71b4a23595941e0bd4c86/e/d906dc673fe307f1dceaff19"
)
TEST_ENV = {
    "ONSHAPE_API": "https://api.example.test",
    "ONSHAPE_ACCESS_KEY": "TEST-ACCESS-KEY-VALUE",
    "ONSHAPE_SECRET_KEY": "TEST-SECRET-KEY-VALUE",
}


class _FakeResponse:
    def __init__(self, payload: dict) -> None:
        self.payload = json.dumps(payload).encode("utf-8")

    def read(self) -> bytes:
        return self.payload

    def __enter__(self) -> "_FakeResponse":
        return self

    def __exit__(self, *args: object) -> bool:
        return False


def _fake_urlopen(calls: list, responses: dict | None = None):
    payloads = responses or {"assembly": ASSEMBLY, "metadata": METADATA}

    def fake(request, timeout=30):
        calls.append(request)
        if "/api/assemblies/" in request.full_url:
            return _FakeResponse(payloads["assembly"])
        if "/api/metadata/" in request.full_url:
            return _FakeResponse(payloads["metadata"])
        raise AssertionError(f"Unexpected request: {request.full_url}")

    return fake


def _write_valid_zip(path: Path) -> Path:
    with zipfile.ZipFile(path, "w") as archive:
        archive.writestr("Robot - Part.stl", "solid part\nendsolid part\n")
    return path


def test_load_target_parses_urls_files_and_configuration(tmp_path: Path) -> None:
    workspace = acquisition.load_target(TARGET_URL + "/")
    assert workspace.document_id == "e91e36c63cca54bfbdc0405b"
    assert workspace.wvm_type == "w"
    assert workspace.wvm_id == "75d71b4a23595941e0bd4c86"
    assert workspace.element_id == "d906dc673fe307f1dceaff19"
    assert workspace.configuration is None

    version = acquisition.load_target(
        "https://cad.onshape.com/documents/doc/v/ver/e/elem?configuration=List_A%3D1"
    )
    assert (version.document_id, version.wvm_type, version.wvm_id, version.element_id) == (
        "doc",
        "v",
        "ver",
        "elem",
    )
    assert version.configuration == "List_A=1"

    target_file = tmp_path / "target.txt"
    target_file.write_text(f"# comment\n\n  {TARGET_URL}  \n", encoding="utf-8")
    assert acquisition.load_target(target_file).document_id == workspace.document_id

    with pytest.raises(ExportError, match="recognizable Onshape"):
        acquisition.load_target("https://cad.onshape.com/documents/only-doc")
    with pytest.raises(ExportError, match="neither an Onshape URL"):
        acquisition.load_target(tmp_path / "missing.txt")
    empty = tmp_path / "empty.txt"
    empty.write_text("# nothing\n", encoding="utf-8")
    with pytest.raises(ExportError, match="does not contain"):
        acquisition.load_target(empty)


def test_build_requests_has_two_endpoints_and_propagates_target() -> None:
    workspace = acquisition.load_target(TARGET_URL)
    requests = acquisition.build_requests(workspace)
    assert [request.name for request in requests] == ["assembly", "metadata"]
    assert requests[0].path == (
        "/api/assemblies/d/e91e36c63cca54bfbdc0405b/w/75d71b4a23595941e0bd4c86/"
        "e/d906dc673fe307f1dceaff19"
    )
    assert requests[0].params == (("includeMateFeatures", "true"),)
    assert requests[1].path == (
        "/api/metadata/d/e91e36c63cca54bfbdc0405b/w/75d71b4a23595941e0bd4c86/"
        "e/d906dc673fe307f1dceaff19/assembly-debug"
    )
    assert requests[1].params == ()

    version = acquisition.build_requests(
        acquisition.load_target(
            "https://cad.onshape.com/documents/e91e36c63cca54bfbdc0405b/"
            "v/1d26bec1e8e23ab57dc8f321/e/d906dc673fe307f1dceaff19"
        )
    )
    assert "/v/1d26bec1e8e23ab57dc8f321/" in version[0].path
    assert version[0].path != requests[0].path

    configured = acquisition.build_requests(
        acquisition.load_target(TARGET_URL + "?configuration=List_A%3D1")
    )
    assert configured[0].params[-1] == ("configuration", "List_A=1")
    assert configured[1].params == (("configuration", "List_A=1"),)


def test_acquire_fetches_directly_and_writes_local_files(tmp_path: Path, monkeypatch) -> None:
    calls: list = []
    monkeypatch.setattr(acquisition.urllib.request, "urlopen", _fake_urlopen(calls))
    geometry = _write_valid_zip(tmp_path / "geometry.zip")
    output = tmp_path / "export"

    first = acquisition.acquire_document(
        TARGET_URL,
        output,
        env_file=None,
        geometry=geometry,
        environ=TEST_ENV,
    )
    assert len(calls) == 2
    assembly_request, metadata_request = calls
    assert assembly_request.full_url == (
        "https://api.example.test/api/assemblies/d/e91e36c63cca54bfbdc0405b/"
        "w/75d71b4a23595941e0bd4c86/e/d906dc673fe307f1dceaff19?includeMateFeatures=true"
    )
    assert metadata_request.full_url == (
        "https://api.example.test/api/metadata/d/e91e36c63cca54bfbdc0405b/"
        "w/75d71b4a23595941e0bd4c86/e/d906dc673fe307f1dceaff19/assembly-debug"
    )
    expected_auth = "Basic " + base64.b64encode(
        b"TEST-ACCESS-KEY-VALUE:TEST-SECRET-KEY-VALUE"
    ).decode("ascii")
    assert assembly_request.headers["Authorization"] == expected_auth
    assert metadata_request.headers["Authorization"] == expected_auth

    assert json.loads((output / "assembly.json").read_text(encoding="utf-8")) == ASSEMBLY
    assert json.loads((output / "metadata.json").read_text(encoding="utf-8")) == METADATA
    record = json.loads((output / "acquisition.json").read_text(encoding="utf-8"))
    assert record["target"]["documentId"] == "e91e36c63cca54bfbdc0405b"
    assert record["geometry"]["stlCount"] == 1
    assert record["requests"] == [
        {
            "name": "assembly",
            "params": {"includeMateFeatures": "true"},
            "path": (
                "/api/assemblies/d/e91e36c63cca54bfbdc0405b/w/75d71b4a23595941e0bd4c86/"
                "e/d906dc673fe307f1dceaff19"
            ),
        },
        {
            "name": "metadata",
            "params": {},
            "path": (
                "/api/metadata/d/e91e36c63cca54bfbdc0405b/w/75d71b4a23595941e0bd4c86/"
                "e/d906dc673fe307f1dceaff19/assembly-debug"
            ),
        },
    ]
    assert set(record) == {"geometry", "outputs", "requests", "target"}
    assert set(record["outputs"]) == {"assembly", "metadata"}
    assert set(first) == {"geometry", "outputs", "target"}
    assert set(first["outputs"]) == {"assembly", "metadata", "record"}
    assert {path.name for path in output.iterdir()} == {
        "acquisition.json",
        "assembly.json",
        "metadata.json",
    }
    for path in (output / "assembly.json", output / "metadata.json", output / "acquisition.json"):
        contents = path.read_text(encoding="utf-8")
        assert "TEST-ACCESS-KEY-VALUE" not in contents
        assert "TEST-SECRET-KEY-VALUE" not in contents

    first_assembly = (output / "assembly.json").read_bytes()
    first_metadata = (output / "metadata.json").read_bytes()

    # Every acquisition run fetches fresh responses.
    second = acquisition.acquire_document(
        TARGET_URL,
        output,
        env_file=None,
        geometry=geometry,
        environ=TEST_ENV,
    )
    assert len(calls) == 4
    assert set(second) == {"geometry", "outputs", "target"}
    assert (output / "assembly.json").read_bytes() == first_assembly
    assert (output / "metadata.json").read_bytes() == first_metadata


def test_acquire_requires_credentials_before_network(tmp_path: Path, monkeypatch) -> None:
    def fail_network(*args, **kwargs):
        raise AssertionError("acquisition must validate credentials before requesting")

    monkeypatch.setattr(acquisition.urllib.request, "urlopen", fail_network)
    with pytest.raises(ExportError, match="ONSHAPE_ACCESS_KEY"):
        acquisition.acquire_document(
            TARGET_URL,
            tmp_path / "out",
            env_file=None,
            environ={},
        )


def test_credentials_loading_and_errors(tmp_path: Path) -> None:
    env_file = tmp_path / ".env"
    env_file.write_text(
        "ONSHAPE_API=https://cad.onshape.com/\n"
        "ONSHAPE_ACCESS_KEY='file-access'\n"
        'ONSHAPE_SECRET_KEY="file-secret"\n',
        encoding="utf-8",
    )
    credentials = acquisition.load_credentials(env_file, environ={})
    assert credentials.base_url == "https://cad.onshape.com"
    assert credentials.access_key == "file-access"
    assert credentials.secret_key == "file-secret"

    override = acquisition.load_credentials(
        env_file,
        environ={
            "ONSHAPE_API": "https://override.example",
            "ONSHAPE_ACCESS_KEY": "env-access",
            "ONSHAPE_SECRET_KEY": "env-secret",
        },
    )
    assert override.base_url == "https://override.example"
    assert override.access_key == "env-access"

    with pytest.raises(ExportError, match="ONSHAPE_ACCESS_KEY"):
        acquisition.load_credentials(
            env_file, environ={"ONSHAPE_ACCESS_KEY": "", "ONSHAPE_SECRET_KEY": ""}
        )

    with pytest.raises(ExportError, match="Invalid Onshape API base URL"):
        acquisition.load_credentials(
            None,
            environ={
                "ONSHAPE_API": "not-a-url",
                "ONSHAPE_ACCESS_KEY": "a",
                "ONSHAPE_SECRET_KEY": "b",
            },
        )


def test_acquire_reports_http_and_network_errors(tmp_path: Path, monkeypatch) -> None:
    def unauthorized(request, timeout=30):
        raise urllib.error.HTTPError(
            request.full_url, 401, "Unauthorized", hdrs=None, fp=io.BytesIO(b"denied")
        )

    monkeypatch.setattr(acquisition.urllib.request, "urlopen", unauthorized)
    with pytest.raises(ExportError, match="rejected the API credentials.*401"):
        acquisition.acquire_document(
            TARGET_URL,
            tmp_path / "out",
            env_file=None,
            environ=TEST_ENV,
        )

    def unreachable(request, timeout=30):
        raise urllib.error.URLError("network disabled")

    monkeypatch.setattr(acquisition.urllib.request, "urlopen", unreachable)
    with pytest.raises(ExportError, match="Could not reach Onshape"):
        acquisition.acquire_document(
            TARGET_URL,
            tmp_path / "out2",
            env_file=None,
            environ=TEST_ENV,
        )


def test_acquire_rejects_mismatched_target_response(tmp_path: Path, monkeypatch) -> None:
    bad_metadata = json.loads(json.dumps(METADATA))
    bad_metadata["requestInfo"]["elementId"] = "different-element"
    calls: list = []
    monkeypatch.setattr(
        acquisition.urllib.request,
        "urlopen",
        _fake_urlopen(calls, {"assembly": ASSEMBLY, "metadata": bad_metadata}),
    )
    with pytest.raises(ExportError, match="does not match the target"):
        acquisition.acquire_document(
            TARGET_URL,
            tmp_path,
            env_file=None,
            environ=TEST_ENV,
        )


def test_validate_geometry_zip_errors(tmp_path: Path) -> None:
    with pytest.raises(ExportError, match="does not exist"):
        acquisition.validate_geometry_zip(tmp_path / "missing.zip")

    bad = tmp_path / "bad.zip"
    bad.write_text("not a zip", encoding="utf-8")
    with pytest.raises(ExportError, match="not valid"):
        acquisition.validate_geometry_zip(bad)

    empty = tmp_path / "empty.zip"
    with zipfile.ZipFile(empty, "w") as archive:
        archive.writestr("readme.txt", "no stl here")
    with pytest.raises(ExportError, match="does not contain any STL"):
        acquisition.validate_geometry_zip(empty)


def test_cli_acquire_fetches_and_writes_responses(tmp_path: Path, monkeypatch, capsys) -> None:
    calls: list = []
    monkeypatch.setattr(acquisition.urllib.request, "urlopen", _fake_urlopen(calls))
    for name in TEST_ENV:
        monkeypatch.delenv(name, raising=False)
    env_file = tmp_path / "test.env"
    env_file.write_text(
        "\n".join(f"{name}={value}" for name, value in TEST_ENV.items()) + "\n",
        encoding="utf-8",
    )
    geometry = _write_valid_zip(tmp_path / "Robot.zip")
    target_file = tmp_path / "target.txt"
    target_file.write_text(TARGET_URL + "\n", encoding="utf-8")
    output = tmp_path / "acquired"

    result = cli_main(
        [
            "acquire",
            "--target",
            str(target_file),
            "--output-dir",
            str(output),
            "--geometry",
            str(geometry),
            "--env-file",
            str(env_file),
        ]
    )
    assert result == 0
    report = json.loads(capsys.readouterr().out)
    assert set(report) == {"geometry", "outputs", "target"}
    assert len(calls) == 2
    assert {path.name for path in output.iterdir()} == {
        "acquisition.json",
        "assembly.json",
        "metadata.json",
    }
