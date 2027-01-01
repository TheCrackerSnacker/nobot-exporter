"""Onshape acquisition: target parsing and direct API requests."""

from __future__ import annotations

import base64
import hashlib
import json
import os
import re
import urllib.error
import urllib.parse
import urllib.request
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

from .onshape import ExportError

DEFAULT_API_URL = "https://cad.onshape.com"
ENV_API = "ONSHAPE_API"
ENV_ACCESS_KEY = "ONSHAPE_ACCESS_KEY"
ENV_SECRET_KEY = "ONSHAPE_SECRET_KEY"

_DOCUMENT_PATH = re.compile(
    r"/documents/(?P<document>[^/]+)/(?P<wvm>[wv])/(?P<wvm_id>[^/]+)/e/(?P<element>[^/]+)"
)


@dataclass(frozen=True)
class Target:
    """Identity extracted from an Onshape document URL."""

    document_id: str
    wvm_type: str
    wvm_id: str
    element_id: str
    configuration: str | None = None
    url: str = ""

    @property
    def wvm_segment(self) -> str:
        return f"{self.wvm_type}/{self.wvm_id}"


@dataclass(frozen=True)
class ApiRequest:
    """One Onshape API request used by the acquisition workflow."""

    name: str
    path: str
    params: tuple[tuple[str, str], ...] = ()


@dataclass(frozen=True)
class OnshapeCredentials:
    base_url: str
    access_key: str
    secret_key: str


def _read_target_text(value: str) -> str:
    candidate = value.strip()
    if candidate.startswith(("http://", "https://")):
        return candidate
    path = Path(candidate)
    if not path.is_file():
        raise ExportError(
            f"Target '{value}' is neither an Onshape URL nor an existing target file."
        )
    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except OSError as exc:
        raise ExportError(f"Could not read target file '{path}': {exc}") from exc
    for line in lines:
        stripped = line.strip()
        if stripped and not stripped.startswith("#"):
            return stripped
    raise ExportError(f"Target file '{path}' does not contain an Onshape URL.")


def load_target(value: str | Path) -> Target:
    """Resolve a URL or target file path to an Onshape document identity."""
    text = _read_target_text(str(value))
    parsed = urllib.parse.urlsplit(text)
    if parsed.scheme not in ("http", "https") or not parsed.netloc:
        raise ExportError(
            f"Target '{text}' is not a valid Onshape document URL. "
            "Expected a URL like https://cad.onshape.com/documents/<id>/w/<id>/e/<id>."
        )
    match = _DOCUMENT_PATH.search(parsed.path)
    if match is None:
        raise ExportError(
            f"Target '{text}' is not a recognizable Onshape document URL. "
            "Expected /documents/<document>/w|v/<workspace-or-version>/e/<element>."
        )
    query = urllib.parse.parse_qs(parsed.query)
    configurations = query.get("configuration") or []
    return Target(
        document_id=match.group("document"),
        wvm_type=match.group("wvm"),
        wvm_id=match.group("wvm_id"),
        element_id=match.group("element"),
        configuration=configurations[0] if configurations else None,
        url=text,
    )


def build_requests(target: Target) -> tuple[ApiRequest, ...]:
    """Return the assembly and metadata requests for a target."""
    params: list[tuple[str, str]] = [("includeMateFeatures", "true")]
    metadata_params: list[tuple[str, str]] = []
    if target.configuration:
        params.append(("configuration", target.configuration))
        metadata_params.append(("configuration", target.configuration))
    prefix = (
        f"/api/assemblies/d/{target.document_id}/{target.wvm_segment}"
        f"/e/{target.element_id}"
    )
    metadata_path = (
        f"/api/metadata/d/{target.document_id}/{target.wvm_segment}"
        f"/e/{target.element_id}/assembly-debug"
    )
    return (
        ApiRequest(
            name="assembly",
            path=prefix,
            params=tuple(params),
        ),
        ApiRequest(
            name="metadata",
            path=metadata_path,
            params=tuple(metadata_params),
        ),
    )


def _parse_env_file(path: Path) -> dict[str, str]:
    values: dict[str, str] = {}
    if not path.is_file():
        return values
    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except OSError as exc:
        raise ExportError(f"Could not read environment file '{path}': {exc}") from exc
    for line in lines:
        stripped = line.strip()
        if not stripped or stripped.startswith("#") or "=" not in stripped:
            continue
        if stripped.startswith("export "):
            stripped = stripped[len("export ") :].strip()
        key, raw_value = stripped.split("=", 1)
        value = raw_value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in ("'", '"'):
            value = value[1:-1]
        values[key.strip()] = value
    return values


def load_credentials(
    env_file: Path | None = Path(".env"),
    *,
    environ: Mapping[str, str] | None = None,
    base_url: str | None = None,
) -> OnshapeCredentials:
    """Load Onshape API credentials from the environment and an optional .env file."""
    environment = dict(os.environ if environ is None else environ)
    file_values = _parse_env_file(env_file) if env_file is not None else {}
    combined = {**file_values, **environment}
    access_key = combined.get(ENV_ACCESS_KEY, "").strip()
    secret_key = combined.get(ENV_SECRET_KEY, "").strip()
    if not access_key or not secret_key:
        location = f" in '{env_file}'" if env_file is not None else ""
        raise ExportError(
            f"Onshape API credentials are missing: set {ENV_ACCESS_KEY} and "
            f"{ENV_SECRET_KEY}{location} (or in the environment) before acquisition."
        )
    api_url = (base_url or combined.get(ENV_API) or DEFAULT_API_URL).strip().rstrip("/")
    parsed = urllib.parse.urlsplit(api_url)
    if parsed.scheme not in ("http", "https") or not parsed.netloc:
        raise ExportError(f"Invalid Onshape API base URL: '{api_url}'.")
    return OnshapeCredentials(
        base_url=api_url,
        access_key=access_key,
        secret_key=secret_key,
    )


def _request_json(
    request: ApiRequest,
    base_url: str,
    credentials: OnshapeCredentials,
    timeout: float,
) -> dict[str, Any]:
    url = base_url + request.path
    if request.params:
        url += "?" + urllib.parse.urlencode(request.params)
    token = base64.b64encode(
        f"{credentials.access_key}:{credentials.secret_key}".encode("utf-8")
    ).decode("ascii")
    http_request = urllib.request.Request(
        url,
        headers={
            "Authorization": f"Basic {token}",
            "Accept": "application/json",
        },
        method="GET",
    )
    try:
        with urllib.request.urlopen(http_request, timeout=timeout) as response:
            body = response.read()
    except urllib.error.HTTPError as exc:
        if exc.code in (401, 403):
            raise ExportError(
                f"Onshape rejected the API credentials (HTTP {exc.code}) while requesting "
                f"{request.name}. Check {ENV_ACCESS_KEY} and {ENV_SECRET_KEY}."
            ) from exc
        if exc.code == 404:
            raise ExportError(
                f"Onshape could not find the {request.name} for this target "
                f"(HTTP 404 at {request.path}). Check the document URL and its workspace/version."
            ) from exc
        detail = ""
        try:
            detail = exc.read(500).decode("utf-8", errors="replace").strip()
        except OSError:
            pass
        suffix = f": {detail}" if detail else ""
        raise ExportError(
            f"Onshape request for {request.name} failed with HTTP {exc.code}{suffix}"
        ) from exc
    except (urllib.error.URLError, TimeoutError, OSError) as exc:
        reason = getattr(exc, "reason", exc)
        raise ExportError(
            f"Could not reach Onshape at {base_url} for the {request.name} request: {reason}"
        ) from exc
    try:
        data = json.loads(body.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ExportError(
            f"Onshape returned invalid JSON for the {request.name} request: {exc}"
        ) from exc
    if not isinstance(data, dict):
        raise ExportError(
            f"Onshape returned a non-object JSON value for the {request.name} request."
        )
    return data


def validate_geometry_zip(path: Path) -> dict[str, Any]:
    """Validate a manually exported Onshape STL ZIP and return identifying data."""
    if not path.is_file():
        raise ExportError(
            f"Geometry ZIP does not exist: '{path}'. Export the assembly geometry "
            "from Onshape and pass it with --geometry."
        )
    try:
        with zipfile.ZipFile(path) as archive:
            names = [
                Path(name).name
                for name in archive.namelist()
                if Path(name).suffix.lower() == ".stl"
                and not Path(name).name.startswith("__MACOSX")
            ]
    except zipfile.BadZipFile as exc:
        raise ExportError(f"Geometry ZIP is not valid: '{path}'.") from exc
    if not names:
        raise ExportError(f"Geometry ZIP '{path}' does not contain any STL files.")
    duplicates = sorted({name for name in names if names.count(name) > 1})
    if duplicates:
        raise ExportError(
            f"Geometry ZIP '{path}' has duplicate STL filenames: {', '.join(duplicates)}."
        )
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    return {"file": path.name, "stlCount": len(names), "sha256": digest}


def _validate_response_identity(
    target: Target,
    assembly: dict[str, Any],
    metadata: dict[str, Any],
) -> None:
    root = assembly.get("rootAssembly")
    if not isinstance(root, dict):
        raise ExportError("Onshape assembly response has no rootAssembly object.")
    for field, expected in (
        ("documentId", target.document_id),
        ("elementId", target.element_id),
    ):
        actual = str(root.get(field) or "")
        if actual and actual != expected:
            raise ExportError(
                f"Onshape assembly response does not match the target: {field} is "
                f"'{actual}' but the target has '{expected}'."
            )
    info = metadata.get("requestInfo")
    if not isinstance(info, dict):
        raise ExportError("Onshape metadata response has no requestInfo object.")
    for field, expected in (
        ("documentId", target.document_id),
        ("elementId", target.element_id),
    ):
        actual = str(info.get(field) or "")
        if actual and actual != expected:
            raise ExportError(
                f"Onshape metadata response does not match the target: {field} is "
                f"'{actual}' but the target has '{expected}'."
            )
    for field, expected in (("wvmType", target.wvm_type), ("wvmId", target.wvm_id)):
        actual = str(info.get(field) or "")
        if actual and actual != expected:
            raise ExportError(
                f"Onshape metadata response does not match the target: {field} is "
                f"'{actual}' but the target has '{expected}'."
            )


def _write_json(path: Path, value: Any) -> str:
    text = json.dumps(value, indent=2) + "\n"
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(text, encoding="utf-8", newline="\n")
    temporary.replace(path)
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def acquire_document(
    target_value: str | Path,
    output_dir: Path,
    *,
    env_file: Path | None = Path(".env"),
    geometry: Path | None = None,
    timeout: float = 30.0,
    environ: Mapping[str, str] | None = None,
    base_url: str | None = None,
) -> dict[str, Any]:
    """Fetch assembly and metadata responses directly from Onshape and write them locally."""
    target = load_target(target_value)
    requests = build_requests(target)
    if geometry is not None:
        geometry_info = validate_geometry_zip(geometry)
    else:
        geometry_info = None

    credentials = load_credentials(env_file, environ=environ, base_url=base_url)
    responses: dict[str, dict[str, Any]] = {}
    records: list[dict[str, Any]] = []
    for request in requests:
        response = _request_json(request, credentials.base_url, credentials, timeout)
        responses[request.name] = response
        records.append(
            {
                "name": request.name,
                "params": dict(sorted(request.params)),
                "path": request.path,
            }
        )

    assembly = responses["assembly"]
    metadata = responses["metadata"]
    _validate_response_identity(target, assembly, metadata)

    output_dir.mkdir(parents=True, exist_ok=True)
    assembly_path = output_dir / "assembly.json"
    metadata_path = output_dir / "metadata.json"
    assembly_hash = _write_json(assembly_path, assembly)
    metadata_hash = _write_json(metadata_path, metadata)
    record = {
        "geometry": geometry_info,
        "outputs": {
            "assembly": {"file": assembly_path.name, "sha256": assembly_hash},
            "metadata": {"file": metadata_path.name, "sha256": metadata_hash},
        },
        "requests": records,
        "target": {
            "configuration": target.configuration,
            "documentId": target.document_id,
            "elementId": target.element_id,
            "url": target.url,
            "wvmId": target.wvm_id,
            "wvmType": target.wvm_type,
        },
    }
    record_path = output_dir / "acquisition.json"
    _write_json(record_path, record)
    return {
        "geometry": geometry_info,
        "outputs": {
            "assembly": str(assembly_path),
            "metadata": str(metadata_path),
            "record": str(record_path),
        },
        "target": record["target"],
    }


__all__ = [
    "ApiRequest",
    "OnshapeCredentials",
    "Target",
    "acquire_document",
    "build_requests",
    "load_credentials",
    "load_target",
    "validate_geometry_zip",
]
