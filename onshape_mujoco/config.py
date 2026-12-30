"""Export configuration loading."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

from .onshape import ExportError


@dataclass(frozen=True)
class ExportConfig:
    export_hidden: bool
    root_bodies_static: bool = False

    @classmethod
    def load(cls, path: Path) -> "ExportConfig":
        if not path.is_file():
            raise ExportError(f"Export config does not exist: '{path}'.")
        try:
            with path.open("r", encoding="utf-8") as stream:
                data = json.load(stream)
        except (OSError, json.JSONDecodeError) as exc:
            raise ExportError(f"Could not read export config '{path}': {exc}") from exc
        if not isinstance(data, dict):
            raise ExportError(f"Export config '{path}' must contain a JSON object.")
        if "export_hidden" not in data:
            raise ExportError(
                f"Export config '{path}' must explicitly define 'export_hidden'."
            )
        export_hidden = data["export_hidden"]
        if not isinstance(export_hidden, bool):
            raise ExportError(
                f"Export config '{path}' field 'export_hidden' must be a boolean."
            )
        root_bodies_static = data.get("root_bodies_static", False)
        if not isinstance(root_bodies_static, bool):
            raise ExportError(
                f"Export config '{path}' field 'root_bodies_static' must be a boolean."
            )
        return cls(
            export_hidden=export_hidden,
            root_bodies_static=root_bodies_static,
        )
