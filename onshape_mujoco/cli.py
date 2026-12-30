"""Command line interface."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .exporter import ExportError, export_model, validate_xml


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="onshape-mujoco",
        description="Build a MuJoCo MJCF model from local Onshape export files.",
    )
    subparsers = parser.add_subparsers(dest="command", required=True)
    export_parser = subparsers.add_parser("export", help="Export local assembly data to MJCF.")
    export_parser.add_argument("--assembly", type=Path, default=Path("export/assembly.json"))
    export_parser.add_argument("--metadata", type=Path, default=Path("export/metadata.json"))
    export_parser.add_argument("--geometry", type=Path, default=Path("export/Robot.zip"))
    export_parser.add_argument(
        "--config",
        type=Path,
        default=Path("export/export_config.json"),
        help="Export configuration JSON. Must define export_hidden and may define root_bodies_static.",
    )
    export_parser.add_argument("--output", type=Path, default=Path("build/Robot.xml"))
    export_parser.add_argument(
        "--mesh-scale",
        type=float,
        default=1.0,
        help="Scale STL coordinates. The default is 1.0.",
    )
    validate_parser = subparsers.add_parser("validate", help="Validate an MJCF file and its meshes.")
    validate_parser.add_argument("model", type=Path)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    try:
        if args.command == "export":
            report = export_model(
                args.assembly,
                args.metadata,
                args.geometry,
                args.output,
                args.mesh_scale,
                config_path=args.config,
            )
            validate_xml(args.output)
            validate_xml(args.output.with_name(report["scene"]))
            print(json.dumps(report, indent=2))
            print(f"\nWrote {args.output}")
            return 0
        validate_xml(args.model)
        print(f"Valid MJCF XML: {args.model}")
        return 0
    except ExportError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
