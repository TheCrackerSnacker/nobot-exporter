"""Command line interface."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .acquisition import acquire_document
from .exporter import ExportError, export_model, validate_xml


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="onshape-mujoco",
        description="Acquire Onshape assembly data and build a MuJoCo MJCF model.",
    )
    subparsers = parser.add_subparsers(dest="command", required=True)
    acquire_parser = subparsers.add_parser(
        "acquire",
        help="Fetch assembly and metadata responses directly from Onshape.",
    )
    acquire_parser.add_argument(
        "--target",
        default="target.txt",
        help="Onshape document URL or path to a file containing one. Default: target.txt.",
    )
    acquire_parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("export"),
        help="Directory for assembly.json, metadata.json, and acquisition.json.",
    )
    acquire_parser.add_argument(
        "--geometry",
        type=Path,
        default=Path("export/Robot.zip"),
        help="Manually exported Onshape geometry ZIP to validate.",
    )
    acquire_parser.add_argument(
        "--env-file",
        type=Path,
        default=Path(".env"),
        help="Optional .env file for Onshape credentials. Default: .env.",
    )
    acquire_parser.add_argument(
        "--timeout",
        type=float,
        default=30.0,
        help="HTTP timeout in seconds. Default: 30.",
    )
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
        "--ir",
        type=Path,
        default=None,
        help="Optional path for deterministic intermediate-representation JSON.",
    )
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
        if args.command == "acquire":
            report = acquire_document(
                args.target,
                args.output_dir,
                env_file=args.env_file,
                geometry=args.geometry,
                timeout=args.timeout,
            )
            print(json.dumps(report, indent=2, sort_keys=True))
            return 0
        if args.command == "export":
            report = export_model(
                args.assembly,
                args.metadata,
                args.geometry,
                args.output,
                args.mesh_scale,
                config_path=args.config,
                ir_path=args.ir,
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
