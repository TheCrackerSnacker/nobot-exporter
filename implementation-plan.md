# Implementation Plan

## 1. Config and CLI

- Add `export/export_config.json` containing the `export_hidden` boolean.
- Add a typed `ExportConfig` loader. `export_hidden` must be explicitly present; a missing key is an error.
- Wire the config into the CLI and exporter entry points so hidden filtering is controlled in one place.
- Update CLI defaults to the current `export/Robot.zip` fixture.
- Keep export local-file and offline. Onshape acquisition remains an explicit command that fetches directly from the API.

## 2. Occurrence graph and hidden filtering

- Build an explicit occurrence graph that resolves both direct root occurrences and nested occurrence paths.
- Determine effective visibility for every occurrence:
  - `hidden` is true when the occurrence itself is hidden.
  - An occurrence is also effectively hidden when any ancestor in its path is hidden.
- When `export_hidden` is `false`:
  - Drop hidden occurrences from the exported model.
  - Drop any mate that references a dropped occurrence.
  - Skip geometry/assets that are no longer referenced.
- Validate both modes against the fixture:
  - `export_hidden=true`: 21 occurrences, 12 meshes, 15 mates.
  - `export_hidden=false`: 13 occurrences, 10 meshes, 10 kept mates.
- Decide whether to keep the extracted `export/Robot/` directory as generated output or document it as a transient/duplicate artifact.

## 3. Metadata resolution

- Flatten all metadata entries globally; root and subassembly parts use the exact same lookup.
- Index metadata by document, element, version, and configuration.
- Allow duplicate metadata entries. Dedupe identical entries during indexing without assuming entries are unique.
- Resolve each part identity as follows:
  1. Prefer the exact document/element/version/configuration entry.
  2. If that configuration is missing, allow color/material fallback to another configuration of the same element and version.
  3. For standard content, assume medium gray `#898989` when color is absent.
  4. If the part name is absent, fall back to the occurrence label, with a warning.
- Never reuse mass across different versions or unrelated elements.

## 4. Mass handling

- Use source-provided computed mass when available.
- Use metadata-provided center of mass and inertia when they are finite and physically valid (symmetric positive-definite tensor).
- If a part identity has no usable source mass, do not assign a placeholder:
  - Export the geometry with zero mass contribution.
  - Omit a free joint from a massless root subtree and omit movable joints on massless children, retaining rigid attachment instead.
  - Emit a warning identifying the part name and identity and list the asset in the report/IR as missing mass.
- Surface warnings in CLI output and any generated warning/report data.
- Do not invent mass from geometry, volume, or another configuration. When source mass exists without source inertia, report the missing inertia and rely on MuJoCo's documented uniform-mesh-density approximation from that source mass.

## 5. Mate resolution and MJCF generation

- Resolve mate endpoints using full occurrence paths, including nested subassembly paths, so `Fastened 6` maps correctly.
- Keep supported mates:
  - fastened
  - revolute
  - slider
- If a kinematic mate cannot be created because a child is unresolved or otherwise invalid, retain the fixed attachment fallback and emit a warning.
- Emit explicit warnings for unsupported mate relations:
  - `Rack and pinion 1` (`RACK_AND_PINION`)
  - `Gear ratio` (`GEAR`)
  - `Linear 1` (`LINEAR`)
- Validate that a movable mate whose child lacks source mass is omitted with a warning, and that masked geometry compiles without fabricated mass.

## 6. Validation and tests

Extend the tests to cover:

- Metadata flattening across root and subassemblies.
- Duplicate metadata entries and deduplication behavior.
- Configuration fallback for color/material.
- Version isolation so metadata is not reused across versions.
- Standard-content color fallback to `#898989`.
- Missing-mass reporting without placeholder mass, including omitted root free joints, omitted movable joints, and massless geometry.
- Nested occurrence hidden propagation.
- Hidden occurrence and mate removal under `export_hidden=false`.
- Nested mate-path resolution, including `Fastened 6`.
- Warnings for all three unsupported mate relations.
- Fixture-level output counts for both `export_hidden` modes.
- Consistency between STL files, the exported ZIP, manifest, and assembly references.

Run tests with `uv run pytest`; MuJoCo compilation tests run when the `simulation` extra is installed.

## 7. Documentation and fixture refresh

- Update `README.md` for current counts, CLI usage, direct acquisition/offline export, and the new config file.
- Document:
  - `export/export_config.json` and `export_hidden`
  - metadata fallback rules
  - standard-content color handling
  - source-based mass/inertia handling and missing-property warnings
  - deterministic IR serialization and expected IR fixture
  - unsupported mate relations and warnings
- Refresh `export/metadata.json` from live acquisition for the target URL in `target.txt`, including the current linked version.
- Keep `acquisition.json` and acquired response files secret-free. Generated `build/` output and extracted `export/Robot/` remain untracked; `export/Robot.zip` stays the geometry fixture.
