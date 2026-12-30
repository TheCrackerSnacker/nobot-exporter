# Implementation Plan

## 1. Config and CLI

- Add `export/export_config.json` containing the `export_hidden` boolean.
- Add a typed `ExportConfig` loader. `export_hidden` must be explicitly present; a missing key is an error.
- Wire the config into the CLI and exporter entry points so hidden filtering is controlled in one place.
- Update CLI defaults off the deleted `export/Robot(24).zip` path.
- Keep offline operation as the default. Live Onshape acquisition remains explicit opt-in.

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
- If a part identity has no usable mass:
  - Assign the low fallback mass of 0.1 g (`0.0001` kg).
  - Emit a warning identifying the part name and identity.
- Surface warnings in CLI output and any generated warning/report data.
- Do not invent mass from geometry, volume, or another configuration.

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
- Validate that `Revolute 1` resolves correctly once missing-mass handling produces valid bodies.

## 6. Validation and tests

Extend the tests to cover:

- Metadata flattening across root and subassemblies.
- Duplicate metadata entries and deduplication behavior.
- Configuration fallback for color/material.
- Version isolation so metadata is not reused across versions.
- Standard-content color fallback to `#898989`.
- Missing-mass fallback to `0.0001` kg and warning generation.
- Nested occurrence hidden propagation.
- Hidden occurrence and mate removal under `export_hidden=false`.
- Nested mate-path resolution, including `Fastened 6`.
- Warnings for all three unsupported mate relations.
- Fixture-level output counts for both `export_hidden` modes.
- Consistency between STL files, the exported ZIP, manifest, and assembly references.

Note: the current environment has no `uv`, no project virtual environment, and system Python lacks `numpy`/`mujoco`. Tests should be run in a prepared environment or the setup requirement should be documented.

## 7. Documentation and fixture refresh

- Update `README.md` for current counts, CLI usage, and the new config file.
- Document:
  - `export/export_config.json` and `export_hidden`
  - metadata fallback rules
  - standard-content color handling
  - 0.1 g fallback mass and warnings
  - unsupported mate relations and warnings
- Check whether `export/metadata.json` needs a fresh fixture export to include the current linked `1d26bec1…` version. Do not make live API calls unless explicitly approved.
- Review dirty working-tree artifacts (`export/Robot.zip`, extracted `export/Robot/`, deleted `export/Robot(24).zip`, updated JSON fixtures) and decide which generated files should be committed or ignored.
