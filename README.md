# Onshape to MuJoCo Exporter

This project acquires Onshape assembly and metadata responses for a target document into local files, then converts those files and a manually exported STL ZIP into a MuJoCo MJCF model. The checked-in baseline fixture lives in `export/`.

## Requirements

* `uv`.
* Python 3.12 x86-64, pinned in `.python-version`. MuJoCo publishes no Windows ARM64 wheels, so on Windows-on-ARM the project uses the x64 interpreter under Windows emulation. Change the pin on other platforms.
* For `acquire` only: an Onshape API key pair. `export` needs no credentials or network access.

MuJoCo is an optional verification dependency in the `simulation` extra. Sync the project environment with:

```text
uv sync --extra simulation
```

Without the extra, `uv sync` still installs everything needed for export and tests; only the MuJoCo compilation check is skipped.

## Onshape API credentials

Copy the API credentials into `.env` in the project directory (the file is gitignored):

```text
ONSHAPE_API=https://cad.onshape.com
ONSHAPE_ACCESS_KEY=your-access-key
ONSHAPE_SECRET_KEY=your-secret-key
```

Environment variables override values from `.env`. Use `--env-file path/to/.env` to read a different file. Credentials are used only for the requests and are never written to `acquisition.json` or the acquired JSON files.

## Acquire from Onshape

Put the Onshape document URL in `target.txt` (or pass the URL directly with `--target`). Workspace URLs (`/documents/<id>/w/<id>/e/<id>`) and version URLs (`/documents/<id>/v/<id>/e/<id>`) are supported:

```text
https://cad.onshape.com/documents/<document>/w/<workspace>/e/<element>
```

Fetch the assembly and metadata responses and validate the manually exported geometry ZIP:

```text
uv run python -m onshape_mujoco acquire --target target.txt --geometry export/Robot.zip
```

This makes exactly two Onshape requests (assembly with `includeMateFeatures=true`, and assembly-debug metadata) and writes:

* `export/assembly.json` and `export/metadata.json` (raw API responses).
* `export/acquisition.json` (target identity, request paths/parameters, response hashes, geometry ZIP hash; no secrets).

Every `acquire` run fetches fresh responses. After acquisition, `export` works from the local files without credentials or network access. Missing credentials, rejected credentials (HTTP 401/403), missing documents, network failures, non-JSON responses, mismatched response identities, and invalid geometry ZIPs produce explicit errors.

The geometry ZIP is the manual STL export from Onshape; the acquisition command validates that it is a readable ZIP containing STL files. It does not download or modify geometry.

## Export the baseline

After acquisition (or directly against the checked-in fixture), run:

```text
uv run python -m onshape_mujoco export
```

The default inputs are `export/assembly.json`, `export/metadata.json`, `export/Robot.zip`, and `export/export_config.json`. The default output is `build/Robot.xml`. Mesh files are written to `build/assets/`. The tool also writes `build/scene.xml` and `build/Robot.report.json`, which contains output counts, missing physical-property records, and warnings.

Pass `--ir` to also write the deterministic intermediate-representation JSON:

```text
uv run python -m onshape_mujoco export --ir build/Robot.ir.json
```

`export/Robot.ir.json` is the checked-in expected IR for the default (`export_hidden: false`) baseline. It contains assets keyed by part identity with archive members and SHA-256 geometry hashes, occurrences with hierarchy and transforms, mates, and parse warnings. Repeated runs and repeated exports serialize byte-for-byte identically.

Open `build/scene.xml` in a MuJoCo viewer to simulate the robot on a floor. Use `build/Robot.xml` for the bare model. The scene includes the model, adds a lit checker-pattern floor at the lowest point of the robot's initial geometry, and adds explicit floor-to-robot contact pairs. These floor-only contacts let gravity settle dynamic root bodies onto the floor without enabling robot self-collision.

Use custom inputs with:

```text
uv run python -m onshape_mujoco export --assembly path/to/assembly.json --metadata path/to/metadata.json --geometry path/to/geometry.zip --config path/to/export_config.json --output build/model.xml --ir build/model.ir.json
```

If STL coordinates use a different unit scale, set `--mesh-scale`. The default is `1.0`. Confirm the scale by inspecting the exported model before simulation.

## Export configuration

`export/export_config.json` must explicitly define the boolean `export_hidden`; `root_bodies_static` is optional:

```json
{
  "export_hidden": false,
  "root_bodies_static": false
}
```

* `export_hidden: true` exports all non-suppressed part occurrences, including hidden ones.
* `export_hidden: false` omits hidden occurrences and any nested occurrences under a hidden assembly occurrence. Mates that reference omitted occurrences are dropped.
* `root_bodies_static: false` (the default when omitted) gives each root body in the exported body tree a free joint, making it dynamic, provided its subtree contains source mass. A root subtree without any source mass stays static and emits a warning instead of receiving fabricated mass.
* `root_bodies_static: true` exports root bodies without a free joint, fixing them to the world. Nested bodies keep their mate joints in either mode.

The supplied baseline has 23 listed occurrences (21 part occurrences). With `export_hidden: false` it exports 13 occurrences, 10 unique meshes, and 6 joints. With `export_hidden: true` it exports 21 occurrences, 12 unique meshes, and 7 joints. The `Revolute 1` child has no source mass, so that joint is omitted with a warning and the body is attached rigidly instead of inventing mass.

## MVP behavior

* `export` reads only local files and makes no network requests. `acquire` always contacts Onshape directly for the two responses.
* It identifies parts by document, element, part, configuration, version, and microversion data. Geometry mapping uses the deterministic Onshape ZIP naming convention and duplicate-name suffixes ordered by the identity's assembly instance number. It validates that identity fields are present, each ZIP member maps to at most one identity, each asset has a SHA-256 geometry hash, and every STL is non-empty with valid binary or ASCII STL structure. It records warnings for unused or unmatched STLs.
* It flattens metadata globally, so parts in subassemblies use the same lookup as parts in the root assembly. Duplicate metadata entries are supported and deduplicated during indexing.
* It prefers metadata matching the part version and configuration. Missing configuration entries may fall back to another configuration of the same element and version for color/material only; mass is never borrowed across configurations or versions. Standard-content parts without color metadata use medium gray `#898989`.
* It reuses each mapped mesh asset across repeated occurrences.
* It preserves occurrence transforms, source colors, and source masses when the metadata provides them. It never invents placeholder mass or inertia. Parts without usable source mass are exported massless (`mass="0" density="0"`) with a warning; free joints on massless root subtrees and movable joints on massless children are omitted with warnings instead of fabricating properties to satisfy MuJoCo.
* When metadata supplies a usable center of mass and symmetric positive-definite inertia tensor, the exporter writes an explicit `<inertial>` element and sets the geom mass contribution to zero. Otherwise, when source mass is available, the geom carries the source mass and MuJoCo approximates inertia from mesh geometry using its uniform-density assumption; the report warns about this approximation. Missing mass or inertia is listed explicitly in the report and IR (`massSource`/`inertiaSource`).
* It converts fastened, revolute, and slider mates into a body tree, including mates whose endpoints use nested occurrence paths. It uses the first mate endpoint as the child and the second endpoint as the parent.
* It makes exported meshes visual only. Collision generation is not part of this MVP. The generated `scene.xml` adds floor-only contact pairs so the robot can rest on its floor.
* It reports unsupported mates, unsupported mate relations, unmapped meshes, missing metadata, missing mass or inertia, static massless roots, omitted massless joints, and extra mate constraints. An occurrence without a matching STL is omitted.
* It does not convert rack-and-pinion, gear, or linear mate relations; those are reported as warnings.

Check all warnings before using a model for simulation. The output is an MVP, not a guarantee of CAD accuracy.

## Validation

The export command checks XML structure, unique asset/body/joint/material names, mesh file existence, geom mesh references, geom mass finite and non-negative, joint types/axes/limits, explicit inertial mass/inertia positivity and triangle inequality, and scene includes. When the `simulation` extra is installed, it also compiles both with MuJoCo.

The checked-in `export/Robot.ir.json` expected IR locks fixture identity mapping, archive members, geometry hashes, transforms, and physical-property sources for regression tests.

Run tests with:

```text
uv run pytest
```
