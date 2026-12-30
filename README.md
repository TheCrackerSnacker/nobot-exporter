# Onshape to MuJoCo Exporter

This MVP converts local Onshape assembly and metadata responses with an STL ZIP into a MuJoCo MJCF model. It uses the supplied baseline in `export/`.

## Requirements

* `uv`.
* Python 3.12 x86-64, pinned in `.python-version`. MuJoCo publishes no Windows ARM64 wheels, so on Windows-on-ARM the project uses the x64 interpreter under Windows emulation. Change the pin on other platforms.

MuJoCo is an optional verification dependency in the `simulation` extra. Sync the project environment with:

```text
uv sync --extra simulation
```

Without the extra, `uv sync` still installs everything needed for export and tests; only the MuJoCo compilation check is skipped.

## Export the baseline

From the project directory, run:

```text
uv run python -m onshape_mujoco export
```

The default inputs are `export/assembly.json`, `export/metadata.json`, `export/Robot.zip`, and `export/export_config.json`. The default output is `build/Robot.xml`. Mesh files are written to `build/assets/`. The tool also writes `build/scene.xml` and `build/Robot.report.json`, which contains output counts and warnings.

Open `build/scene.xml` in a MuJoCo viewer to simulate the robot on a floor. Use `build/Robot.xml` for the bare model. The scene includes the model, adds a lit checker-pattern floor at the lowest point of the robot's initial geometry, and adds explicit floor-to-robot contact pairs. These floor-only contacts let gravity settle dynamic root bodies onto the floor without enabling robot self-collision.

Use custom inputs with:

```text
uv run python -m onshape_mujoco export --assembly path/to/assembly.json --metadata path/to/metadata.json --geometry path/to/geometry.zip --config path/to/export_config.json --output build/model.xml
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
* `root_bodies_static: false` (the default when omitted) gives each root body in the exported body tree a free joint, making it dynamic.
* `root_bodies_static: true` exports root bodies without a free joint, fixing them to the world. Nested bodies keep their mate joints in either mode.

The supplied baseline has 23 listed occurrences (21 part occurrences). With `export_hidden: false` it exports 13 occurrences, 10 unique meshes, and 7 joints. With `export_hidden: true` it exports 21 occurrences, 12 unique meshes, and 8 joints.

## MVP behavior

* It reads only local files. It makes no network requests.
* It identifies parts by document, element, part, configuration, version, and microversion data. It uses metadata names to match the Onshape STL names.
* It flattens metadata globally, so parts in subassemblies use the same lookup as parts in the root assembly. Duplicate metadata entries are supported and deduplicated during indexing.
* It prefers metadata matching the part version and configuration. Missing configuration entries may fall back to another configuration of the same element and version for color/material only; mass is never borrowed across configurations or versions. Standard-content parts without color metadata use medium gray `#898989`.
* It reuses each mapped mesh asset across repeated occurrences.
* It preserves occurrence transforms, source colors, and source masses when the metadata provides them. Parts without usable source mass receive a fallback mass of `0.0001 kg` (0.1 g) and a warning.
* It converts fastened, revolute, and slider mates into a body tree, including mates whose endpoints use nested occurrence paths. It uses the first mate endpoint as the child and the second endpoint as the parent.
* It makes exported meshes visual only. Collision generation is not part of this MVP. The generated `scene.xml` adds floor-only contact pairs so the robot can rest on its floor.
* It calculates inertia from each mesh and its assigned mass. MuJoCo assumes uniform density. The report warns about this approximation.
* It reports unsupported mates, unsupported mate relations, unmapped meshes, missing metadata, fallback mass, and extra mate constraints. An occurrence without a matching STL is omitted.
* It does not convert rack-and-pinion, gear, or linear mate relations; those are reported as warnings.

Check all warnings before using a model for simulation. The output is an MVP, not a guarantee of CAD accuracy.

## Validation

The export command checks XML syntax and mesh file references for the model and its scene. When the `simulation` extra is installed, it also compiles both with MuJoCo.

Run tests with:

```text
uv run pytest
```
