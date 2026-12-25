# Onshape to MuJoCo Exporter

This MVP converts local Onshape assembly and metadata responses with an STL ZIP into a MuJoCo MJCF model. It uses the supplied baseline in `export/`.

## Requirements

* `uv`.
* MuJoCo, installed by `uv sync`.

Sync the project environment with:

```text
uv sync
```

## Export the baseline

From the project directory, run:

```text
uv run python -m onshape_mujoco export
```

The default output is `build/Robot.xml`. Mesh files are written to `build/assets/`. The tool also writes `build/Robot.report.json` with output counts and warnings.

Use custom inputs with:

```text
uv run python -m onshape_mujoco export --assembly path/to/assembly.json --metadata path/to/metadata.json --geometry path/to/geometry.zip --output build/model.xml
```

If STL coordinates use a different unit scale, set `--mesh-scale`. The default is `1.0`. Confirm the scale by inspecting the exported model before simulation.

## MVP behavior

* It reads only local files. It makes no network requests.
* It identifies parts by document, element, part, configuration, and microversion data. It uses metadata names to match the Onshape STL names.
* It reuses each mapped mesh asset across repeated occurrences.
* It preserves occurrence transforms, source colors, and source masses when the metadata provides them.
* It converts fastened, revolute, and slider mates into a body tree. It uses the first mate endpoint as the child and the second endpoint as the parent.
* It makes exported meshes visual only. Collision generation is not part of this MVP.
* It calculates inertia from each mesh and its source mass. MuJoCo assumes uniform density. The report warns about this approximation.
* It reports unsupported mates, unmapped meshes, missing mass, and extra mate constraints. An occurrence without a matching STL is omitted.
* It does not convert gear or rack-and-pinion relations.
* It does not call the Onshape API or create API cache records. Use the supplied responses or provide local response files.

Check all warnings before using a model for simulation. The output is an MVP, not a guarantee of CAD accuracy.

The supplied baseline currently exports 18 occurrences, 10 unique meshes, and 7 joints. The geometry ZIP does not contain an STL for the `TestComponent` false configuration or the standard content bolt. The exporter reports those gaps and does not export the affected occurrences or mates.

## Validation

The export command checks XML syntax, mesh file references, and MuJoCo compilation.

Run tests with:

```text
uv run pytest
```
