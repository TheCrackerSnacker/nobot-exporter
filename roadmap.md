# MVP Roadmap

## MVP outcome

Export the supplied Onshape robot assembly to a deterministic MuJoCo MJCF model. Use the checked-in baseline files in `export/`: `assembly.json`, `metadata.json`, `manifest.txt`, `acquisition.json`, `Robot.ir.json`, and `Robot.zip`. The workflow must also support obtaining the two API responses directly from Onshape. It keeps visual meshes, reuses repeated geometry, and converts supported rigid and simple joint relationships.

The MVP must work offline after acquisition. It must report missing or unsupported data. It must not invent physical properties.

## Current implementation status

The offline export MVP and direct acquisition workflow are in place.

* It acquires assembly and metadata responses for a target Onshape document URL (workspace or version), using `target.txt` or `--target`, with HTTP Basic auth from `.env`.
* Each acquisition run makes exactly two fresh Onshape requests directly and writes `assembly.json`, `metadata.json`, and `acquisition.json`. Credentials are never written to output files.
* It validates acquisition inputs and outputs: credentials, HTTP/network/JSON failures, response identity mismatches, and manually exported geometry ZIPs. Once acquired, export runs offline from local JSON and geometry files.
* It reads the supplied assembly JSON, metadata JSON, and geometry ZIP. Geometry mapping validates identity fields, unique member ownership, SHA-256 geometry hashes, deterministic duplicate-name suffix ordering, and non-empty valid STL members.
* It writes an MJCF file, shared mesh assets, scene, warning report, optional deterministic IR JSON, and an `acquisition.json` record with source identity, request details, and response/geometry hashes.
* It exports occurrence transforms, colors, available source masses and inertia tensors, and supported fastened, revolute, and slider mates with available limits.
* It validates XML syntax, asset/mesh references, names, geom mesh references, joint types/axes/limits, geom and inertial mass properties, and scene includes. It compiles the model only when the optional MuJoCo Python package is installed.
* It serializes the intermediate representation deterministically; `export/Robot.ir.json` is the checked-in expected IR fixture for the default baseline and is covered by regression tests.
* The refreshed fixture metadata matches the live target document; linked-document entries include the current linked version.

The baseline exports 13 occurrences, 10 unique meshes, and 6 joints with `export_hidden: false`, or 21 occurrences, 12 unique meshes, and 7 joints with `export_hidden: true`. The linked `TestComponent` false configuration and the hidden standard-content bolt are present in the geometry ZIP and are excluded by default because they are hidden, not because their STLs are missing. Source mass and inertia are preserved when available and missing properties are reported explicitly; no placeholder mass or inertia is invented. A massless root subtree stays static without a free joint, and `Revolute 1` is omitted because its child has no source mass (the body is attached rigidly instead). Review the report before using the model.

## MVP boundaries

### Included

* The supplied Onshape document, workspace, element, and default configuration.
* One geometry ZIP that the user exports manually.
* Direct assembly and metadata acquisition from Onshape.
* A normalized intermediate representation for assets, occurrences, transforms, materials, mass properties, and supported joints.
* Deterministic mapping from assembly identities to geometry ZIP files.
* Full-resolution visual STL meshes, with shared assets for repeated occurrences.
* Rigid attachments and basic revolute and slider joints, where the API data is clear.
* MJCF output and structural validation.
* Offline export from local assembly/metadata JSON and geometry.
* A CLI that reports errors and warnings.

### Not included in the first MVP

* Automated geometry export from Onshape.
* Convex decomposition or other automated collision generation.
* Gears, motion coupling, and other complex relations.
* Visual mesh simplification.
* Broad support for every Onshape configuration and joint type.
* A guarantee of accurate inertias when the source data is missing or unclear.
* Optimization for assemblies with thousands of unique meshes before profiling.

## Roadmap

### Phase 1: Establish the supplied baseline

**Work**

* Treat the files in `export/` as the source fixture. Keep the manifest with the raw responses and geometry ZIP.
* Record the source document, workspace, element, endpoint, and request settings from the manifest and response data.
* Inventory the assembly size, unique geometry, repeated occurrences, linked documents, subassemblies, materials, and mates.
* Confirm the API fields that identify a part geometry and the ZIP naming rules against this data.
* Record gaps and ambiguous cases before building conversion logic. In particular, the baseline has gear and rack-and-pinion relations that are outside the first MVP joint scope.

**Exit criteria**

* The supplied fixture can be used without an Onshape account or network access.
* The assembly, metadata, and ZIP inputs refer to the same source identity.
* The fixture has documented counts and examples for repeated geometry, duplicate names, linked documents, materials, and supported and unsupported relations.
* Each geometry can be matched to its expected identity, or the unresolved match is recorded as a blocker.
* The MVP output scope for unsupported relations is clear. It reports them and does not silently change mechanism behavior.

### Phase 2: Build direct acquisition and offline export

**Work**

* Add a small API client for the required assembly and metadata requests.
* Write the two responses and an acquisition record locally.
* Exclude authentication secrets from acquired files and `acquisition.json`.
* Read the manually exported geometry ZIP.
* Keep `export` local-file only so acquired inputs can be exported without network access.

**Exit criteria**

* Acquisition uses only the two required requests for the selected workflow and fetches fresh responses on each run.
* Acquired inputs can be exported offline without credentials or network requests.
* Invalid credentials, missing responses, and invalid ZIP files produce actionable errors.

### Phase 3: Define and validate the intermediate representation

**Work**

* Represent unique geometry assets separately from assembly occurrences.
* Store identities, hierarchy, transforms, colors, mass properties, mates, and supported relations.
* Validate references, transforms, and required fields when building the representation.
* Keep MuJoCo-specific types out of the representation.

**Exit criteria**

* Every occurrence points to one valid asset or has a clear missing-geometry error.
* Repeated parts share one asset and retain separate transforms.
* Serialization of the fixture representation is stable across repeated runs.
* Missing mass or inertia data is reported.

### Phase 4: Export visual geometry and basic kinematics

**Work**

* Write deterministic mesh asset names and copy full-resolution visual STL files.
* Convert rigid attachments to MuJoCo body structure.
* Convert supported revolute and slider joints, including axes and limits when available.
* Apply available colors and materials.
* Emit warnings for unsupported or ambiguous relationships.

**Exit criteria**

* The exporter produces an MJCF model and all referenced mesh files.
* Repeated geometry is written once and referenced by multiple occurrences.
* Supported joint axes and limits match the fixture data.
* The exporter does not assign fabricated mass or inertia values.

### Phase 5: Validate and package the MVP

**Work**

* Add structural checks for assets, transforms, bodies, joints, limits, and physical properties.
* Load the output with MuJoCo and report compile errors.
* Add a CLI command for acquisition and a command for offline export.
* Document setup, Onshape inputs, expected output, limitations, and troubleshooting.
* Run the complete fixture workflow in automated tests.

**Exit criteria**

* The supplied baseline exports successfully in offline mode for the MVP-supported features.
* MuJoCo loads the generated model.
* Output is deterministic for the same fixture and settings.
* Test failures identify the invalid input or unsupported feature.
* A user can follow the documentation to produce and inspect an export.

## MVP acceptance checklist

* [x] A user can provide an Onshape document identity and a manually exported geometry ZIP.
* [x] The tool acquires assembly and metadata responses directly from Onshape.
* [x] Geometry matching is based on validated identity rules, not part names alone (deterministic ZIP naming convention, duplicate-name suffix ordering, identity-keyed assets, and unused/missing STL warnings).
* [x] Repeated occurrences share mesh assets.
* [x] The exporter preserves visual geometry and occurrence placement.
* [x] Supported rigid, revolute, and slider relationships produce valid MJCF.
* [x] Missing data and unsupported relationships produce clear warnings or errors.
* [x] Offline export makes no network request.
* [x] The output compiles in MuJoCo and is deterministic for the fixture.

## Risks to resolve early

* Onshape ZIP naming may not expose enough information to map every geometry unambiguously.
* Assembly and metadata responses may not include all required mass, inertia, or joint data.
* A simple joint conversion may not represent every robot mechanism correctly.
* Large visual meshes may create slow loads or poor simulation performance without collision geometry.

Resolve identity and data availability in Phase 1. Do not expand feature scope to hide missing source data.
