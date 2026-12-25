# MVP Roadmap

## MVP outcome

Export the supplied Onshape robot assembly to a deterministic MuJoCo MJCF model. Use the checked-in baseline files in `export/`: `assembly.json`, `metadata.json`, `manifest.txt`, and `Robot(24).zip`. The workflow must also support obtaining the two API responses and replaying them offline. It keeps visual meshes, reuses repeated geometry, and converts supported rigid and simple joint relationships.

The MVP must work offline after acquisition. It must report missing or unsupported data. It must not invent physical properties.

## Current implementation status

The first offline MVP is in place.

* It reads the supplied assembly JSON, metadata JSON, and geometry ZIP.
* It writes an MJCF file, shared mesh assets, and a warning report.
* It exports occurrence transforms, colors, available source masses, and supported fastened, revolute, and slider mates.
* It validates XML syntax and mesh references. It compiles the model only when the optional MuJoCo Python package is installed.
* It does not yet acquire data from Onshape or cache API responses.

The baseline exports 18 occurrences, 10 unique meshes, and 7 joints. It has no STL for the `TestComponent` false configuration or the standard content bolt. Mates that use these missing parts are not exported. Review the report before using the model.

## MVP boundaries

### Included

* The supplied Onshape document, workspace, element, and default configuration.
* One geometry ZIP that the user exports manually.
* Assembly and metadata acquisition, with response caching.
* A normalized intermediate representation for assets, occurrences, transforms, materials, mass properties, and supported joints.
* Deterministic mapping from assembly identities to geometry ZIP files.
* Full-resolution visual STL meshes, with shared assets for repeated occurrences.
* Rigid attachments and basic revolute and slider joints, where the API data is clear.
* MJCF output and structural validation.
* Offline replay from cached responses and local geometry.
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

### Phase 2: Build acquisition and offline replay

**Work**

* Add a small API client for the required assembly and metadata requests.
* Cache responses by document identity, configuration, endpoint, and request parameters.
* Exclude authentication secrets from cache records.
* Read the manually exported geometry ZIP.
* Add offline mode that rejects network access.

**Exit criteria**

* Online acquisition uses only the required requests for the selected workflow.
* A second run can use cached responses.
* Offline mode produces the same inputs and makes no network requests.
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

* [ ] A user can provide an Onshape document identity and a manually exported geometry ZIP.
* [ ] The tool acquires or replays assembly and metadata responses.
* [ ] Geometry matching is based on validated identity rules, not part names alone.
* [ ] Repeated occurrences share mesh assets.
* [ ] The exporter preserves visual geometry and occurrence placement.
* [ ] Supported rigid, revolute, and slider relationships produce valid MJCF.
* [ ] Missing data and unsupported relationships produce clear warnings or errors.
* [ ] Offline export makes no network request.
* [ ] The output compiles in MuJoCo and is deterministic for the fixture.

## Risks to resolve early

* Onshape ZIP naming may not expose enough information to map every geometry unambiguously.
* Assembly and metadata responses may not include all required mass, inertia, or joint data.
* A simple joint conversion may not represent every robot mechanism correctly.
* Large visual meshes may create slow loads or poor simulation performance without collision geometry.

Resolve identity and data availability in Phase 1. Do not expand feature scope to hide missing source data.
