# Onshape-to-MuJoCo Exporter

## 1. Objective

Build a Python exporter that converts large Onshape robot assemblies into MuJoCo models while minimizing Onshape API usage.

The primary target is detailed FRC robot CAD, including assemblies with thousands of occurrences, extensive fastener detail, and repeated components.

The exporter should preserve full visual geometry while producing simulation-ready physical geometry and kinematic structure.

## 2. Acquisition strategy

The exporter will use a hybrid acquisition process:

1. **Manual geometry export:** Export the Onshape assembly to a ZIP containing STL files for unique part geometries.
2. **Assembly API request:** Retrieve the assembly structure, occurrences, transforms, mates, and relations.
3. **Metadata API request:** Retrieve part metadata, including colors and material-related properties, using the assembly-debug metadata endpoint.

The target is two Onshape API requests plus one manual geometry export, regardless of assembly size.

This avoids per-occurrence or per-part API requests, which would be impractical for large assemblies.

### Geometry identity and deduplication

The geometry ZIP contains one STL per unique geometry, with repeated occurrences referencing the same exported geometry.

The exporter will reconstruct this mapping using Onshape identity information and the ZIP export naming convention.

A geometry identity key should account for all fields that can distinguish geometry, including:

- Document ID
- Microversion ID
- Element ID
- Configuration
- Part ID

The exact identity fields must be validated against actual assembly and metadata responses.

STL filenames are expected to follow Onshape's deterministic naming convention, including suffixes for duplicate part names with different geometries. The implementation must reproduce the exporter's ordering and naming behavior rather than assume that matching part names are sufficient.

This mapping needs explicit tests for:
- Repeated occurrences
- Different configurations of the same part
- Different versions of the same part
- Duplicate part names
- Linked documents
- Multiple geometries with otherwise similar metadata

## 3. Intermediate representation

Onshape acquisition and MuJoCo conversion should be separate stages.

The exporter will construct a normalized intermediate representation (IR) containing:

- Unique geometry assets
- Assembly occurrences and hierarchy
- Occurrence transforms
- Part and document identity
- Materials and colors
- Mass properties
- Mates and mate connectors
- Relations and patterns
- Rigid-body groupings
- Joint definitions and limits

The IR should not depend on MuJoCo-specific data structures. This allows acquisition, validation, and future output formats to evolve independently.

### Asset versus occurrence distinction

Geometry assets and assembly occurrences must be represented separately.

A geometry asset is an immutable, deduplicated mesh resource. An occurrence references an asset and supplies its own transform and assembly context.

This allows:
- Each STL to be loaded and processed once.
- Repeated components to share MuJoCo mesh assets.
- Geometry simplification to happen once per unique part.
- Occurrences to retain independent transforms and kinematic relationships.

## 4. Geometry handling

Visual and collision geometry should be treated independently.

### Visual geometry

- Preserve the full-resolution exported STL by default.
- Reuse geometry assets across repeated occurrences.
- Preserve available material and color information.
- Permit optional visual simplification when explicitly configured.

### Collision geometry

Generate separate simplified collision representations.

Possible strategies include:
- Primitive approximations
- Bounding boxes
- Convex hulls
- Convex decomposition
- Simplified triangle meshes

Collision geometry should prioritize simulation performance and physical usefulness rather than visual fidelity.

For example, a detailed MAXSpline extrusion may retain all its grooves and holes visually while using a simple collision representation.

Simplification should be performed per unique geometry asset, not per occurrence.

## 5. Physical properties and kinematics

The exporter should preserve available mass properties and assembly relationships.

Mass and inertia should be obtained from the available metadata where possible. If the selected API response does not contain sufficient information, the exporter should report the missing properties rather than silently invent them.

These properties may be obtained by combining the mesh shape with the part density from the metadata.

Mates, mate connectors, and relations must be converted into a kinematic structure suitable for MuJoCo.

Fastened components should be grouped into rigid bodies where appropriate. Movable joints should preserve their axes, limits, and relevant relationships.

The implementation should distinguish between:
- Rigid attachment
- Revolute joints
- Slider joints
- Other supported joint types
- Relations such as gears and motion coupling

Unsupported or ambiguous relationships should generate explicit warnings.

## 6. Caching and reproducibility

The exporter should support both response caching and offline replay.

Cache API responses using keys that incorporate:
- Document and version identity
- Endpoint
- Relevant query parameters
- Configuration
- Other request fields that affect the response

Authentication secrets must never be stored in cache records.

An offline fixture should contain:
- A manifest
- Raw assembly response
- Raw metadata response
- Geometry ZIP and extracted STLs
- Export configuration
- Expected intermediate representation
- Expected MJCF output
- Relevant hashes and version information

Offline mode must prohibit network requests.

The same inputs and configuration should produce deterministic output, including stable asset names, mesh processing, and MJCF serialization.

## 7. Validation

Validation should cover both structural correctness and simulation behavior.

### Structural checks
- Every occurrence references a valid geometry asset.
- All transforms are valid.
- Rigid-body groupings are consistent.
- Joint axes and limits are valid.
- Mass and inertia values are physically plausible.
- No expected geometry is missing.

### Simulation checks
- MJCF compiles successfully.
- Initial configuration matches the CAD assembly.
- Joints move along expected axes.
- Limits are respected.
- Contacts behave plausibly.
- The simulation remains numerically stable.

Simulation success alone does not establish CAD accuracy. Structural comparisons and visual inspection remain necessary.

## 8. Proposed package structure

```text
onshape_mujoco/
    api/
        client.py
        cache.py
        replay.py
        endpoints.py

    acquisition/
        assembly.py
        metadata.py
        geometry.py

    model/
        assembly.py
        instances.py
        mates.py
        relations.py
        materials.py
        geometry.py

    conversion/
        bodies.py
        joints.py
        constraints.py
        meshes.py
        materials.py

    mujoco/
        exporter.py
        loader.py

    validation/
        structural.py
        physical.py
        assertions.py

    cli.py

tests/
    fixtures/
    acquisition/
    export/
    validation/
```

## 9. Design principles

1. Minimize Onshape API usage.
2. Deduplicate geometry at the asset level.
3. Separate acquisition, intermediate representation, and conversion.
4. Preserve full visual geometry independently of collision geometry.
5. Make all processing deterministic and cacheable.
6. Support complete offline reproduction.
7. Report unsupported or missing information explicitly.
8. Optimize for large assemblies rather than small demonstration models.
