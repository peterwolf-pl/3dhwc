# 3DHWC - Hot-wire CNC simulator

Browser-based experimental CAM and digital twin for cutting EPS/XPS sculptures with a straight, tensioned hot wire and an indexed rotary table.

## Run locally

Requires a modern WebGL browser, Python 3 for a local HTTP server, and internet access to load the pinned Three.js modules. No backend or account is required; imported files stay in the browser.

    python3 -m http.server 8080

Open localhost:8080 in a browser. Do not open index.html via file:// because ES modules and workers require HTTP. Run regression tests with Node.js 20+:

    npm test

## Workflow

1. Load a closed STL, OBJ or self-contained GLB (uncompressed static triangle meshes; no external textures required), or use the procedural gnome.
2. Select the input up axis, desired object height and stock dimensions in millimetres. The target is centered in XY, with its bottom on the stock base.
3. Set voxel resolution, wire span, axis travel, rotary indexing angle, fixture clearance, kerf and safety allowance.
4. Calculate both machines using the same target, stock and pass budget.
5. Scrub or play the stock-removal animation. The blue source mesh can be shown through the stock; the orange wire remains a straight segment between the two machine endpoints.
6. Compare retained stock, residual allowance, estimated motion time and target support.
7. Select a proposed split plane, then calculate both parts independently. The split is snapped to the voxel grid; each part is reoriented with its seam face on the fixture and assigned a cropped stock block.
8. Export the selected machine plan as JSON for engineering inspection only.

## Machine model

- A: synchronized endpoints, YL = YR and ZL = ZR, plus indexed rotary A axis (3 controlled DOF).
- B: independent YL, ZL, YR, ZR, plus indexed A axis (5 controlled DOF).
- X positions are fixed at +/- half wire span. Per candidate, the hot wire is described by y = b(h) + m*x, z = h + k*x, where m and k are constant slopes and b(h) is a piecewise-linear support envelope.
- The table rotates only between passes. The wire is retracted above the entire rotating stock envelope before indexing.
- The planner protects occupied target cells, checks travel and table/fixture keep-out, and uses a bounded greedy search over discrete angles and wire slopes.
- The voxel simulation subtracts conservative swept-kerf cells and releases only disconnected non-target, non-fixture components. Offcut clearance is an explicit manual operation at the end of each pass. It never directly subtracts the source model from the stock.
- A disconnected target component triggers a stop and support warning.
- Split ranking uses nearby residual allowance and estimated seam area. Actual split evaluation reruns the planner on the two voxelized targets rather than assuming improvement.

## Limitations and next stages

This is an experimental geometric MVP, not a validated physical simulation or machine controller.

- Straight tensioned wire with fixed calibrated kerf. No transient heat transfer, wire sag, thermal expansion, melt lag, material-dependent cutting force, or variable kerf.
- Voxel overlap is conservative for target protection but can overestimate material removal and piece separation at coarse resolutions. Results are resolution-dependent. Use several voxel pitches and compare convergence before drawing hardware conclusions.
- Mesh parity filling assumes watertight, non-self-intersecting solid geometry; it is not a full topology-repair tool.
- Indexed rotation only, not simultaneous continuous A-axis interpolation. Search is heuristic, not a globally optimal CAM solver; tilt and slope are fixed during a pass. A synchronized solution remains available as a fallback for B.
- Fixture geometry is simplified. Structural strength, gravity, offcut handling, remounting and joining are not modeled.
- Estimated motion time excludes heat-up, manual clearance, fixturing and some park transitions. Playback is illustrative, not real-time.
- Part-validation results are geometric estimates only; no seam/joint design or production STL splitting.
- JSON is not G-code and must not be sent to a CNC controller. Real hardware requires calibration, collision checks, guarding, extraction and independent safety interlocks.

Roadmap: continuous five-axis swept-surface solver, adaptive voxel/SDF refinement, experimental thermal calibration for EPS/XPS, physically realistic wire deflection and offcut handling, original-mesh splitting and join design, validated machine-specific postprocessors.
