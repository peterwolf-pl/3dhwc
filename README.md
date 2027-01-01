# 3DHWC 0.3 - Hot-wire CNC simulator

Browser CAM / geometric digital twin for EPS/XPS sculpture machining with a straight tensioned hot wire and rotary A axis.

## Run locally

    git switch feature/hotwire-simulator-mvp
    npm install
    npm test
    python3 -m http.server 8080

Open localhost:8080. The browser uses pinned Three.js and Manifold WASM CDN modules; internet access is required on first load. The Node test suite uses the pinned local Manifold package. Imported models remain in the browser.

## Workflow

1. Load a closed STL, OBJ or uncompressed self-contained GLB. Choose up axis, final height and stock dimensions in millimetres.
2. Enter actual machine span, travel, fixture clearance, kerf and feeds.
3. Calculate both machine configurations. Use the detailed preset for smaller cells, finer angular search and additional passes. Click **Wytnij więcej z aktualnego wyniku** to continue local finishing from the current stock, without restarting roughing.
4. Play/scrub the complete trajectory: park, A-axis indexing, approach, simultaneous cutting, retrace and manual offcut removal.
5. Turn on the orange excess-material map. Compare remaining excess, retained target, pass count and estimated motion duration.
6. Select a suggested seam or screen three candidates automatically. Replan the selected two parts at full settings.
7. Choose no joints, separate dowels with sockets, or integral pins and sockets. Export ZIP containing capped source-mesh STLs and assembly.json.
8. Inspect the JSON trajectory; only export controller-specific G-code with a calibrated machine profile and verified physical dry run.

## Geometry and machine modes

- A: coupled Y/Z endpoints plus rotary A (3 DOF).
- B: independent YL/ZL/YR/ZR plus A (5 DOF). Both endpoints and A can change during a single interpolated movement.
- X positions are fixed at +/- half wire span. Straight wire remains straight between its endpoints.
- Initial bounded greedy support-envelope search now uses smaller angular increments, up to 96 passes.
- Refinement adds continuously rotating/tilting cuts and a configuration-space BFS that seeks accessible gaps behind the initial silhouette. Every refinement trajectory is tested against protected target cells, machine travel and simplified fixture keep-out with bounded swept-wire sampling.
- Separate fragments are removed only if disconnected from target and fixture. A candidate that disconnects the target from its support is rejected. Manual clearance occurs at park.
- Independent machine retains a better synchronized plan as a fallback.
- This is not a globally optimal CAM solver; no unlimited search or guarantee of reaching all recesses. Some undercuts are impossible with a straight wire.

## Residual-driven finishing (0.3)

The previous envelope and through-channel search required a route from above to below the stock. This misses open-sided and blind concavities. The new stage projects protected target cells and actual residual stock into a cropped wire-configuration grid for each orientation. A flood-fill finds positions reachable from above; horizontal and vertical local cutting strokes are ranked by remaining material. A stroke can enter an accessible recess and retrace the same opening, including sideways cuts under protrusions. Independent endpoints are evaluated at intermediate vertical inclinations. Each candidate is checked by the existing swept-wire, travel, fixture and support simulation before acceptance.

Default 12 additional local cuts, detailed preset 24, maximum 64 per run. Continuation appends accepted passes to both existing plans. Report distinguishes budget exhausted, no accepted candidate in the finite search, and no residual voxels. Failure to find a path is not a proof of geometric impossibility. Arbitrary rotation/tilt changes in a closed recess are not exhaustively searched; the earlier continuous stage is still available.

Regression fixture (100 x 100 x 120 mm, pitch 5 mm, two upper protrusions and a connecting bridge): previous refined planner left 104 / 87 excess cells for sync / independent, and the added stage reached zero remaining excess cells in both discrete models, with zero missing target cells. These are geometric voxel results, not physical accuracy or evidence about a particular uploaded STL. Coarse swept-voxel overlap can overestimate material removal.

## Original-mesh splitting and joints

The plane is snapped to the analysis grid but CSG splits the original scaled triangle mesh (not the voxels). Manifold WASM closes cut faces and checks volume conservation. Invalid non-manifold input is rejected. Joint placement searches the seam and verifies that a probe cylinder containing the desired socket, minimum wall and blind-hole floor is contained in the original solid. It can produce fewer joints than requested, or reject a seam with insufficient space. Part STLs preserve the assembly frame. Separate dowels or integral pins are optional.

The voxel part-screening calculation assumes separate seam-down fixturing and does not include subsequently generated joint geometry. Recalculate imported final STLs and verify fit. Internal sockets normally need drilling/milling; a straight hot wire cannot form arbitrary blind holes. Joint strength and EPS material compression are not certified.

## CNC export

The full JSON trajectory contains the same motion blocks used by playback. The experimental G93 inverse-time postprocessor requires a real machine profile with unique axis letters, sign, offset, measured soft limits, maximum axis rates, machine/calibration IDs and confirmed G93 support. Start pose must be manually verified. There are manual M0 inspection and offcut-clearance pauses; there are no heater-on commands.

Dry-run export is explicitly marked heater physically disconnected. A SHA-256 fingerprint binds the exact motion and machine profile. Production export requires the operator to enter that fingerprint after a real dry run and attest to machine checks. Any profile or mode change invalidates approval. No controller connection or automated hardware validation is present. Verify controller dialect, independent interlocks, extraction, guarding, wire tension, accelerations and physical travel before use.

## Limitations

- Geometric voxel approximation, not calibrated heat transfer or FEM. Kerf is fixed. No thermal lag, wire sag, tension changes, offcut gravity, foam strength or actual machine acceleration model.
- Conservative swept-cell overlap protects the voxelized target but may overestimate removed material or separation, especially at coarse pitch. Compare convergence at multiple resolutions. 650,000-cell cap.
- Continuous cuts use interpolated support profiles and bounded candidate search; not continuous global optimization. Some refinement attempts are rejected. The result can remain imperfect.
- Original-mesh CSG needs closed, consistently oriented triangle solids. The browser CDN/WASM workflow must be tested on the actual device.
- No physical machine has been validated by this software. Operator confirmation is not independent certification. Do not treat generated G-code as safe without real machine validation.

## Tests

Core regression tests, simultaneous axis interpolation and undercut refinement, target-collision rejection, complete trajectory and G93 gate, STL serialization, and a Manifold cube split with dowels. Run npm install before npm test.
