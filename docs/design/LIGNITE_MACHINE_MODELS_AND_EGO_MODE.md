# Lignite demo: better machine models and an ego driving mode (plan)

Status: plan only, no code. Written 2026-12-16 for one local lane to build as a single package. The owner decisions are in section 9.

## 1. Goal

1. Optional, better-looking bucket-wheel excavator and spreader models in `demos/LigniteDesktop`, loaded at run time, with the existing procedural machines as the default and the fallback.
2. A "fun" ego mode: the player takes over one excavator, sits in its cab and drives, slews, lifts the boom and cuts. Every cut and every move goes through the checks Auto Mode uses. A physically impossible state is never allowed (standing rule).

## 2. What the demo has today (read from master c6abd77)

- The machines are already articulated procedural meshes in `Dx11Viewport.RebuildExcavatorMeshes` and its spreader twin: undercarriage, superstructure, boom (pivot at (4, 0, 30) in model space), wheel, plus for the spreader its boom, the bandwagon (BSW), hopper and bridge, each its own vertex/index buffer drawn with its own world matrix. So the part split and the pivots exist already; a loaded model only has to fill the same slots.
- Pose inputs are small: `ExcavatorPose` (pos, z, yaw, boom slew, boom pitch, wheel spin, is-cutting) and `SpreaderPose`. The viewer draws any pose, so the model work is pure rendering and does not touch the simulation.
- Vertex formats are `VertexPNColor` and `VertexPNUV`. A loaded model needs one of them (vertex colours baked from the base colour texture, or UVs plus a texture slot).
- Auto Mode: `AutoExcavatorUnit` (a state machine: stations, terraces, phases) cuts strips through `AutoMineCoordinator.CarveStripWithPullback` into `DgmTileStore.Carve`. `Carve` clamps the face slope (I10), calls `ExactDigWorld.TryCut`, which refuses a cut that would leave ground overhanging (`DigCutRecord.Refused`, nothing applied, no grid fall-back), and repairs belts (I2). `MineInvariants.Check` verifies I1 to I10 after steps (crawler grade, belts, mass, capacity, stand planum, finite, spoil, overhang).
- A manual "hero" excavator exists: `Viewport.ExcX/ExcY/ExcYaw/ExcSlew/ExcBoomPitch`, route driving (`StepDrive`, 0.12 m/s, 60 m turn radius, slew 0.035 rad/s) and `MainWindow.CutAtStationAsync`, which calls `store.Carve` under `AcquireSimExclusive`. It is click-driven and scripted, not steered by keys, and it does not check the crawler grade. Ego mode replaces this path.
- Inverse kinematics for pitch to floor level: `AutoExcavatorUnit.ComputeBoomPitchForTerrace` (clamp -0.46 to 0.34 rad).
- The project is WPF plus Vortice (Windows only). The logic files are also compiled into `tests/geometry3Sharp.Tests` (list in its csproj), so logic written as plain C# without WPF is unit-testable on Linux CI. The lane works on Windows, so it can also look at the result.

## 3. Model sourcing (checked on the real pages, 2026-12-16)

The list that came with the idea read like generated search output. Result of the check:

| Candidate | Verified | Verdict |
|---|---|---|
| Mint.gg "Bucket Wheel Excavator" | Page says "Free under CC0 1.0: no account, no attribution, commercial use allowed". GLB 3.8 MB, 19,892 triangles, FBX/OBJ/STL/USDZ also offered. But: the page says Mint generated the model (no human author), the file has ONE mesh and ONE material with 3 embedded textures, no skeleton, no animation, and parts must be separated by hand. | Usable licence-wise, but not "a few closed parts": the part split is a mesh-cutting job (section 5). Possibly AI-generated, so the proportions of a real Bagger 288 are not guaranteed. |
| GrabCAD Bagger 288 and Stacker Reclaimer | The pages could not be fetched (blocked for automated access). GrabCAD's help page "How can models be used and shared?" says downloaded models are generally for private use; public non-commercial sharing needs attribution and a link; commercial use needs the designer's permission. No redistribution licence. | Do not use. A model must not be fetched into the repo or shipped by us. The user may still load a file he downloaded himself (section 4). |
| Sketchfab models listed | The Sketchfab page and the search could not be verified (robots block, search returned no matching model page). Licence per model is CC-BY or similar, never assumed. | Unverified. The lane checks licence, download and triangle count in the browser on the machine, before relying on any of them. |
| Spreader / stacker-reclaimer | No verified free model found. Real belt spreaders (Absetzer) are rare as assets, stacker-reclaimers differ (they pick up, and the boom has no discharge belt loop). | Procedural spreader (section 6), no external model. |

Rules for the lane:

- Only CC0 is fetched automatically. CC-BY needs the author line shown in the app (About panel and the model tooltip) and the licence text in the cache folder.
- Mesh files never go into the repo or CI. Test meshes are procedural.
- Fetch at run time into a cache like the terrain tiles (`DgmTileStore` pattern): download once, pin the SHA-256 in code, verify before use, ignore a file whose hash differs.
- If the CC0 download has no stable direct URL (the page offers a button, no documented API), do not scrape around a block. Fall back to "bring your own model": the app reads `*.glb` plus a sidecar JSON from `%LOCALAPPDATA%/LigniteDesktop/models/`, and the About text names the page and the hash to expect. The licence question then belongs to the user, not to us.
- AI-generated assets have an unclear copyright status even when labelled CC0. This is the weakest point of the model route and a reason to keep the procedural machines the default.

## 4. Loader and dependency

Recommendation: a small own GLB reader (about 300 to 400 lines, `System.Text.Json`, no new package): GLB header, JSON chunk, BIN chunk, accessors for POSITION, NORMAL, TEXCOORD_0, indices (uint16/uint32), node tree with TRS or matrix, one material with a base colour texture decoded by WPF `BitmapDecoder` (PNG/JPEG). It rejects what it does not understand (Draco, meshopt, sparse accessors, skins) with a clear message and falls back to the procedural machine. Reason: the demo needs three things from glTF and not a render pipeline; an own reader has no licence or version risk.

Alternative: SharpGLTF (MIT licence, believed; the lane confirms on the repository and NuGet page before use) if the own reader grows beyond 600 lines or the downloaded model needs extensions. Adding a package to `LigniteDesktop.csproj` is an owner decision (section 9).

Output of the loader: a list of `ModelPart { Name, Vertices (pos, normal, uv or colour), Indices, LocalToModel }`, in metres after a scale step (section 5), Z up like the viewer.

## 5. Part split, pivots and the joint mapping

Parts and the simulated state that drives them:

| Part | Driven by | Pivot (model space) |
|---|---|---|
| Crawler/undercarriage | pos, yaw, terrain tilt (`ExcPitch/ExcRoll`) | model origin on the ground |
| Superstructure (house, counterweight boom, cab) | `BoomSlew` about Z | slewing ring centre |
| Wheel boom (with belt) | `BoomPitch` about Y | boom trunnion (procedural: (4, 0, 30)) |
| Bucket wheel | `WheelSpin` about the wheel axis | wheel hub at the boom tip |
| Discharge belt / spreader boom | spreader slew and pitch | spreader boom trunnion |

Split strategies, in this order, per model:

1. Nodes: if the glTF has named nodes for the parts (a human-made model), use them and read pivots from the node transforms.
2. Connected components: group triangles by connected component and assign each to a part by the centroid position relative to the sidecar's part regions.
3. Cutting planes (the Mint model has one mesh): the sidecar JSON gives per part a region (axis-aligned box or plane set in model space) and the pivot. Triangles are assigned by centroid, crossing triangles are not cut. This leaves visible gaps or overlaps at the seams when a part moves, and that is accepted visually only up to a limit (rule: with the boom at a range of 0.34 rad, no gap above 0.5 m; the lane measures and reports it). If the part split fails the test, the model is shown rigid (see below).
4. Nothing separable: the model is drawn as one rigid body with yaw and tilt only, the boom pitch and slew are shown by the procedural parts that stay, or the model is rejected. The lane picks and documents which, per decision 9.5.

Scale: the model is fitted to `ExcavatorSpec` length/width/height (Bagger 288: 220 x 46 x 96 m). The sidecar records the fitted bounding box; a ratio off by more than 15 % from the spec shows a warning and uses non-uniform scale only if the owner agrees. The simulation never reads the model: reach, wheel size and cut geometry come from `ExcavatorSpec`. So a prettier model cannot change a result, which also makes the A/B test trivial (section 8, step 3).

## 6. Spreader

No verified model, so: a parametric procedural spreader. Keep the existing one as the base and improve it: lattice boom with a parametric truss (length from `SpreaderAgent.BoomLengthM`), counterweight boom, discharge head and pulley, bandwagon with belt loop, three crawler groups. Parameters in one `SpreaderModelSpec`. Same `SpreaderPose`, no change of the simulation. A stacker-reclaimer glTF may be loaded through the same sidecar route later if the user supplies one; no code is needed beyond section 4 and 5.

## 7. Ego mode

### 7.1 Principle

The player does not get a second rule set. Ego input is converted to the same commands the unit uses: a pose change (drive step, slew step, pitch step) and strips cut with `CarveStripWithPullback`. Everything the unit checks is checked: the crawler grade and cross slope (I1, `MineInvariants.CrawlerGradeOnTheGround`), the face slope clamp (I10 inside `Carve`), the overhang refusal (I3), belts (I2), mass conservation (I4), finite values (I7). A refused move or cut is not applied and is shown ("blocked: slope", "blocked: would leave an overhang"); the player keeps control and nothing is rolled back.

### 7.2 New logic class (testable, no WPF)

`ManualExcavatorController` (new file, added to the tests csproj): holds the pose and the input state, advances in fixed steps `Step(dt, ControlInput)`:

- Drive: forward/back at up to `DriveSpeed` (0.12 m/s), steering by crawler differential limited by `MinTurnRadius` (60 m) or in-place turn at `InPlaceTurnRate`. Before a step is applied the ground under the planned position is sampled; if grade or cross slope exceed `ExcavatorSpec.MaxTravelGradeDeg` / `MaxTravelCrossSlopeDeg` (plus `TerrainPlanner.GradeToleranceDeg`), the step is refused. Same function as the audit, not a copy.
- Slew: rate limit 0.035 rad/s (viewer constant), slewing while cutting limited by the auto unit's strip rate. Boom pitch: rate 0.045 rad/s, range -0.46 to 0.34 (the IK clamp).
- Wheel: on/off toggle. Cutting needs the wheel on and the boom above the ground it touches.
- Cut: while the wheel is on, every slew increment of at least `MinStripAngleRadF` produces one strip `[axis - a/2, axis + a/2]` with `rIn = ClearanceRadius`, `rOut = OuterRadius`, `floorZ` from the pitch (inverse of `ComputeBoomPitchForTerrace`), `window` and `tanBatter` from `MiningOptions`. It calls `CarveStripWithPullback` (so a pulled-back retry exists), books the volume to the belt exactly as `CutAtStationAsync` does (`EnqueueCut` with the delta by class, or `NoteRemovedWithoutBelt`).
- Belt interlock: if the belt behind the machine is full, the cut stops (the same condition Auto Mode waits on). This keeps mass balance (I4, I5) and is realistic.
- Availability: if the unit's `MachineTimeline` says the machine is down, controls are locked and the HUD shows the reason. Option "ignore breakdowns" is off by default.

### 7.3 Speeds and the "fun" scale

Real speeds are slow (7 m/min, 2 deg/s). Default is nameplate speed with time scale 1. A "fun speed" slider multiplies the time that passes per frame (it runs `Step` several times per frame, the way the sim's time scale does), up to a limit where the sub-step stays at the validated `maxSubStepSec`. Rates are never exceeded per sub-step; only more sub-steps happen. This keeps every check meaningful at any scale. Owner decision 9.2 says whether a separate "arcade" rate multiplier (physically faster machine) is wanted at all; the plan recommends not to.

### 7.4 Takeover and release

- Takeover: `AutoMineCoordinator` gets one flag per unit (`ControlMode { Auto, Manual }`). In Manual the coordinator does not call the unit's state machine, but the unit stays in the lists so belts, spreader pairing, invariants and mass balance still see it. The unit's pose is owned by the controller.
- Invariant adjustments while Manual: I6 (stand on planum) is not applied to that unit; I1 is. The coordinator records the manual metres and m3 separately in the pass log so Auto statistics are not polluted.
- Release: the unit does not teleport. It switches to `Positioning`, picks the nearest station of its bench line that is reachable under the grade limit, and drives there with the normal travel code (I1 again). If no station is reachable it becomes `Blocked` with its reason (the existing state). Dozer earthwork under a new stand is paid in time as in Auto Mode.
- Only one machine at a time is ego. Others keep running. Save/load of plans does not store the ego state.
- The sim worker and exclusive lock: ego steps run on the sim worker like other machines (commands are queued, the viewer reads the snapshot), not on the UI thread. The lane reads `MainWindow.SimWorker.cs` first; the one rule is that a cut happens under the same exclusive access as `CutAtStationAsync`.

### 7.5 Camera and controls

- Cab camera: eye at the boom-tip cabin (procedural model: boom-tip cantilevered cabin) or a driver cab on the superstructure; a toggle switches between cab view, a chase camera behind the superstructure and the existing orbit camera. Field of view 70 degrees, near plane 0.5 m, mouse look limited to +-80 degrees of the cab's forward axis (the cab turns with the slew).
- Keys (while ego): W/S drive, A/D steer, Left/Right slew, Up/Down boom, Space wheel on/off, Shift hold = precise (half rate), C camera toggle, Esc release control. The existing WASD camera keys are disabled while ego is on. A gamepad is out of scope.
- HUD: speed, slope under tracks (with limit), boom pitch, wheel state, belt fill, last refusal reason, volume dug this session.

## 8. Steps, acceptance tests, effort

Tests use procedural terrain and procedural GLB bytes only (a test builds a valid GLB in memory). Each test class lives in `tests/geometry3Sharp.Tests`; WPF/DX11 code is verified by running the app.

| Step | Content | Acceptance (also the tests) | Effort |
|---|---|---|---|
| 0 | Read `MainWindow.SimWorker.cs`, `AutoExcavatorUnit` strip code, `CutAtStationAsync`; write the control-flow sketch into the PR | sketch reviewed by the lane's own second pass | 0.3 d |
| 1 | `ManualExcavatorController` with drive, slew, pitch, wheel, strips | canary: a scripted input replay that slews over one auto strip gives the same removed volume and the same chunk state as the auto unit for the same station (bit identical); rate limits hold per step (property test over random inputs); grade-refused move leaves the pose unchanged | 1.5 d |
| 2 | Takeover/release in the coordinator, invariants | fuzz: seeded random control input for 10,000 steps on a procedural terrain, then `MineInvariants.Check` returns nothing and mass balance closes; release resumes Auto with no I1 violation; a cliff case: no path to a station gives `Blocked`, no teleport | 1.5 d |
| 3 | Refusal path | negative canary: a cut commanded under overhanging ground is refused, store hash unchanged before and after, HUD reason set; a pulled-back retry is counted | 0.5 d |
| 4 | Cab/chase camera, key map, HUD, fun-speed slider (WPF/DX11) | runs on the lane's machine; screenshot of each camera in the PR; speed slider at maximum keeps the sub-step bound (test on the controller) | 1.5 d |
| 5 | GLB reader, part split, scale, sidecar, cache and hash pin | reader test on in-memory GLBs (valid, truncated, Draco flag, sparse accessor: clear refusal); split test on a synthetic 5-node GLB and on a fused single mesh with plane regions (seam gap under the stated limit at pitch 0.34); download test with a local stub server (hash mismatch is ignored); no model in the repo | 2 d |
| 6 | Procedural spreader upgrade | `SpreaderPose` unchanged; screenshots; no simulation test changes (A/B run: a 24 h recorder run before and after has identical volumes, since the model does not enter the simulation) | 1 d |
| 7 | Docs, `LIGNITE_*.md` update, owner-facing note on licences and credits; own internal review with `docs/REVIEW_CHECKLIST.md` | `python3 tools/check_docs.py` passes; the PR lists the checklist classes checked | 0.5 d |

Total about 8 to 9 lane-days; the coordinator's estimate of 2 to 4 days holds only for the cab camera and the controller without the loader and the part split. The split is the uncertain item (step 5).

Mutants the lane applies by hand to step 1 to 3, each with the test that must fail: remove the grade check; call `TryCut` instead of `Carve` (skips I10); ignore the slew rate; apply a refused cut anyway; skip the belt booking; release teleports.

## 9. Owner decisions

1. Model route: CC0 Mint model auto-download (if a stable URL exists), bring-your-own file, or procedural only. Recommendation: procedural default, bring-your-own optional, no auto-download until the copyright question of AI-generated assets is accepted.
2. Fun speed: time-scale slider only (recommended) or also a faster machine.
3. A new NuGet package (SharpGLTF) or the own reader. Recommendation: own reader.
4. CC-BY models: allow with an attribution line, or CC0 only.
5. A model that cannot be split: show rigid, or refuse.
6. Ego mode may dig coal and overburden alike, and its volume counts in the mass balance and the pit statistics (recommended), or only in a separate "sandbox" copy.

## 10. Risks and weak points

- The Mint model has one mesh, so the visible quality of the moving parts depends on the plane split; a bad split looks worse than the procedural machine.
- Whether the Mint download has a direct, permitted URL is unknown (the page was read as text only).
- The Sketchfab and GrabCAD pages could not be read here, so nothing about them is verified.
- Ego cuts run at nameplate speed by default, so a first-time player digs very little; the fun-speed slider is the answer, and its sub-step bound must be verified, not assumed.
- The unit state machine assumes it owns its pose; release is the riskiest step, hence the fuzz test and the Blocked state.

## 11. Instruction for the lane

See the PR description (the ready-to-paste block). The work is one package on one branch with its own internal review, and the review happens afterwards.
