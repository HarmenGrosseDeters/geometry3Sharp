# Tunnel digger game: design note and dig-latency spike

Status: spike and chunked dig prototype measured 2026-12-10 (section 4a); the gate passed; the game itself is not started. Idea: [ROADMAP.md](../ROADMAP.md) (game example, owner 2026-12-09). Findings it builds on:
[DOGFOODING_DEMOS_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/research/DOGFOODING_DEMOS_2026-11.md) (WebAssembly speed and bits).

## 1. Idea and purpose

A small first-person or fly-through digger in the browser demo stack (`demos/G3Demos`, Blazor WebAssembly plus three.js). The player digs into a solid block;
each dig is an exact Boolean difference. The purpose is dogfooding, not a product: an interactive loop of repeated exact Booleans on a growing mesh shows
accumulated robustness and speed problems that single-shot corpus tests do not, and it measures what the library can do in WebAssembly.

Prior art: games that deform terrain use voxels (Minecraft style, Teardown) or a signed distance field with marching cubes or dual contouring, because a
dig is a cheap local density edit. Mesh CSG digging is rare. The library has both routes (`MarchingCubes`, `AdaptiveDualContouring`, exact Booleans). This game
uses the Boolean route on purpose: exact, watertight at every step, no voxel staircase, and the same bits as the desktop.

## 2. Library search (AGENT_WORKFLOW section 3.1)

| Need | Building block | Status |
|---|---|---|
| Dig | `ExactMeshBoolean` (Difference), `SolidBooleanPipeline` | covered, measured in section 4 |
| Lining of a tunnel | `MeshMiteredOffset`, `MeshOffset` | covered, not measured here |
| Walkable floor (navigation mesh) | `ConstrainedDelaunayMesh2`, `QualityMesh2` on the floor polygon, `Clipper2Polygons` for 2D offsets | covered; the extraction of the floor polygon from the dug mesh is game code |
| Runtime LOD | `Reducer` (with `MaxDeviation`) | covered, not measured here |
| Picking a dig point | `DMeshAABBTree3` ray queries (or three.js raycast on the render mesh) | covered |
| Browser shell | `demos/G3Demos` (viewer.js, OrbitControls, Probe case runner, e2e check) | covered; first-person camera and game loop are missing |
| Chunked world, tunnel graph, dig tool, walker | none | game code |

## 3. Spike

`demos/G3Demos/Demos/DigSpike.cs`: a block of 13 by 4 by 4 units (12 triangles), then `Digs` Boolean differences with one cutter each, timed per dig, with the
result of every dig fed into the next. The tunnel cutters use exact rational circles (`Shapes.Circle` through `PrismZ`); the blob spheres come from `Shapes.Sphere` (normalized cube; only correctly rounded square roots, no `Math.Sin` or `Math.Cos`). So native and browser get the same input bits. Two scenes:

- **tunnel:** 48 overlapping pipe segments (12-gon, radius 0.5, length 0.5, step 0.25) along a path that wiggles by dyadic steps; the tunnel ends inside the block.
- **blobs:** 48 spheres (`Sides` 10 vertices per cube edge) at pseudo-random positions in the block; they overlap, so the surface grows with every dig.

A native host (`demos/DigSpikeNative`, the same source file against the library's netstandard2.0 build) and `demos/G3Demos/e2e/dig-spike.mjs` (headless Chromium
on a published build) run the same scenes, with the parameters `{"Mode":"tunnel","Engine":"boolean"}` (defaults: 48 digs, 12 sides) and `{"Mode":"blobs","Engine":"boolean","Sides":10}`. Both Blazor builds were published with the .NET 10.0.115 SDK, wasm-tools 10.0.16, on 4 cores. Each number is a single run without warm-up (the first native dig includes the JIT), so small differences (for example p95 79 against 47 ms) are not conclusive; the trends are.

## 4. Results

| Scene (triangles at the end) | Runtime | Median / p95 / max ms per dig | Total ms |
|---|---|---|---|
| tunnel (2,322) | native netstandard2.0 on net10.0 | 24 / 79 / 494 (first dig is JIT) | 2,063 |
| tunnel | browser AOT | 24 / 47 / 48 | 1,263 |
| tunnel | browser interpreted | 110 / 184 / 223 | 5,516 |
| blobs (24,438) | native | 79 / 186 / 369 | 4,698 |
| blobs | browser AOT | 168 / 277 / 293 | 8,087 |
| blobs | browser interpreted | 656 / 937 / 1,084 | 28,060 |

- **Bits:** the hash chain over the vertex bits of every intermediate result and the final hash are identical in all three runtimes, for both scenes
  (tunnel `c0a67210f479b818`, blobs `97cc969f1bfeb74c`). All 96 digs succeed; every final mesh is closed, winding-closed and manifold (blobs end with 2 components: a sphere cut off the block).
- **Latency grows with the whole mesh:** a dig is a Boolean of the entire world against a small cutter, so the cost rises with the world's triangle count
  (blobs AOT: 11 ms at 12 triangles, about 290 ms at 24k). With the world as one mesh the interactive budget (about 100 to 200 ms per dig) holds up to roughly 2 to 8k triangles in AOT and 1 to 2k interpreted (interpolated from one run each).
- **AOT is needed:** interpreted is 4 to 5 times slower than AOT here, at 12 MB against 48 MB of download.

## 4a. Chunked dig prototype (step 2 of the plan)

`demos/G3Demos/Demos/DigChunks.cs` (`ChunkedWorld`, engine part, game independent; `DigChunks.Run`, the measurement). The world is a box of 24 by 24 by 8 units split into closed blocks; a dig is one exact difference per chunk whose closed bounds meet the cutter's bounds (a cutter flush with a chunk plane also takes the neighbour, whose face is imprinted so that the seam can be hidden, section 4b). The run first digs 1 sphere per step (radius 0.5, 10 vertices per cube edge) until the world has 50k triangles (all chunks, seam faces included), then measures 24 digs while it grows to about 73k. Every 4th dig is aligned with a chunk plane: a box with a face exactly in the plane (coplanar case) or a sphere centred in it. Run natively with `DigSpikeNative dig-chunks '{"Chunk":4}'`, in the browser with `e2e/dig-chunks-gate.mjs` (pins the native bits).

| Chunk edge (grid) | Native median / p95 / max ms | Browser AOT median / p95 / max ms | Seam digs, AOT median / max |
|---|---|---|---|
| 2 (12x12x4) | 24 / 64 / 68 | 40 / 71 / 90 | 45 / 51 |
| 4 (6x6x2) | 20 / 65 / 77 | 35 / 76 / 137 | 44 / 75 |
| 8 (3x3x1) | 33 / 96 / 163 | not run | not run |
| 24 (one mesh) | 155 / 180 / 187 | 727 / 868 / 892 | 727 / 892 |

- **Gate passed:** median 35 ms (chunk 4, at 50k to 73k world triangles) against the limit of 100 ms; the p95 is 82 ms. Chunking is 7 times faster than one mesh natively and 20 times in the browser.
- **Bits:** the hash chain and the final hash of the chunk 4 and chunk 2 runs are identical native and in the browser. All Booleans succeed, also for the coplanar and the straddling cutters; every chunk is closed, winding-closed and manifold.
- **Seams:** the tunnel faces in grid planes inside the world (`seamTris`: 6,072 of 73k at chunk 4, 14,724 at chunk 2) are the internal coplanar faces that rendering must hide; the count grows with the chunk count. Chunk 4 is the default for the game.
- Chunk-4 numbers are those of the flush-aware overlap rule of section 4b; the hashes pinned in `e2e/dig-chunks-gate.mjs` are `dec87480e5fa663d` / `6efc1b2a4628b203`.
- **A failed chunk Boolean is an error:** `ChunkedWorld.Dig` leaves the chunk unchanged and reports the failure; a game must treat it as an error (show it, count it, never continue silently), as the demos do, because the neighbouring chunks of that dig have already changed and the world would no longer match the player's cut.
- Not done here: merging chunks across seams (union) and `Reducer` on far chunks (step 4).

## 4b. Playable core (step 3 of the plan)

A new tab "Tunnel digger" in `demos/G3Demos` (`Pages/DigGame.razor`, `wwwroot/js/dig.js`, `Demos/DigGame.cs`). All geometry runs in C# (`GameWorld`: brushes on a 1/16 grid, `ChunkedWorld.Dig`, hash chain, checks of the touched chunks); `dig.js` only draws (three.js, z up), moves the camera (drag, W A S D, Q / E), picks the point under the pointer by a ray against the drawn chunks, and shows a ghost of the brush. A click sends the pick to C#, which digs and replaces the meshes of the touched chunks; one dig per click, so a dig never queues behind another. The world is 16 by 16 by 8 units in 32 chunks; brushes are a sphere of radius 0.5 or 1 and a 12-gon pipe along the dominant view axis; vertex colours show strata bands of one unit (the first sketch of the layers a mining game needs).

- **Hidden seams:** `ChunkedWorld.VisibleTriangles` hides a triangle in an inner grid plane when its centroid lies in a triangle of the neighbour's face in the same plane. A face the neighbour lost (a flush cutter opened it) stays drawn as the cavity wall. This needs the neighbour of a flush cutter to be imprinted too, so `Overlapping` uses closed bounds: a cutter that only touches a chunk face goes through the Boolean for that chunk.
- **Checks:** the HUD shows digs and failures, the last dig time and chunks touched, the median dig, triangles (all / drawn), whether every touched chunk is closed and manifold, and the hash chain.
- **Browser check:** `e2e/dig-game.mjs` replays a scripted 24-dig sequence (Probe case `game`; native: `DigSpikeNative game '{"Digs":24}'`) and requires the same bits as native (`chain=94ee8c614753e39e out=28d1cae91ef01686`), then clicks the canvas, requires that each click digs, no dig fails and the touched chunks stay sound. In AOT a click dig takes about 66 ms (median of 4, mostly the first digs with the large cutters at 12k triangles).
- **Not done:** lining, navigation mesh and LOD (step 4); sky, collision of the camera with the world, saving.

## 4c. Lignite mine demo (mining follow-up)

A second tab "Lignite mine" (`Pages/MineGame.razor`, `Demos/MineGame.cs`) on the same engine and the same `dig.js`. The field is 32 by 32 units (1 unit = 10 m): an overburden layer of 8 units (top soil, loess, sand, grey and brown clay) over a coal seam of 2 units, each its own `ChunkedWorld` in its own frame (z measured from the layer's base, so a layer's chunk planes stay dyadic); the layer interface is two coincident faces of different meshes, drawn front side only. `MineWorld.CreatePit` starts a game with an open pit of four benches (Sohlen): floors 2 units apart, each 3 units narrower, batters of 1 : 2 (a dyadic shift of the corners, so the walls stay planar), a berm of 2 units between benches, and the last floor on top of the seam. The pit's own volume (2,410.7 units^3, checked by a test) is not counted: the balance starts from it. The page draws the strata by height in a shader, the sun with shadows, the ground around the field and a bucket-wheel excavator at the last cut (at its real size, below).

- **Cut:** a bucket-wheel cut is one exact solid, an annular sector around a pivot (the exact rational circle, so the same bits everywhere), extruded to the bench height and optionally sheared along the heading by a dyadic factor: the top is shifted over the foot, so the cut leaves a real 3D overhang that no height field can hold. The heading is the nearest 64th turn by dot products (no `Math.Atan2`). The cut is subtracted from every layer it reaches, one Boolean per touched chunk.
- **Checked volumes:** the removed volume of a layer is the volume change of its touched chunks (the Booleans are exact, the volume sums are floating point). With "verify", each chunk's change is compared with the volume of its Intersection with the cutter, and the check holds to 1e-9 units^3 (the residual is about 1e-13 in the scripted run). Coal and overburden are accounted per layer (m^3 with 1 unit = 10 m; t with 1.3 and 1.8 t per m^3), with the stripping ratio.
- **Haul and spoil:** removed overburden goes to the haul as bank volume. A dump unions a frustum heap into one spoil mesh and consumes haul by its loose volume divided by the swell (1.25); with too little haul the dump is refused and nothing changes. The overburden balance, initial volume minus the volume now minus (haul plus spoil / swell), is 4e-13 units^3 in the scripted run; the page shows it with a red mark above 1e-9.
- **Section view:** `MineWorld.Section` cuts the whole mine at a plane (x or y, any half-unit position): an exact Boolean difference with a half-space box on each chunk the plane crosses, chunks wholly behind it are dropped, the world itself is not changed. The cap faces lie exactly in the plane; their area per stratum is the area of each cap triangle clipped to the stratum's height range, shown with labels next to the cap (the strata areas of a pit through its centre equal the analytic bench profile in a test). A plane on a chunk plane keeps the neighbouring chunk's face as the cap.
- **Conveyor and spreader:** `MineWorld.SpreaderRun` is the end of the conveyor: it puts the haul on a dump field east of the pit (30 heap positions, 5 units apart, so the heaps do not touch and their loose volumes add up), one exact union per heap, until the haul no longer covers the next heap (refused, nothing changes) or the field is full. The page shows the belt from the pit over posts to a boom at the next heap, and bars for dumped against hauled overburden, the stripping ratio against the Hambach figure 6.2 : 1 and the dump field; the balance residual stays below 1e-9 units^3 (a test; about 1e-12 in the browser run).
- **Bench planning:** `BenchPlan` turns a plan outline (any simple polygon, convex or not; clockwise input is reversed) into a staircase: bench k has its floor at `FloorTop - k * BenchHeight` and its outline is the previous floor outline moved inwards by the berm (2) plus the batter's foot (`Batter * BenchHeight`). The cutter of a bench is a closed solid from its floor to the top whose top outline is the mitered offset of the floor outline by `Batter * height`, so every wall is a plane of one slope, also at reflex corners (the miter uses square roots only, no trigonometry; scaling a plan by 2 scales the cutter bit for bit). A plan is refused when the outline is not simple, a bench no longer fits, or the top outline leaves the 32 by 32 field. Tests check the offset area and the cutter volume against closed forms (`A + L d + d^2 * sum tan(turn / 2)`, integrated over the height) on a right-angled and an oblique polygon, and the removed volume of a planned pit against the exact union of its cutters clipped to the world.
- **Hambach-inspired scenario (real proportions, owner feedback 2026-12-11):** `HambachScenario` is a kidney-shaped plan with four benches of 37.5 m (1.5 units; a single slope is at most 40 m in the Rhenish pits), walls leaning 0.75 : 1 and berms of 56 m, at the scale 1 unit = 25 m (`HambachScenario.UnitMetres`; an 800 m field, 250 m deep, a seam of 50 m under 200 m of overburden). The first version had 30 m benches with 10 m berms at 20 m a unit and an excavator of less than half its real length (about 90 m of 220 m) next to berms it could not stand on. Now the machine is drawn from the public figures of the Bagger 288 in metres (220 by 46 by 96 m, wheel 21.6 m with 18 buckets, three rows of four crawler tracks) and scaled by the mine's scale, the wheel sits at the middle radius of the cut and touches the floor, and the cut is derived from it. Sources and the assumptions (berm, reach) are in `docs/sources/terrain-analysis-and-spatial.md`; a test pins the relations (berm between one and two chassis widths, bench at most 40 m, machine length under 10 units, the pit inside the field). The page starts with this scenario; the planner presets use the same bench, berm and batter; the seeded pits keep their geometry (so every seed still gives the same hash) and are shown at the same scale, so their benches are 50 m. The last floor of the default pit stays 1.5 units above the seam: opening the seam is the player's first cut. The terrain-model figures are the ones of the first version (a W-E and a N-S profile of the Geobasis NRW DGM 1 m, dl-de/zero-2-0, read off once outside the repository).
- **Excavator model (owner 2026-12-11):** `ExcavatorSpec` holds length, width, height, wheel diameter, reach and bucket count in metres, with presets from public data (Bagger 288, Bagger 293, a 1950s class; each says what is published and what assumed). The machine drawn and the cut both follow from it: the sweep is the annulus `reach -/+ wheel / 2` (one pass is one wheel diameter deep), the cut is as high as the bench up to the machine's `MaxBench` (1.8 wheel diameters, 39 m for the 288), and the pit's berm must hold the chassis (`MinBerm`, 1.1 widths). So the type sets the bench height, the cut width and the volume removed per pass (an exact Boolean of that cutter; a test checks that the 288 removes more than the 1950s machine). The page has a preset selector. Not modelled: boom pitch limits, the high cut and the deep cut as separate passes, a belt road.
- **Path mode (owner 2026-12-11):** the click mode "mark a path" collects waypoints on the ground; `MinePath.BuildNav` takes the walkable surface of the mine (up-facing faces within 30 degrees of the drawn surface of both layers, coal under the remaining overburden left out) as a `NavMesh` (`FromTriangles`) and `MinePath.Plan` finds the route between each two points with the nav mesh's A* (`NavMesh.FindPath`, the planner of the tunnel demo's minecart), starts and ends it at the marked points, smooths the centroid zigzag and resamples it to one pass of the machine (`Spacing` = 0.8 of the pass depth, so passes overlap). Walls are not walkable: points on two benches give "not connected". Execute drives the machine from pass to pass (`PlanStand`, then `Cut`, every pass an exact Boolean with the machine's own cutter, so the type sets width, depth, height and volume per pass) and updates the chunks after each pass; Stop ends it, a failed pass stops it. Tests: the surface levels of the pit (ground and four floors, none at the seam under cover), benches not connected, route length and pass spacing, and a run whose removed volume is positive, whose overburden balance closes to 1e-9 and whose hash is the same twice. Not done: a ramp between benches, slewing animation within a pass, driving the machine on the route during the cut.
- **Real terrain, local only (owner 2026-12-11):** on a page served from localhost (`isLocalHost` in `dig.js`; the published demo does not show it) a file chooser reads an XYZ ASCII grid (the Geobasis NRW `dgm1_xyz` product, unzipped; dl-de/zero-2-0) or an ESRI ASCII grid with the library's `HeightGridReader` into memory: nothing is uploaded, stored or committed, and the repository's terrain stays procedural (the tests and the e2e use a generated hill with a pit). `MineTerrain.Fit` cuts a window of 32 units (800 m at 25 m a unit) out of the grid, maps its lowest point to 2.5 units and rounds heights to 1/16; relief above 7.25 units grows the unit in steps of 5 m. `MineWorld.CreateFromTerrain` cuts the overburden above the terrain TIN away, one patch per chunk column (a closed solid from the TIN to 10.5, extended by a cell into its neighbours so that no patch lies on a chunk plane) with the usual exact Booleans; the balance starts from that state, and cuts, paths, dumps, section and lake work as in any mine. Tests: the cutter is a closed solid, the volume the mine loses equals the closed-form prism volume between the TIN and the field top (1e-6), chunks stay sound, a cut and a path on the terrain mine, reader and fit errors (no-data nodes, grid too small). Not done: GeoTIFF (convert to ASCII first), a window picker on a map, the surface below the seam (the terrain stays above 2.5 units).
- **Machine motion:** a click no longer teleports the machine. `MineWorld.PlanStand` gives the pose of a cut (pivot, heading, floor) and `Cut` uses exactly it; the machine faces its work (`FaceDirection`: from where it stands to the pick, the camera's direction only for a pick at its own feet, so the view no longer spins the machine), drives to the pivot (`driveExcavator` in `dig.js`: turn towards the target by the shorter way, drive forwards or backwards, follow the ground height under it, settle into the heading) and then the cut is made. A click while a dig is under way is ignored.
- **Recultivation lake:** `MineWorld.Lake(h)` fills every void of the mine up to the absolute level `h`: per chunk the water is the exact Boolean difference of the chunk's box below the level and the chunk mesh (chunks wholly below count box volume minus mesh volume, chunks wholly above nothing), so the water volume is the exact void below the level and the surface is the set of the upward horizontal faces at the level (their area is the pit's cross-section there). `LevelForVolume` finds the level for a water volume by bisection (a multiple of 1/256 unit). An enclosed cave fills too: this is a model of the pit filling up, not a hydraulic simulation. The page has a level slider with the exact volume and surface area, a time-lapse button, and the water follows later cuts. Tests: a one-bench pit whose void is the integral of `(16 + (z - z0))^2` (levels below the floor, on a chunk plane, in the seam layer, at the rim), the surface area equals the section, the bisection brackets the target level, and the void of a cut equals the removed volume.
- **Random mine and replay seed:** `BenchPlan.FromSeed(seed)` makes a pit from one number: an integer xorshift generator, a star-shaped outline of 7 to 10 corners (the exact rational circle, radii 10 to 13 units, coordinates snapped to 1/16) and 2 or 3 benches, so the plan is always simple and fits the field. The seed is the whole mine: the page's "Random mine from the seed" loads it, and the browser reproduces the native hash of a seed bit for bit (`seedpit` case of the probe and the native host, pinned in `e2e/mine-game.mjs`). Tests: 60 seeds always build, are deterministic, use every corner and bench count and the radius range, and give different pits; the pits of three seeds are sound and differ from their neighbour.
- **STL export:** `MineWorld.ExportSolid` joins the chunks of each layer by a balanced tree of exact unions (124 chunks in under half a second natively), shifts the overburden to absolute height, and unions the layers (they share the plane `z = Z0`) and optionally the spoil into one solid; `DemoExport` (in `Core.cs`, shared with the digger) checks it (closed, winding-closed, manifold, finite, positive volume) and writes a binary STL byte for byte like the library's `STLWriter` (a test compares them). `STLWriter` itself is not used in the page: it streams through a producer and a consumer thread and waits for them, which never finishes on the browser's single thread. A part that fails to join, or a result that is not a sound solid, fails the export with the reason, never a file with holes. Tests: grids of cubes join into one solid, broken parts are refused, `Check` flags each way a mesh is not a solid, the file layout and its read-back, the mine's export has the volume of all its parts and fewer triangles than the chunks, and the browser reproduces the native hash of the export of seed 42 (`mineexport` case).
- **Browser check:** `e2e/mine-game.mjs` replays 8 scripted cuts and 4 dumps (Probe case `mine`, native `DigSpikeNative mine '{"Cuts":8}'`) and requires the same bits as native (`chain=8e30cd085f0641a8 out=e2022ee4316ac626`), then cuts and dumps by pointer clicks and requires sound chunks, a refused empty dump, and residuals below 1e-9.
- **Not done:** haul trucks and a belt that moves (the haul is a volume), slope stability, a real lignite seam (one flat seam here), a free-form excavator pose (the sector is the wheel's swept volume only).

## 4d. Follow-up roadmap (owner OK 2026-12-11; one PR per feature, each with its own review)

Ideas that use what the library does best (exact Booleans, repair, offsets, remeshing). Order for the lignite demo first, the tunnel digger second.

| Area | Idea |
|---|---|
| Lignite | Section view with labelled strata and exact areas (section 4c, done); mass balance with a conveyor-fed spoil dump built by exact union (section 4c, done); bench planning (a 2D outline, benches as offset rings with a constant slope; section 4c, done); a Hambach-inspired scenario from coarse figures and the NRW terrain model (dl-de/zero-2-0, no data file committed; section 4c, done) next to a procedural random-mine generator (section 4c, done); recultivation (a lake whose level follows from the exact volume, a time-lapse of the mine's life; lake and time-lapse of the filling are in section 4c, done). |
| Tunnel | A boring machine sweeping a cutter profile along a spline, with the lining as an offset shell and a ring every metre (section 4e, done); procedural ore veins and water pockets with the exact volume mined (section 4f, done); stability (a thickness check flags thin overhangs, which collapse as a Boolean chunk; section 4g, done); a walkable floor mesh with a minecart (section 4h, done); a challenge mode (connect two points with minimal excavated volume, scored exactly; section 4i, done). |
| Both | Export of the current state as a watertight STL (the mine side is in section 4c, done: exact joins plus a final soundness check; the tunnel side in section 4j, done); replay and share a dig sequence as a short seed (tunnel side: section 4j, done; mine side: the seeded pit of section 4c). |

## 4e. Boring machine (roadmap item 1)

`Demos/TunnelBoring.cs` (`TunnelBore`, `TunnelProfile`, `TunnelFrames`, `TunnelSpline`, scripted run `TunnelBoreScript`, Probe case `tbm`) and a panel in the Tunnel digger tab. A convex cutter profile (a 12-gon of radius 0.75 from the exact rational circle) is swept along a Catmull-Rom spline; the spline is resampled by arc length and cut into rings of 1 unit (1 unit = 1 m), two segments each.

- **Frames:** rotation-minimizing frames by double reflection, with only `+ - * /` and correctly rounded square roots, so the bits equal the browser's. The section planes are the miter planes of the neighbouring segments; a path whose bend is too tight for the profile (the miter shifts at the profile radius add up to 0.9 of a segment) is refused with a status, and nothing is dug.
- **Advance:** one ring is one closed swept solid (a fan cap at each end) and one exact Boolean per touched chunk. Neighbouring rings share their section vertices bit for bit, so a ring starts exactly on the face the previous one ended with (the flush case of 4b). The removed volume is the volume change of the touched chunks and equals the solid's volume in a test (1e-9); rings that cross a chunk plane agree only to the rounding of the chunk results (1e-13 to 1e-7), and the rings at the ends of the default path, which leave the world, remove less than their solid.
- **Lining:** the shell between the cutter profile and its mitered inward offset (each edge moves by the thickness 0.125, a test measures it), built directly as a closed mesh per ring; the lining stays flush with the wall (up to that rounding at chunk planes). Rings alternate in colour. The page shows the rings, the excavated and the lining volume.
- **Check:** `e2e/dig-game.mjs` pins the scripted run (`DigSpikeNative tbm '{"Rings":8}'`: `chain=9fdf5710bf365c61 out=dc2ebde7852970cb liningHash=57272e094186f061`) and clicks the advance buttons. Not done: a thrust animation, lining joints and bolts.

## 4f. Ore veins and water pockets (roadmap item 2)

`Demos/TunnelGeology.cs` (`Geology`, `Inclusion`, `GeologyScript`, Probe case `geo`): a seeded set of closed bodies inside the rock, flat sheared ellipsoids (ore veins) and spheres (water pockets), built from the exact-circle sphere with dyadic scale and shear and positions on the 1/16 grid, so the same seed gives the same bits natively and in the browser. A seed is a number; a boring run uses the path to place every second body near it.

- **Exact volume mined:** a dig cuts every body whose bounds meet the cutter with two exact Booleans. The volume of the Intersection is the ore or water taken; the Difference replaces the body. The two volumes add up to the body's volume before, checked to 1e-9 units^3 on every cut; a violation is a failed dig, not a silent one (the bodies before the failing one are already cut, so a ring that fails on geology cannot be completed: a failed dig stops the run). Per dig, rock = removed volume of the chunks minus ore minus water (the bodies are part of the solid); the page shows the ledger, which balances to zero.
- **Water:** the first cut of a pocket breaches it (counted once); the volume cut is released into the tunnel. No flooding simulation.
- **Library finding:** in the seed 3 run, `Difference(body, cutter)` returned a closed, manifold mesh whose volume was 9.6e-9 off while Intersection, Union and `Difference(cutter, body)` agreed to 1e-15 (reported to the coordinator for an issue). The cut then takes the remainder as `Difference(body, Intersection)`, which passes the identity; `retries` counts it, and a test witnesses it (update the pin when the library is fixed).
- **Page:** a seed field, a checkbox that shows the bodies through the rock (gold ore, blue water; otherwise they show where a cut exposes them), and the ledger. Check: `e2e/dig-game.mjs` pins `DigSpikeNative geo '{"Seed":7,"Rings":8}'` (`geoHash=47f8a0b18e31db90`) and the page ledger.

## 4g. Stability: thin roofs collapse (roadmap item 3)

`Demos/TunnelStability.cs` (`Stability.Find`, `Collapse`, `CollapseAll`, `StabilityScript`, Probe case `stab`) and a panel in the Tunnel digger tab (roof limit, check, collapse, auto-collapse after every dig).

- **Thickness check:** for every ceiling face of the drawn surface (it looks down, steeper than 60 degrees from the wall) the vertical distance up to the next face of the surface is the roof thickness; it uses only `+ - * /`, so flags are the same bits in the browser. The surface is every triangle of every chunk except the interface between two solid chunks: a triangle in an inner grid plane is hidden where the neighbour's faces in that plane cover it, and only the uncovered part stays (so the roof of a cavity flush with a chunk plane, an untouched big face of the chunk above, counts; `ChunkedWorld.VisibleTriangles` hides it by its centroid). Vertices count as in a plane within 2^-20 of a 16 unit world (9.5e-7): Booleans with skew cutters leave vertices up to 3.8e-7 off a plane (axis-parallel cuts round exactly and leave none). Slivers and the world's bottom face are dropped. The check is O(ceilings x faces).
- **Roofs:** flagged faces whose plan bounding boxes touch form one overhang; its block is the footprint (outward to 1/16) from just below its lowest ceiling point up to the roof's upper surface. Stacked roofs over one footprint fall together.
- **Collapse:** the block is cut like a dig (one exact Boolean per touched chunk, ore and water cut too); the rubble is the Intersection of the chunk before with the block, and its volume equals what the world lost (1e-9). `CollapseAll` re-checks after each fall (at most 6). Rubble is not drawn, and there is no rock fall animation.
- **Check:** `e2e/dig-game.mjs` pins `DigSpikeNative stab '{"Depth":0.5}'` (a tunnel whose crown is 0.5 below the surface) and drives the panel on a fresh world with 5 rings (limit 2 flags nothing, limit 4 flags and collapses the roof).

## 4h. Walkable floor and minecart (roadmap item 4)

`Demos/TunnelNav.cs` (`NavMesh`, `NavPath`, `Minecart`, `NavScript`, Probe case `nav`) and a panel in the Tunnel digger tab (show floor, send minecart).

- **Floor from the cut surface:** the surface of section 4g without the world's outer faces; a triangle is floor when it looks up with a slope of at most 30 degrees (z component of the unit normal at least cos 30) and the next face above is at least 1 m away (head room). The plan named a 2D floor polygon and `ConstrainedDelaunayMesh2`; the cut surface is already a triangle mesh with the true heights (a tunnel over a tunnel, a ramp), so it is used as it is.
- **Path:** triangles that share a vertex (welded within the plane tolerance) are neighbours; the path is A* over the centroids (ties by triangle index, so the result is deterministic), resampled every 0.5 m. Two tunnels that do not meet are reported as "the floor is not connected". `Minecart` rides the polyline at a constant speed and turns round at the ends; the page animates the same ping-pong.
- **Check:** `e2e/dig-game.mjs` pins `DigSpikeNative nav '{"Rings":8}'` (101 floor triangles, area 5.61105979603, path hash `cbc999ceb171218a`) and sends the cart on the 5 ring tunnel (it moves). Not done: collision of the player's camera with the floor, a walking character.

## 4i. Challenge: connect two chambers (roadmap item 5)

`Demos/TunnelChallenge.cs` (`Connectivity`, `Challenge`, `ChallengeScript`, Probe case `challenge`) and a panel in the Tunnel digger tab (start challenge, check connection). `GameWorld.CutterLog` keeps every cutter that dug successfully.

- **World:** a seeded start and goal chamber (spheres of radius 0.75, snapped to 1/16, 5 m apart in the page, up to 13 m in the script) are dug into the 16 by 16 by 8 world; the geology of section 4f is generated with pockets and veins near the straight line between them. The chambers keep clear of the bodies.
- **Score (exact up to the rounding of the chunk results):** the excavated volume is the volume the chunks lost since the chambers were dug (sum of exact Boolean results; the per-dig ledger agrees to that rounding, about 1e-13 here), plus 10 m^3 for every water pocket breached. Lower is better. The par is the lower bound for the machine's profile: its exact area times the distance between the chambers' surfaces. Rating by score over par: gold up to 1.25, silver 2, bronze 4, otherwise connected.
- **Connected:** union-find over everything dug (both chambers and every cutter). Two pieces are joined when their Intersection has volume, or when their Union is one closed manifold solid whose volume is the sum of both (they share a face, like neighbouring rings). Pieces that touch only in an edge or a point are not joined. Exact Booleans and volumes only, so every platform answers alike. A Boolean that refuses a piece never counts as joined, so the page can say "not connected" for a piece it could not test; the verdict rules are plain functions (`OverlapJoined`, `SolidJoined`, `Rate`) with a test for every condition.
- **Check:** `e2e/dig-game.mjs` pins `DigSpikeNative challenge '{"Seed":3}'` (connected, excavated 2.89766951692, par 2.76378361548, gold, `out=99ccba6f6d1a0256`) and drives the page to the same volume. Not done: a leaderboard, a time limit, chambers in other shapes.

## 4j. Replay by share code and STL export of the tunnel digger (roadmap item 6)

`Demos/TunnelShare.cs` (`DigReplay`, `TunnelExport`, `ShareScript`, Probe case `tunnelshare`) and a panel in the Tunnel digger tab (share code, replay, export STL). The export reuses `DemoExport` (exact unions, soundness check, binary STL without the library's threaded writer, which never finishes in WebAssembly) from the lignite export.

- **Share code:** "seed-digs" (for example `7-6`, at most 40 digs) is the whole sequence. A small integer generator picks brush, point (on the 1/16 grid, 1 unit from the sides) and axis of every dig, so the same code gives the same world bits in the browser and natively. A longer code continues the shorter one.
- **Export:** the world's chunks are joined by exact unions into one solid, checked (closed, manifold, finite, positive volume; the volume equals the chunks' sum to about 1e-12) and written as binary STL. An unsound solid is refused with the reason.
- **Check:** `e2e/dig-game.mjs` pins `DigSpikeNative tunnelshare '{"Seed":7,"Digs":6}'` (chain `7251992c064777d3`, 3436 triangles, 171884 bytes) and drives the page to the same hash and triangle count. Not done: recording the player's own digs into a code (the code replays generated digs only).

## 5. Decision: AOT (owner 2026-12-10)

The game and the demos ship the AOT build (`RunAOTCompilation=true`), accepting the 48 MB download against 12 MB for the interpreted build. `.github/workflows/pages.yml` already publishes the demos AOT-compiled, so no workflow change is needed. The interpreted build stays a measurement baseline only.

## 6. Design (if the game is built)

- **Chunks:** the world is a grid of closed blocks (for example 4 by 4 by 4 units), each its own mesh, so a dig touches only the chunks its cutter overlaps and costs the
  per-chunk price (the tunnel scene at 1 to 2k triangles: 6 to 48 ms in AOT). Open question for the first game PR: chunk faces. A closed block per chunk keeps every Boolean
  valid; the visible chunk seams are coplanar internal faces that must be hidden (render only faces not shared with a neighbour) or merged by a union before LOD.
- **Dig tool:** a fixed set of procedural brushes (sphere, 12-gon pipe segment), dyadic positions, a dig rate limit, and a preview (ghost brush) while the Boolean runs. The
  Boolean runs in the Blazor thread (single threaded): the UI freezes for the dig time, so digs are queued and one per frame at most.
- **Lining and LOD:** the lining is `MeshMiteredOffset` of the tunnel wall inward, built after the dig stops; LOD is `Reducer` with `MaxDeviation` on far chunks.
- **Navigation mesh:** the floor polygon of the tunnel (cut by a plane at walking height) goes to `ConstrainedDelaunayMesh2`; a walker follows a path on it.
- **Checks shown:** every dig shows status, ms, triangles, `NotCleanReasons` and the hash chain, as the other demos do.

## 7. Risks

| Risk | Note |
|---|---|
| Dig latency in the browser | Section 4: whole-world Booleans do not scale; chunking is a must, a coarse preview is likely. A first PR measures chunked digs before any game code. |
| Bits across platforms | The spike matches native bit for bit in both browser builds. Findings 6 and 16 of the dogfooding study (`Solidify`, `Math.Sin`) show where it can break: game code must not use `Math.Sin` or `Math.Cos` for geometry. |
| Mesh growth | Repeated digs on one spot add triangles; `Reducer` or a union of chunk pieces must keep a bound. Not measured. |
| Coplanar chunk seams | Cutters aligned with a chunk face are the hardest Boolean case (exact, but slow); the brush set uses dyadic offsets that avoid it, and a test must dig exactly on a seam. |
| Scope creep | One procedural level, no assets, no sound; the game is a harness. |

## 8. Plan

1. This note, the spike, the browser check script (this PR).
2. (done, section 4a) Chunked digging: a chunk grid, per-dig timing for chunk sizes, seams; extend `DigSpike` and the browser check. Gate: median dig at most 100 ms in AOT at 50k world triangles, or the idea is shelved. `demos/DigSpikeNative` is not built by CI and can break when `Core.cs` or `ComplexShapes.cs` change: this step either folds the native host into the e2e check or adds a build line to the linux job (a workflow change, owner decision).
3. (done, section 4b) Playable core in `G3Demos` (a new tab): camera, picking, dig, status panel, scripted e2e dig sequence with a hash check against the native run.
4. Lining, navigation mesh and LOD.
5. A guide and a compiled example in `docs/examples/` (the dig sequence without the browser).

Size estimate: 6 to 10 sessions and 3 to 5 PRs for a playable prototype. A Unity example (`G3_USING_UNITY`) is a separate follow-up.
