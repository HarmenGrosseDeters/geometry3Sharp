# Civil engineering demo: road corridor and tunnel

Status: step 1 (earthworks corridor) built 2026-12-11; steps 2 and 3 planned. Idea: [ROADMAP.md](../ROADMAP.md) (showcase examples, owner 2026-12-09) and the parked terrain showcase in [terrain-slope-blocks-berms-geotiff-showcase.md](../plans/terrain-slope-blocks-berms-geotiff-showcase.md). Sibling demos: [TUNNEL_DIGGER_GAME.md](TUNNEL_DIGGER_GAME.md).

## 1. Idea and purpose

One procedural road project, built in steps, that uses the library the way a civil engineer would: earthworks of a road corridor on terrain, a tunnel through a ridge, and the quantities of both with exact volumes. Dogfooding as in the other demos (`demos/G3Demos`): every result shows the checks a customer would run; procedural data only, no files.

Prior art: corridor design in Civil 3D, OpenRoads and 12d builds assemblies (a cross section template swept along an alignment) and reports volumes by the average end area method between stations. Here the slopes are built by `TerrainSlopeDesign` and certified per triangle, and the volumes are exact differences of height fields, not station sections.

## 2. Library search (AGENT_WORKFLOW section 3.1)

| Need | Building block | Status |
|---|---|---|
| Side slopes of cut and fill along an alignment | `TerrainSlopeDesign` with two open toes (`SlopeToe`, Left and Right, separate cut and fill ratios) | covered |
| Volumes of the platform | `TerrainVolumeDifference` (terrain against the road surface as a height field; the overlap domain is the strip) | covered |
| Independent check of the slope volumes | `TerrainVolumeDifference` of the original against `Composite` | covered |
| Mass balance | a level search around `Evaluate` (net grows with the level) | demo code |
| Tunnel bore, portals, lining | `ExactMeshBoolean`, `ChunkedWorld` (dig engine), `MeshMiteredOffset` | step 2 |
| Cross sections, long profile | `TerrainSlopeDesign.Pieces`, plane cuts | step 3 |

## 3. Step 1 as built (`CorridorDemo.cs`, tab "Road corridor")

- Procedural terrain (polynomial, so native and browser get the same bits), a four point alignment with a bend, a constant grade, a platform of constant width.
- Both platform edges are open toes at the road's height; `Direction.Auto` gives cut where the terrain is above the road and fill where it is below. Separate cut and fill ratios.
- Earthwork = slopes (design volumes) + platform (exact difference to the terrain, also per leg). The slope volumes are checked against the composite terrain (difference of the original and the composite).
- Balance: bisection of the road level for net = 0 within 1 percent (at most 14 designs, each a certified design).
- A design the library does not certify is shown with its status, never hidden.

Finding: the composite terrain is not closed along the platform (a hole with steps at the ends), so the platform is not welded into it; its volume comes from its own height field instead.

## 4. Plan

1. (done) Earthworks corridor: this note, the tab, tests.
2. Tunnel: a ridge solid (the terrain extruded down), the bore as a swept prism along a grade, portals cut by the same slope design, the lining by `MeshMiteredOffset`, excavated volume exact; dig engine for an interactive "drive the tunnel" mode.
3. Long profile and cross sections at stations; haul distance (mass haul diagram) from the platform legs; a guide and a compiled example in `docs/examples/`.

Owner questions (morning): whether step 2 should be interactive (as the digger) or a parameter tab like step 1.
