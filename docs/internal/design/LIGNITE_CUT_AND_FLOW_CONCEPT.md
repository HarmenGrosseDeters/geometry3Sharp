# Lignite demo: undercuts and full belts by construction (concept)

Status: concept; the owner chose option C on 2026-12-15 (23:50 Berlin). Build order: B (cut blocks), dump plan, rate network, after the lane's spreader and pullback PRs. No code yet. Thread "Design a better undercut and belt-full concept", 2026-12-15. A **NON-CERTIFIED** demo model; the option names and numbers below are assumptions unless a source or a measurement is given.

Code references are to the test branch `claude/lignite-2883-with-dump-room` at 6a9e3e8 (the build the 240 h trace ran on). The spreader and pullback code is being changed in the owner's local lane right now; this note does not touch it and its options start after those PRs.

## 1. Problem and baseline

Both problems are handled **after** they arise today:

- **Undercuts.** The planner picks a strip (ring sector) and a cutter from the terrace floor to the reach top. If the grid samples show ground above the reach, the outer radius is pulled back by bisection and 3 m (`ResolveSafeReachWithoutOverhang`); if the exact result still has a roof, the cut is refused, pulled back 5 m and tried once more (`AutoExcavatorUnit.Step`). What is pulled back stays as a nose or fin; what is refused is not dug.
- **Full belts.** A strip is one lump of up to about 1,100 bank m3 (trimmed from up to 6,000), dropped at once into a face-belt queue whose buffer is 250 bank m3 (`ConveyorSegment.DefaultBufferBankM3`). The spreader buffer is 400 bank m3. The excavator freezes while its face-belt queue is full (`ConveyorNetwork.CanAcceptCut`). A spreader shifts only after a pass of 25,000 bank m3 or a stalled pass, and only if the shifted track is level within 4.5 m (`IsShiftTrackLevel`).

Baseline (PR 2893 trace, 240 h, UI-matched headless run on the 10 km Hambach block, report in the project files `reports/lignite-trace-2026-12-15/`):

| Metric | Baseline 6a9e3e8, 240 h |
|---|---|
| Refused cuts (overhang) | 1,575 of 10,810 (15 %); 181 of 212 refusals in the 24 h run are below 1e-3 m2 |
| Strips skipped (ground above reach) | 1,097, mostly after 145 h (up to 42 per hour) |
| Face fins (detector) | 108 hits on all three excavators |
| Belt-blocked share | Bagger_1 0 %, Bagger_2 48 % (115 h), Bagger_3 29 % (69 h) |
| Spreader stalled | Absetzer_2 90 h, Absetzer_1 32 h; buffers full 54 h and 27 h equivalent |
| Spreader shifts | 0 for both spreaders in 240 h |
| Dump mounds | up to 16.7 m above the ring |
| Mined volume per day | 308k falling to 187k bank m3 (sum about 2.59 Mm3) |
| Mass balance | closes, 0 m3 unbooked |

**What the numbers say.** The belt is not the bottleneck: the spreaders are. Both spreaders stall for 32 h and 90 h because they never shift and keep dumping on their first stand (mounds of 16.7 m). The full belt in front of Bagger_2 and Bagger_3 is the backlog of a sink that has stopped. A rate controller at the excavator alone would turn "blocked 48 %" into "digs at half rate" and would not move one more cubic metre. Any option must therefore fix the sink (dump planning) first; the lump size is the second-order cause.

**Undercut cause.** The planner chooses the cut first and checks reach afterwards, on 1 m grid samples, while the exact solid has ground between the samples. The cutter top is a plane at floor + window; any ground a millimetre above that plane inside the footprint becomes a roof and a refusal. The bench height is not guaranteed to be at most the reach, because the stations are placed on the existing terrain, not on a bench design (the pit design package found the same: the designed stair does not fit the existing pit, `MINE_PIT_DESIGN.md` section 5.1).

## 2. Prior art (public sources only)

| Source | What it shows | Use here |
|---|---|---|
| Bucket-wheel textbooks: Rasper, *Der Schaufelradbagger als Gewinnungsgerät* (1973); Durst and Vogt, *Bucket Wheel Excavator* (1988). Not re-read in this session; general content. | Block (terrace) cutting: a block is planned per stand and cut top-down in slices; slice height is a fraction of the wheel diameter; the highest slice is bounded by the machine's cutting height. | Plan blocks and slices from the bench design, not strip by strip from the terrain. |
| Che and Chen, "Determination and Analysis of the Theoretical Production of a Bucket Wheel Excavator", *Archives of Mining Sciences* 59(1), 2014, 283-291 | Slice height 8.5 m with a 17 m wheel on a Rhenish-type excavator (about half the diameter); a slewing speed law for constant output instead of the 1/cos rule. | Slice height = 0.5 wheel diameter (the demo already uses this); output is set by slewing speed. |
| EP 0412399 B1 (priority 1989, granted 1994), "dug volume control for a bucket wheel excavator" | Slewing speed and boom height are controlled from the wheel drive current and the weight and volume of the dug material. | The dig rate is a controlled continuous quantity, not a sequence of lumps. |
| Vendor application note: laser volume-flow scanner (SICK Bulkscan LMS511) on the boom belt of a bucket-wheel excavator in a Rhenish lignite mine | The measured volume flow on the first belt varies the slewing speed and so the output; peak loads are avoided. | Backpressure acts through the slewing speed, as a rate. |
| US 5,857,274 (Krupp Fördertechnik, 1999) | Short-term surge storage at a transfer point by stopping or creeping belts while the wheel keeps digging. | Small surge stores at transfer points are real; they absorb seconds to minutes, not the stop of a spreader. |
| Michalakopoulos, Roumpos, Panagiotou, "ARENA simulation of continuous lignite excavation systems" (year not shown on the page read) | Discrete-event model of 7 excavators and 16 km of belts; continuous flow approximated by discrete bucket loads; the study target is the bottleneck probability at a junction. | Discrete-event with small packets is the standard model; it reports bottlenecks, it does not prevent them. |
| "Discrete-Event Simulation of Continuous Mining Systems in Multi-layer Lignite Deposits", Springer, Mine Planning and Equipment Selection proceedings (2014/15) | Same model class for multi-seam lignite (only the title and abstract page were reachable). | As above. |
| Rate-based simulation libraries (Arena Flow process panel, AnyLogic Fluid Library), general knowledge | Mixed discrete-continuous models: tanks with capacity, pipelines with rate limits, rates solved from downstream capacity each step. | The pattern for option C's flow network. |

Two things follow. Real operations plan the cut geometry (blocks and slices) before digging and control the output continuously through the slewing speed with belt-load feedback. Mine simulations of continuous systems are mostly discrete-event with small packets and measure blocking as an output; a model where full belts cannot arise needs the rates to be limited by the downstream state, which is what the fluid libraries do.

## 3. Options

All three keep the exact Boolean digging, the mass balance and the invariant layer (I1-I10, PR 2796). They differ in how much is planned before the state change.

### Option A: reactive, tightened (keep the structure)

**What changes.** (1) Admission instead of freeze: a strip starts only if the free room downstream (face-belt buffer + spreader buffer) is at least its estimated volume; the strip size follows the free room. (2) The exact reach pre-check: before the Boolean, the highest point of the chunk meshes inside the strip footprint (exact, from the chunk vertices and the footprint boundary crossings) is compared to the reach top, replacing the 1 m grid test. (3) Spreader shift on time: shift when the pass is done or the room at the current stand falls below one hour of inflow, with a level check over the boom's reach instead of the 4.5 m band.

**What it removes.** Grid-grazing refusals (the 181 of 212 below 1e-3 m2) and lumps larger than the free room.

**What it leaves.** Fins and noses from pullback, refusals of real roofs, bench height above reach (still found per strip), and the spreader still has no plan of where its room is.

**Cost.** One Sonnet session, one PR, about one day.

### Option B: planned cut blocks (geometry by construction), lump flow kept

**What changes.**

1. **Block plan per stand.** From the bench design (`PitDesign`, `PitBlockModel` slabs) each stand gets a block: the ring sector the wheel reaches from that stand, between two radial planes, split into slices of height at most 0.5 wheel diameter from the reach top down to the bench floor. Neighbouring blocks share their radial planes and stands share their advance planes, so the blocks tile the bench: a fin between two blocks cannot exist.
2. **Column cutter.** Each slice is cut with a cutter whose top lies above the highest point of the world (`max chunk MaxZ + 1 m`), whose sides are vertical (radial planes, inner clearance cylinder) and whose outer face leans back at the batter. A solid minus such a cutter has no downward-facing face from the cutter, so the overhang refusal cannot fire (section 5 of `LIGNITE_EXACT_DIG.md` stays as the invariant backstop, expected count 0).
3. **Reach is a plan constraint, checked once, exactly.** Before a block is assigned, the highest ground inside its footprint (exact, from the chunk meshes) must be at most the reach top + δ, where δ is the wheel's own height above its nominal reach (assumed 0.5 m, to be sourced). A block above it is not attempted: the plan assigns its upper part to a stand on a higher bench or marks it unreachable for the current machine set, and the UI shows the plan coverage. Bench height <= reach becomes a property of the plan, checked before the machine moves.

**Flow.** Lumps stay, with option A's admission rule.

**What it removes.** Refusals, pullback, noses, fins and strips skipped mid-run (they become plan-time decisions with a visible cause).

**What it leaves.** The lump flow and its freeze, and the spreader still has no plan of its room. On Hambach, part of the face may honestly be unreachable with three machines; output may fall until the plan adds a stand on a higher bench (see weak points).

**Cost.** Two to three Sonnet sessions, two PRs (block plan + cutter; UI coverage view), one Opus review of the cutter argument and the exact reach check.

### Option C (recommended): planned cut blocks + flow-rate network + dump plan

Option B's geometry, plus a material flow in which a full belt and a stuck spreader cannot arise.

1. **Rates, not lumps.** Every belt has a capacity (bank m3/s) and a small surge store (transfer chute, assumed 1 to 2 minutes of belt capacity). Each flow sub-step the allowed rates are solved from the sinks back to the sources: a node accepts at most its outflow plus its free store per step, never more than its capacity. A Bandverteiler splits by the receiving spreaders' acceptance. The excavator's dig rate is `min(nameplate x performance factor, allowed inflow of its face belt)`, applied as slewing speed, as on the real machine (EP 0412399, the volume-flow control above). A belt above capacity or a store above its size cannot occur; the only hard stops are breakdowns (`MachineAvailability`) and a chain whose sink accepts nothing.
2. **The Boolean as the swept volume.** A slice is cut in strips sized to about one minute at nameplate (about 170 bank m3 at 10,000 m3/h). The strip's Boolean is applied when the wheel starts it; its material is held in a bounded "in the wheel" store and released onto the face belt at the dig rate. The mass balance gets this term; it is at most one strip per excavator. The next strip starts only when the store is empty.
3. **Dump plan with reserved room.** Each spreader gets a dump design (high dump and deep dump target surfaces from the dump bench and the repose angle) split into dump blocks along its track. The room of a block is the volume between the current ground and the target surface (measured, as `DumpRoomM3` does today). The spreader fills blocks in a planned order and shifts its track when the blocks it reaches from the current stand are full: the shift is planned from the room, not triggered by a failure. The dispatcher looks ahead: when the remaining reachable room divided by the inflow falls below the shift time plus a margin, the shift is scheduled and the Bandverteiler sends the flow to the other spreader during it. No dump surface rises above its target, so the 16.7 m mounds cannot form.
4. **Admission at the plan level.** An excavator starts a block only if the dump plan has room reserved for its loose volume (bank x swell). Running out of room is then a plan-time event ("dump design full") with a cause, not a frozen machine.

**What it removes.** Everything option B removes, plus full belts, freezes, the spreader's never-shift state and the mounds. "Blocked" is replaced by "rate-limited", which is a cause the UI can show (which sink limits which excavator).

**Cost.** Four to six Sonnet sessions in three PRs (B's block plan and cutter; flow network; dump plan and dispatcher), an Opus review of the cutter argument and the flow solver's bounds, and two 240 h runs per PR.

## 4. Comparison

| | A reactive, tightened | B planned blocks | C blocks + flow + dump plan |
|---|---|---|---|
| Overhang refusals | fewer (grid grazing gone) | 0 by construction (backstop only) | 0 by construction |
| Fins and noses | stay | gone (blocks tile the bench) | gone |
| Bench above reach | found per strip during the run | found at plan time, shown | found at plan time, shown |
| Full belt, frozen excavator | fewer | fewer | cannot arise (rate limit) |
| Spreader never shifts, mounds | better trigger, no plan | as A | planned shifts, target surface |
| Throughput | small gain | may fall where the plan finds the face unreachable | bounded by the real sink capacity, which is the honest number |
| Cost | 1 session | 2 to 3 sessions | 4 to 6 sessions |

## 5. Recommendation

Option C, built in the order B (geometry), then the dump plan, then the rate network. Long-term reason: the owner's rule says an impossible state is never applied; A keeps checking after choosing and will keep finding new edge cases (the 15 % refusals came from exactly that pattern), while C makes the impossible states unreachable by the way the plan and the flow are built. The order puts the larger measured cause first: the spreaders stall 32 h and 90 h, so the dump plan moves more volume than any change at the excavator. Short-term argument for A: it is cheap and lowers the counts quickly, but it does not remove a class.

## 6. Verification (pre-registered before any code)

Runs: the UI-matched headless recorder (`TerrainDigBenchmark record --ui --hourly --machines --trace`, 10 km Hambach block, Auto defaults, 3 excavators, 2 spreaders), 24 h per push and 240 h before ready, each logging the commit and the canary result. Baseline: section 1 (6a9e3e8). Anomaly detectors: PR 2893. Invariants: I1-I10 of PR 2796 run in every recorded step.

| Id | Check | Pass rule (C; B only the geometry rows) |
|---|---|---|
| V1 | Overhang refusals and `WorldOverhangColumns` | 0 refusals in 240 h (the backstop stays armed); 0 overhang columns |
| V2 | Face fins | 0 hits of the face-fin detector, or each remaining hit explained as a block edge on the plan |
| V3 | Plan coverage | every block above reach is reported at plan time; 0 strips skipped during the run |
| V4 | Belt and store bounds | every belt flow at most its capacity and every store at most its size at every sub-step (asserted, not sampled) |
| V5 | Spreaders | each spreader shifts at least once per its planned room; no dump surface above its target + 0.5 m; mound detector quiet |
| V6 | Throughput | mined volume over 240 h at least 90 % of the baseline's 2.59 Mm3, or the shortfall named by a sink (dump design full, plan coverage) |
| V7 | Mass balance | closes to the existing tolerance, with the new "in the wheel" term at most one strip per excavator |
| V8 | Determinism | same commit, same seed: identical trace; the per-step check does not change the trace |

**Kill rules.** Option C stops ("stopped, cause understood" or "not understood", per the project rule) if V6 fails with no sink named, or if the 240 h wall time exceeds twice the baseline's 27 minutes. Option B stops if the block plan cannot cover at least 80 % of the baseline's dug volume on Hambach with the default stands and no higher-bench stand helps.

**Canaries.** (1) Geometry: a procedural tall face 10 m above the reach must be rejected at plan time and dug 0 m3; the 6a9e3e8 build on the same seed must show its known refusals (the detector sees the defect). (2) Flow: a spreader with zero room must drive its excavators' rate to 0 with V4 holding; a scratch patch that lets one belt run 10 % over capacity must fire V4. (3) Dump: the 52534b5 build (spreader on the pit floor at -205 m) must still fire the no-fill-room detector. (4) Mass balance: the vanishing-spoil scratch patch must fire the books detector.

**Blind counter-review.** A separate session gets the traces and the pass table, not this note's conclusion, and argues against the verdict.

## 7. Weak points and their status

| Weak point | Status |
|---|---|
| Why the spreaders never shift is not fully diagnosed. Measured on the 240 h trace (step 0, 2026-12-15): the spreaders hardly travel along their belts. Absetzer_2 stays within 19 m in x at constant y for 240 h (phase alternates AdvancingAlongBelt and DumpingSlew); Absetzer_1 stays within 3 m for most samples (range 172 m by 145 m over the run). So almost all spoil is placed from one stand, which explains the mounds. Hypotheses for the cause: the along-belt traversability test (`IsBeltPointTraversable`) stops the travel, and the shift tests then fail on the spreader's own mounds or on the rim. | Partly measured; the cause in the code is not confirmed (observe-only; the owner's lane is changing the spreader code). The dump plan step starts by reproducing it on a 24 h run. |
| The reach tolerance δ (wheel height above the nominal reach) is assumed at 0.5 m. | Open; needs a source or a geometry argument from the wheel radius. |
| On Hambach, the existing faces may be higher than the default stands reach, so option B may honestly dig less until the plan adds stands on higher benches. | Open; V6 and the kill rule measure it. The pit design package's fit to the existing pit is the related open item. |
| The "in the wheel" store shows the ground cut up to one minute before the material reaches the belt. | Accepted as a bounded lag (one strip per excavator, in the mass balance); the alternative, Booleans per sub-step, costs more Booleans. |
| One strip per minute raises the Boolean count by about 4x over today's 300 to 1,100 m3 strips (37 ms each at 16 m chunks). | Estimated 240 h headless time about 1.5x to 2x; the kill rule bounds it. |
| Surge store sizes, belt capacities and the dump target surfaces are assumptions, not published values. | Same status as `LIGNITE_MATERIAL_FLOW.md`; the time-model package calibrates throughput on public annual totals. |
| Prior art is the public literature above; the two textbooks were not re-read in this session, and the Springer and ARENA papers were read as abstracts only. | Open; read before the flow solver design is frozen. |
| One terrain, one seed, one build per canary. | Accepted for the demo; a second seed is part of V8. |

## 8. Step B design (chosen option C, first step; prepared 2026-12-16 before code)

**Block.** A stand gets a `CutBlock`: stand position, slew range `[axis - lo, axis + hi]`, inner clearance `rIn`, outer radius `rOut` = stand-off reach for one cut depth, bench floor `zFloor`, reach top `zReach` (stand + high window, at most `ExcavatorSpec.MaxBench`), slice floors from `zReach` down to `zFloor` in steps of at most 0.5 wheel diameter. Strips inside a slice are consecutive slew intervals (`StripEdges`); every strip after the first starts `StripOverlapRad` (0.003 rad, the planner's value) before its edge, inside ground the previous strip removed, so their union is the slice and nothing is left out. Neighbouring stands along the bench take their slew limits from the same plane, so blocks of one bench tile it.

**Column cutter.** No new geometry: `ExactDigWorld.BuildCutter` with `window = reach top + δ + 1 m - floor` (`CutBlockPlan.ColumnWindow`); the reach check below guarantees that no ground in its footprint is higher than reach top + δ, so the top lies at least 1 m above all of it. Its top lies above all ground in the footprint, its sides are the radial planes and the inner cylinder (vertical), its outer face leans back at the batter (the remaining ground lies below that plane, so its face points up) and turns vertical where the 80 m batter run ends. A difference with this solid has no face from the cutter's top inside ground, so the roof test (`OverhangArea`) has nothing to find. The refusal stays as the backstop and is expected to fire 0 times.

**Reach check (plan time).** `FootprintMaxZ(world, footprint)`: the highest ground in the cutter's plan footprint (the 2-degree polygon of `BuildCutter`), from the chunk meshes: the maximum over chunk vertices inside the polygon, the crossings of top-surface edges with the polygon edges, and the polygon corners. The top surface is piecewise linear, so its maximum over a polygon lies at one of these points; double arithmetic is enough against δ = 0.5 m. A block is accepted for a stand only if `FootprintMaxZ <= zReach + δ` for every slice footprint; otherwise its slices above `zReach` go to the plan as "needs a higher stand" (shown in the UI coverage layer) and the block is not attempted. Ground that rises during the run cannot happen inside a block (only digging changes it there; dumps are outside the pit) and is asserted.

**What goes.** `ResolveSafeReachWithoutOverhang`, the 5 m retry after a refusal, `CertainlyOverhangs` for planning and the strip trim at 1,100 m3 (the strip size becomes a parameter of the flow step). These are in the code of PR 2896, so step B is wired after it merges; the block plan, the footprint maximum and their tests are new files and do not depend on it.

**Pre-registered tests** (each with a hand mutant that must make it fail):

| Id | Test | Mutant it must kill |
|---|---|---|
| B1 | Procedural ridge 1 mm above the old reach plane between two samples (the 181 grazing refusals of the 24 h run): column cutter cut is accepted, result has `OverhangArea` 0 and `WorldOverhangColumns` 0 | cutter top at floor + window (old rule) |
| B2 | Strips of one slice: the sum of the removed volumes equals one cut of the whole slice to 1e-9 relative; no cell left above the slice floor in the footprint | gap of 1e-3 rad between strips; overlapping strips |
| B3 | `FootprintMaxZ` against brute force (1 cm sampling plus all chunk vertices) on 50 random procedural terrains and footprints, including footprints across chunk seams | vertices only (no edge crossings); polygon without corners |
| B4 | Tall face 10 m above `zReach`: block rejected at plan time, 0 m3 dug, the coverage layer lists the slice | check only the first slice |
| B5 | Invariance: translation by whole chunks and a 500 m datum shift, a uniform 2^k scale of the whole scene (positions, heights, radii, δ) gives the same accepted blocks and volumes bit for bit | footprint maximum in world coordinates without a local origin |
| B6 | Determinism: the block plan of a stand is the same in parallel and serial and on repeated runs | |
| B7 | 24 h UI-matched Hambach run: 0 overhang refusals, 0 strips skipped mid-run, face-fin detector 0 hits or each hit on a block edge, mined volume per day reported against the baseline | (run check, section 6 V1 to V3) |

Cost of the probes: B1 to B6 are procedural and well under 5 s each; B7 is the real-data run (27 minutes for 240 h, about 3 minutes for 24 h).

### 8.1 Results of the first run (2026-12-16, before the wiring)

Code: `demos/LigniteDesktop/CutBlockPlan.cs` (new file; it does not touch the cut loop of PR 2896), tests `CutBlockPlanTests` (net10.0, about 1 s each). B1, B3 and B4 pass as pre-registered. Three pre-registered rules were wrong and were changed after the first run; each change and its cause:

| Id | Pre-registered | Result | Change |
|---|---|---|---|
| B2 | strips share their end angle bit for bit; volume equal to 1e-9 | strip 2 fell back to the grid (6 crossing pairs after the rounding): coplanar radial faces of neighbouring strips. With the planner's 0.003 rad overlap: clean, but 1.1e-5 more volume | overlap kept (`StripOverlapRad`); the volume bound is now the chord loss of a 2 degree segment (relative θ²/12 = 1.0e-4, one-sided: finer chords cut more). Both cutters are chord polygons; the 1e-9 ignored that |
| B4 | the first slice is rejected | the upper slice's footprint ends before the face; the lower slice's batter reaches under it, so slice 1 is rejected | expectation corrected to slice 1; the block is rejected as pre-registered |
| B5 | 2^k scale of the whole scene | not applicable: the store's grid is fixed at 1 m | translation by two chunks plus a 500 m datum shift; heights within one packing quantum (the stores pack over their own height range) |
| B6 | parallel equals serial | dropped: the code has no parallel path (repeatability is checked in B3) | |

Hand mutants, each of which makes at least one of these tests fail (8 of 8 killed): old cutter top, vertices only in the footprint maximum, no polygon corners, only the first slice checked, no strip overlap (fall-back), a gap of 0.01 rad between strips, reach tolerance ignored, footprint without the batter run.

**Weakest point.** B7 (the 24 h Hambach run) is not done: it needs the wiring into the cut loop, which waits for PR 2896. All checks so far are procedural.

### 8.2 Wiring into the cut loop (branch `claude/lignite-step-b-wiring`, on top of PR 2913)

`MiningOptions.PlannedBlocks` (default on, passed through by the coordinator): when a terrace becomes active, the footprint of its whole sweep (widened by the strips' overlap and minimum half arc) is checked once with `FootprintMaxZ`. A reachable terrace is cut strip by strip with the column window and the full outer radius: no pullback, no retry. An unreachable terrace is skipped whole (`AutoExcavatorUnit.UnreachableTerraces`, also counted as skipped strips). A refusal can still happen only if the check missed ground; it then counts in `RefusedCuts` as the backstop. Off: the reactive pullback of PR 2913, unchanged. `TerrainDigBenchmark record --reactive` switches it off for A/B runs.

**First real-data A/B** (master recorder `record --hours 6`, 6 km Hambach block, not the UI-matched 10 km run, one seed):

| | planned blocks | reactive (PR 2913) |
|---|---|---|
| cuts | 91 | 784 |
| refused / pulled back / pullback retries | 0 / 0 / 0 | 13 / 727 / 31 |
| terraces skipped at plan time | 294 | 0 |
| excavated | 26,921 m3 | 44,350 m3 |
| overhang columns in the world | 0 | 0 |

The planned path removes every refusal and pullback, but digs 39 % less. The cause is the weak point named in section 7: at most stands the face is taller than the reach, and the reactive path digs the toe of those faces in 727 pulled-back strips. Cutting the toe of a face taller than the bench design is what a block plan exists to prevent, so the difference is not a defect of the check; it means the plan needs stands on higher benches (or a pit design whose benches are at most the reach) before planned blocks can carry the output. Against the kill rule of section 6 (at least 80 % of the baseline volume, and no higher-bench stand helps) this is **not yet a kill**: 61 % fails the first half, and the higher-bench stand has not been tried.

**Tests changed.** Four existing tests (`AutoExcavator_NeverDiggsFasterThanCapacity`, `Evaluate_WithAHalfRateTimeModel_...`, `Coordinator_GivesEveryExcavatorItsOwnTimeline_...`, `Excavators_StopWhenTheSpreadersCannotTakeMaterial_...`) dug the toe of a 120 m pit wall with a 24 m reach; their scenes now have a 20 m face, which keeps what they test (capacity, time model, interlock). The two pullback tests of PR 2913 set `PlannedBlocks = false`. New: `B7a` (reachable bench cut whole with 0 refusals and 0 pullbacks; cliff above the reach skipped and untouched; cliff only at the sweep's edge skipped; bench 0.2 m above the reach cut) and the coordinator pass-through test. 284 lignite tests pass.

**Wiring mutants:** old window in the planned path, reach check ignored, no re-check after stepping down a terrace, footprint narrowed to a fifth of the sweep, coordinator dropping the switch: all killed. Survivor: the footprint without the strips' overlap and minimum half arc (0.009 rad, about 1 m at 116 m). It is below the 1 m grid: ground above the reach within that band also raises the interpolated surface inside the narrower footprint, so the procedural cases cannot separate it; the backstop refusal stays armed for it.

### 8.3 Stands on a higher bench, H1 (pre-registered 2026-12-16 06:40 Berlin, before code)

Decision: faces taller than the reach are worked from a higher bench (coordinator decision on the owner's card, recommended option; the owner can overrule). Cause seen in the code: `BuildAndStart` seeds each bench line on the steepest point of a slope and traces the contour through it, so the machine stands in the middle of a face whose top is far above its reach.

**H1 (initial selection).** After the seed is chosen, it moves uphill along the terrain gradient in 10 m steps (at most 400 m) until the face it would cut fits the reach: the column-cutter footprint of a sweep of `SweepTotalDeg` facing uphill from the seed, with floor at the seed's ground and reach top at ground + `HighWindow`, holds no ground above reach top + δ (`CutBlockPlan.FootprintMaxZ`). The contour is traced through that point. If no step passes, the original seed is kept (and the plan-time check skips its terraces, as now). Re-planning during the run (H2: an excavator whose whole bench is unreachable moves to a higher bench by crawler travel on a ramp) is not part of H1.

**Hypothesis.** Most of the 39 % shortfall comes from the initial bench lines: with H1, the planned path digs at least 80 % of the reactive path's volume in 6 h on the same block, with 0 refusals and 0 pullbacks.

**Checks, fixed now.** (1) 6 h master recorder on the 6 km Hambach block, planned with H1 against the reactive run of section 8.2 (44,350 m3); the canary of the recorder must pass and the commit is logged. Pass: planned volume >= 80 % of 44,350 m3, refusals 0, overhang columns 0. (2) The same at 24 h (planned with H1 against reactive at 24 h, both run now). (3) Procedural test: a two-level scene (a 60 m face in front of a 20 m bench, reach 24 m) where the seed on the face moves up to the bench whose face fits; mutants: no move, move downhill, check without the tolerance.

**Kill rule.** If (1) fails with the cause understood (for example: the raised lines stand on plateaus with little to dig, or they collide), H1 is stopped and the shortfall stays until H2; "cause not understood" means re-check first. A pass of (1) is not a validation of the design: it is one seed, one block and the non-UI recorder.

**Results (2026-12-16, master recorder, 6 km Hambach block, canary OK, recorder logs commit f4a0683 plus the uncommitted fix below).**

| run | cuts | refused | pulled back | terraces skipped | volume m3 |
|---|---:|---:|---:|---:|---:|
| (1) 6 h, H1 | 64 | 0 | 0 | 289 | 46,149 (104 % of 44,350) |
| (2) 24 h, H1, before the fix | 315 | 8 | 0 | 675 | 202,450 |
| (2) 24 h, reactive, before the fix | 2906 | 186 | 2532 | 0 | 211,759 |
| (2) 24 h, H1, with the fix | 308 | 0 | 0 | 675 | 202,514 (95.6 %) |
| (2) 24 h, reactive, with the fix | 2796 | 6 | 2602 | 0 | 211,803 |

Bench raise steps on the three seeds: 2, 0, 1. Overhang columns in the world: 0 in every run.

- (1) passes. (2) as measured first FAILED on the refusal count (8 against 0), with the volume share passing. Cause understood: the backstop in `ExactDigWorld.TryCut` judged the downward area of the whole result chunk, so sub-millimetre folds that earlier rounding repairs had committed (logged as `RepairFoldAreaM2`, not refused) refused every later cut through that chunk. A diagnostic run showed, for each refused cut, no ground above the cut top (footprint maximum about 4 m below the reach top) and a refused area equal to the downward area the chunks held before the cut.
- Fix: `ExactDigWorld.NewOverhangArea` counts only result triangles that are not in the input chunk (same three vertex positions, same orientation; untouched triangles keep their vertices bit for bit because the result is the nearest double of each exact point). Test `OverhangRefusal_CountsOnlyTheRoofTheCutAdds_NotDownwardFacesAlreadyInTheChunk` (a 1e-2 m2 cave in the chunk stands in for a fold); mutants killed: old whole-chunk measure, no rotation to a canonical start vertex, every downward triangle counted. The roof tests (`ReachBelowTerrain_IsRefused...`, `CutUnderAHillside_IsRefused...`) still pass. The same fix cuts the reactive refusals from 186 to 6, and the 6 h recorded replay (`cuts-hambach-6h.csv`) from 31 to 18 refusals (0 fall-backs, 0 overhang columns).
- (3) passes: `H1_SeedOnATallFace_MovesUpToTheBenchWhoseFaceFits` (seed on a 60 m face, one 10 m step onto the 100 m bench, footprint 8.7 m below the reach top; a bump 0.3 m above the reach top keeps the seed). Mutants killed: no move, move downhill, check without the tolerance.
- Weak points: one seed and one block, non-UI recorder (the `--ui` recorder is on the 2883 test branch only); the planned path skips 675 terraces in 24 h and still digs 4.4 % less (faces that need H2); a pre-existing fold that the cutter splits counts as new roof area (not seen on Hambach); the folds themselves stay in the world (sub-millimetre, below the overhang-column check).

**Correction (2026-12-16, integration PR 2926): H1 judged the wrong stand.** The check above put the stand on the seed, but `MiningPlan.Build` puts every pivot `StandOff` (about 90 m for the Bagger 288) downhill of the line traced through the seed. On the terraced test pit of PR 2796 the line moved up 90 to 130 m, so the stands landed on a berm whose footprint held the next bench: every terrace was skipped at plan time and no excavator dug. `RaiseToReachableBench` now takes `standOffM` and judges the stand in front of the line (test `H1_JudgesTheStandInFrontOfTheLine_NotTheLinePoint`).

UI-matched 6 h run on the integration (10 km, `record --ui --hourly --machines`): with the fix 1862 cuts, 74,317 m3, 0 terraces skipped, 0 pulled back, 2 refused, 0 overhang columns, raise steps 9, 5, 4. Before: 40 cuts, 22,423 m3, 370 terraces skipped (raise steps 2, 0, 0). Reactive on the same build: 1274 cuts, 75,592 m3.

**Keeping the narrowed check honest.** The backstop now leaves out downward faces the chunk already held, so those folds are logged instead: `DigCutRecord.OldFoldAreaM2` per cut (the area left out) and `ExactDigWorld.WorldFolds()` per run (triangles, chunks, plan area, largest triangle; printed by the recorder). The world state check I3 (`WorldOverhangColumns`, PR 2796) counts columns that cross the solid twice and does not use the cut-time measure, so it is unchanged by this fix; it does not see sub-millimetre folds either (they cross no cell's sample line).

**UI-matched runs (24 h, recorder `--ui`: 10 km region, frame step 1/60 s x 40, exact dig, High cut, terraces bottom-to-top; flags ported from PR 2901).**

| run | cuts | refused | pulled back | terraces skipped | volume m3 | folds in the world |
|---|---:|---:|---:|---:|---:|---|
| planned + H1 | 293 | 0 | 0 | 1185 | 102,091 (96.1 %) | 4247 triangles, 8.9e-10 m2 |
| reactive | 2670 | 0 | 2514 | 0 | 106,286 | 15,701 triangles, 1.1e-3 m2 (largest 2.7e-4 m2) |

Both runs stop digging after 17 h with the same pattern. This base has no dump-room fix (PR 2890 open), so this is most likely the known belt-full stall (spreaders full, interlock); not checked with machine states here. The reactive path's pullback strips leave about a million times more fold area than the planned column cuts.

### 8.4 Re-planning to a higher bench, H2 (pre-registered 2026-12-16 07:30 Berlin, before code)

Owner decision 2026-12-16 07:20 Berlin (card): faces taller than the reach are worked from a higher bench. H1 handles the start. H2 handles a bench that becomes unreachable during the run: in the 6 km 24 h run the planned path skips 675 terraces, and in the UI-matched run 1185.

**H2.** An excavator re-plans when it finishes one whole pass along its bench (all stations, both directions) without cutting, and at least one terrace of that pass was skipped as unreachable. The new stand comes from `RaiseToReachableBench`, seeded at the current stand. The move to it is a crawler trip that must keep the travel contract of PR 2796 (invariant I1: crawler grade and cross slope within the limits, path on the ground). If no such path exists (the higher bench has no ramp), the excavator stays and the case is counted (`UnreachableBenchStops`). It never teleports.

**Dependencies.** H2 changes `AutoMineCoordinator`, which PR 2913 (pullback) and PR 2796 (terrain-true travel, I1) both rewrite. H2 is built only on a base with both merged. Ramps belong to pit design. Without a ramp, H2 can only reach benches whose slope is within the crawler limit.

**Hypothesis.** H2 brings the planned path to at least 100 % of the reactive path's volume over 24 h on the 6 km block, with 0 refusals, 0 I1 violations and 0 overhang columns.

**Checks, fixed now.** (1) 24 h master recorder, 6 km, planned + H1 + H2 against reactive. (2) The same with `--ui` once the belt-full stall fix (PR 2890) is on the base; until then, UI runs stop at 17 h for both paths (section 8.3) and cannot judge H2. (3) A procedural test with a bench that runs out of reach after one pass and a higher bench linked by a slope within the crawler limit: the machine drives there and cuts. A second scene with a cliff and no ramp: the machine stays and the stop is counted. Mutants: no trigger, a trigger after any skipped terrace (re-planning thrash), a move without the I1 check.

**Kill rule.** If (1) stays below 95 % because the needed benches have no ramp (`UnreachableBenchStops` > 0 on most machines), H2 stops and ramps go to the pit design step. "Cause not understood" means re-check first.

## 9. Dump plan (second step of option C; pre-registered 2026-12-16 08:10 Berlin, before code)

Started on its own branch after the owner's lane moved off the spreader PR (coordinator, 2026-12-16 07:24 Berlin). The base is PR 2890 (dump room, belt-full stall fix), which is not merged yet.

### 9.1 Step 0: why the spreaders do not travel (confirmed)

Reproduced on the UI-matched 24 h run (PR 2890 merged locally, planned blocks): Absetzer_2 stays between 36 and 54 m of its 420 m bench for 24 h; Absetzer_1 between 262 and 265 m of 285 m. A probe that counts why a travel step reverses (not committed) gives:

| spreader | advances | reversed: own crawler path too steep | reversed: belt line too steep or off planum | reversed: bench end |
|---|---:|---:|---:|---:|
| Absetzer_1 | 902 | 413 | 0 | 414 |
| Absetzer_2 | 713 | 223 | 0 | 0 |

**Correction (2026-12-16 08:50 Berlin): the cause stated in the next paragraph is wrong for the start of the run.** A height profile along the belts and the crawler lines at t = 0 (before any dump) shows the crawler lines already off the planum. Absetzer_2: a +5.9 m bump at 75 m and a -12 m drop at 0-15 m, so its first 8 m look-ahead is over 11.5 deg either way. Absetzer_1 (deep dump): its whole crawler line lies 8 to 27 m below the planum, on the pit slope. A keep-clear band that keeps spoil off the track (built on the dump-plan branch) did not change the travel: Absetzer_2 stayed at 35-54 m of 420 m. The real cause is the dump bench layout: the belt line is chosen level, but the 45 m bridge puts the crawler line on unlevelled ground. Own spoil may add to this later in a run; that part is not measured. The superseded text follows.

Superseded: the check on the spreader's own crawler path (`IsBeltPointTraversable`, the stand line `BridgeLengthM` beside the belt, 11.5 deg over at least 8 m) fails on spoil the spreader has just dumped, because the discharge point and the crawler line overlap on the dump side. The spreader reverses at its own mound, dumps again near the same place and builds the mound higher: a closed loop. Absetzer_1 also sits at the bench end, so it ping-pongs between the end and its mound.

### 9.2 Design

- **Dump blocks.** Each spreader's dump bench is split into blocks of 20 m along the belt. A block is the reach band on the dump side (between the boom's inner and outer discharge radius) minus a **crawler keep-clear band** (the spreader's own stand line plus half its track width plus a 5 m margin). The target surface is the planum plus the lift (high dump) or minus the depth (deep dump), limited by the repose angle from the band edge. The room of a block is the volume between the current ground and the target surface, measured on the grid like `DumpRoomM3`.
- **By construction.** Spoil is placed only inside a block, never above its target surface. The keep-clear band is never filled, so a spreader cannot block its own path (closes 9.1), and no mound can rise above the design (closes the 16.7 m mounds of section 1).
- **Fill order and travel.** The spreader fills the block in front of it until its room is below one batch, then travels to the next block with room, in its pass direction, and reverses at the bench end. Travel uses the crawler band, which stays at the planum.
- **Planned shift.** When the room left within reach from the current track, divided by the measured inflow, falls below the shift time plus a margin, a track shift (Bandruecken, one reach width) is scheduled. During the shift the Bandverteiler sends the flow to the other spreader. If the dump design has no further track, the state "dump design full" is reported with its cause, instead of a frozen machine.
- Admission of excavator blocks against reserved room is left to the rate-network step.

**Amendment (2026-12-16 08:50 Berlin, after the correction in 9.1 and before any further code).** The design adds a layout rule: the dump bench is placed only where the whole band from the belt to the crawler line plus `TrackHalfWidthM` is within the crawler grade, and within 0.35 m of the planum after road fill (a spreader can fill up to the planum but cannot cut). Where no such line exists in the search area, "no dump bench site" is reported with its cause. The layout code is in `AutoMineCoordinator` (`RelocateSpreader`, `BuildLevelDumpBenchLine`), so this part waits for #2913 and #2796 like H2. The keep-clear band stays as the guard against own spoil. The checks below are unchanged.

### 9.3 Checks, fixed now

1. **UI-matched 24 h and 240 h** (`record --ui`, PR 2890 base, planned blocks). Pass if all of these hold:
   - each spreader's travel covers at least 80 % of its bench length in every full pass;
   - max over dump areas of (ground minus target) is at most 0.35 m (the existing room tolerance);
   - the crawler keep-clear band stays within 0.35 m of the planum;
   - stalled spreader time is at most 1 % of the run, unless "dump design full" is reported with its cause;
   - excavated volume is at least the 2890 baseline (224,137 m3 at 24 h, section 8.3);
   - mass balance closes.
2. **Procedural test.** On a straight 400 m dump bench, 60,000 m3 bank is fed at nameplate rate. The spreader must pass the whole bench, no cell may rise above its target, and the crawler band must stay at the planum. A second scene with a short bench must schedule a shift before the room runs out, and route the flow to the other spreader during it.
3. **Mutants:**
   - keep-clear band width 0 (the loop of 9.1 must come back);
   - target surface ignored;
   - shift never scheduled;
   - block room not updated after a dump.

**Kill rule.** If check 1 fails with the cause understood (for example, the dump benches the auto layout makes are too short for one pass per shift), the dump plan stops at that point and the layout goes to pit design. "Cause not understood" means re-check first. A pass of check 1 is one layout, one region, and the recorder.

### 9.4 Layout rule: first results (2026-12-16, master 8751d70)

Built: `SpreaderAgent.TraversableRange` walks a straight dump line with the spreader's own step test (now shared as `StepTraversable`, so the layout and the moving machine judge a step the same way). `AutoMineCoordinator.TrimDumpLineToTrack` lays each dump bench over the longest stretch a spreader can travel, trying start points every 30 m. The room is then measured over that stretch (`LevelSpreaderTrack`, on by default; recorder `--old-dump-layout` for the A/B). Test `DumpLayout_LaysTheBenchOnlyWhereTheSpreaderCanTravel`; mutants killed: no crawler-grade test, a single start point, switch off by default.

UI-matched 24 h (`record --ui`, exact dig, planned blocks):

| | master (old layout) | layout rule |
|---|---|---|
| excavated m3 | 282,087 | 280,213 (-0.7 %) |
| Absetzer_1 (deep dump) travel along its bench | 40-40 m of 285 m (never moves) | 55-242 m of 263 m |
| Absetzer_2 (high dump) travel | 25-394 m of 420 m | 28-347 m of 367 m |
| dump room at start (loose m3) | 1.64 M, 0.90 M | 1.46 M, 0.69 M |
| spreader stalled s (A1, A2) | 6,953, 9,414 | 13,919, 9,513 |
| refused cuts | 77 | 76 |

The layout rule does what it claims: the deep-dump spreader now travels along its bench. It does not pass check 1 of 9.3: Absetzer_1 is stalled for 16 % of the run, twice as long as before, on a bench with less room. Cause not yet measured. Candidates: the shorter bench fills sooner, and there is still no planned shift. Next comes the rest of 9.2: blocks with target surfaces and a planned shift. The refusals are a separate finding (the reach check judged a steeper face than the cut gets; separate PR).

A 3 h `record --ui --trace` run reports the same critical outside-basin anomaly with and without the rule. Absetzer_2, the recultivation high dump, stands on the unmined plateau from t = 0. That comes from where its dump bench is chosen, not from the crawler track: a separate defect.

### 9.5 Recultivation spreader start stand (2026-12-16)

Cause of the outside-basin anomaly: the recultivation candidates had to lie at z >= ZRef - 140 m, and every dump candidate below ZRef - 30 m. ZRef is the
90th height percentile. On the 10 km Hambach block it is 211 m, on the outer dump's crown, while the plateau is ~80-115 m (it falls ~40 m across
the block). So the whole plateau counted as "in the pit", and the flat-ground score put Absetzer_2 on unmined plateau (z 81 m, nothing higher within 400 m).

Rule: a recultivation stand lies 25-150 m below the local plateau (`AutoMineCoordinator.PlateauZ`, the most common height in a +-3 km window, 2 m bins).
A local level was chosen because a single height fails on the tilted plateau (block mode 103 m vs 80 m at the old stand). The highest ground nearby (the
trace detector's measure) was not used, because next to an outer dump it makes plateau look like pit. The rule applies in `BuildAndStart` and `StartOptimized`.

Results: the Hambach UI 3 h trace has 0 anomalies, and Absetzer_2 starts at z -62 m, 33 m below the 400 m ring. Test
`DumpLayout_PutsTheRecultivationSpreaderInsideThePit_NotOnThePlateau` (plateau + outer dump crown that lifts ZRef + inner dump terrace) fails on the
old rule. Mutants killed: old filter restored, minimum depth 0.

Weak point: if no candidate qualifies, the seed fall-back is unchecked and may still be plateau. The window mode assumes plateau is the most common level
within 3 km, which can fail deep inside a pit larger than the window.

### 9.6 Belt-full stall census (2026-12-16, UI 24 h exact dig, `record --ui --trace`)

The recorder now logs every stall (`trace-stalls.csv`, `StallLog.cs`). For each frame it records the immediate reason, read off the belt chain from
the excavator's face belt to the spreader. It also writes a spreader time series and the travel of each machine. The selftest has a canary for the
reason classifier. Runs: master 8751d70 (recorder files only) and PR 2940 head 5809c5b. Excavator hours are summed over the three excavators.

| | master | PR 2940 |
|---|---:|---:|
| excavated (m3) | 282,234 | 217,728 |
| excavator blocked by the belt (h) | 7.90 | 17.59 |
| - spreader down (its own or behind a head-of-line packet) | 5.11 | 3.74 |
| - link belt at capacity (`belt-admission-downstream`) | 2.62 | 12.35 |
| - no fill room at the spreader | 0.01 | 1.47 |
| spreader buffer full (h) | 4.77 | 20.89 |
| - down | 4.31 | 4.38 |
| - waiting for the dozers after a track shift | 0 | 13.17 |
| - no room at the tip | 0.02 | 1.76 |
| travel Absetzer_1 / Absetzer_2 (m) | 0 / 4,584 | 5,062 / 1,804 |

**Mechanisms.** In both runs, missing dump room explains under 10 % of the stall time.
1. **Spreader breakdowns pass straight to the excavators (master: 65 %).** No one takes over the flow, and one packet waiting for the broken
   spreader holds the Bandverteiler's belt. That is the head-of-line case: it also stops excavators whose own spreader has room (2.4 h on master).
2. **Link belts at capacity (master: 33 %).** Two excavators feed one spreader link that is sized for one excavator. The interlock stops and starts
   each excavator at the 250 m3 buffer instead of throttling its output.
3. **Unbounded shift earthwork (PR 2940 only).** After its first retreat shift at 10.8 h, Absetzer_2 waits 13.2 h for dozers (129,000 m3 of track
   earthwork at 8,000 m3/h), and all sand and gravel goes to Absetzer_1. The new start stand in the pit (9.5) triggered it; the defect is that a shift
   is accepted whatever its earthwork costs. **PR 2940 is not mergeable as it stands** (-23 % volume).

Weak points: one run each, one seed. The spreader travel hours also count waiting for dozers, because the state stays Advancing; the metres are right.

### 9.7 Real-world practices against the model

Public sources: ABB spreader page (automatic slewing between two reversal points; the crawler moves to a new dump site only when the target height
is reached), the SICK volume-flow note (excavator slew speed set from the measured belt load), and Wikipedia (spreaders up to 20,000 m3/h with booms
up to 195 m; excavator 240,000 m3/day; liftable and slewable booms; feed regulated to the belt load).

| practice | model | how |
|---|---|---|
| excavator output throttled to what downstream accepts | missing | hard interlock stop at the belt buffer; only the nameplate caps the rate |
| high plus deep dumping from one stand | missing | one fixed mode per spreader (Hochschuettung or Tiefschuettung) |
| slew through a block, creep only when the reachable volume is exhausted | partly | slews +-50 deg, but steps 7.5 m after every half slew, whatever the room (Absetzer_2: 4.6 km in 24 h on master) |
| scheduled belt shifts, flow taken over meanwhile | partly | planned shift at 90 % of the strip; earthwork unbounded (mechanism 3); class-locked material is not taken over |
| distribution point routes to the spreader with room | partly | least belt load within the class group; one held packet blocks the distributor (mechanism 1) |

Figures: the model's spreader takes 10,000 m3/h loose with a 100 m boom (public: up to 20,000 m3/h and 195 m), and the excavator nameplate matches
(10,000 m3/h). No public figure was found for dump block width or shift interval (the model uses a 60 m strip, 25 m height, 24 m shift).

Mechanism to practice: 1 -> routing by room without head-of-line blocking, and takeover during down time and shifts; 2 -> throttling (and links sized
for the flow they get); 3 -> scheduled shifts with an earthwork bound. Slewing blocks and high plus deep dumping cut travel (the owner's rule:
these machines are slow, so every travel move is avoided), but stalls are not where they would gain most.

### 9.8 Step R1, takeover routing: pre-registration (2026-12-16, before any measurement)

Target: mechanism 1 of 9.6. When the class's spreader belt is full, the distribution point switches the packet to the spreader with the most room
instead of holding it (`ConveyorNetwork.TakeoverWhenFull`, default on). The volume sent away from its class's spreader is booked (`TakeoverBankM3`).
Branch `claude/lignite-takeover-routing`, from master, so that the dump-layout changes of PR 2940 (and its shift defect) stay out of the measurement.

Measured with the same run as 9.6 master (UI 24 h, exact dig, `--trace`), against those numbers:
- **Pass:** excavator hours blocked by "spreader down" plus head-of-line fall by at least 70 % (from 5.11 h); total excavator blocked hours fall by
  at least 40 % (from 7.90 h); excavated volume at least 282,234 m3; mass balance closes; overhang columns 0. Takeover volume is reported, expected
  to be at most 15 % of the overburden.
- **Canary:** `--no-takeover` reproduces the 9.6 master run (same cut count 7108, same volume).
- **Kill:** if total blocked hours fall by less than 25 %, stop and re-check the cause.
- **Mutant:** takeover off (the canary run) must bring the blocked hours back.

Spreader availability: modelled at 0.88 (MTBF 60 h, MTTR 8 h, assumed; no public figure for large spreaders was found). The master run measured 0.91
(4.3 down hours in 48 spreader-hours). A lower breakdown rate would shrink mechanism 1, but the defect is the pass-through, not the rate.

### 9.9 Step R1 result (2026-12-16)

The same UI 24 h run as in 9.6, on master 4b94c6c (lignite code identical to 8751d70) plus R1. The canary `--no-takeover` reproduces the 9.6 master
run exactly: 7108 cuts, 282,234 m3.

| criterion (9.8) | master | R1 | verdict |
|---|---:|---:|---|
| blocked by spreader down plus head-of-line (h) | 5.11 | 0.96 (-81 %) | pass (>= 70 %) |
| total excavator blocked (h) | 7.90 | 6.30 (-20 %) | **miss** (>= 40 %), under the 25 % kill line |
| excavated (m3) | 282,234 | 294,009 (+4.2 %) | pass |
| takeover share of the dumped volume | - | 20.5 % (60,305 bank m3) | above the expected 15 % |
| mass balance, overhang columns | closes, 0 | closes, 0 | pass |

**Kill check: cause understood.** The blocked time moved to mechanism 2. Link belts at capacity went from 2.62 h to 5.14 h, because the flow
that used to wait behind a broken spreader now runs, and the excavators dig 4.2 % more. Mechanism 2 is a capacity limit, not a defect. The UI
default fleet is 3 excavators (3 x 6,800 bank m3/h at the 0.85 performance factor) against 2 spreaders and their links (2 x 8,000 bank m3/h).
Throttling (R2) smooths that limit but cannot lift it. Only a balanced fleet or larger spreaders and links (public: up to 20,000 m3/h) can.

R1 is kept: it removes the pass-through, with no regression. Weak point: one run. The takeover share is a geotechnical deviation (clay and topsoil
dumped by the other spreader) that a real operation would limit; it is booked, not bounded.

### 9.10 Step R2, throttle instead of stop: pre-registration (2026-12-16, before any measurement)

Real excavators set their slew speed from the measured belt load (SICK volume-flow note; Wikipedia). The demo stops an excavator dead when its face
belt buffer is full, and lets it dig at full rate again once there is room. R2 (`AutoExcavatorUnit.ThrottleToBelt`, default on) scales the
excavator's dig rate by the free part of its face-belt buffer: full rate up to half full, then linearly down to zero at full. The interlock stays
as the backstop. The time at reduced rate is booked as throttled time (equivalent full-stop hours), not as blocked time. Built on R1 (PR 2943).

Measured with the same UI 24 h `--trace` run, against R1 (9.9):
- **Pass:** excavator blocked hours fall by at least 70 % (from 6.30 h); excavated volume at least 99 % of R1 (291,069 m3); mass balance closes;
  overhang columns 0. Throttled hours are reported. They are expected to be about the blocked hours they replace, because the limit is capacity.
- **Canary:** `--no-throttle` reproduces the R1 run (7181 cuts, 294,009 m3).
- **Kill:** if blocked hours fall by less than 30 %, stop and re-check (for example, cut packets larger than the buffer would defeat any throttle).
- **Mutant:** throttle factor fixed at 1 must bring the blocked hours back.

### 9.11 Step R2 result: stopped, cause understood; R2b continuous wheel feed pre-registered (2026-12-16)

Three throttle controllers were measured with the UI 24 h `--trace` run on R1 (branch `claude/lignite-throttle`):
- v1 (7d21800, rate by own buffer fill), v3 (315312c, follows the measured take-off, zero throttle booked as blocked) and v4 (f5d6886, rated flow
  while the belt head runs free) all gave the same cut sequence: 7,724 cuts, 208,645 m3 (-29 % against R1's 294,009 m3). v3 blocked 16.5 h
  (interlock plus zero-throttle stops). Canary `--no-throttle` reproduced R1 exactly (7,181 cuts, 294,009 m3). **Fail.**
- Cause (per-step trace of Bagger_1 in a 1 h UI run): one strip removes 745-968 bank m3 and goes onto the face belt as one packet, three to
  four times the 250 m3 buffer (queue 908 m3 right after a cut). The kill clause of 9.10 named exactly this. Any throttle is zero while the
  queue is over the buffer, and the dig budget, already about -970 m3 after the strip, then stops refilling, so each cycle waits the drain
  time and then the full budget repayment (about 830 s instead of 510 s). With the interlock alone the budget refills during the drain.
- The queue over the buffer is itself a physically impossible state (a hopper holding four times its volume; standing rule): a wheel
  delivers its strip over the time it takes to dig it, not at once.

R2b, continuous wheel feed (pre-registration, before any measurement). A cut's material goes to a per-excavator wheel store in the network
(counted as enqueued and on the belts, so the books still close) and reaches the face belt at the excavator's dig rate times the throttle.
Release stops while the face buffer is full (booked as blocked). The next strip starts, and the sweep ends, only when the wheel store is empty.
Throttle v4 stays.
- **Pass:** excavator blocked hours (interlock plus zero-throttle stops) fall by at least 70 % against R1 (6.30 h); excavated volume at least
  99 % of R1 (291,069 m3); peak face queue at most buffer plus one step of dig rate (no hopper over its volume); mass balance closes;
  overhang columns 0.
- **Canary:** `--no-throttle --no-wheel-feed` reproduces R1 exactly.
- **Kill / re-check:** blocked hours fall by less than 30 %: read the census before anything else.
- **Weak point named now:** the strip geometry stays as it is (cut first, deliver over time), so the terrain shows a strip removed before its
  material has left the wheel; with 745-968 m3 strips that is up to about 8 minutes of dig ahead of the material.

### 9.11a Step R2b result (2026-12-16, UI 24 h `--trace`, code 481eadc)

| run | cuts | volume m3 | excavator blocked h | peak face queue m3 (buffer 250) |
|---|---:|---:|---:|---|
| R1 (`--no-throttle --no-wheel-feed`, canary) | 7,181 | 294,009 | 6.02 | 1,014 / 340 / 1,664 |
| R2b (throttle v4 + wheel feed) | 6,997 | 293,358 (+1,153 still on the wheels) | 2.78 | 1 / 146 / 177 |

- Canary: exact (R1's cuts and volume).
- Blocked hours -54 % (census: 6.30 h to 2.78 h, -56 %): the pre-registered pass (-70 %) is **missed**; the kill line (-30 %) is not hit.
- Volume 99.8 % of R1: pass. The hopper never holds more than its volume any more (was up to 6.7x): pass. Overhang columns 0.
- The remaining 2.78 h is one event: Bagger_3 held from 2.87 h to 5.65 h while Absetzer_2 was down (2.75-5.32 h). Its distributor outlet and
  the connecting belt to Absetzer_1 were at capacity: two excavators' material (plus takeover) on one 8,000 m3/h link while a spreader is
  down. That is the link-capacity mechanism of 9.6 (33 % of master's blocking), which fleet B+C (9.12) addresses; throttling cannot add capacity.
- Throttled time: Bagger_2 1.45 h, Bagger_3 1.81 h (equivalent full-stop hours).
- Hand mutants (tests in `ConveyorSpreaderTests`): metering off, no strip gate, no buffer clip, wheel feed not in transit, rebuild discards
  the wheel, held delivery not booked, release ignores the throttle: killed. Survivor: the sweep-end gate (the strip gate already stops new
  strips; without the sweep-end gate the last strip's material is delivered after the terrace step instead of before, no mass is lost).
- Weak points: one run, one seed; the strip is removed from the terrain up to about 8 minutes before its material has left the wheel.

### 9.12 Fleet B+C: pre-registration (2026-12-16, before any measurement)

Owner choice (2026-12-16 ~17:20 Berlin): B + C. B = the default fleet becomes 3 excavators and 3 spreaders (today 3 and 2). C = spreader and
link capacities come from cited public figures for the modelled machine class, not tuned. Throttling and wheel feed (R2b) and takeover routing (R1) stay on.

Cited figures (theoretical ratings; the demo keeps its performance and availability factors on top):
- Excavator class: 240,000 m3/day = 10,000 loose m3/h (Bagger 288, Wikipedia), unchanged.
- Spreader class: Bandabsetzer 1102 A2RsB 15400, theoretical 15,400 loose m3/h, boom 120 m (KuLaDig, LVR, dl-by-de/2.0). The demo's
  spreader today takes 10,000 loose m3/h; it becomes 15,400 loose (12,320 bank) m3/h.
- Belts: B 2800 steel-cord belts, 2,800 mm wide, 7.5 m/s (KuLaDig BKM 20103032/20103035, dl-by-de/2.0). No public volume rating; the
  theoretical flow from the DIN 22101 cross-section (3-roll trough 35 deg, dynamic surcharge 15 deg, usable width 0.9 B - 0.05 m, middle roll
  1.05 m) is A = 0.88 m2, Q = A v = 23,900 loose m3/h. The belts that feed one spreader (connecting belt from the distributor, tripper-car
  bridge) are rated min(belt, spreader) = 15,400 loose m3/h. Face and collecting belts carry one excavator each in this topology and keep the
  excavator's 10,000 (a larger rating would only empty the hopper faster).

Room check before any run: with 3 spreaders the dump layout must place 3 dump benches with track (TraversableRange) and room
(DumpRoomM3) for at least 24 h of their share at the cited rate; the setup log lists each bench length and room. If the block has no room for a
third bench, the run stops there and that is the result (no forced placement).

Measured with the UI 24 h `--trace` run, against R2b (9.11a), and repeated with a second seed:
- **Pass:** excavator blocked hours (interlock plus zero-throttle stops) at most 1 % of excavator hours (0.72 h for 3 excavators);
  spreader travel per placed m3 not higher than R2b; excavated volume not lower than R2b (293,358 m3); mass balance closes; overhang columns 0; no new
  anomaly class in `--trace`.
- **Canary:** `--excavators 3 --spreaders 2 --legacy-capacity` reproduces the R2b run exactly (6,997 cuts, 293,358 m3).
- **Kill / re-check:** blocked hours fall by less than 30 % against R2b (2.78 h): stop and read the stall census before changing anything else
  (capacity was then not the limit).
- **Weak points named now:** the DIN cross-section is a design formula, not a measured rating; theoretical ratings overstate continuous
  flow, which the performance factor is meant to cover; a third spreader changes the class routing (topsoil to the last spreader).

### 9.12a Fleet B+C result (2026-12-16, UI 24 h `--trace`, code 059f1ac)

| run | cuts | volume m3 | excavator blocked h | spreader travel m per 1,000 loose m3 placed |
|---|---:|---:|---:|---:|
| seed 1, old fleet (2 spreaders, legacy ratings; canary = R2b exactly) | 6,997 | 293,358 | 2.78 | 12.4 |
| seed 1, B+C | 8,139 | 326,664 | 0.00 | 4.2 |
| seed 2, old fleet | 8,393 | 254,774 | 0.00 | 15.1 |
| seed 2, B+C | 8,473 | 262,094 | 0.00 | 15.9 |

- Blocked hours at most 1 % (0.72 h): **pass** on both seeds. Volume not lower: **pass** (+11.4 % / +2.9 %). Overhang columns 0; no new
  anomaly class (same classes as the canary). Canary exact.
- Spreader travel per placed m3: **pass** on seed 1 (-66 %), **miss** on seed 2 (+5 %): the third spreader (recultivation high dump) does most
  of the travelling (5,072 m) while placing almost nothing (315 m3 loose).
- Seed 2 is limited by excavator breakdowns (Bagger_1 64.5k m3 against 136.8k on seed 1), not by belts: blocked hours were already 0 with the old
  fleet there, so the gain is small.
- Weak points: the recultivation spreader is underused (seed 1: 41k m3 placed, buffer full 5.3 h while down; seed 2: 315 m3), so class
  routing to the last spreader needs a look; two seeds only; the 23,900 m3/h belt figure is derived (DIN cross-section), but it is not binding.

### 9.13 Step R4, slewing blocks: pre-registration (2026-12-16, before any measurement)

Cause found in 9.12a: a spreader advances 7.5 m along its bench after every half slew, whether or not it placed anything there; a lightly fed
spreader (the recultivation spreader gets only topsoil) therefore travels on time, not on volume (5,072 m for 315 m3 on seed 2). Real spreaders
fill a block by slewing from one stand and move on only when the block is full (9.7, owner 2026-12-16: every travel move is avoided).
R4 (`SpreaderAgent.AdvanceOnlyWhenArcFull`, default on): at a slew reversal the spreader advances only if the half arc just swept had no room at
any point (the discharge tip never found ground below its target level). Recorder `--old-advance` restores the old rule.
Measured with the UI 24 h `--trace` run on fleet B+C (9.12a), seeds 1 and 2:
- **Pass:** spreader travel per 1,000 loose m3 placed falls by at least 50 % on both seeds (from 4.2 and 15.9 m); excavated volume not lower
  than 9.12a (326,664 / 262,094 m3) minus 1 %; excavator blocked hours stay at most 0.72 h; overhang columns 0; no new anomaly class.
- **Canary:** `--old-advance` reproduces 9.12a seed 1 exactly (8,139 cuts, 326,664 m3).
- **Kill / re-check:** travel falls by less than 20 % on either seed.
- **Weak point named now:** a spreader that never advances on a partly full arc builds its dump to target level inside one arc, so the
  dump surface may show block steps; the dump-mound anomaly counts are reported.

### 9.13a Step R4 result (2026-12-16, UI 24 h `--trace`, code 0d1fa45, fleet B+C)

| run | cuts | volume m3 | blocked h | spreader travel m | stands kept (A1/A2/A3) |
|---|---:|---:|---:|---:|---|
| seed 1, `--old-advance` (canary = 9.12a seed 1 exactly) | 8,139 | 326,664 | 0.00 | 1,690 | 0 |
| seed 1, R4 | 8,139 | 326,664 | 0.00 | 0 | 1,291 / 1,261 / 987 |
| seed 2, R4 (9.12a: 5,080 m) | 8,473 | 262,094 | 0.00 | 0 | 1,407 / 1,415 / 1,334 |

- Spreader travel -100 % on both seeds: **pass**. Volume unchanged (the same cuts): **pass**. Blocked 0 h: **pass**. Placed volumes within
  0.1 % of 9.12a. Overhang columns 0. Canary exact.
- Anomalies: the same classes; dump-mound 2 to 0 on seed 1; no-shift-progress 4 to 5 (Absetzer_3 no longer makes its one track shift). That
  detector flags 12 h without a shift while placing, which slewing blocks make normal; it is a time rule, not a defect signal, and needs a
  volume-based threshold (open).
- Reading: the room around one stand (tens of thousands of m3 within the 100 m boom) holds a whole day at these rates, so every 7.5 m advance
  was travel without need. Weak points: 24 h is too short to see the move-on behaviour in the full run (covered only by the unit tests); the
  recultivation spreader still places little (topsoil only; seed 1 it stands 5.3 h with a full buffer while down).

### 9.13b Step R4 over 72 h (2026-12-17, UI `--trace`, code 0d1fa45, fleet B+C)

Closes the 9.13a weak point "24 h is too short to see the move-on behaviour".

| run | cuts | volume m3 | blocked h | spreader travel m | spreader shifts | stall hours (all "down") |
|---|---:|---:|---:|---:|---:|---:|
| seed 1 | 28,056 | 692,906 | 0.00 | 0 | 0 | 10.7 |
| seed 2 | 29,416 | 696,163 | 0.00 | 8 | 0 | 0 |

- The spreader side holds over 72 h: no excavator was blocked by the belt, and no spreader travelled or shifted, because the room around the
  start stands (1.64 / 1.40 / 0.90 million loose m3) is not used up in 72 h. The move-on step therefore still is not seen in a full run; it is
  covered by the unit tests only. Overhang columns 0, fall-backs 0.
- New finding, excavator side: the mining rate falls to 24-29 % of its peak after about 48 h (detector volume-collapse). Machine phase hours
  over 72 h (trace-machines):

| machine | seed | cutting | belt shift / dozer wait | travel | maintenance |
|---|---:|---:|---:|---:|---:|
| Bagger_1 | 1 | 29.8 | 27.5 | 0.5 | 14.3 |
| Bagger_1 | 2 | 30.0 | 26.7 | 0.3 | 15.2 |
| Bagger_2 | 1 | 16.0 | 18.0 | 24.8 | 12.8 |
| Bagger_2 | 2 | 18.5 | 20.2 | 25.2 | 7.7 |
| Bagger_3 | 1 | 57.2 | 4.0 | 1.0 | 10.0 |

- Bagger_1 stops at exactly 184,097 bank m3 at station 7 on both seeds and stands about 20 h in phase Bandruecken (the phase also carries
  the dozer wait for a road or ramp, `TerrainPlanner.EarthworkRateM3PerHour` = 2,000 m3/h). Deterministic, not a breakdown. Cause being
  confirmed with a per-move earthwork log (`EarthworkWaitLog`).
- Bagger_2 works a shallow face: one pass over its 23 stations yields about 4,500 m3, so a third of its time is travel and a quarter belt
  shifts (one every two passes, `slicesPerShift` from the 6 m cut depth). This breaks the volume-per-stand rule (9.7) on the excavator side.
- R3 (bounded shift earthwork): the PR 2940 layout rule merged into this stack (48de7a9) gives 326,559 m3 in 24 h and no spreader shift in
  57 h (the 72 h run ended at a machine restart), so there is no dozer hold to bound. R3 is parked until a run shows spreader moves.
- The 72 h logs use the old time-based no-shift-progress rule (built before 8c6f49e); the reruns with the earthwork log use the new rule.

### 9.13c Station moves at a face toe: cause and pre-registration (2026-12-17, before the fix is measured)

Per-move earthwork log (`AutoExcavatorUnit.EarthworkWaitLog`, recorder prints each wait) on the 72 h runs of 9.13b, code 8c6f49e:

| seed | machine | at h | to station | distance m | road m3 (cut + fill) | wait h |
|---|---|---:|---:|---:|---:|---:|
| 1 | Bagger_1 | 34.0 | 7 | 22 | 41,220 | 20.6 |
| 1 | Bagger_1 | 65.1 | 8 | 25 | 45,418 | 22.7 |
| 1 | Bagger_3 | 68.0 | 16 | 41 | 74,260 | 37.1 |
| 2 | Bagger_1 | 42.7 | 7 | 22 | 41,220 | 20.6 |
| 2 | Bagger_1 | 66.2 | 8 | 25 | 45,418 | 22.7 |

Cause (logged on the first move): the direct route was refused with "no path within the grade limit" although the straight 22 m line is
level (ground 195.9 m along its whole length, steepest 2 m step 0.0 deg). `TerrainPlanner.Plan` only searches a grid of 8 m nodes and drops a
node whose 16 m cell gradient exceeds 1.5 times the limit; at a face toe every node near the crawler sees the face, so the search finds
nothing and the move falls through to `DesignAccessRoad`. A real excavator walks along its own level working bench.

Fix: `Plan` first tries the straight line and returns it when it keeps the route contract (`MaxGradeDeg` within the limit plus tolerance);
the cross-slope check in `PlanAdvance` still applies. `TerrainPlanner.StraightLineFirst` (default on), recorder `--old-route-search`.
Unit test `TerrainPlanner_Plan_DrivesALevelStepAlongAFaceToe` (level floor, 30 m face 3 m beside the line) fails without the fix (null route).

Measured with the UI 72 h `--trace` run, seeds 1 and 2:
- **Pass:** no dozer wait above 1 h for a station move of at most 50 m; excavated volume at least 5 % above 9.13b (692,906 / 696,163 m3);
  crawler grade contract holds (max crawler grade within the limit plus tolerance); overhang columns 0; no new anomaly class.
- **Canary:** `--old-route-search` reproduces the 9.13b seed 1 run exactly (28,056 cuts, 692,906 m3).
- **Kill / re-check:** a station move of at most 50 m still waits for a road on either seed.
- **Weak point named now:** the straight line is checked for grade only along its centre; a 46 m wide crawler beside a face could clip the
  face edge. `PlanAdvance` checks the cross slope over the undercarriage width, which covers that, but not ground clearance.

### 9.13d Station-move fix result (2026-12-17, UI 72 h `--trace`, code ff9ea56)

| run | cuts | volume m3 | dozer waits before station moves | strips skipped (ground above reach) | overhang columns |
|---|---:|---:|---|---:|---:|
| seed 1, `--old-route-search` (canary = 9.13b seed 1 exactly) | 28,056 | 692,906 | Bagger_1 43.3 h (2 moves), Bagger_3 37.1 h (1) | 0 | 0 |
| seed 1, fix | 29,925 | 838,748 (+21.0 %) | Bagger_3 37.1 h (1) | 112 | 0 |
| seed 2, fix (9.13b: 696,163) | 30,583 | 833,890 (+19.8 %) | none | 112 | 0 |

- Canary exact. Volume +21.0 / +19.8 %: **pass** (needed +5 %). Bagger_1 walks to stations 7 and 8 with no wait on both seeds.
- **Kill clause hit on seed 1:** Bagger_3's 41 m move to station 16 still waits 37.1 h for a 74,260 m3 road. This is a different case: the
  line falls 2.3 m (stand 17.3 m, pivot ground 15.0 m) with an 18 deg step at the previous slice's edge, so the straight line is rightly
  refused; the average fall (3.2 deg over 41 m) is at the limit. The fallback designs a full access road for what a dozer would solve
  with a short graded ramp along the line. Next step (pre-registered in 9.13e): grade the short line itself, priced by a dry run.
- New anomaly class unreachable-strips (3): Bagger_1 now reaches stations 8 and 9, where 112 strips have ground above the reach top
  (bench raise needed, the H2 case of 9.2 now has work). The I2b invariant message (BSW to Absetzer_1, 19.1 m over 45 m) is the same in the
  canary: older, not caused by the fix.

### 9.13e Short station moves on a graded track: pre-registration (2026-12-17, before any measurement)

Hypothesis: a station move of at most `ShortMoveMaxM` (60 m, ASSUMED: about two stand spacings) whose height change keeps the grade limit
over its length needs only the line itself graded (a crawler-wide track from the stand height to the pivot ground, batters to the ground),
not a designed access road. `AutoExcavatorUnit.ShortMoveTrackGrading` (default on) tries this after the straight line and before
`DesignAccessRoad`; the earthwork is booked (tag "track") and turned into dozer time like a road. Recorder `--no-track-grading`.
Measured with the UI 72 h `--trace` run, seeds 1 and 2 (base = 9.13d):
- **Pass:** no dozer wait above 2 h for a station move of at most 60 m on either seed; volume not lower than 9.13d minus 1 %
  (838,748 / 833,890 m3); crawler grade contract and overhang columns 0 unchanged; booked track earthwork per move logged.
- **Canary:** `--no-track-grading` reproduces 9.13d seed 1 exactly (29,925 cuts, 838,748 m3).
- **Kill / re-check:** Bagger_3's move to station 16 (seed 1) still waits more than 2 h.
- **Weak point named now:** the track batters may cut into the toe of the face beside the line (the next cut then sees a changed toe);
  the overhang check covers the result, the earthwork volume is reported.

### 9.13f Short-move track grading: stopped before measurement, cause understood (2026-12-17)

The 9.13e build failed its own unit test (41 m step down a 2.3 m slice edge): the route over the graded line broke the grade limit. Cause:
stations 41 m apart have overlapping stand planums (radius 26 m each), and each planum is graded flat, so the 2.3 m fall cannot be spread
over the line between two flat pads; it lands in the 15 m between the pad edges. A first amendment (stand planum up to 1 m off the pivot
ground, before any run) did not change that. No 72 h run was judged; the attempt is kept as a diff
(`spikes/lignite-dig/concept-c-runs-2026-12-16/track-grading-attempt.diff.txt`). Candidate for a new pre-registration: when the pads
overlap, the next stand keeps the current planum level (fill or cut under the pad, about 5,000-6,000 m3, about 3 h of dozer time at
2,000 m3/h instead of 37 h). Weak point: that rule moves material into the pit floor that the next slice may cut again.

### 9.13g Short moves keep the working level where stand pads overlap: pre-registration (2026-12-17, before any measurement)

Follows 9.13f. `AutoExcavatorUnit.ShortMoveTrackGrading` (default on, recorder `--no-track-grading`): a station move of at most 60 m is
made on the graded line itself before an access road is designed. Where the two stand pads overlap (distance below two stand radii,
2 x 26 m) the new pad keeps the current working level (the dozers fill or cut under it); otherwise the pad follows the pivot ground within
the grade limit (95 %) between the pads. Either way the new pad may differ from the pivot ground by at most `ShortMoveStandAdjustM`
(3 m, ASSUMED: about one slice-edge step); beyond that the old road design applies. Earthwork is booked (tag "track") as dozer time.
Unit test `ShortStationStep_DownASliceEdge_IsGradedAsATrack` (41 m, 2.3 m step): track wait below 4 h; fails with the overlap rule removed.
Estimate before running: pad fill about 5,000-6,000 m3, about 3 h at 2,000 m3/h.
Measured with the UI 72 h `--trace` run, seeds 1 and 2 (base = 9.13d):
- **Pass:** no dozer wait above 4 h for a station move of at most 60 m on either seed; volume not lower than 9.13d minus 1 %
  (838,748 / 833,890 m3); overhang columns 0; crawler grade contract holds; track earthwork per move logged.
- **Canary:** `--no-track-grading` reproduces 9.13d seed 1 exactly (29,925 cuts, 838,748 m3).
- **Kill / re-check:** Bagger_3's move to station 16 (seed 1) still waits more than 4 h.
- **Weak point named now:** the fill under the pad lands on the pit floor that a later slice may cut again (double handling); the booked
  track volume is reported.

### 9.13h High + deep cut from a flat top: pre-registration (2026-12-17, owner choice B, before any 72 h measurement)

Cause (face census at start, seed 1, recorder `--face-census`): H1 (`CutBlockPlan.RaiseToReachableBench`) climbs until the cut fits the
reach. For Bagger_2's 35 m face (5 m above the 30 m window) that point is the flat top: 0.2-1.3 m of ground above the working level within
120 m, 57 bank m3 per metre of bench, against 1,650 (Bagger_1) and 1,063 (Bagger_3); without the raise it would have 509. Over 72 h
Bagger_2 dug 101,242 / 108,048 m3 (9.13d), a third of its time travelling.
Owner choice B (2026-12-17 07:45): a stand on top of a face taller than the reach digs high and deep. Real practice: a bucket-wheel working
block spans above and below the machine's bench level (Wikipedia, bucket-wheel excavator); no public deep-cut figure found.
Rule (`AutoMineCoordinator.DeepCutFromFlatTop`, default on, recorder `--no-deep-top`): a stand H1 raised (at least one step) whose mean face
height in front of its stations (`MeanFaceHeightM`, 10-100 m along each swing axis, above the working level) is below 0.25 of the high
window (ASSUMED) gets `CutKind.HighDeep` with a deep window of 10.8 m (ASSUMED: one slice, half the wheel diameter). At start on seed 1 this
flags Bagger_2 only (0.6 m; Bagger_1 16.5 m, Bagger_3 10.6 m). Unit test `MeanFaceHeight_KnownAnswer_SlopeAndFlatTop`.
Measured with the UI 72 h `--trace` run, seeds 1 and 2, on top of 9.13g:
- **Pass:** Bagger_2 digs at least twice its 9.13d volume on both seeds; total volume at least 5 % above the 9.13g run of the same seed;
  overhang columns 0; fall-backs 0; no new anomaly class.
- **Canary:** `--no-deep-top` reproduces the 9.13g seed 1 run exactly.
- **Kill / re-check:** Bagger_2 below 1.5 times its 9.13d volume on either seed.
- **Weak points named now:** the deep figure and the flat-top fraction are assumed; the deep slice lowers the top of the face and moves
  the face edge back, which the lower bench's excavator (here none) would see; travel per m3 is reported.

### 9.13i Planned dump-bench move by measured strip room: pre-registration (2026-12-17, before any 72 h measurement)

Census (B runs 9.13h, `trace-spreaders.csv`): Absetzer_2 (Tiefschuettung, 420 m bench, planum 139 m above the pit floor) never shifts and is
not stuck: it places 788k-938k loose m3 from one stand area (bench distance 40 -> 32 m), tip room falls from 61k to ~0 by 70 h, room along the
bench measured at 2.7 h is 1.37M loose m3. The detector and the planned move (`PlannedShiftDue`, 0.9 x strip) both use the model strip
25 m x 60 m x bench length = 630k, which a deep dump exceeds about 2x. So the planned move is due from ~23 h and tried every step, and the
warning fires on a spreader with room. Rule (`AutoMineCoordinator.MeasuredStripCapacity`, default on, recorder `--old-strip-capacity`): the
strip capacity is the room measured along the bench (`DumpRoomM3`) when the strip starts (first step, and after every move); the detector
reads it from the trace (`StripCapacity`), else the model.
- **Pass:** no `no-shift-progress` on either seed; total volume within 0.5 % of 9.13h of the same seed (no shift succeeded in 9.13h, so the
  prediction is an identical cut log unless a planned move now fires at a different time); no new anomaly class; overhang 0, fall-backs 0.
- **Canary:** `--old-strip-capacity` reproduces the 9.13h seed 1 run exactly (cut-log hash).
- **Kill / re-check:** a spreader-full stall with bench room below 10 % of its measured strip while the detector stays silent (the detector
  would then hide a real stuck spreader), or volume below 9.13h by more than 0.5 %.
- **Weak points named now:** `DumpRoomM3` is an estimate (5 m grid, fill to the median planum, no repose shape); the selftest canary keeps the
  model path (its samples carry no measured room).

### 9.13i result: pass, and the real stall behind it (2026-12-17, UI 72 h, seeds 1 and 2)

`no-shift-progress` is gone on both seeds; volume is identical to 9.13h (1,134,315 / 1,155,423 m3) and the cut list (`cuts.csv`) is identical
on seed 1, so the planned move never fired and the rule only corrects the judgement. Canary `--old-strip-capacity` gives the same cut list
and still raises the warning (2x). Kill clause not hit: whenever Absetzer_2 stalled, 520-620k loose m3 of room were still along its bench.
Note: these runs include the master merge (c5059a5), which moved Absetzer_2 to a 330 m bench (planum 207 m above the floor). It changes
no cut, but adds `buffer-full` (3-4 warnings, Absetzer_2, also in the canary), so it is a merge effect, not this rule.
What the warning hid: Absetzer_2 stalls 4.9 h (17,790 s), half its frames are `no-room-here`, and it stays at 40 m of its 330 m bench for
72 h. Cause (code reading, `SpreaderAgent.Step`): R4 keeps the stand while the ground under the tip point is below the target, but the dump
itself (`DumpTerrace`, repose-capped terrace around the tip) is refused; the spreader slews back over an arc that takes nothing.

### 9.13j R4 judged by the dumps: pre-registration (2026-12-17, before any 72 h measurement)

Rule (`SpreaderAgent.ArcRoomFromDumps`, default on, recorder `--arc-room-by-height`): at a slew reversal the half arc had room when at least
one dump on it placed half its load; only when no dump was tried on the arc (waiting for a batch) does the ground under the tip decide.
Unit test `SlewingBlocks_ArcWhoseDumpsFail_MovesOn`.
- **Pass:** Absetzer_2 stalled time at least 50 % lower on seed 1 (17,790 s) and it advances along its bench; total volume not below 9.13i
  by more than 0.5 % on either seed; total spreader travel reported (expected up: travel is the cost of moving on); no new anomaly class
  against the canary; overhang 0, fall-backs 0.
- **Canary:** `--arc-room-by-height` reproduces the 9.13i seed 1 cut list exactly.
- **Kill / re-check:** Absetzer_2 stall not lower by 25 %, or any spreader travelling more than 1 km in 72 h (stand hopping instead of blocks).
- **Weak points named now:** "half the load" is the existing refusal threshold, not a cited practice; whether `DumpTerrace` refuses
  rightly (repose shape) is not checked here.

### 9.14 Dump layout rule in the flow stack and R3 shift-earthwork bound: pre-registration (2026-12-17, before any measurement)

The layout rule of 9.6 (`LevelSpreaderTrack`, `TraversableRange`, `TrimDumpLineToTrack`) lived only on the 2940 branch; it is merged into the
stack of PR 2952. Its 24 h result there was -23 % volume, because Absetzer_2 accepted a bench move priced at 129k m3 of dozer work (13 h hold);
the 72 h runs of the stack never moved a bench, which does not show the case is gone. R3 bound (`AutoMineCoordinator.BoundShiftEarthwork`,
default on, recorder `--no-shift-bound`): a bench move whose priced earthwork is above one 8 h shift of the dump bench crew
(`SpreaderAgent.MaxShiftDozerHours` x 8,000 m3/h = 64,000 m3, both ASSUMED, no public figure) is refused and retried later, like any refused move.
Canary hook `--force-shift-h H`: from hour H every spreader that has not moved its bench tries to.
- **Runs:** UI 72 h `--trace` seeds 1 and 2 (layout on, bound on); canary seed 1 `--old-dump-layout --no-shift-bound` vs 9.13i seed 1;
  forced-move pair, 24 h seed 1, `--force-shift-h 6` with and without `--no-shift-bound`.
- **Pass:** volume on both seeds at least 99.5 % of 9.13i of the same seed; no spreader start position outside its traversable track
  (the 9.6 defect); forced pair: with the bound no accepted move above 64,000 m3 and the refusals are logged with their price; without the
  bound at least one move above 64,000 m3 is accepted (shows the bound is what stops it); no new anomaly class against the canary.
- **Canary:** `--old-dump-layout --no-shift-bound` reproduces the 9.13i seed 1 cut list exactly.
- **Kill / re-check:** volume below 99.5 % on either seed, or the forced pair without the bound accepts no large move (then the hook does not
  reach the case and the bound is untested).
- **Weak points named now:** the 8 h bound and the crew rate are assumptions; a refused move leaves the spreader on a full strip, which only
  takeover routing absorbs.

### 9.14a Forced-move canary missed twice; cause and amended pre-registration (2026-12-17, before measuring the fix)

Forced pair 1 (`--force-shift-h 6`, once): the forced moves were free (self-built track), so the bound was never reached. Forced pair 2 (a
move every 3 h): with the bound, 135 high-dump moves were refused, priced up to 191,538 m3; without it, no large move was accepted either.
Procedural probe (high dump, ground waving 4-14 m beside the bench): the dozer grading of a moved track (`GradeProfileLine`) clamps only the
grade, the move is then judged by `IsSelfBuiltTrackReady`, which also limits roughness against the chord (2 m); a graded track with 3.4-6.3 m
roughness fails. And the grading is done on the real ground before that check, so the earthwork happens, no move follows, and its price is
charged to the next move: this is how 9.6's 129k m3 hold arose. Fix (`SpreaderAgent.GradeToChord`, default on, recorder
`--old-shift-grading`): the track is graded to the grade limit AND within 0.4 x the flatness of its chord (half the check's limit each side,
so any sub-stretch chord holds), on a copy; the real ground is graded only if the graded copy passes the check and the price is within the
bound. Known-answer test `HighDumpMove_OverWavyGround_IsGradedUsable_AndBoundedByDozerTime` (8 m waves: usable after grading and priced above
64,000 m3 with the old cap; refused by the bound with the real ground untouched); hand mutants "old grading" and "no bound" killed.
Amended runs (same pass/kill lines as 9.14): seeds 1 and 2 with the fix; canary `--old-dump-layout --no-shift-bound --old-shift-grading`
vs 9.13i seed 1; forced pair every 3 h with and without `--no-shift-bound`, where the run without the bound must now accept a move above
64,000 m3 and the run with it none.

### 9.14 result: pass (2026-12-17, UI 72 h seeds 1 and 2, forced pair 24 h, commit 9724568)

- **Volume:** 1,134,315 / 1,155,423 m3, identical to 9.13i on both seeds (pass line 99.5 %); excavators blocked 0 h; overhang 0, fall-backs 0.
- **Canary:** `--old-dump-layout --no-shift-bound --old-shift-grading` gives the 9.13i seed 1 cut list exactly.
- **Forced pair (a move every 3 h, seed 1):** without the bound the high dump (Absetzer_3) accepts a move with a 15.8 h dozer hold (about
  126k m3, the 9.6 case); with it no move above 64,000 m3 is accepted and 135 are refused, priced up to 171,489 m3, the real ground
  untouched. Volume identical in both (takeover routing absorbs the hold).
- **Layout:** with the rule the dump benches are trimmed to the track (263 / 295 / 345 m instead of 375 / 330 / 345 m) and the spreaders
  start on it; Absetzer_2 now travels along its bench (40 -> 92 / 100 m) and its stall drops (17,790 -> 9,869 s on seed 1). No new anomaly
  class against the canary. No bench move in the 72 h runs (all spreaders still have strip room).
- **Weak point:** Absetzer_1 stalls more on seed 1 (6,700 -> 24,409 s): its trimmed bench lies on the shallow -39 m level, not the -140 m
  one, so it has less room per stand; total spreader stall seed 1 +17 % (56.3k -> 66.0k s), with no effect on the excavators. The 8 h bound
  and the crew rate are assumptions.

### 9.13j result: kill, code removed (2026-12-17, UI 72 h, seeds 1 and 2)

The runs with the rule equal the canary `--arc-room-by-height` cut for cut (seed 1 `cuts.csv` identical, and identical to 9.13i); Absetzer_2
stall unchanged (17,790 s seed 1, 10,177 s seed 2): kill clause (not 25 % lower) hit. Cause, from new per-spreader counters (recorder hourly
`diag` line, no effect on the run): up to ~40 h Absetzer_2 places every dump (0 refused of ~3k by 15 h); later 32-34 % of its dumps are refused
(12,565 of 39,824 / 15,484 of 45,609), all with the tip ground still below the target, but every half arc still places at least one, so it
keeps its stand all 72 h (4,186 / 4,442 stands kept, 0 advances, 0 track blocks) and places 891k / 990k loose m3 from the 40 m point of its
330 m bench. Correction to 9.13i: 9,303 s of seed 1's stall is a breakdown (2.7-5.3 h); the rest (~8.5k s, 3 % of 72 h) is the nearly full block.
The excavators are never blocked (takeover routes past it), so mined volume does not depend on it. The rule is kept as a diff
(`spikes/lignite-dig/concept-c-runs-2026-12-16/arc-room-from-dumps-9.13j.diff.txt`), logs `spreader-913ij/`.
Status: stopped, cause understood. A move-on rule for a nearly full block needs an acceptance threshold (share of refused dumps per arc), which
is a tuning value without a cited practice; per the two-miss rule the next step is a method change (real slewing-block sizes and refill
practice from the literature, or a block plan for the spreader like `CutBlockPlan`), not a third threshold.

### 9.13h result: pass on volume, one clause missed (spreader shift detector), 2026-12-17, UI 72 h, seeds 1 and 2

Base changed before measuring: 9.13g was removed (kill), so B runs on the 9.13d code (commit 55154d4 on the throttle branch) and is
compared with the 9.13d runs of the same seed (route-fix-ff9ea56); 9.13g equalled 9.13d up to 68 h and booked the same 37 h wait.

| | seed 1 base | seed 1 B | seed 2 base | seed 2 B |
|---|---:|---:|---:|---:|
| total m3 | 838,748 | 1,134,315 (+35.2 %) | 833,890 | 1,155,423 (+38.6 %) |
| Bagger_2 m3 | 101,242 | 396,813 (3.92x) | 108,048 | 429,585 (3.98x) |
| Bagger_1 / Bagger_3 m3 | 349,185 / 388,318 | identical | 341,141 / 384,697 | identical |
| refused cuts / fall-backs / overhang columns | 624 / 0 / 0 | 0 / 0 / 0 | 655 / 0 / 0 | 0 / 0 / 0 |
| cuts | 29,925 | 6,289 | 31,305 | 6,190 |
| belt blocked h | 0 | 0 | 0 | 0 |

- **Pass clauses met:** Bagger_2 at least 2x (3.9x / 4.0x), total at least +5 % (+35 % / +39 %), overhang 0, fall-backs 0. Only Bagger_2's
  plan changes (the other two excavators dig the same m3 to the cubic metre). The refused cuts of the base (624 / 655) are gone, and B's deep cuts are
  full-size where the base made many tiny cuts on the thin top, so the cut count drops.
- **Missed clause: a new anomaly class.** `no-shift-progress` (critical) fires for Absetzer_2 (seed 1 at 63.5 h; seed 2 at 54.3 h and
  66.3 h): it placed 788k-938k loose m3 without a shift, more than 1.25x its 630k m3 strip. It did not fire in the base because the base
  delivered about 300k m3 less. Not a B mechanism: it is the spreader move-on gap parked after three failed scenario attempts (9.13a);
  higher excavator output now makes it binding. `face-fins` warnings rise (22 -> 34) only because Bagger_2 now digs (12-13 warnings,
  largest share 0.17 % of cells, below the base maximum 0.25 %).
- **Canary:** `--no-deep-top` on seed 1 reproduces the 9.13d seed 1 run exactly (29,925 cuts, 838,748 m3, same cut-log hash and anomaly list).
- **Weak points:** the deep window (10.8 m) and the flat-top fraction (0.25) are assumed, not cited; seed 1 still has Bagger_3's 37 h
  road wait (9.13g open); the spreader shift is now the limit of the next 24 h of any longer run.

### 9.13g result: kill clause hit, code removed (2026-12-17, UI 72 h, seeds 1 and 2)

Up to 68 h the runs equal the 9.13d runs (canary `--no-track-grading` identical to 9.13d seed 1). At 68.0 h on seed 1 Bagger_3's 41 m move to
station 16 now takes the track rule, but the graded track books 74,622 m3 (the designed road booked 74,260 m3) and the wait stays 37.3 h:
kill. Cause: the track is graded 48 m wide (`roadHalfW`) with batters to the ground, and beside the line stands Bagger_3's own face
(mean 10.6 m above the working level); the batters cut into it. The volume is the face, not the step. This is the second miss on this case
(9.13f, 9.13g), so the next step is an analysis of the ground around the move (face position, slice floors, why the pivot ground is 2.3 m
below the working level) instead of a third rule. The code is removed from the branch and kept as a diff
(`spikes/lignite-dig/concept-c-runs-2026-12-16/track-grading-9.13g-plus-deep-top.diff.txt`). The runs were stopped at 71 h (final totals
not taken; the miss was already seen).
