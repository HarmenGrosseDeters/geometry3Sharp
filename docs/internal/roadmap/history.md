# History

Part of the [roadmap](../ROADMAP.md).

- **Scope:** finished material whose value is mostly the record: Phase 1, the Phase 2 feature table, and the takeover
  of the abandoned work (2026-10-30 to 2026-11-02) with its stage table and slot order, and a short log of the platform
  milestones of November 2026. The stages themselves are
  kept on the topic pages; this page links them.
- **Status:** done.

### Open

- Nothing open here. The open items of the takeover stages are on their topic pages.

### Done / history

#### Takeover of the abandoned work (2026-10-30)

Status on 2026-10-30. Several sessions stopped mid-way; their work is parked in draft PRs titled
`[WIP, quality unverified]`. **Its quality is questionable.** After takeover, question and check everything in it,
including its tests, numbers and recorded conclusions: re-run the numbers, run the mutation checks, and get the
independent review of [REVIEW_CHECKLIST.md](../REVIEW_CHECKLIST.md). A green CI is not acceptance. A PR that does not
hold up is discarded with the owner, not patched until it passes. The stages run in this order:

The stage table of the takeover, by topic:

| Stage | Where |
|---|---|
| 0 to 3 | [below](#stages-0-to-3) |
| 4. References | [meshing2d.md](meshing2d.md#stage-4-references) |
| 5. Quadtree | [terrain.md](terrain.md#stage-5-quadtree) |
| 6. Meshing M1 | [meshing2d.md](meshing2d.md#stage-6-meshing-m1) |
| 6b. Meshing provenance check | [meshing2d.md](meshing2d.md#stage-6b-meshing-provenance-check) |
| 7. Envelope containment | [alpha-wrap-and-repair.md](alpha-wrap-and-repair.md#stage-7-envelope-containment) |
| 7b. Alpha wrap quality | [alpha-wrap-and-repair.md](alpha-wrap-and-repair.md#stage-7b-alpha-wrap-quality) |
| B. Boolean performance | [exact-boolean.md](exact-boolean.md#stage-b-boolean-performance) |
| R. SafeRounding | [exact-boolean.md](exact-boolean.md#stage-r-saferounding) |
| 8. Planned follow-ups | [platform.md](platform.md#stage-8-planned-follow-ups) |

#### Stages 0 to 3

Done on 2026-10-31: local CI green, the small fixes and the parts of #193 merged, the plans checked. Hidden tests replaced by [references](../design/ACCEPTANCE_STRATEGY.md)

Why this order: a reference must exist before an implementation is accepted against it. The quadtree comes before meshing because terrain phase 1 waits for it and its PR is further along.

#### Slot order (owner, 2026-11-01)

Limits on parallel work:

Order when slots free up (owner, 2026-11-01; on that day 4 large and 2 medium sessions ran, above the limit below):

The items of this order, by topic: 1 (Remesher) and 2 (wrap resolution) on
[alpha-wrap-and-repair.md](alpha-wrap-and-repair.md#remesher-slot-order-item-1); the terrain part of 2 on
[terrain.md](terrain.md#terrain-session-record-2026-11-01-to-2026-11-03); 3 (meshing) on
[meshing2d.md](meshing2d.md#meshing-session-record-slot-order-item-3-2026-11-01-to-2026-11-07); 4 on
[alpha-wrap-and-repair.md](alpha-wrap-and-repair.md#wrap-resolution-7b-reducer-and-remesher-sessions-slot-order-item-4).
The session limits that followed it are in the [roadmap index](../ROADMAP.md#session-limits).

5. Decided 2026-11-01: stage 7b follows the wrap-resolution session (see 7b). The question whether a large performance session pauses for Terrain is moot: the boolean-performance session finished (#256) and Terrain runs.

#### Phase 1: foundation

- [x] Targets net10.0 and netstandard2.0
- [x] CI on GitHub Actions: tests on net10.0 (Linux) and net48 (netstandard2.0 build, Windows), pack, package smoke test
- [x] Package metadata: SPDX license, README, XML docs, symbols
- [x] Mesh formats PLY, 3MF, glTF/GLB (read and write)
- Package ID and publishing: moved to Release, after the library "just works"
- [x] API docs and examples per operation ([OPERATIONS.md](../../OPERATIONS.md), examples run as tests)

- [x] Fork feature overview: [Additions in this fork](../../../README.md#additions-in-this-fork), grouped by capability
  with links to implemented operations and integration guides.

#### Phase 2: robustness, feature table

The Phase 2 items are on [exact-boolean.md](exact-boolean.md#phase-2-items-on-exact-booleans) and
[alpha-wrap-and-repair.md](alpha-wrap-and-repair.md#phase-2-items-alpha-wrap-remeshers-feature-detection-notcleanreason).

| Feature | Research / port source | Why |
|---|---|---|
| Exact, robust mesh booleans and arrangements | Zhou et al. 2016 *Mesh Arrangements for Solid Geometry*; Cherchi et al. 2020/2022 (indirect predicates); Trettner et al. 2022 *EMBER*; Manifold (Apache-2.0) | The biggest gap; the existing `MeshBoolean` is not robust, the winding-number variant is voxel based. `ExactPredicates` is the base. |
| Alpha wrapping / shrink wrap | Portaneri et al. 2022 *Alpha Wrapping with an Offset* | Guaranteed watertight manifold output from any input: scan repair, 3D printing, biomedical CAD. Complements `MeshAutoRepair`. |

#### Platform and tooling milestones, November 2026 (log, appended 2026-11-17)

Merge dates from `git log origin/master`. The details are on [platform.md](platform.md) and the topic pages.

- 2026-11-04: test suite on German Windows (#383).
- 2026-11-09: mutation shards split, green on all 14 shards (#403); mutation tooling follow-ups (#445).
- 2026-11-10: test tiers and the per-test time limit (#447).
- 2026-11-11: changed-line coverage gate, nightly on master (#434).
- 2026-11-12: FPTaylor filter bounds (#627).
- 2026-11-13: CLI / MCP update finished (#707); runtime watch (#726); net48 tests under blame-hang (#828); smaller
  test sets per mutation shard (#777); Clipper2 C# sources vendored (#751) and FINDINGS item 5 fixed (#826).
- 2026-11-14: Clipper2 NuGet package removed from the addon, addon 2.0.0 (#851); the #756 orientation guard (#874);
  determinism proof stage 0, analyzer rules G3D0001-9 (#871); `g3cli tpms` (#879).
- 2026-11-15: exact fallback monomial kernels instead of BigInteger (#769, for #711).
- 2026-11-16: `DualContouring` takes exact Hermite data by default (`ExactHermite`, `QEFEigenTolerance` 0.02; owner decision): the output of
  a plain `DualContouring` changes (sharper creases, same triangle count); `ExactHermite = false` with tolerance 0.1 is the former output;
  `WindingContouring`, `MeshWindingNumberSolidify` and `MeshOffset` keep tolerance 0.1 (they set `HermiteF`).
- 2026-11-17: NativeAOT feasibility study ([NATIVE_AOT_FEASIBILITY.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/NATIVE_AOT_FEASIBILITY.md), #1052; native package not now (owner 2026-11-17, spike #1052));
  test-only certifying checker of `ExactMeshBoolean` (#1061); mutation gate run 44013112256 on master dispatched (survivors of three shards: PR #1077, merged).
- 2026-11-17 (later): Exact Boolean 4.0 stage 0 (#1093); `ExactMeshBoolean` coplanar-stack prefilter (#1064, #1047); RC4a parameters passed through (#1068); float `MeshMeshCut` / `MeshBoolean` `[Obsolete]` (#1037);
  tet default alpha diagonal / 40 (#1073); `Remesher.ApplySafePreset` (#1085); `ExactTriangulation2` guard limits in `long` (#1086); gate-change check (#1087) and its label rule (#1094); review-checklist diff triggers (#1088);
  coverage-gate tests (#1089); `DoNotAllocate` diagnostics (#1090); scale-free repair study (#1095); `SnapRounding2` culture-invariant text (#1092); quad remeshing: study (#1078), `DPolyMesh` (#1097), `CrossField` (#1098),
  Hermitian form (#1099), `QuadRemesher` stage 2 (#1100), `SparseCholesky` vector kernels (#1103); `MeshRobustRepair` lost-part report F1 (#1101).
- 2026-11-18: **Exact Boolean 3.0 complete** (all touched mutation shards green above threshold on master; boolean CsCheck families `#1120`); `SolidBooleanPipeline` (`#1112`) and `PairContactsMode` (`#1122`); lazy `ExactMesh` 4.0 stage 1 (`#1107`); alpha wrap target triangle count (`#1106`) and open-input double count (`#1123`, `#1127`); `MeshRobustRepair.ResultVolumeIoU` (`#1114`).
- 2026-11-19 to 2026-11-26: Exact volume sign (`#1191`) & `#1067` removal (`#1178`); tet P3 size control (`#1155`), P4(a) local alpha & P4(b) creases (`#1196`); quad stage 3B opt-in `PureQuads` (`#1153`), `g3cli quad` (`#1160`), `SizeAdaptation` (`#1162`), stage 4 `PreserveCreases`; `ContourLoftStack` holes (`#1197`) & `LoweredSaddle`; open cutting sheets (`#1223`) & `MeshSheetExtension` (`#1550`); `SolidBooleanPipeline.Verification` (`#1488`); `ExactWindingCache` open-edge angles (`#1514`); certifying checker step A (`#1520`); slope envelope (`#1515`); intrinsic `EnableIntegerCoordinates` (`#1311`); `TwoLevelMarchingTetrahedra` & `TpmsLattice.TwoLevelSheet`; determinism stage 1 (`#1076`, O1–O5); browser demos (`demos/G3Demos`, published to GitHub Pages 2026-11-25).
- 2026-11-29 to 2026-12-05: Boolean speed stop lifted by owner (2026-11-29); attribute & provenance propagation (`#1764`); `SolidBooleanPipeline.Verification` v2 (`#1760`), `BatchUnion` `4A-2`, and Stage 5A–5C remediation + `g3cli`/MCP tools (`#1923`, `#1959`); differentiable volumetric CSG (`BooleanVolumeGradient` `M1`/`M2`/`SE(3)` + `ExactMeshBoolean.SkipMeshOutput`: `#1755`, `#1810`, `#1900`, `#1958`); Stage 3A cell-graph DFS (`#1964`) and Stage 3B `ExactMeshPartition` (`#2017`); `ToleranceBandBoolean` (`#2138`); `MeshAlphaWrap.SnapToInput` (`#1988`) & feature-pass K corners (`#2105`); `g3cli passage_wrap` (`#2100`); `MeshMiteredOffset` convex inward inset (`#2022`); `MeshRobustRepair` cluster repair (`#1930`), open-sheet handling (`#1983`, `#2010`, `#2011`), needle volume guard (`#2001`), capped-volume orientation (`#1994`); `#1786` guide-claims contract audits across terrain, formats, remeshing, contouring, geodesics, analysis, meshing, Clipper2, and getting started; `.NET 11` compatibility probe (`#2160`); Stage 5 coplanar speedup passes (`#2111`, `#2122`, `#2133`, `#2154`) and browser demo expansions (`#2156`, `#2157`, `#2163`).
- 2026-12-06 to 2026-12-08: Stage 5 `LinearCoplanarPairs` on by default (`#2188`, `#2185`), parallel Stage 5 (`#2171`), the coupled multi-sheet rounding escalation (`#2148`), `PolyhedralCutCellMesher` (`#2139`), Stage 5 pair path per plane (`#2300`, `#2293` closed), patch cell-graph classification for closed binary booleans (`#2323`), the `#1630` rounding levers O2 (`#2372`), O3a (`#2385`), O3c (`#2394`) and the budget law (b2) (`#2402`, `#2380` closed); `ExactMeshPartition` interval filter and balanced sum (`#2379`), Antipodal winding tree once per mesh (`#2384`) and `CoreMath.Atan2` tiny-ratio exit (`#2390`) for `#2371`; `MeshMiteredOffset` seam-preserving cleanup (`#2178`), exact shared-wall cancellation (`#2296`), `!hasBackStop` (`#2330`); `LiepaHoleFill` (`#2181`), mesh-repair and upstream-class hardening (`#2184`, `#2183`, `#2186`, audit batches B and C `#2342`, `#2364`); `PolyhedralGeodesicDistance` rule 4' (`#2093`); `QualityMesh2` `halfCot` cap and (2,1) coarsening (`#2187`, `#2182`); CDT speed track levers (`#2306`, `#2329`, `#2337`, `#2349`, `#2358`, `#2367`); tet P3 follow-ups (`#2274`, `#2321`, `#2348`); `QuadRemesher` I1-I4 checker (`#2361`) and `QuadHoleFill` fallback (`#2382`); Stryker retired (`#2347`); `.NET 11` conversion and CI leg (`#2333`, `#2351`); CI split into three linux legs (`#2388`, `#2393`) and the audit cuts (`#2397`); slow-test slices of `#1928` (to `#2406`).
- 2026-12-08 (afternoon): `ExactPlanarSimplify` levers (`#2400`, `#2395`), `ExactResolveMaxPairs` pair-list reuse (`#2398`), the `#1630` rounding options A and O3b step 1 (`#2407`, `#2412`, `#2415`; track parked), `#2409` lever 3 (`#2420`), the `#2371` fixes (`#2401`; closed), `Remesher` projection quality floor (`#2304`, `#2303` closed) and `#2411` (`#2404`), opt-in `RescueCompoundPasses` (`#2374`), `#2366` (CDT parallel phases) and `#2413` (`QualityMesh2` coarsening fast paths), the certified empty-rest cover for the volume IoU (`#2425`), audit batch D (`#2418`), the Thingi10K rounding comparison with Valque and Lazard 2025 (`#2414`) and the `MeshRobustRepair` phase timing (`#2433`, `#2435`), `BooleanComparison defect-clusters` (`#2436`), the week plan (`#2437`). Owner decisions of the day: `#2399` parked, `#2362` default on (guarded), `#2419` Step B order accepted, `#1806` option C not built, `#2359` Stage 1 approved, O3b track parked, `#2378` and `#2371` closed.
