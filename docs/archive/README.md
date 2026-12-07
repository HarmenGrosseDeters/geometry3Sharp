# Historical Documentation Archive

> **Historical Record:** Documents in `docs/archive/` capture point-in-time audits, inventories, handovers, and completed plans. They are preserved for traceability and are no longer maintained as live specifications. For current documentation, start at [docs/OPERATIONS.md](../OPERATIONS.md) or [docs/design/README.md](../design/README.md).

## Audits & Inventories (`audits/`)

| Document | Date | Original source | Current successor |
|---|---|---|---|
| [UPSTREAM_AUDIT_2026_10.md](audits/UPSTREAM_AUDIT_2026_10.md) | 2026-10 | English translation of `docs/Analyse-2026-10.md` (upstream `ece3364` bug audit & fix rounds 1–15) | [docs/UPSTREAM_CHANGES.md](../UPSTREAM_CHANGES.md), [docs/ROBUSTNESS_SWEEP.md](../ROBUSTNESS_SWEEP.md) |
| [EXACT_PREDICATES_INVENTORY_2026_10.md](audits/EXACT_PREDICATES_INVENTORY_2026_10.md) | 2026-10 | English translation of `docs/PREDICATES.md` (exact predicate comparison across g3, Triangle.NET fork, Old-Custom) | [docs/design/EXACT_FALLBACK_MONOMIALS.md](../design/EXACT_FALLBACK_MONOMIALS.md), [docs/design/INDIRECT_PREDICATES.md](../design/INDIRECT_PREDICATES.md) |

## Completed Plans (`plans/`)

| Plan | Completed | Merged PR(s) / resolution | Current successor |
|---|---|---|---|
| [alphawrap-feature-pass-k-follow-ups.md](plans/alphawrap-feature-pass-k-follow-ups.md) | 2026-12 | `#2105` (sharp-feature pass K corners) | [docs/guides/repair-and-wrapping.md](../guides/repair-and-wrapping.md), [docs/design/ALPHA_WRAP_FEATURE_VALIDITY.md](../design/ALPHA_WRAP_FEATURE_VALIDITY.md) |
| [boolean-differentiable-volumetric-csg.md](plans/boolean-differentiable-volumetric-csg.md) | 2026-12 | `#1755`, `#1810`, `#1900`, `#1958` (`BooleanVolumeGradient` `M1`/`M2`/`SE(3)` + `SkipMeshOutput`) | [docs/guides/booleans-and-imprint.md](../guides/booleans-and-imprint.md), [benchmarks/BooleanVolumeGradient/README.md](../../benchmarks/BooleanVolumeGradient/README.md) |
| [boolean-multimaterial-partition-spike-2b0.md](plans/boolean-multimaterial-partition-spike-2b0.md) | 2026-12 | `#1912`, `#1964` (`4A-1` cell-graph DFS), `#2017` (`2B` `ExactMeshPartition`) | [docs/design/EXACT_MESH_PARTITION.md](../design/EXACT_MESH_PARTITION.md), [docs/guides/booleans-and-imprint.md](../guides/booleans-and-imprint.md) |
| [boolean-provenance-and-attributes.md](plans/boolean-provenance-and-attributes.md) | 2026-11 | `#1764` (opt-in provenance & attribute propagation) | [docs/guides/booleans-and-imprint.md](../guides/booleans-and-imprint.md) |
| [boolean-scaling-hygiene-and-batch-union.md](plans/boolean-scaling-hygiene-and-batch-union.md) | 2026-12 | `#1758` (`4B-0`), `SolidBooleanPipeline.BatchUnion` (`4A-2`), `4C-1` dropped | [benchmarks/SolidBooleanBatchUnion/README.md](../../benchmarks/SolidBooleanBatchUnion/README.md), [docs/guides/booleans-and-imprint.md](../guides/booleans-and-imprint.md) |
| [boolean-verification-v2.md](plans/boolean-verification-v2.md) | 2026-11 | `#1760` (`SolidBooleanPipeline.Verification` v2 & certificate hygiene) | [docs/guides/booleans-and-imprint.md](../guides/booleans-and-imprint.md) |
| [platform-tests-above-20s.md](plans/platform-tests-above-20s.md) | 2026-11 | `#698` closed; active slow-test slices tracked under `#1928` | [docs/OPEN_TOPICS.md](../OPEN_TOPICS.md), [docs/research/SLOW_TESTS_2026-11.md](../research/SLOW_TESTS_2026-11.md) |
| [solid-boolean-remediation-and-mcp.md](plans/solid-boolean-remediation-and-mcp.md) | 2026-12 | `#1923` (`Diagnose()` & typed remediation), `#1959` (`g3cli` / MCP tools) | [docs/guides/booleans-and-imprint.md](../guides/booleans-and-imprint.md), [tools/g3cli/README.md](../../tools/g3cli/README.md) |
| [tet-p3-follow-ups.md](plans/tet-p3-follow-ups.md) | 2026-12 | `#2274` (`CurvatureSizingFactor`), `#2321` (`TargetTetCount`), `#2348` (`BoundaryFollowsSize` curvature & custom `MinSizeFactor`) | [docs/guides/meshing-2d-and-tet.md](../guides/meshing-2d-and-tet.md), [docs/design/TET_MESHING.md](../design/TET_MESHING.md) §17.18–17.20 |
