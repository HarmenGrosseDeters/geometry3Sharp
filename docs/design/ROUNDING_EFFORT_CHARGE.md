# The effort charge of MeshRoundingRepair (#2478 lever B)

Status: built (owner decision 2026-12-09 22:55). Class 16 of [REVIEW_CHECKLIST.md](../REVIEW_CHECKLIST.md): a budget charge must not
depend on the implementation.

## The charge

`PairTests`, which `MaxPairTests` limits (budget `pair_budget`: `MaxPairTests` grown with the initial defects), is the sum of three
terms, each a quantity of the mesh and the edit:

| term | counts | weight |
|---|---|---|
| `ExactPairTests` | the exact triangle pair tests the evaluations make | 1 |
| `EnumeratedNeighbours` | per query of an added triangle, the box neighbours the edit does not remove, the pass of the old partners did not test, and the star filter does not take | 1/16 (`NeighbourWeight`) |
| `ScanUnits` | per added triangle that the hub index or the hub batch answers, the number of edges at its hub (`Mesh.GetVtxEdgeCount`, before the edit; the triangles of a closed manifold hub) | 1/1024 (`ScanWeight`) |

The old side of an evaluation charges its exact tests only. A query that is left to the box tree (two hubs, a moved hub, fewer than
64 edges, wide around its hub) also counts the neighbours the star filter takes, as the tree lists them all; it charges no scan units.

## Why the scan term

One caveat: the batch answers an added triangle whose azimuth range is wide, which the index leaves to the box tree (no scan units,
the filtered neighbours counted at 1/16), so for such a triangle in a batched edit the charge depends on the structure. No tested
input has one.

**Pairs that are apart (#2764).** The box of a long thin triangle that lies askew to the axes is as large as the triangle is long, so in a turned
solid an edit there has thousands of box neighbours that are nowhere near it. Before the exact test a separating axis of one of the two triangles
(`TriangleSeparatingAxes`, the proven filter of the full pair search) is looked for: such a pair has no common point, gets no exact test and is
charged as a box neighbour, 1/16 (`FarPairs` counts them). The decisions are those of the exact test, so an `Apply` that ends before its limit
makes the same edits. In turned mitered offsets 90 % of the exact tests were such pairs, and the repair ended at `MaxPairTests` although the
limit was ample for the same solid along the axes; a turned row of pipes took 34 times the effort of the straight one, now 3 times. The same
filter runs in the joint sample (there such a pair is charged as a test, so that the sample ends where it did, except in the last run of a refused offset, where it is charged as a neighbour and the sample goes on for longer: two of 280 offsets need that) and in the crossings of a joint move.

The hub index and the batch list a hub's star by a search in sorted azimuth ranges. The neighbours they keep do not show that work:
before lever B it was not charged at all (the "uncharged index scans" of #2509), so its time was bounded by the structure, not by the
budget. A charge by what the structure visits would move with every change of the structure (class 16). The vertex-star size of the
hub is the work a box-tree query at the hub does (it returns the whole star), a quantity of the mesh that every way of listing
shares. The weight is small because the structure's real work is output-sensitive: at 1/16 (the weight of a neighbour) the FanCylZ
union of 20000 slices would be charged 100M against a budget of 8M and lever 2's gain would be lost.

Prior art: Z3's `rlimit` counts logical resource units defined by the algorithm's inputs, so that the limit is reproducible across
builds and machines; wall-clock and visit counts are not.

## Calibration (procedural fans, no corpus data)

| input (union with its 1-ulp copy) | exact | neighbours / 16 | scan / 1024 | effort before | effort after | budget |
|---|---|---|---|---|---|---|
| FanCylZ 240 | 11528 | 658 | 225 | 12186 | 12411 | 5M |
| FanCylZ 5000 | 236537 | 13532 | 97656 | 250069 | 347725 | 5M |
| FanCylZ 20000 | 945419 | 54087 | 1562500 | 999505 | 2.56M | 8M |
| FanCylZ 30000 | - | - | - | 1.50M | 5.02M | 12M |
| ShiftedCylinder 5000 (#1630) | 555201 | 32197 | 16356 | 587398 | 603753 | 5M |

The scan term grows with n^2 (4n queries at a hub of n edges), the rest with n. No FanCylZ size up to 30000 slices stops at the default budget with the charge. Beyond that the generator is no help: the
`FanCylZ` input is rejected as not closed from 40000 slices on (it fails on master the same way, so it is the input, not the
charge). The extrapolation, effort about 50 n + n^2 / 256 against a budget that grows to 20M (4 x 5M) near 50000 slices, puts the
first stop near 65000 slices, where master still finishes clean; it is not measured. A measurement needs a fan generator that is
closed at that size.

The reports of the corpus (thingi-pairs, abc-pairs, strata) count the runs whose stop or result
changes; the weight is the owner's to set from them.

## The ledger tests

`MeshRoundingRepairBudgetLedgerTests` pins the ledger of FanCylZ(240) (evaluations, exact tests, neighbours, scan units, effort:
`PortableMath` input, so the numbers hold on every platform), the scan units as the structure of the input (4n queries at a hub of n
edges), the independence of the listing (batch, index and the cross-check give the same units and effort), that the weight scales
the scan term and nothing else, that a budget exhausted by the scan term alone stops the repair and is reported
(`EvaluationLimitReached`, `StoppedByPairTests`, not clean), the 2^k frames of `Similarity`, and the reset on a second `Compute` or
`Apply`.
