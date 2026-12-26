# M2 cover certificate (#2220 PR 3)

Design and proof for the skip of `CoverSubsegment` in `ConstrainedDelaunayMesh2` (`comp_geom/ConstrainedDelaunayMesh2.cs`). The output of the mesher is unchanged bit for bit: the certificate only skips a call that provably changes nothing, and every other call runs the old scans.

## 1. What the cover test does

For every subsegment u-w of the output whose markers or lock could still grow, `CoverSubsegment` visits candidate sources S: those in the grid cells that u reaches (within the tube, `tube = 2 * tol`, of u) and the sources of the constraints in the star of u and of w (the edges around and opposite each end). A candidate s is taken (its marker and lock added) when it would add something (`addsLock` or `addsMarker`) and passes, at both ends, the perpendicular filter and `SegDist2(end, s) <= tube^2`. The result is a union over the taken sources; the order of the candidates and the early return when nothing more can be added do not change it.

Let `cand_old(u, w)` be the candidates above, `near(v, s)` the test "perpendicular filter and `SegDist2 <= tube^2` at the scaled point v" (the same expressions and operands as `ConsiderCoverSource`), and `add(s)` the test "s would add the lock or a marker, given the markers and the lock the subsegment already has" (its own sources add nothing).

**Taken set.** `T(u, w) = { s in cand_old(u, w) : add(s) and near(u, s) and near(w, s) }`. The call changes the subsegment iff `T` is not empty.

## 2. The certificate

For a vertex v let `Near(v)` = `{ s in cand(v) : near(v, s) }`, where `cand(v)` is the grid cells v reaches together with the sources of the constraints in the star of v (every one of the two edges of each spoke). It is computed once per vertex, on first use, from the same grid and the same star walk as the scans, and kept in a pool (`WorkNearBuilt` counts the builds).

**Skip rule.** A call (u, w) is skipped when no `s` in `Near(u)` and no `s` in `Near(w)` has `add(s) and near(u, s) and near(w, s)`. Otherwise the old scans run unchanged.

**Theorem.** If the rule skips, `T(u, w)` is empty (so the old call changes nothing).

*Proof.* Let `s` be in `T(u, w)`. Then `s` is in `cand_old(u, w)`, which is contained in `cand(u) union cand(w)`: the cells of the old scan are those of u (they are in `cand(u)`), and its star scans are those of the stars of u and of w, whose constraints `cand(u)` and `cand(w)` contain (the old scan leaves out the subsegment's own constraint, `cand` does not; its sources add nothing, so this only enlarges the set). If `s` is in `cand(u)`, then `near(u, s)` puts it in `Near(u)`; if it is in `cand(w)`, `near(w, s)` puts it in `Near(w)`. In both cases the rule finds `add(s)`, `near(u, s)` and `near(w, s)` and does not skip. Contrapositive: a skip implies `T = {}`. The tests are evaluated with the arithmetic of `ConsiderCoverSource` on the same operands, so `near` and `add` mean the same in the proof and in the old code. QED.

**Grid completeness and the star walk of the lists.** The proof above does not use it: the lists contain the candidates of the old scans, whatever they are. It matters for what `Near` holds beyond them. In exact arithmetic the grid is complete: let `p` be the point of a source s nearest to the vertex v, `dist(v, s) <= tube`; the traversal visits every cell the segment passes through, so a cell that contains p (a visited one, also when p is on a border, as the segment is in the cells on both sides of it, or a corner, where it is in the diagonal pair) is visited, and the cells v reaches (the cells of the box of half side `tube` round v) contain p. So a source near v is in the cells v reaches, and the star walk adds nothing. The star walk is kept, as in the old scans, for the rounding of the traversal (the steps `tx`, `ty` are computed in doubles and a cell grazed at a corner can be skipped), which no input I could build triggers; mutant "star walk removed from `BuildNear`" therefore survives, as does "star removed" in the old code. The cell reach is not redundant: `NearLists_AVertexAcrossARowBorderFromASource_...` puts a source just below a border between two rows and a vertex 1.4 tolerances above it (found by a first run: `GridBorderYForTests`), and compares every list with a scan of all sources.

## 3. The obligation this replaces (the InsertPiece overlap)

The plan in #2220 asked for a proof that two sources through both ends of a subsegment share its edge (overlapping collinear pieces share one constraint in `InsertPiece`), to conclude "clean ends, no hit". That claim is not needed and is not proved here: it has the tolerance exceptions of `InsertPiece` (`Near`, `Shortens`, the apex rule at an existing edge), under which a chain can pass both ends without carrying the edge. The rule above checks the condition itself, for the sources of the vertex lists, at both ends, per subsegment; so the proof is local and short. The price is that a vertex with many sources near it makes the per-call check as long as the old candidate loop, never longer by more than the list of the two ends.

## 4. Cost

- Per vertex: one grid query and one star walk (what the old call did for each end of each of its subsegments). A vertex has about 4 subsegments on `crossings` and 2 on `parcels`, so the per-call work of the scans (27 grid candidates and two star walks per call on `crossings`) drops to the per-vertex build plus a loop over the two lists (about 2 sources per vertex on `crossings`, about 8 on `parcels`, the sources of the constraints at the vertex).
- Worst case: the lists are subsets of what the old scans visit for the same vertices, so the work stays within the old work plus the per-call loop over the two lists (at most the number of sources near the ends). No step budget is needed: there is no quadratic term in the number of subsegments that the old scans lack.
- Memory: one `int` offset and length per vertex, one `int` stamp per source (a source is put into a list once: `stamp[s] == v + 1`, not a scan of the list built so far, which was quadratic in the length of a list, found in review), and the pool (the total of the list lengths, capped below 2^30 entries).

## 5. Where the tests look

Every case of `ConstrainedDelaunayMesh2FilterTests` (hashes pinned on master) runs with the certificate, and `FiltersOff_And_HashGrid_GiveTheSameResult` compares it with `NoCoverCertificate` (scans always); `ForceCoverFallback` makes the rule fail so that the scans run after it; the counters `WorkCoverSkipped`, `WorkCoverFallbacks`, `WorkNearBuilt`, `WorkNearEntries` fail on master (the members do not exist) and pin that a subsegment with no source near both ends skips. The mutants of each part of the rule are in the PR.
