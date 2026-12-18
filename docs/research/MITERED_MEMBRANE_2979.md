# The MiteredOffset "membrane" of #2979: what it is and what detects it

Lane P2 of [#2979](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2979), 2026-12-18. Diagnosis only: no library change.
Probes: branch `claude/p2-2979-membrane-probe`, commit `af7852f28` (`tests/geometry3Sharp.Tests/Membrane2979ProbeTests.cs`).
Numbers come from that commit or from earlier builds of the same measures, with identical counts where a case was rerun; the
ONO v1 row comes from commit `73cd88fc1`.

Structured probe printouts for all figures below are in #2979 comment 7836500772; the pre-registration, amendment and result
summary are comments 7823971858, 7833000086 and 7834238969. Context: P2 and P5 in `docs/design/MITERED_OFFSET_ALGORITHM.md`
(PR 3036, not yet on master) and [BOOLEAN_ALGORITHM.md](../design/BOOLEAN_ALGORITHM.md).

**Question.** What exactly is the "membrane" defect of the terrain block (`L = 900`, Outward `d = 2`)? Which measurable property of
the unrepaired and of the repaired output detects it without false positives or misses? Claim 2 says which part of this can be
tested.

**Runs.** Each case has three runs:
- **A**: the exact union, `SafeRounding` off, exact vertices.
- **B**: the default run, measured on the mesh handed to the distance check.
- **C**: a separate provenance run (`TrackFaceProvenance`), so its counts can differ from A.

```
G3_2979_GEN=real G3_2979M="terrain:900;terrain:300" G3_2979M_PROV=1 \
  dotnet test tests/geometry3Sharp.Tests -c Release -f net10.0 --filter "FullyQualifiedName~Membrane2979ProbeTests.Measure"
# Thingi10K: G3_2979M="stl:<file>:<fraction of diagonal>;..."; section 4: filter ...Membrane2979ProbeTests.MinimalCrack
```

## 1. Definition

**Geometric.** The membrane is a hair-thin void: a region outside the exact union, inside the offset band, reaching the input. Its
two walls are faces of two different convex pieces (a face prism and an edge wedge). In exact arithmetic these faces would be one
plane and cancel. At the main location they hinge on an input edge (section 5).

**Topological.**
- There are two opposite-facing result sheets whose projections overlap.
- Each sheet lies on or in front of the other's plane, so the region between them is exterior (class V).
- Model, not measured: the gap is 0 on the hinge and grows outwards. The probe measures one gap per pair.

At L=900 the membrane is **not** a zero-volume double sheet: no deep pair is coplanar (C = 0), and no pair shares vertex ids (KR
same-id = 0). It is **not** a fin: no deep pair is a slab (S = 0). It is a crack.

**Classification.** Two result triangles form a pair when all of these hold:
- they are opposite-facing: their exact normals point in opposite directions (negative dot product);
- all six corners are within the gap bound of the other plane, measured by exact signed offsets;
- their projected overlap is positive.

The overlap test is a double-precision clip, so it can report rounding-level areas; the count with overlap ≥ 1e-8 d² is given
alongside. The double box prefilter could miss gaps near the bound; the deep V gaps reported here are at most 8.27e-3 d
(#2979 comment 7836500772).

The offset signs give the class: V (all on or in front), S (all on or behind), C (all zero), X (mixed). **Depth** is the minimum
distance of the pair's corners to the input.

## 2. Claims

1. The membrane is a thin void (V) between a prism wall and a wedge face that should coincide. Run A holds 10 such pairs: 8 with
   overlap ≥ 1e-8 d², and 2 with rounding-level overlap (9.1e-13 and 4.5e-13 d², likely edge contacts). Their exact gaps are
   5.4e-15 to 1.0e-14 d, below one true IEEE 754 ulp at `x ≈ 0.88` (`2^-53` in work coordinates, about 2.8e-14 d; the probe prints
   `max|coordinate| · 2^-52 ≈ 5.0e-14 d`). They reach depth 0, and each pair touches a vertex below 0.9 d (#2979 comment
   7836500772).
2. **Detector M_DEEP:** the number of opposite-facing pairs with gap ≤ 1e-2 d, positive overlap and depth < 0.9 d (#2979 comments
   7833000086, 7836500772).
   - **Zero by construction where no vertex is below 0.9 d.** M_DEEP > 0 implies such a vertex, because depth uses the check's
     distance. The library refuses those (up to a 64-ulp slack). The 0 on the 24 successful runs (the L=300 canary and the Thingi
     sample) is therefore a consistency check. The one exception is 627441 A (open point 5).
   - **The informative result is the converse.** M_DEEP is positive on A of every case refused below 0.9 d (8 of 8), and on B of
     each of them whose B reached the check (7 of 7). It is 0 on the two A runs refused for degenerate triangles (49384, 39930).
   - **M_deep9** (gap ≤ 1e-9 d on A) separates the membrane from a second class of deep voids (claim 5), 10 against 0, in this
     sample. There is only one positive case. On B, the repair widens the membrane to 2.0e-6 to 8.4e-4 d, so the gap no longer
     separates the classes there.
3. The 543 and the "2" are two keys on the same output (section 3; #2979 comments 7823294672, 7836500772):
   - The 543 is the F8 key of `Membranes()` (on branch `claude/project-thread-p9dwx5`): 540 pairs not in the exact pair list
     (consistent with F8 collisions) plus 3 pairs of the void.
   - The "2" is the different-id subset of the bit-identical key (`ExactFinGap` on `claude/project-thread-p9dwx5`).
4. The stage is the offset construction (P2). Run A already contains the void, and the result gaps do not exceed the gaps of
   their operand faces. Rounding and repair widen the void; they do not create it.
5. The Thingi refusals below 0.9 d are a different class: gaps between two wedges at a vertex, with angles ≥ 1e-6 rad between the
   faces. M_DEEP detects them too.

## 3. Argument and reconciliation of 543 vs 2

Terrain block, `d = 2`, work frame; all lengths are relative to `d` (printouts in #2979 comment 7836500772; ONO v1 L=300 also
in 7833000086).

| Measure (L=900) | A exact (86,876 tris) | B repaired (27,034) | C provenance (95,658) | L=300 A / B |
|---|---|---|---|---|
| K8: F8 corner key (`Membranes()` on `claude/project-thread-p9dwx5`) | 543 | 3 | 375 | 0 / 0 |
| KR: corners bit-identical, same / different ids | 0 / 2 | 0 / 0 | 0 / 2 | 0 / 0 |
| vertices below 0.9 d | 5 | 5 | 5 | 0 / 0 |
| ONO v1 (pre-registered, double normals) | 758 | 1257 | 887 | 345 / 132 |
| M_DEEP (gap <= 1e-2 d) | 10 (V 10; 8 overlap >= 1e-8 d²) | 7 (V 6, X 1) | 10 | 0 / 0 |
| M_deep9 (gap <= 1e-9 d) | 10 | 0 | 10 | 0 / 0 |

- **The 543 (K8).** `Vector3d.ToString()` prints F8, which resolves about 2.6e-6 d in the work frame (scale 2^-9). Every smaller
  triangle collapses to one key, and two such triangles count as "opposite" whenever their sorted strings differ in order.
  Joined to the exact pair list (#2979 comment 7836500772), K8's pairs split into 540 not in the list (consistent with key
  collisions) and 3 deep pairs of the void.
- **The "2" (KR, `ExactFinGap` on `claude/project-thread-p9dwx5`).** The bit-identical key on the rounded corners gives 0 same-id
  and 2 different-id pairs. Their exact gaps are 2.1e-31 and 8.5e-29, absolute in the boolean's coordinates (#2979 comment
  7823294672). Whether they lie on the void is not established (open point 4).
- **The pre-registered measure failed its canary (#2979 comment 7833000086).**
  - ONO v1 took orientation from the double normals of rounded slivers, which flip, and its area threshold accepted micro-folds
    at needles. ONO v2 uses exact normals.
  - The void's sheets are not on `x = 0.87890625`: they are near-vertical walls through the boundary edge on that plane (exact
    normals within 0.002 rad of the x axis), so the pre-registered "on the line" criterion counted 0 (#2979 comment 7836500772).
- **Opposite overlap alone is not the defect.** The succeeding L=300 run has 214 ONO v2 pairs with gap ≤ 1e-2 d (A: V 74, S 99,
  C 8, X 33; #2979 comment 7836500772), all at depth ≥ 0.999 d. They are lips, slits and coplanar contacts of the outer surface.
  Depth separates them, because a correct mitered union has no boundary closer than d to the input.

**Real data** (#2979 comment 7836500772):
- Thingi10K seeded sample: `benchmarks/MeshMiteredOffsetThingi/thingi_offset.py plan <cases.jsonl> --count 16 --max-tris 3000
  --fractions 0.01 --modes Outward` (fixed seed `20261211`).
- The four #2640 models at 0.005.

| Set | Successful runs | M_DEEP on successes | Refused below 0.9 d | M_DEEP on those (A / B) | M_deep9 on A |
|---|---|---|---|---|---|
| 16 seeded models, 0.01 | 22 (11 A, 11 B) | 0 | 118921, 77938, 77940 | 76/76, 7/7, 11/11 | 0, 0, 0 |
| #2640 models, 0.005 | 0 | – | 206495, 118679, 697213, 1228190 | 23/22, 40/(B refused before the check), 10/9, 16/16 | 0, 0, 0, 0 |
| terrain L=300 | 2 (A, B) | 0 | – | – | – |
| terrain L=900 | 0 | – | A, B | 10/7 | 10 |

The 16-model set has 32 runs (#2979 comment 7836500772): 22 successes, 6 refusals below 0.9 d, 2 A runs with degenerate triangles
(49384, 39930) and 2 B runs refused by `RoundingNotClean` (118317, 118304; no B measurement).

In the provenance runs, every deep pair of the Thingi refusals is "Wedge vs Wedge" (#2979 comment 7836500772):

| Case | Deep pairs (run C) | Minimum gap | Angle between the operand faces (from opposite) |
|---|---|---|---|
| terrain L=900 | 10 | 5.4e-15 d | all < 1e-6 rad |
| 7 Thingi refusals | 7 to 69 each, 176 in total | 2.4e-6 d to 3.5e-3 d | 22 of 176 between 1e-6 and 1e-3 rad, the rest >= 1e-3 rad |

Run C is separate: for 118921 it has 69 deep pairs, where A and B have 76.

This gives two classes:
- **H (hinge crack, the #2979 membrane):** a prism wall against a wedge face, result gaps below one true ulp, angle below 1e-6 rad.
- **G (gap between wedges, the #2640 family):** a real dihedral gap that no corner piece covers.

## 4. Minimal procedural case

`MinimalCase` in the probe builds three convex solids in the terrain's work frame:
- an input block I, with the top face tilted (slope 0.002 in x) and the right wall on x = 0.87890625;
- the prism P of the top face, of height d along the double unit normal n;
- a hand-built mitered wedge W at the top-right edge (a, b).

P's right wall and W's left wall are the quad (a, b, b + d n, a + d n). W's copies of the two outer points are moved by single ulps.
The union of I, P and W is computed with `ExactMeshBoolean`, exact (A) and with default rounding (B) (#2979 comment 7836500772).

| W's outer wall points | Result | M_DEEP (A and B) | Class, gap |
|---|---|---|---|
| bit-identical to P's (control) | Success | 0 | – |
| +1 ulp in z (sub-ulp tilt about the hinge) | Success | 4 | V, 2.2e-19 d |
| +1 ulp in x (away from P) | Success | 4 | V, 2.8e-14 d |
| -1 ulp in x or in z (into P) | Success | 0 | (overlap, absorbed by the union) |

The sign of the deviation decides the outcome: tilted outwards, the wall leaves a void reaching the hinge; tilted inwards, the
pieces overlap and the union is correct. The boolean reports success throughout, because the crack is a faithful image of its
operands.

Limits:
- I is an operand, so every variant, the control included, has 8 to 10 vertices below 0.9 d. The 4-vs-0 difference therefore
  comes only from the pair condition.
- The case uses three solids, where the amendment predicted two.
- It shows that the boolean preserves such a crack, not that `MeshMiteredOffset` builds one.

## 5. Stage

The stage is the offset construction (P2). The evidence (#2979 comments 7818070559, 7836500772):

- **Run A contains it.** The 10 deep V pairs and the 5 vertices below 0.9 d are present without repair. Comment 7818070559 showed
  the same vertices in every on/off combination of `SafeRounding` and `SimplifyFlatRegions`.
- **The result gaps are bounded by the operand gaps.** In run C every deep pair maps to one prism face and one wedge face, at an
  angle below 1e-6 rad. A result piece lies in its operand's plane, so its gap is at most the **operand gap** (the symmetric
  maximum over all 6 corner-to-other-plane offsets across both operand triangles). By contrast, the **plane fit** below measures
  the maximum distance of the combined operand vertices (`U+W`) from one well-conditioned plane through three of them.

  | Location | Operand gap (both planes) | Result gaps | Plane fit of `U+W` (one plane) |
  |---|---|---|---|
  | 1 | 5.67e-15 d | 5.40e-15 to 5.67e-15 d | 6.7e-15 d (6 points) |
  | 2 | 1.42e-13 d (~5 true ulps) | 6.5e-15 and 1.0e-14 d | 1.4e-14 d (5 points) |

  Two operand pairs (one at each location) are X as whole triangles; the result pieces cut from them are V.
- **The two pieces realise the same plane differently.**
  - At location 1, the prism walls and the wedge faces share the two hinge points (the input edge) bit for bit. Their outer
    points differ by 7.3e-6 d and 6.8e-5 d (1.5e8 and 1.4e9 probe ulps; 2.6e8 and 2.4e9 true ulps), yet all 6 points have a plane
    fit of 6.7e-15 d. These are different points, not rounded copies.
  - Each set of double points rounds off the ideal plane on its own, so the realised planes hinge on the edge with a sub-ulp
    tilt. A 1 ulp move in the minimal case reproduces this, together with its sign rule.
  - At location 2 the faces share one point. The other wedge points lie 4.4e-5 d and 1.99 d from the nearest prism point, and the
    5 combined points have a plane fit of 1.4e-14 d.
- **Repair widens, it does not create.** B has 7 deep pairs at the same depths as A (0, 0.0335 and 0.6638 d), with gaps of 2.0e-6
  to 8.4e-4 d, and 5 vertices below 0.9 d. No pair-by-pair correspondence between A and B was computed.

## 6. Open points

1. **Shallow cracks.** A crack whose lower part is covered by a third piece stays above 0.9 d. M_DEEP misses it by design, and it
   looks like the benign outer-surface pairs (214 at L=300). **Open.**
2. **H vs G on repaired output.** On B the gap ranges overlap: H 2.0e-6 to 8.4e-4 d, G 2.4e-6 to 8.3e-3 d. Separating them needs
   run A (M_deep9) or the provenance angle. **Accepted** (a diagnosis tool, not a runtime check).
3. **Sample size.** The sample is one terrain function, distances 0.01 and 0.005, and 16 + 4 models. There is one H case with two
   locations, so M_deep9's separation rests on one positive case. **Accepted** (named in the pre-registration).
4. **KR's 2 pairs.** Their location relative to the crack was not measured. **Open.**
5. **627441 A.** It succeeds with one exact vertex below 0.9 d, M_DEEP = 0, and B has none. Either a later stage removes the
   vertex, or M_DEEP misses a case without overlap. **Open.**
6. **Predictions of the amendment (#2979 comment 7833000086).** **Addressed.**
   - Thingi successes give 0: held, by construction.
   - The #2640 refusals are positive: held (4 of 4). "All V" failed: there are some X pairs (2 of 23, 6 of 40, 4 of 10, 4 of 16;
     #2979 comment 7836500772).
   - The minimal case: held, with three solids and a hand-built wedge.
   - Hinge-only sharing: held at one of two locations.
7. **Which code path builds the wedge's outer points differently from the prism's.** Candidates are wedge clipping, the miter and
   the canonical order. This belongs to a fix lane. **Open.**
