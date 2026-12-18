# The MiteredOffset "membrane" of #2979: what it is and what detects it

Lane P2 of [#2979](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2979), 2026-12-18. Diagnosis only: no library change.
Probes are on the probe branch `claude/p2-2979-membrane-probe` (commit `af7852f28`, `tests/geometry3Sharp.Tests/Membrane2979ProbeTests.cs`).
Every number below comes from that commit. The pre-registration and its amendment are #2979 comments 7823971858 and 7833000086.
Context: P2 and P5 in `docs/design/MITERED_OFFSET_ALGORITHM.md` (PR 3036, not yet on master) and
[BOOLEAN_ALGORITHM.md](../design/BOOLEAN_ALGORITHM.md).

**Question.** What exactly is the "membrane" defect of the terrain block (`L = 900`, Outward `d = 2`)? Which measurable property of
the unrepaired and of the repaired output detects it without false positives or misses? Section 2 says which part of this can be
tested: on successful runs, a zero count holds by construction.

**Runs.** Each case has three runs:

- **A**: the exact union with `SafeRounding` off and exact vertices.
- **B**: the default run, measured on the result handed to the distance check.
- **C**: a provenance run with `TrackFaceProvenance`. It is a separate run, so its counts can differ from A.

Commands (the env variables select the cases; without them the test does nothing):

```
G3_2979_GEN=real G3_2979M="terrain:900;terrain:300" G3_2979M_PROV=1 \
  dotnet test tests/geometry3Sharp.Tests -c Release -f net10.0 --filter "FullyQualifiedName~Membrane2979ProbeTests.Measure"
G3_2979M="stl:<file>:0.01;..." ...                     # Thingi10K models, distance as a fraction of the diagonal
dotnet test ... --filter "FullyQualifiedName~Membrane2979ProbeTests.MinimalCrack"   # section 4
```

## 1. Definition

**Geometric.** The membrane is a hair-thin void: a region outside the exact union, inside the offset band. It is hinged on an input
edge. Its two walls are faces of two different convex pieces (a face prism and an edge wedge). In exact arithmetic these two faces
should be the same plane and cancel.

**Topological.**
- Two result sheets that face away from each other.
- Their projections overlap.
- Each sheet lies on or in front of the other's plane, so the region between them is exterior (class V below).
- Model, not measured: the gap is 0 on the hinge and grows outwards (the probe measures one gap per pair).

At L=900 the membrane is **not** a zero-volume double sheet: no deep pair is exactly coplanar (C = 0), and no pair has the same
vertex ids (KR same-id count = 0). It is **not** a fin either: there is no slab or fold (S = 0 among the deep pairs). It is an
opposite-facing near-coplanar overlap with exterior between the sheets: a crack.

**Classification used here.** Two result triangles form a pair when all of these hold:
- they face away from each other: the dot product of their exact normals (from the exact vertices) is negative;
- every one of the six corners is within the gap bound of the other plane, using exact signed offsets;
- their projected overlap is positive. This is a double-precision clip, so edge contacts can give a rounding-level area; the
  count with overlap at least 1e-8 d² is given next to it. (The double box prefilter could miss gaps near the bound; the deep
  gaps here are at most 8.3e-3 d.)

The signs of the six offsets give the class: V (all on or in front), S (all on or behind), C (all zero), X (mixed). The **depth** of
a pair is the minimum distance of its corners to the input.

## 2. Claims

1. The membrane of #2979 is a thin void (V) between a prism wall and a wedge face that should coincide. The exact union holds 10
   such pairs: 8 with overlap at least 1e-8 d², and 2 edge contacts (overlap 9.1e-13 and 4.5e-13 d²). Their exact gaps are
   5.4e-15 d to 1.0e-14 d, below one ulp of the coordinates (about 5e-14 d). The probe's "ulp" is max|coordinate|·2^-52, which is
   1 to 2 true ulps. They reach the input (depth 0), and each of the 10 pairs touches a vertex below 0.9 d.
2. **Detector M_DEEP:** the number of opposite-facing pairs with gap at most 1e-2 d, positive overlap and depth below 0.9 d.
   - **By construction**, M_DEEP > 0 implies a vertex below 0.9 d: depth uses the same distance to the input as the check. The
     library refuses a result when a vertex is below 0.9 d (less a 64-ulp slack), so a successful B always has M_DEEP = 0. The 0 on
     the 24 successful runs (the L=300 canary and the Thingi sample) is a consistency check, not a false-positive test.
   - The informative result is the converse. M_DEEP is positive on A of every case refused below 0.9 d (8 of 8), and on B of every
     one of them whose B run reached the check (7 of 7). One case contradicts the converse (627441, open point 5).
   - M_DEEP is 0 on the two A runs refused for other reasons (degenerate triangles: 49384, 39930).
   - In this sample, the restriction to gaps at most 1e-9 d (M_deep9) on A separates the #2979 membrane from a second class of deep
     thin voids (claim 5): 10 against 0. There is only one positive case.
   - On B, the repair widens the membrane to 2.0e-6 to 8.4e-4 d, so the gap alone no longer separates the two classes there.
3. The old numbers are two keys applied to the same output (section 3). The 543 is the F8 key of the old `Membranes()` on the
   unrepaired L=900 result. 540 of those pairs are not in the exact pair list, which is consistent with F8 key collisions; 3 are
   pairs of the void. The "2" is the different-id subset of the bit-identical key.
4. The stage is the offset construction (P2). Run A already contains the void. The result gaps do not exceed the gap of the
   operand faces they come from, so the exact union adds no gap. Rounding and repair widen the void; they do not create it.
5. The Thingi refusals below 0.9 d are a related but different class: thin gaps between two wedges at a vertex, with real angles
   of 1e-6 rad and more between the faces. M_DEEP detects them too.

## 3. Argument and reconciliation of 543 vs 2

Terrain block, `d = 2`, measured in the work frame (all lengths relative to `d`).

| Measure (L=900) | A exact (86,876 tris) | B repaired (27,034) | C provenance (95,658) | L=300 A / B |
|---|---|---|---|---|
| K8: corners equal printed with F8 (old `Membranes()`) | 543 | 3 | 375 | 0 / 0 |
| KR: corners bit-identical, same / different ids | 0 / 2 | 0 / 0 | 0 / 2 | 0 / 0 |
| vertices below 0.9 d | 5 | 5 | 5 | 0 / 0 |
| ONO v1 (pre-registered, double normals) | 758 | 1257 | 887 | 345 / 132 |
| M_DEEP (gap <= 1e-2 d) | 10 (V 10; 8 overlap >= 1e-8 d²) | 7 (V 6, X 1) | 10 | 0 / 0 |
| M_deep9 (gap <= 1e-9 d) | 10 | 0 | 10 | 0 / 0 |

- **The 543 (K8).** `Vector3d.ToString()` prints with F8. In the work frame (scale 2^-9) F8 resolves about 2.6e-6 d, so every triangle
  smaller than that collapses to one key. Two such triangles count as "opposite" whenever the order of their sorted strings
  differs. Joining K8's pairs to the exact pair list gives two groups:
  - 540 pairs that are not in the exact pair list (consistent with key collisions);
  - 3 pairs of the deep void.
- **The "2" (KR, `ExactFinGap`).** KR uses the bit-identical key on the rounded corners. It counts 0 same-id pairs and 2
  different-id pairs. Their exact gaps are 2e-31 and 8e-29, absolute distances in the boolean's coordinates as printed in #2979.
  Whether these two pairs lie on the void is not established (open point 4).
- **The pre-registered measure failed its canary.** ONO v1 decided orientation with double normals of rounded slivers, and those
  normals flip. Its relative area threshold also accepted micro-folds at needles. ONO v2 uses exact normals.
- **Opposite overlap alone is not the defect.** Even on the succeeding L=300 run, ONO v2 finds 214 pairs with gap at most 1e-2 d
  (A: V 74, S 99, C 8, X 33). None of them reaches below 0.9 d (all have depth >= 0.999 d): these are lips, slits and coplanar
  contacts of the outer offset surface. Depth separates them, because a correct mitered union has no boundary closer than d to the
  input.
- **What ONO v1 missed.** At L=900 the void's sheets are not on the plane x = 0.87890625 itself. They are the near-vertical wall
  faces through the boundary edge that lies on that plane (exact normals within 0.002 rad of the x axis). The pre-registered "on
  the line" criterion therefore counted 0.

**Real data:** Thingi10K, seeded sample `thingi_offset.py plan <cases.jsonl> --count 16 --max-tris 3000 --fractions 0.01 --modes
Outward`, plus the #2640 models at 0.005. The script's seed is fixed (20261211), so the sample is reproducible.

| Set | Successful runs | M_DEEP on successes | Refused below 0.9 d | M_DEEP on those (A / B) | M_deep9 on A |
|---|---|---|---|---|---|
| 16 seeded models, 0.01 | 22 (11 A, 11 B) | 0 | 118921, 77938, 77940 | 76/76, 7/7, 11/11 | 0, 0, 0 |
| #2640 models, 0.005 | 0 | – | 206495, 118679, 697213, 1228190 | 23/22, 40/(B refused before the check), 10/9, 16/16 | 0, 0, 0, 0 |
| terrain L=300 | 2 (A, B) | 0 | – | – | – |
| terrain L=900 | 0 | – | A, B | 10/7 | 10 |

The 32 runs of the 16-model set are 22 successes, 6 refusals below 0.9 d, 2 A runs refused for degenerate triangles (49384,
39930) and 2 B runs refused by `RoundingNotClean` (118317, 118304; no B measurement).

In the provenance runs, every deep pair of the Thingi refusals is "Wedge vs Wedge":

| Case | Deep pairs (run C) | Minimum gap | Angle between the operand faces (from opposite) |
|---|---|---|---|
| terrain L=900 | 10 | 5.4e-15 d | all < 1e-6 rad |
| 7 Thingi refusals | 7 to 69 each, 176 in total | 2.4e-6 d to 3.5e-3 d | 22 of 176 between 1e-6 and 1e-3 rad, the rest >= 1e-3 rad |

Run C is a separate run: for 118921 it has 69 deep pairs, while A and B have 76.

The two classes are therefore:
- **H (hinge crack, the #2979 membrane):** a prism wall and a wedge face, with result gaps below one ulp, angle below 1e-6 rad.
- **G (gap between wedges, the #2640 family):** a real dihedral gap that no corner piece covers.

## 4. Minimal procedural case

The case uses three convex solids in the terrain's work frame (`MinimalCase` in the probe):
- an input block I whose top face is tilted (slope 0.002 in x) and whose right wall is the plane x = 0.87890625;
- the prism P of the top face (height d along the double unit normal n);
- the mitered wedge W at the top-right edge (a, b), built by hand (hand miter apex), not by `MeshMiteredOffset`.

P's right wall and W's left wall are the quad (a, b, b + d n, a + d n). W's copies of the two outer points are moved by single ulps.
The test computes the union of I, P and W with `ExactMeshBoolean`, once exact (A) and once with the default rounding (B).

| W's outer wall points | Result | M_DEEP (A and B) | Class, gap |
|---|---|---|---|
| bit-identical to P's (control) | Success | 0 | – |
| +1 ulp in z (sub-ulp tilt about the hinge) | Success | 4 | V, 2.2e-19 d |
| +1 ulp in x (away from P) | Success | 4 | V, 2.8e-14 d |
| -1 ulp in x or in z (into P) | Success | 0 | (overlap, absorbed by the union) |

The measure detects the case, and it is 0 on the control and on the overlapping variants. The sign of the deviation decides the
outcome: tilted outwards, the wall leaves a void that reaches the hinge (depth 0); tilted inwards, the pieces overlap and the union
is correct. The boolean reports success in every variant, because the crack is a faithful image of its operands.

Three limits apply:
- I is an operand, so every variant, the control included, has 8 to 10 result vertices below 0.9 d. The 4-vs-0 difference comes
  from the opposite-facing pair condition alone; the depth condition is not exercised.
- The case uses three solids, while the amendment predicted "a union of two convex pieces".
- It shows that the boolean preserves such a crack, not that `MeshMiteredOffset` produces it.

## 5. Stage

The stage is the offset construction (P2). The evidence:

- **Run A contains it.** With `SafeRounding` off and exact vertices, the 10 deep V pairs and the 5 vertices below 0.9 d are already
  present. The issue thread showed the same vertices with `SafeRounding` and `SimplifyFlatRegions` in every on/off combination.
- **The result gaps do not exceed the operand gaps.** In run C every deep pair maps to one prism face and one wedge face, with an
  angle between them below 1e-6 rad. The operand gap is the largest offset over the whole operand triangle, so it bounds the gap of
  the smaller result piece:
  - location 1: operand gap 5.67e-15 d, result gaps 5.40e-15 d to 5.67e-15 d;
  - location 2: operand gap 1.42e-13 d (above one ulp), result gaps 6.5e-15 d and 1.0e-14 d.

  The exact union adds no gap. Some operand pairs (one at location 1, the one at location 2) have corners on both sides of each
  other's plane (X as whole triangles); the result pieces cut from them are V.
- **The two pieces realise the same plane differently.** At location 1 (two prism faces, two wedge faces) the prism wall and the
  wedge face share the two hinge points (the input edge) bit for bit, but not their outer points. The wedge's outer points lie in
  the same plane (all 6 points within 6.7e-15 d of one plane), 7.3e-6 d and 6.8e-5 d from the prism's: 1e8 to 1e9 ulp, so they
  are different points, not rounded copies. Each set of double points carries its own sub-ulp rounding off the ideal plane, so the
  two realised planes hinge on the shared edge with a sub-ulp tilt. In the minimal case, a 1 ulp move of the outer points
  reproduces this and its sign rule. At location 2 the faces share only one point bit for bit (the other wedge points lie 4.4e-5 d
  and 1.99 d from the nearest prism point); all 5 points lie within 1.4e-14 d of one plane.
- **Repair widens, it does not create.** B has 7 deep pairs at the same depths as A (0, 0.0335 and 0.6638 d), with gaps from
  2.0e-6 d to 8.4e-4 d. B also has 5 vertices below 0.9 d. A pair-by-pair correspondence between A and B was not computed.

## 6. Open points

1. **Shallow cracks.** A crack whose lower part is covered by a third piece would stay above 0.9 d. M_DEEP misses it by design,
   and it cannot be told apart from the benign outer-surface pairs (214 at L=300). **Open.**
2. **Class H vs G on repaired output.** On B the gaps overlap (H 2.0e-6 to 8.4e-4 d, G 2.4e-6 to 8e-3 d). Telling them apart needs
   run A (M_deep9) or the provenance angle. **Accepted** (diagnosis tool, not a runtime check).
3. **Sample size.** One terrain function, distances 0.01 and 0.005, 16 + 4 models. Only one H case exists, with two locations,
   so M_deep9's separation rests on one positive case. **Accepted**, named in the pre-registration.
4. **KR's 2 pairs.** Their location relative to the crack was not measured. **Open.**
5. **627441, A:** one exact result vertex below 0.9 d, with M_DEEP = 0. The run itself succeeds and B has none. It is either a
   vertex that a later stage removes or a miss of M_DEEP without overlap. **Open.**
6. **Predictions of the amendment.**
   - Thingi successes give M_DEEP = 0: held, but by construction (claim 2).
   - The #2640 refusals give M_DEEP > 0: held (4 of 4). Their deep pairs are mostly V, with some X (2 of 23, 6 of 40, 4 of 10,
     4 of 16), so "all V" failed as stated.
   - The minimal case: held, with three solids instead of two and a hand-built wedge (section 4).
   - Stage, prism wall vs wedge face sharing only the hinge points: held at one of two locations (location 2 shares one point).
   **Addressed.**
7. **Which code path builds the wedge's outer points differently from the prism's.** Wedge clipping, the miter, or the canonical
   order are candidates; this belongs to a fix lane. **Open.**
