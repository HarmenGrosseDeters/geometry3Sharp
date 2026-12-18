# The MiteredOffset "membrane" of #2979: what it is and what detects it

Lane P2 of [#2979](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2979), 2026-12-18. Diagnosis only: no library change.
Probes are on the probe branch `claude/p2-2979-membrane-probe` (commit `af7852f28`, `tests/geometry3Sharp.Tests/Membrane2979ProbeTests.cs`).
The pre-registration and its amendment are #2979 comments 7823971858 and 7833000086. Context: P2 and P5 in
`docs/design/MITERED_OFFSET_ALGORITHM.md` (PR 3036, not yet on master) and
[BOOLEAN_ALGORITHM.md](../design/BOOLEAN_ALGORITHM.md).

**Question.** What exactly is the "membrane" defect of the terrain block (`L = 900`, Outward `d = 2`)? Which measurable property of
the unrepaired and of the repaired output detects it without false positives or misses?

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

**Geometric.** The membrane is a hair-thin void: a region outside the exact union, inside the offset band. It has the shape of a wedge
hinged on an input edge. Its two walls are faces of two different convex pieces (a face prism and an edge wedge). In exact
arithmetic these two faces should be the same plane and cancel.

**Topological.**
- Two result sheets, oriented opposite each other.
- Their projections overlap.
- Each sheet lies on or in front of the other's plane, so the region between them is exterior (class V below).
- They meet only along the hinge, where the gap is 0. The gap grows to its largest value at the outer offset surface.

So the membrane is **not** a zero-volume double sheet: no result pair is exactly coplanar (C = 0), and no pair has the same vertex
ids (KR same-id count = 0). It is **not** a fin either: there is no slab or fold (S = 0 among the deep pairs). It is an opposite
near-coplanar overlap with exterior between the sheets: a crack.

**Classification used here.** Two result triangles form a pair when all of these hold:
- the sign of the dot product of their exact normals is negative (exact normals from the exact vertices);
- every one of the six corners is within the gap bound of the other plane, using exact signed offsets;
- their projected overlap is positive.

The signs of the six offsets give the class: V (all on or in front), S (all on or behind), C (all zero), X (mixed). The **depth** of
a pair is the minimum distance of its corners to the input.

## 2. Claims

1. The membrane of #2979 is a thin void (V) between a prism wall and a wedge face that should coincide. The exact union holds 10
   such pairs, with exact gaps from 5.4e-15 d to 1.0e-14 d (below one ulp of the coordinates, about 5e-14 d). They reach the
   input (depth 0) and touch all 5 vertices below 0.9 d.
2. **Detector M_DEEP:** the number of exactly opposite pairs with gap at most 1e-2 d, positive overlap and depth below 0.9 d. Results:
   - Positive on A of every case refused below 0.9 d (7 of 7), and on B of the 6 of them whose B run reached the distance check.
   - 0 on every succeeding run (24 of 24: the L=300 canary and the Thingi sample), and 0 on the two A runs refused for other reasons (degenerate triangles: 49384, 39930).
   - On A, the restriction to gaps at most 1e-9 d (M_deep9) separates the #2979 membrane from a second class of deep thin voids
     (claim 5) without overlap: 10 against 0.
   - On B, the repair widens the membrane to 2.0e-6 to 8.4e-4 d, so the gap alone no longer separates the two classes there.
3. The old numbers are two keys applied to the same output (section 3). The 543 is the F8 key of the old `Membranes()` on the
   unrepaired L=900 result; 540 of those pairs are key collisions and 3 are pairs of the void. The "2" is the different-id subset of
   the bit-identical key.
4. The stage is the offset construction (P2). Run A already contains the void, and the exact union reproduces exactly the gap
   that is already present between the two operand faces. Rounding and repair widen the void; they do not create it.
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
| M_DEEP (gap <= 1e-2 d) | 10 (V 10) | 7 (V 6, X 1) | 10 | 0 / 0 |
| M_deep9 (gap <= 1e-9 d) | 10 | 0 | 10 | 0 / 0 |

- **The 543 (K8).** `Vector3d.ToString()` prints with F8. In the work frame (scale 2^-9) F8 resolves about 2.6e-6 d, so every triangle
  smaller than that collapses to one key. Two such triangles count as "opposite" whenever the order of their sorted strings
  differs. Joining K8's pairs to the exact pair list gives two groups:
  - 540 pairs that are not an exactly opposite overlap at all (key collisions);
  - 3 pairs of the deep void.
- **The "2" (KR, `ExactFinGap`).** KR uses the bit-identical key on the rounded corners. It counts 0 same-id pairs and 2
  different-id pairs; their exact gaps are 2e-31 and 8e-29 (#2979). Whether these two pairs lie on the void is not established
  (open point 4).
- **The pre-registered measure failed its canary.** ONO v1 decided orientation with double normals of rounded slivers, and those
  normals flip. Its relative area threshold also accepted micro-folds at needles. ONO v2 uses exact normals.
- **Opposite overlap alone is not the defect.** Even on the succeeding L=300 run, ONO v2 finds 214 pairs with gap at most 1e-2 d.
  They are V, S and X pairs, and none of them reaches below 0.9 d (the 182 pairs within 1e-3 d all have depth >= 0.999 d): lips
  and slits of the outer offset surface. Depth separates them, because a correct mitered union has no boundary closer than d to
  the input.
- **What ONO v1 missed.** At L=900 the void's sheets are not on the plane x = 0.87890625 itself. They are the near-vertical wall
  faces through the boundary edge that lies on that plane (exact normals within 0.002 rad of the x axis). The pre-registered "on
  the line" criterion therefore counted 0.

**Real data** (Thingi10K, seeded sample `thingi_offset.py plan --count 16 --max-tris 3000 --fractions 0.01 --modes Outward`, plus the
#2640 models at 0.005):

| Set | Runs that succeed (A + B) | M_DEEP on successes | Refused below 0.9 d | M_DEEP on those (A / B) | M_deep9 on A |
|---|---|---|---|---|---|
| 16 seeded models, 0.01 | 11 + 11 | 0 | 118921, 77938, 77940 | 76/76, 7/7, 11/11 | 0, 0, 0 |
| #2640 models, 0.005 | 0 | – | 206495, 118679, 697213 | 23/22, 40/(B refused before the check), 10/9 | 0, 0, 0 |
| terrain L=300 / L=900 | 2 + 0 | 0 | L=900 | 10/7 | 10 |

The model 1228190 was killed twice during the probe run (memory, not diagnosed) and gave no result. In the provenance runs,
every deep pair of the Thingi refusals is "Wedge vs Wedge":

| Case | Deep pairs | Minimum gap | Angle between the operand faces (from opposite) |
|---|---|---|---|
| terrain L=900 | 10 | 5.4e-15 d | all < 1e-6 rad |
| 6 Thingi refusals | 7 to 69 each | 2.4e-6 d to 3.5e-3 d | 22 of 160 between 1e-6 and 1e-3 rad, the rest >= 1e-3 rad |

The two classes are therefore:
- **H (hinge crack, the #2979 membrane):** a prism wall and a wedge face, within one ulp, angle below 1e-6 rad.
- **G (gap between wedges, the #2640 family):** a real dihedral gap that no corner piece covers.

## 4. Minimal procedural case

The case uses three convex solids in the terrain's work frame (`MinimalCase` in the probe):
- an input block I whose top face is tilted (slope 0.002 in x) and whose right wall is the plane x = 0.87890625;
- the prism P of the top face (height d along the double unit normal n);
- the mitered wedge W at the top-right edge (a, b).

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

## 5. Stage

The stage is the offset construction (P2). The evidence:

- **Run A contains it.** With `SafeRounding` off and exact vertices, the 10 deep V pairs and the 5 vertices below 0.9 d are already
  present. The issue thread showed the same vertices with `SafeRounding` and `SimplifyFlatRegions` in every on/off combination.
- **The operand gap equals the result gap.** In run C every deep pair maps to one prism face and one wedge face. The exact gap
  between those two operand faces is 5.67e-15 d (and 1.4e-13 d for the second location), the same as the gap of the result pair.
  The angle between the faces is below 1e-6 rad. The exact union adds nothing.
- **The two pieces realise the same plane differently.** The prism wall and the wedge face share the two hinge points (the input
  edge) bit for bit, but not their outer points. The wedge's outer points lie elsewhere in the same plane, 7e-6 d to 7e-5 d from
  the prism's (about 1e8 ulp: different points, not rounded copies). Each set of double points carries its own sub-ulp rounding off
  the ideal plane, so the two realised planes hinge on the shared edge with a sub-ulp tilt. In the minimal case, a 1 ulp move of
  the outer points reproduces this and its sign rule.
- **Repair widens, it does not create.** On B the same pairs have gaps of 2.0e-6 to 8.4e-4 d, and the 5 vertices are unchanged.

## 6. Open points

1. **Shallow cracks.** A crack whose lower part is covered by a third piece would stay above 0.9 d. M_DEEP misses it by design,
   and it cannot be told apart from the benign outer-surface pairs (214 at L=300). **Open.**
2. **Class H vs G on repaired output.** On B the gaps overlap (H 2.0e-6 to 8.4e-4 d, G 2.4e-6 to 8e-3 d). Telling them apart needs
   run A (M_deep9) or the provenance angle. **Accepted** (diagnosis tool, not a runtime check).
3. **Sample size.** One terrain function, distances 0.01 and 0.005, 16 + 4 models (1228190 gave no result). Only one H case exists,
   with two locations. **Accepted**, named in the pre-registration.
4. **KR's 2 pairs.** Their location relative to the crack was not measured. **Open.**
5. **627441, A:** one exact result vertex below 0.9 d, with M_DEEP = 0. The run itself succeeds and B has none. It is either a
   vertex that a later stage removes or a miss of M_DEEP without overlap. **Open.**
6. **Predictions of the amendment.**
   - Thingi successes give M_DEEP = 0: held.
   - The #2640 refusals give M_DEEP > 0: held. Their deep pairs are mostly V, with some X (2 of 23, 6 of 40, 4 of 10), so "all V"
     failed as stated.
   - The minimal case: held.
   - Stage, prism wall vs wedge face sharing only the hinge points: held.
   **Addressed.**
7. **Which code path builds the wedge's outer points differently from the prism's.** Wedge clipping, the miter, or the canonical
   order are candidates; this belongs to a fix lane. **Open.**
