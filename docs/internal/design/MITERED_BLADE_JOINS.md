# Mitered offset: the joins at blades (#2062)

A blade is an edge whose two faces almost fold back onto each other: the tip of a thin wedge, the rim of a thin sheet, a knife edge. Its miter is longer than `MiterLimit`,
so its wedge ends in a bevel. This note says how `MeshMiteredOffset` builds the pieces there, and proves that they leave no gap (up to the limits in section 7). Code: `is_blade`, `blade_rim_direction`,
`blade_bevel_point`, `blade_bevel_slide`, `back_stop_cuts_vertex_cone`, `has_two_bevels`, `cut_blade_tips` in `mesh_ops/MeshMiteredOffset.cs`.

## 1. What went wrong

The offset is the union of the solid with one prism per face, one wedge per convex edge and one corner per vertex. At a blade three of these were wrong or missing:

1. **Wedge turned away.** The bevel direction of a wedge was `(n1 + n2) / |n1 + n2|`. With nearly opposite normals this sum is tiny. A normal averaged over a patch of nearly coplanar
   faces is not exactly perpendicular to the edge, and this tilt (up to 1.4e-5 rad) then decides the direction of the sum. The bevel no longer pointed out of the blade.
2. **Corner cut by its back stop.** The back stop (`-axis . x <= 0.01 d`, less at short edges) keeps a shallow corner from growing a spike backwards. Its axis is the mean of the face normals,
   which at a blade can point anywhere, also so that the plane cuts away what the corner has to cover.
3. **Corner dropped.** A corner that reached its clipping box, or that had only two distinct face normals, was not built at all.

Each leaves a gap down to the input. The offset was refused, by the distance check or as a thin blade; a few gaps between 0.95 d and 1 d passed as `Success`.

## 2. What a corner has to cover

Units: `d = 1`, the vertex `v` is the origin. Let `e` be the unit directions of the edges at `v`, and

- `V = { x : e . x <= 0 for every edge direction e }`, the cone of the vertex,
- `B` the closed ball of radius 1.

**Lemma 1.** If `v` is a nearest input point of `x` and `|x| <= 1`, then `x` lies in `V` and in `B`.
Proof: if `e . x > 0`, the point `t e` of that edge is nearer to `x` than `v` for small `t > 0`, since `|x - t e|^2 = |x|^2 - 2 t (e . x) + t^2`.

A point whose nearest input point lies inside a face or an edge is covered by the prism or the wedge there (section 4). So the corner has one duty: contain `V ∩ B`, apart from what lies in the solid.

**Lemma 2.** A half space `{ n . x <= r }` with `|n| = 1` and `r >= 1` contains `B`. A half space `{ e . x <= r }` with an edge direction `e` and `r >= 0` contains `V`.
Proof: `n . x <= |x| <= 1 <= r`; and `e . x <= 0 <= r` by the definition of `V`.

**Theorem.** A corner that is an intersection of any number of half spaces of these two kinds contains `V ∩ B`.
Proof: each of them contains it.

The theorem names no blade and does not count them, so a vertex with several blades needs no argument of its own. The planes of a corner:

| plane | kind | why |
|---|---|---|
| offset plane of a face, partner plane | ball | distance 1 |
| bevel of a wedge | ball | distance `MiterLimit >= 1` |
| cut of a tip (`cut_tips`) | ball | unit direction of the tip, distance `MiterLimit >= 1` |
| offset plane of the face across an edge (`ridge_plane_across`, #2363) | ball | the vertex lies below that face, so the plane is at least 1 away |
| offset plane on the far side of a wall (`wall_plane_across`, `DoubleSided`) | ball | distance 1 beyond the vertex or more |
| rim plane across a face (`rim_plane_across`, `DoubleSided`) | ball | moved out to distance 1 at a blade, see below |
| clipping box | ball | half width above 1 |
| edge plane | cone | right side 0 to 0.02, or relaxed further |
| back stop | neither | section 3 |

So a corner that is too long never has to be dropped, it can always be cut. This is the "square join" of the 2D polygon offsets, one dimension higher.

The rim plane of a face whose far edge is a boundary edge goes through that edge, which may be nearer than `d`. For an ordinary corner this is meant: the sheet ends flush. But it is the plane of the whole line of the
edge, and beside the edge it cuts away points that nothing else covers (seen: a gap down to 0.33 d, up to 2 d away from the rim). Such corners were dropped before, and the offset was mostly refused. So at a blade the plane is moved
out to `d`; the corner piece can reach past that plane by less than `d` there (the wedges of the blade edges keep their own reach, as before).

A shifted plane of a merged patch (`PatchPlanes`) is not exactly at distance 1 from the vertex: it holds the faces of the patch only within its spread. The error is that of the prism next to it,
at most about 1e-3 d by the acceptance rule of the shift, in practice the spread of the patch; it exists with and without blades.

## 3. The back stop

**Lemma 3.** `{ -axis . x <= r }`, `r >= 0`, contains `V` exactly if `axis . x >= 0` on `V`, that is if `axis` is a combination of the reversed edge directions with factors of at least 0.
Proof: `V` is a cone, so `-axis . x` is bounded on it only if it is never positive. The second form is Farkas' lemma.

At an ordinary convex corner this holds. At a blade it is tested: `back_stop_cuts_vertex_cone` clips the box `[-1, 1]^3`, which contains `B`, to `V` and looks for a vertex with `-axis . x > r / 10`. Where
one exists the back stop is left out. The tolerance is safe: a linear function on a convex polyhedron has its extremes at vertices, so without such a vertex the back stop
`-axis . x <= r` spares all of `V ∩ B`.

Without the back stop the corner can reach backwards, into or through the thin part. It is then cut at `MiterLimit` like every other tip, so it stays as near as the miter of the blade itself.
In `DoubleSided` the cut of #2363 at the natural miter of the corner is applied as well; it is never nearer than `d`, so coverage holds, and the shell can be smaller there than `Outward` minus `Inward`.

## 4. The wedge

The wedge of an edge has to cover the points within 1 of the edge whose nearest input point lies on it. Across the edge these lie in the sector between `n1` and `n2` on the outer side, which is narrower
than 180 degrees at a convex edge. The profile of the wedge is a convex polygon: the edge, the points `n1` and `n2`, and the two points where the offset planes meet the bevel plane `rim . x = M`,
`M = MiterLimit >= 1`. If `n1`, `n2` and `rim` are perpendicular to the edge and `rim` has the same angle to both normals, two of its sides lie on the rays that bound the sector, and the three others on lines at distance 1, `M`
and 1. By the argument of Lemma 2 the profile contains the part of `B` in the sector.

`blade_rim_direction` returns `(n1 - n2) x edge`, normalized, away from the face: perpendicular to the edge and to `n1 - n2` whatever the length of `n1 + n2`. It is used where the part of `n1 + n2`
along the edge exceeds 1e-6 of its length. Below that the sum is as good, and an ordinary crease keeps its bits. The limit must not be coarse: neighbouring wedges of one straight tip would get slightly different
directions, and slivers between them (seen at 1e-3).

**Error.** A patch normal is off the perpendicular by at most 1.4e-5 rad. The wedge then misses a sliver of the sector of at most about `(1 + M) * 1.4e-5 d`, so 7e-5 d at the default `MiterLimit` of 4.
The distance check allows 0.05 d. The bound grows with the limit: at `MiterLimit` 1000 it is 0.014 d, at the largest one, 1e4, it is 0.14 d (measured: 0.027 d), and what exceeds the check is refused.

**Overlap.** Wedges end in planes across their edge, at the vertex. The edge planes of the corner reach at least 0.02 d (or a quarter of a short edge) beyond them, so the two overlap and no gap can open between them by rounding.

**One plane per patch.** Along a blade the parts of the two sides lie nearly on top of each other. Parts of one patch must then share one plane: planes that differ by the spread of the patch cut each other into slivers
that the rounding cannot clean. So the vertices of a blade with a patch normal take the shifted patch planes (`mixedVert`), and the bevel points of the wedge move with their face points onto them, along the bevel
plane (`blade_bevel_slide`).

## 5. Where the rule applies

- **Edges:** `|n1 + n2| * max(MiterLimit, 4) < 2`. The miter of an edge is `2 / |n1 + n2|`, so these are the edges whose miter is longer than the limit, and at least 4. The 4 keeps a
  low `MiterLimit` from changing the corners of a box. Faces meet there at less than about 29 degrees.
- **Corners:** only at a vertex with such a blade among its convex edges. Two distinct normals are enough only if the bevels there have different directions. A straight tip with a vertex in its middle has one direction, its
  wedges share their end cap, and it needs no corner.
- **DoubleSided:** both sides, each with its own convex edges.
- **Open sheets:** the corner of a vertex on an open rim does not change in `DoubleSided`: the sheet ends flush there by definition, and that rim is exempt from the lower distance bound. The wedges of a blade that ends there
  do get their bevel direction and shared planes.
- Without a blade nothing changes, bit for bit.

## 6. The second run

Everything above is about coverage. The union still has to be rounded, and other pieces mean other roundings. So where the offset is refused (`Failed`, or `BudgetExceeded`,
because the joins add pieces) and a join of this note was built (a rim plane moved out to `d` is one), `Compute` runs once more without them.
A call that succeeded before therefore still succeeds. If both runs refuse, the first refusal stands. In 3,600 runs on random blades this rescued 2.

## 7. Not solved

- With a `MiterLimit` of 50 and more some thin hulls are still refused with a gap of nearly 0 d. No piece is missing there; the gap starts at the end of the overlap between wedge and corner. The cause is not known.
- A blade vertex next to an edge much shorter than `d` can keep a small notch: one of 1,628 such shapes succeeds at 0.958 d. That is within the distance the check allows (0.95 d).
- An inner blade vertex with fewer than two convex edges on a side gets no corner at all, so section 2 says nothing about it. Two of about 2,300 random open sheets (both intersect themselves) succeed with a gap there, 0.51 d and 0.57 d;
  before this change they were 0 d and 0.56 d.
- Neighbouring wedges that lie apart by 1e-9 to 1e-7 d can still leave a crossing after rounding; the measured drift bound of the repair (#2641) solves the known cases.

## 8. Other methods

- **Minkowski sum with a polyhedron** (Rossignac and Requicha 1986, Campen and Kobbelt 2010): covers everything within `d` without special cases, but faces no longer move by exactly `d`.
- **Several offset points per vertex** (Cao et al. 2024): watertight; the distance is measured to the planes of the faces, so two opposite planes put no demand on the rim (our inference, the paper shows no such case).
- **3D straight skeleton** (Aurenhammer and Walzl 2016): valid mitered offsets without a miter limit; the edge speed `1 / sin` grows without bound at a blade.
- **2D offsets with a miter limit and square joins**: the model for the cut above.

Sources: [docs/sources/meshing-and-repair.md](../../sources/meshing-and-repair.md).
