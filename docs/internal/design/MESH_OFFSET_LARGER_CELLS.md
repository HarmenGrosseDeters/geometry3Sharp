# Larger cells for MeshOffset (`LargeCellContour`)

Status: the grid is library code without a caller; its use as an option of `MeshOffset` follows (#3201). This note holds the proofs that the comments in `mesh_ops/MeshOffsetLargeCells*.cs` and `mesh_ops/MeshOffsetCrossing.cs` name. Measurements are on #3201.

`MeshOffset` contours cells of one size h. Where the offset surface is nearly flat, cells of 2h and 4h are enough. An octree goes from large to small cells and stops where the flatness is *proven*, so the small cells there are never made.

Notation: the input is a closed solid, u(x) the distance to it, sd(x) the signed distance (negative inside), d the offset (negative inwards), S the surface sd = d. B is a cell, R half its diagonal, c its centre. The rules are written for d > 0; inwards all signs turn. A slack for rounding is added on the safe side everywhere; it is absolute, for a model of size about 1 near the origin, which is where `MeshOffset` brings its input.

## 1. Cells without surface

- **Distance rule.** If |u(c) - |d|| > R, no point of B has u = |d|, because u changes by at most the distance. B is empty.
- **Side rule.** If u(c) > R, the input does not reach into B, and all of B is on one side of it. If u(c1) + u(c2) is more than the distance of the centres of two neighbours, the input does not cross the segment between them, and both are on the same side. So one inside test per connected group of such cells decides them all. The wrong side has no surface.
- **Two triangle rule.** The distance to a triangle is a convex function. For weights w1 + w2 = 1, u <= min(d1, d2) <= w1 d1 + w2 d2, and the right side is largest at a corner of B. If it is below |d| at all eight corners, B is empty.

## 2. The slab rule: a large cell with a proven surface

Take the triangles of the input around the one nearest to c that lie over B along a unit direction n, connected through edges. Conditions:

1. Seen along n they cover all of B (folded, they could be over the centre without that; the limit of 75 degrees excludes it): they are over its centre, and no edge between one of them and a triangle that is not among them passes over B. Every one of them has a normal within 75 degrees of n.
2. Their heights along n over B differ by at most 2 w. The plane n.x = a lies |d| above the middle of these heights. Let s(x) = n.x - a.
3. Take D > w. No triangle of the input is within |d| of the points of B, stretched by D + E along n (E < D, below), that have s >= D, and one of these points is outside.
4. The points of B with s < -2|d| + D, if there are any, are not reached by the input and lie inside.

Then S within B lies in the slab |s| <= D:

- At s >= D every point is outside and farther than |d| away (3), so sd > d.
- At -2|d| + D <= s <= -D there is an input point straight along n, at a distance of at most ||d| + s| + w < |d| (1, 2). So u < |d|, hence sd < d.
- Below that the points are inside (4), so sd < 0 < d.

The cell is accepted as a leaf if, in addition, the signs at its corners belong to one piece of surface.

**The band of a triangle.** For x in B with |s(x)| <= E:

- sd(x) <= |d| + s + w <= d + |s| + D, by the input point along n.
- x+ = x + (D - s) n has s = D and is in the stretched cell, because D - s <= D + E. So sd(x+) >= d, and sd(x) >= d - (D - s) >= d - (D + |s|).

So |sd - d| <= D + |s|, at once for a whole piece of a triangle that lies in B: |s| is convex, so its corners decide. A triangle across several leaves is cut at their planes, and each part is measured in its own leaf. What this does not prove goes to `MeshOffset.band_deviation`, the certificate of the grid of one size. The slab rule therefore saves work only; a triangle is never accepted without one of the two bounds.

## 3. Cells of different sizes side by side

Neighbours differ by at most one level. A large leaf next to smaller ones is split if a sign at the middle of a common edge or face disagrees with its corners. Splitting goes on until none is left.

The dual polygons at a change of size become fans, as in Ju and Udeshi's contouring of octrees: around a point on the common edge, with a point in each common face. **Such a fan crosses nothing** if each cell has one vertex, strictly inside: every triangle lies in one convex cell, and those in the same cell share its vertex and have their opposite sides on the boundary of the cell, where these do not cross. Quads between cells of one size use the envelope rule of `DualContouring`. All other triangles get the exact test for crossings, and vertices move within their cells until none is left. If that fails, or if the mesh is not closed (seen only with cells above |d| / 2, which `MeshOffset` refuses), there is no mesh, and the caller uses the grid of one size.

## 4. The check for missing surface

It is the check of `MeshOffset` (`cover_offset`): each patch of the offset surface of a face, an edge or a vertex is near the result, or not part of S. `MeshOffset.CrossingProof` settles large patches at once. It moves the patch inwards and outwards by slightly more than the certified band. Neither copy can touch the result, and the result, a closed surface, has the two on different sides. So every line between them crosses the result near the patch. The parity of the crossings is counted at one point p of the patch, and p must be on the input: only then is its inner copy at most |d| - reach away from it. A rectangle of a row of patches whose middle lies beside the slanted side of its triangle is therefore split first. The steps are in the comment of the class. The proof uses the band certificate, so it is asked for only if the uncertified triangles are known one by one; both copies must keep clear of those. Patches that are not settled are split and end in the search as before.

## 5. What a wrong step would do

The certificate and the check look at the finished mesh. A fault in the tree, in the fans or in the split rule can cost triangles, a certificate or completeness, but it cannot turn into a wrong statement. Wrong statements could come only from sections 2 (the band of a triangle) and 4. The tests compare both with the methods without shortcuts: a search over all triangles of the input, and `cover_offset` without `CrossingProof`.

## Sources

T. Ju, T. Udeshi, *Intersection-free contouring on an octree grid*, Pacific Graphics 2006 (known through the summary in [DC_INTERSECTION_FREE.md](DC_INTERSECTION_FREE.md)). The slab rule, the band of a triangle and the crossing proof are own constructions.
