using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    // MarkLostSurface: Losses.EnclosedSpace where a wrap leaves out space that the input encloses (#3494)
    public partial class MeshRobustRepair
    {
        // in the working frame (a share does not depend on it). A cancel ends the mark only: the result is complete
        void mark_enclosed_space(DMesh3 given)
        {
            // (with RefuseWrapMissingVolume the wrap was measured before its simplification)
            if (double.IsNaN(WrapMissingVolumeShare)) {
                phase_timer.Restart();
                WrapMissingVolumeShare = MeshRobustRepairWrapVolume.MissingShare(given, OrientedReference(given) ?? given, Mesh);
                end_phase("enclosed_space");
            }
            // (a wrap of the file as given is no solid of the file anyway, and says so: ThickenedSurface, InputWrapReason)
            if (InputWrapReason != "" || !(WrapMissingVolumeShare > MeshRobustRepairWrapVolume.MaxMissingShare))
                return;
            // (nor are the sheets of a file that is mostly surface without a solid, eg a scanned terrain: what its relief closes in was never a body. A body that stands on it counts)
            double share = WrapMissingVolumeShare;
            if (ThickenedSurfaceShare > MeshRobustRepairWrapVolume.MostlySheets) {
                phase_timer.Restart();
                DMesh3 rest = MeshRobustRepairThickened.WithoutSheets(given, Mesh, CancelF);
                if (rest == null)
                    return;
                share = MeshRobustRepairWrapVolume.MissingShare(rest, OrientedReference(rest) ?? rest, Mesh);
                end_phase("enclosed_space");
            }
            if (share > MeshRobustRepairWrapVolume.MaxMissingShare)
                ResultLosses |= Losses.EnclosedSpace;
        }
    }

    /// <summary>
    /// The share of an input's solid that an alpha wrap of it leaves out (MeshRobustRepair.WrapMissingVolumeShare, #3494). A wrap encloses its input, so a
    /// point inside the input and outside the wrap is lost volume: the ball passed openings wider than alpha, and the wrap covers both sides of the surface.
    ///
    /// Measured along Grid x Grid lines through the bounding box in each of its three axes. The input's surface cuts a line into pieces, longer ones are cut to
    /// 1 / Pieces of the box, and each piece is asked at its midpoint. So a wall is met however thin it is, where the points of a grid lie beside it. A
    /// thin wall is met along one axis only, a thick body along all three: a point weighs 1 / sum of 1 / length over the pieces of the three axes through it.
    /// (That sum is how densely the lines of all axes sample the place, so the weights add up to the volume in both cases: the balance heuristic of sampling.)
    ///
    /// An open input with parts turned both ways has no exact inside, so a point counts only where three readings agree:
    /// - |generalized winding number| of the input as given above Winding,
    /// - the same for the oriented reference: between walls wound in mixed directions the two contradict each other,
    /// - at least half of the rays in Directions cross the input an odd number of times: the space between double walls gives an even number. Not asked
    ///   where the winding number is 1.5 or more (bodies in one another: an even number is right there).
    /// The rays are only shot from points outside the wrap. Measured on the 9 real files of #3494 that end in the wrap: 0 to 3.5 % for the right results, 75 to
    /// 96 % for the thin skins; the winding number alone gives 30 % for a right one.
    /// </summary>
    internal static class MeshRobustRepairWrapVolume
    {
        /// <summary> a wrap that leaves out more than this share is marked, or refused with RefuseWrapMissingVolume </summary>
        internal const double MaxMissingShare = 0.05;
        /// <summary> where more than this share of the input's area is surface without a solid (ThickenedSurfaceShare), its sheets don't count for the mark. Real files: 69 to 97 % for scanned terrain, at most 23 % for solids and rooms </summary>
        internal const double MostlySheets = 0.5;
        internal const double Winding = 0.6;
        internal const double SureWinding = 0.9;
        internal const double NestedWinding = 1.5;
        internal const int Grid = 48;
        internal const int Pieces = 8;
        // (where in its cell a line runs: not the center, where it would meet the edges of a regular mesh)
        const double LineU = 0.4142, LineV = 0.5772;
        const double Golden = 0.6180339887498949;
        internal const int Directions = 32;

        /// <summary> the share (0 to 1); NaN if the input has no solid on any of the lines </summary>
        /// <param name="winding"> the first two readings: SureWinding asks only for places closed in on nearly all sides, not for those under an open roof </param>
        /// <param name="parts"> parts of the reading: a place counts too if the surface of one of them alone closes it in </param>
        /// <param name="crossings"> (tests) false: the winding number of the wrap is asked at every place, as on the lines that meet an edge of the wrap </param>
        internal static double MissingShare(DMesh3 given, DMesh3 reference, DMesh3 wrap, bool parallel = true, int grid = Grid, double winding = Winding, List<DMesh3> parts = null, bool crossings = true)
        {
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(given);
            if (given.TriangleCount == 0 || wrap.TriangleCount == 0 || !(box.Volume > 0))
                return double.NaN;
            var givenTree = tree(given, box.Center);
            var referenceTree = ReferenceEquals(given, reference) ? givenTree : tree(reference, box.Center);
            var wrapTree = tree(wrap, box.Center);
            var partTrees = new List<DMeshAABBTree3>();
            foreach (DMesh3 part in parts ?? new List<DMesh3>())
                partTrees.Add(tree(part, box.Center));
            var rays = directions();
            bool wrapCloses = crossings && wrap.IsClosed() && MeshRepairMetrics.InconsistentlyOrientedEdges(wrap) == 0;
            // (closer to a crossing than this the winding number decides on which side a place lies: the parameter of a hit is off by up to 2^-23 of the distance to the triangle and itself,
            // and far from the origin by the rounding of the coordinates)
            double close = CloseToCrossing * (box.DiagonalLength + wrap.CachedBounds.DiagonalLength) + 1e-15 * (box.Min.MaxAbs + box.Max.MaxAbs);
            int n = grid;
            // The crossings of a line with the wrap tell most places that it holds. The others are asked first, their winding number decides. Most wraps leave nothing out: then one place
            // with solid is enough, and the places that the wrap holds are asked only where something is missing.
            // (summed per slab of lines in parallel, the slabs in order: deterministic)
            var missing = new double[3 * n];
            var kept = new double[3 * n];
            var keptHere = new List<double>[3 * n];     // the weights of the kept places among those asked first (0: not kept), in their order
            int solidFound = 0;
            Action<int, int> slab = (i, step) => {      // step 0: the places that the crossings don't put into the wrap. 1: is there solid at the others. 2: kept, over all places
                int axis = i / n, u = (axis + 1) % 3, v = (axis + 2) % 3, next = 0;
                Vector3d size = box.Max - box.Min, direction = Vector3d.Zero, start = box.Min;
                direction[axis] = 1;
                double piece = size[axis] / Pieces;
                start[axis] -= piece;       // (outside, so that a side of the box is hit too)
                var hits = new List<int>();
                var cuts = new List<double>();
                var through = new List<Crossing>();
                if (step == 0)
                    keptHere[i] = new List<double>();
                for (int k = 0; k < n; ++k) {
                    if (step == 1 && Volatile.Read(ref solidFound) != 0)
                        return;
                    Vector3d origin = start;
                    // (each line elsewhere in its cell: in step, all of them can pass bars that run along the axes)
                    double inU = LineU + k * Golden, inV = LineV + (i % n) * Golden;
                    origin[u] += (i % n + inU - Math.Floor(inU)) * (size[u] / n);
                    origin[v] += (k + inV - Math.Floor(inV)) * (size[v] / n);
                    var ray = new Ray3d(origin, direction);
                    hits.Clear();
                    givenTree.FindAllHitTriangles(ray, hits);
                    cuts.Clear();
                    for (int c = 0; c <= Pieces; ++c)
                        cuts.Add((c + 1) * piece);
                    foreach (int t in hits) {
                        double at = MeshQueries.TriangleIntersection(given, t, ray).RayParameter;
                        if (at > piece && at < (Pieces + 1) * piece)
                            cuts.Add(at);
                    }
                    cuts.Sort();
                    bool known = wrapCloses && cross(wrapTree, ray, hits, through);
                    int passed = 0;
                    for (int c = 1; c < cuts.Count; ++c) {
                        double length = cuts[c] - cuts[c - 1];
                        if (!(length > 0))
                            continue;
                        double middle = 0.5 * (cuts[c] + cuts[c - 1]);
                        while (passed < through.Count && through[passed].At <= middle)
                            ++passed;
                        bool inside = known && passed % 2 == 1 && middle - through[passed - 1].At > close && through[passed].At - middle > close;
                        if (step == 2 && inside == false)
                            kept[i] += keptHere[i][next++];
                        if ((step == 0) == inside || step == 2 && inside == false)
                            continue;
                        Vector3d q = origin;
                        q[axis] += middle;
                        if (step == 0)
                            keptHere[i].Add(0);
                        double w = Math.Abs(givenTree.FastWindingFor(q, 0.5, winding, NestedWinding));
                        // (an open sheet beside a body takes from its winding number, and the rays that meet it are odd: the body's own surface closes the place in all the same. Not in a room whose inner walls are a part of their own: there the whole is empty)
                        DMeshAABBTree3 body = null;
                        for (int p = 0; w > 0.5 && p < partTrees.Count && body == null; ++p)
                            if (partTrees[p].Bounds.Contains(q) && Math.Abs(partTrees[p].FastWindingFor(q, winding)) > winding && crossed_oddly(partTrees[p], q, rays))
                                body = partTrees[p];
                        if (body == null && !(w > winding))
                            continue;
                        if (body == null && referenceTree != givenTree && !(Math.Abs(referenceTree.FastWindingFor(q, winding)) > winding))
                            continue;
                        double weight = 1 / (size[axis] / length + size[u] / piece_length(givenTree, q, u, box) + size[v] / piece_length(givenTree, q, v, box));
                        if (step == 2)
                            kept[i] += weight;
                        else if (step == 1) {
                            if (weight > 0) {
                                Volatile.Write(ref solidFound, 1);
                                return;
                            }
                        } else if (wrapTree.FastWindingFor(q, 0.5) > 0.5)
                            keptHere[i][keptHere[i].Count - 1] = weight;
                        else if (body != null || w >= NestedWinding || crossed_oddly(givenTree, q, rays))
                            missing[i] += weight;
                    }
                }
            };
            Action<int> all = (step) => {
                if (parallel)
                    gParallel.ForEach(Interval1i.Range(3 * n), i => slab(i, step));
                else
                    for (int i = 0; i < 3 * n; ++i)
                        slab(i, step);
            };
            all(0);
            double solid = 0, lost = 0;
            foreach (double m in missing)
                lost += m;
            if (lost > 0) {
                all(2);
                for (int i = 0; i < 3 * n; ++i)
                    solid += kept[i] + missing[i];
                return lost / solid;
            }
            for (int i = 0; i < 3 * n && solidFound == 0; ++i)
                foreach (double weight in keptHere[i])
                    if (weight > 0)
                        solidFound = 1;
            if (solidFound == 0)
                all(1);
            return solidFound != 0 ? 0 : double.NaN;
        }

        struct Crossing
        {
            public double At;
            public bool In;
        }
        // (8 times the error of the parameter of a hit)
        const double CloseToCrossing = 1.0 / (1 << 20);
        // (a hit with a smaller barycentric coordinate counts as a hit on an edge: the line can have missed the triangle on the other side)
        const double OnEdge = 1.0 / (1 << 20);

        // where the ray enters and leaves the closed surface of the tree, in order; false if it meets an edge or a corner, or does not go in and out in turn: then nothing is known
        static bool cross(DMeshAABBTree3 tree, Ray3d ray, List<int> hits, List<Crossing> crossings)
        {
            hits.Clear();
            crossings.Clear();
            tree.FindAllHitTriangles(ray, hits);
            foreach (int t in hits) {
                IntrRay3Triangle3 hit = MeshQueries.TriangleIntersection(tree.Mesh, t, ray);
                if (!(hit.TriangleBaryCoords.MinAbs > OnEdge))
                    return false;
                crossings.Add(new Crossing { At = hit.RayParameter, In = tree.Mesh.GetTriNormal(t).Dot(ray.Direction) < 0 });
            }
            crossings.Sort((a, b) => a.At.CompareTo(b.At));
            for (int c = 0; c < crossings.Count; ++c)
                if (crossings[c].In != (c % 2 == 0))
                    return false;
            return crossings.Count % 2 == 0;
        }

        /// <summary> the empty space of given that result keeps, closed in on nearly all sides by its surface, and wrap fills, as a share (0 or more) of the solid of result; NaN if that has none on the grid of points.
        /// Empty is a place with a winding number below 1/2 that most rays leave with an even number of crossings: in a body with parts turned both ways the winding number alone reads the solid as empty.
        /// Places closer than the clearance of MeshRobustRepairFilledOpenings to the surface do not count: there it is the wrap's own thickness </summary>
        internal static double FilledShare(DMesh3 given, DMesh3 result, DMesh3 wrap, bool parallel = true, int grid = Grid)
        {
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(given);
            if (given.TriangleCount == 0 || result.TriangleCount == 0 || wrap.TriangleCount == 0)
                return double.NaN;
            DMeshAABBTree3 givenTree = tree(given, box.Center), resultTree = tree(result, box.Center), wrapTree = tree(wrap, box.Center);
            double clearance = MeshRobustRepairFilledOpenings.MinClearance * box.DiagonalLength;
            var rays = directions();
            var solid = new int[grid];
            var filled = new int[grid];
            Action<int> slab = (i) => {
                for (int j = 0; j < grid; ++j)
                    for (int k = 0; k < grid; ++k) {
                        // (each line elsewhere in its cell, as above)
                        double u = LineU + k * Golden, v = LineV + j * Golden;
                        Vector3d at = new Vector3d(i + 0.5, j + u - Math.Floor(u), k + v - Math.Floor(v)) / grid, size = box.Max - box.Min;
                        Vector3d q = box.Min + new Vector3d(at.x * size.x, at.y * size.y, at.z * size.z);
                        if (resultTree.FastWindingNumber(q) > 0.5)
                            ++solid[i];
                        else if (wrapTree.FastWindingNumber(q) > 0.5 && Math.Abs(givenTree.FastWindingNumber(q)) < 0.5
                                 && givenTree.FindNearestTriangle(q, clearance) == DMesh3.InvalidID && closed_in(resultTree, q, rays) && crossed_oddly(givenTree, q, rays) == false)
                            ++filled[i];
                    }
            };
            if (parallel)
                gParallel.ForEach(Interval1i.Range(grid), slab);
            else
                for (int i = 0; i < grid; ++i)
                    slab(i);
            int all = 0, lost = 0;
            for (int i = 0; i < grid; ++i) {
                all += solid[i];
                lost += filled[i];
            }
            return all > 0 ? lost / (double)all : double.NaN;
        }

        /// <summary>
        /// the space that is empty in given and solid in its wrap, as a share (0 to 1) of the solid of the wrap, by places farther than the clearance of MeshRobustRepairFilledOpenings from the surface. Empty is a place as in
        /// FilledShare, with each triangle once (a wall stored twice turns the winding number behind it), or one that bodies (given without its sheets, or null) close in and have empty: a large sheet that goes through a
        /// hollow space takes up to 1/2 from the winding number there, and makes half of the rays odd.
        /// withGaps: the same by all places farther than skin (in diagonals) from the surface, so with the narrow gaps that the wrap closes. After a cancel both say nothing
        /// </summary>
        internal static double FilledByWrap(DMesh3 given, DMesh3 bodies, DMesh3 wrap, double skin, out double withGaps, bool parallel = true, int grid = Grid, Func<bool> cancelF = null)
        {
            withGaps = 0;
            given = MeshRobustRepairLoss.without_repeats(given);
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(given);
            if (given.TriangleCount == 0 || wrap.TriangleCount == 0)
                return 0;
            DMeshAABBTree3 givenTree = tree(given, box.Center), bodyTree = bodies == null ? null : tree(MeshRobustRepairLoss.without_repeats(bodies), box.Center), wrapTree = tree(wrap, box.Center);
            double clearance = MeshRobustRepairFilledOpenings.MinClearance * box.DiagonalLength;
            skin *= box.DiagonalLength;
            var rays = directions();
            var solid = new int[grid];
            var filled = new int[grid];
            var gaps = new int[grid];
            Action<int> slab = (i) => {
                for (int j = 0; j < grid && (cancelF == null || cancelF() == false); ++j)
                    for (int k = 0; k < grid; ++k) {
                        double u = LineU + k * Golden, v = LineV + j * Golden;
                        Vector3d at = new Vector3d(i + 0.5, j + u - Math.Floor(u), k + v - Math.Floor(v)) / grid, size = box.Max - box.Min;
                        Vector3d q = box.Min + new Vector3d(at.x * size.x, at.y * size.y, at.z * size.z);
                        if (!(wrapTree.FastWindingNumber(q) > 0.5))
                            continue;
                        ++solid[i];
                        if (givenTree.FindNearestTriangle(q, Math.Min(skin, clearance)) != DMesh3.InvalidID)
                            continue;
                        double w = Math.Abs(givenTree.FastWindingNumber(q));
                        if ((w < 0.5 && crossed_oddly(givenTree, q, rays) == false)
                            || (bodyTree != null && w < Winding && Math.Abs(bodyTree.FastWindingNumber(q)) < 0.5 && closed_in(bodyTree, q, rays) && crossed_oddly(bodyTree, q, rays) == false)) {
                            if (skin <= clearance || givenTree.FindNearestTriangle(q, skin) == DMesh3.InvalidID)
                                ++gaps[i];
                            if (givenTree.FindNearestTriangle(q, clearance) == DMesh3.InvalidID)
                                ++filled[i];
                        }
                    }
            };
            if (parallel)
                gParallel.ForEach(Interval1i.Range(grid), slab);
            else
                for (int i = 0; i < grid; ++i)
                    slab(i);
            int all = 0, n = 0, near = 0;
            for (int i = 0; i < grid; ++i) {
                all += solid[i];
                n += filled[i];
                near += gaps[i];
            }
            withGaps = near < MinFilledPlaces ? 0 : near / (double)all;
            // (a thin shell has few places, too few for a number: 1 in 20 of 300 is 15 +- 4)
            if (all < MinPlacesForAShare && grid == Grid)
                FilledByWrap(given, bodies, wrap, skin / box.DiagonalLength, out withGaps, parallel, 2 * grid, cancelF);
            return n < MinFilledPlaces ? 0 : n / (double)all;
        }
        // (a place or two say nothing)
        const int MinFilledPlaces = 3;
        const int MinPlacesForAShare = 2000;

        // at most one in ten directions leaves (a place whose walls the result lost is not kept)
        static bool closed_in(DMeshAABBTree3 tree, Vector3d q, Vector3d[] rays)
        {
            int free = 0;
            foreach (Vector3d r in rays)
                if (tree.FindNearestHitTriangle(new Ray3d(q, r)) == DMesh3.InvalidID && ++free > rays.Length / 10)
                    return false;
            return true;
        }

        // the length of the piece around q of the line through q along an axis
        static double piece_length(DMeshAABBTree3 tree, Vector3d q, int axis, AxisAlignedBox3d box)
        {
            double piece = (box.Max[axis] - box.Min[axis]) / Pieces, before = q[axis] - box.Min[axis];
            before -= Math.Floor(before / piece) * piece;
            Vector3d direction = Vector3d.Zero;
            direction[axis] = 1;
            return hit_distance(tree, new Ray3d(q, direction), piece - before) + hit_distance(tree, new Ray3d(q, -direction), before);
        }

        static double hit_distance(DMeshAABBTree3 tree, Ray3d ray, double limit)
        {
            int t = tree.FindNearestHitTriangle(ray, limit);
            return t == DMesh3.InvalidID ? limit : Math.Min(limit, MeshQueries.TriangleIntersection(tree.Mesh, t, ray).RayParameter);
        }

        internal static bool crossed_oddly(DMeshAABBTree3 tree, Vector3d q, Vector3d[] rays)
        {
            int odd = 0;
            foreach (Vector3d r in rays)
                odd += tree.FindAllHitTriangles(new Ray3d(q, r)) & 1;
            return 2 * odd >= rays.Length;
        }

        // (builds the cache of the winding number before the parallel queries)
        internal static DMeshAABBTree3 tree(DMesh3 mesh, Vector3d at)
        {
            var t = new DMeshAABBTree3(mesh, true);
            t.FastWindingNumber(at);
            return t;
        }

        // evenly spread directions (Fibonacci sphere), none along an axis
        internal static Vector3d[] directions()
        {
            var r = new Vector3d[Directions];
            for (int i = 0; i < r.Length; ++i) {
                double z = 1 - 2 * (i + 0.5) / r.Length, f = i * Math.PI * (3 - Math.Sqrt(5)), s = Math.Sqrt(1 - z * z);
                r[i] = new Vector3d(s * Math.Cos(f), s * Math.Sin(f), z);
            }
            return r;
        }
    }
}
