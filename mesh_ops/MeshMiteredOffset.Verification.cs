// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    // MeshMiteredOffset, the checks of a result: distances, contacts, clean solid.
    public partial class MeshMiteredOffset
    {
        // (#2062) set while the corner polyhedra are built: a rim vertex of a thin blade has no corner (thin_rim_corner_lost), only without the blade joins; then no octree cuboid may stand in its place
        bool thinRimCornerLost;

        // (#2363) a wedge of the last compute_in_work_frame has a tapered clip plane (WedgeClipPlan.Tapers): inputs that were refused before the taper; their result has to keep the narrower bound
        bool taperedWedges;

        const double MaxDistanceSlack = 1.05, MaxDistanceSlackTapered = 1.02;

        bool verify_result_distances(DMesh3 resWork, DMesh3 inputWork, List<(Vector3d a, Vector3d b)> boundaryEdges, double dWork)
        {
            VerifyHook?.Invoke(resWork, inputWork, dWork);
            if (verify_result_distances_core(resWork, inputWork, boundaryEdges, dWork, Mode, MiterLimit, Cancellation, out OffsetStatus errStatus, out string errMsg,
                taperedWedges ? MaxDistanceSlackTapered : MaxDistanceSlack))
                return true;
            fail(errStatus, errMsg);
            return false;
        }

        internal static bool verify_result_distances_core(DMesh3 resWork, DMesh3 inputWork, List<(Vector3d a, Vector3d b)> boundaryEdges,
            double dWork, OffsetModes mode, double miterLimit, CancellationToken cancellation, out OffsetStatus errStatus, out string errMsg,
            double maxSlack = MaxDistanceSlack)
        {
            errStatus = OffsetStatus.Success;
            errMsg = "";
            var inputTree = new DMeshAABBTree3(inputWork, autoBuild: true);
            SegmentBvh bndBvh = (mode == OffsetModes.DoubleSided && boundaryEdges != null && boundaryEdges.Count > 0)
                ? new SegmentBvh(boundaryEdges)
                : null;
            double maxFactor = miterLimit * Math.Sqrt(3.0) * maxSlack;
            // #2740: a notch at 0.93 d passed 0.90 d. One rounding repair may move a vertex by 0.05 d (MaxDisplacement), and real
            // results at d = 1e-4 of the diagonal lie at 0.97 d, so 0.99 d refused them. A vertex that two repairs in a row moved
            // below 0.95 d is refused
            double minFactor = 0.95;
            double rimFactor = 1.10;

            foreach (int vid in resWork.VertexIndices()) {
                if (cancellation.IsCancellationRequested) {
                    errStatus = OffsetStatus.Cancelled;
                    errMsg = "cancelled during result distance verification";
                    return false;
                }
                Vector3d v = resWork.GetVertex(vid);
                if (!v.IsFinite) {
                    errStatus = OffsetStatus.Failed;
                    errMsg = "result contains a non-finite vertex coordinate";
                    return false;
                }
                double coordScale = Math.Max(1.0, max_abs(v));
                double ulpSlack = ExactPoint3.ScaleB(1.0, pow2_exp(coordScale) - 46); // 64 * ulp(coordScale)
                double maxAllowed = maxFactor * dWork + ulpSlack;
                double minAllowed = minFactor * dWork - ulpSlack;

                int nearestTid = inputTree.FindNearestTriangleByClosestPoint(v, out double dist);
                if (nearestTid == DMesh3.InvalidID || !MathUtil.IsFinite(dist) || dist == double.MaxValue) {
                    errStatus = OffsetStatus.Failed;
                    errMsg = "failed to verify result vertex distance against input";
                    return false;
                }
                if (dist > maxAllowed) {
                    errStatus = OffsetStatus.Failed;
                    errMsg = string.Format(System.Globalization.CultureInfo.InvariantCulture,
                        "result vertex distance ({0:G4}*d) exceeds mitered offset bound ({1:G4}*d)",
                        dist / dWork, maxFactor);
                    return false;
                }
                if (dist < minAllowed) {
                    // In DoubleSided mode, flat boundary-rim cap walls legitimately contain vertices at distance [0, d]
                    // from the sheet along its open boundary edges.
                    if (bndBvh != null) {
                        double bndDist = Math.Sqrt(Math.Max(0.0, bndBvh.MinDistanceSquared(v)));
                        if (bndDist <= rimFactor * dWork + ulpSlack)
                            continue;
                    }
                    errStatus = OffsetStatus.Failed;
                    errMsg = string.Format(System.Globalization.CultureInfo.InvariantCulture,
                        "result vertex distance ({0:G4}*d) is below offset distance bound ({1:G4}*d)",
                        dist / dWork, minFactor);
                    return false;
                }
            }
            return true;
        }

        static bool has_new_false_contact(DMesh3 mesh, Dictionary<int, int> prePointIds)
        {
            var posToPid = new Dictionary<Vector3d, int>(mesh.VertexCount);
            foreach (int vid in mesh.VertexIndices()) {
                if (!prePointIds.TryGetValue(vid, out int pid))
                    continue;
                Vector3d p = canon_pos(mesh.GetVertex(vid));
                if (posToPid.TryGetValue(p, out int firstPid)) {
                    if (firstPid != pid)
                        return true;
                } else {
                    posToPid[p] = pid;
                }
            }
            return false;
        }

        internal static bool is_pure_contacts_only(DMesh3 mesh, string reason, int pairCap = SolidBooleanPipeline.FinalCheckPairCap)
        {
            if (reason != "self-intersections")
                return false;
            if (!ExactMeshBoolean.IsWindingClosed(mesh))
                return false;
            if (MeshRepairMetrics.SelfIntersectionsAtMost(mesh, pairCap) > pairCap)
                return false;
            return SolidBooleanPipeline.CrossingTrianglesOfAll(mesh).Count == 0;
        }

        // d / the input's diagonal in the work frame (the same ratio as in the world), set before the booleans, for the refusal message; NaN before it
        double offsetRatio = double.NaN;

        // The final check's reason, with the cause when the offset is small (#2145): below 1e-4 of the diagonal the rounding keeps triangles down to
        // c d^2 (rounding_degenerate_area), and what the coplanar cleanup cannot merge is refused here: the slivers of an acute part's offset, or of a
        // rotated input whose faces are planar only up to rounding, or a small closed component that the fallback's repair kept.
        string with_small_offset_cause(string reason)
        {
            if (reason != "degenerate triangles" || !(offsetRatio < SmallOffsetLimit))
                return reason;
            string ratio = offsetRatio.ToString("G3", System.Globalization.CultureInfo.InvariantCulture);
            if (!SimplifyFlatRegions)
                return reason + " (the offset distance is " + ratio + " of the diagonal; with SimplifyFlatRegions = false a small offset keeps its strips of width d,"
                    + " which can be below the degenerate area of 1e-12 diagonal^2; see the limits in the offsets guide, #2145)";
            return reason + " (the offset distance is " + ratio + " of the diagonal; at such a small distance the likely cause is the offset of an acute part,"
                + " or of faces that are planar only up to rounding as in a rotated input, which keeps slivers below the degenerate area of 1e-12 diagonal^2,"
                + " or a small closed component of the result; see the limits in the offsets guide, #2145)";
        }

        /// <summary>
        /// The area below which the rounding repair of the offset's exact booleans calls a triangle degenerate, relative to the squared diagonal
        /// (<see cref="ExactMeshBoolean.RoundingDegenerateArea"/>): min(1e-12, c (d/diag)^2) with c = <see cref="SmallOffsetDegenerateAreaFactor"/> (#2145).
        /// </summary>
        /// <remarks>
        /// The exact union of a small offset holds strips of width d and corner triangles of size d x d. Below d of about 1.4e-6 diag their area falls under the
        /// repair's default 1e-12 diag^2, and the repair collapses them as degenerate. That destroys the offset geometry, so a box refused every d below
        /// about 1.8e-6 diag. Scaling the threshold with d^2 keeps every triangle with an area of at least c d^2 out of the repair: a d x d corner has
        /// d^2/2, four decades above it.
        /// After the boolean, the coplanar cleanup (<see cref="SimplifyFlatRegions"/>, #2080 and #2178) merges the strips into their neighbouring faces. The final check
        /// (<see cref="MeshRobustRepair.NotCleanReason"/>) keeps its 1e-12, so a result is never called clean with a triangle that check rejects. An
        /// acute part, whose offset has slivers of a width far below d that the cleanup cannot merge, is still refused there, with the cause in
        /// <see cref="Error"/>.
        /// It is used only as a fallback (Compute): the booleans run with the default 1e-12 first, and only when one of them refuses with
        /// RoundingNotClean at d below SmallOffsetLimit = 1e-4 of the input's diagonal, Compute runs once more with this value. So every result the default run gives is unchanged, bit for bit; only those refusals
        /// change (the lowered value alone fragments some results that the default run gives cleanly, and the cleanup then reverts: a box with a
        /// separate tiny box at d = 1e-5 diag gave 138 + 134 triangles instead of 12 + 12).
        /// The min() keeps the default for every d above 1e-4 diag (1e-4 (d/diag)^2 >= 1e-12).
        /// Below it the repair's other area guards scale with the same value (MeshRoundingRepair: tiny components below 1e4 DegenerateArea diag^2 are
        /// removed), so a small closed component of the exact result that the repair removed before is kept, and is then judged by the final check.
        /// It does not change whether ExactMeshBoolean takes an input as thin or tiny (KeepWhenEmptied, judged at 1e-12).
        /// c = 1e-4 was measured on a box, a needle tet, a sliver tet, a five-pointed star prism and a thin one.
        /// With 1e-2 the repair still collapses the acute parts' corner triangles, so they keep the old limits: the star is refused in the boolean
        /// below 1.8e-5 of its diagonal, against 5.6e-6 with 1e-4. 1e-6 gives the same limits as 1e-4, except on the sliver tet (1e-6 against 1.8e-5).
        /// Limits with 1e-4, in d / diagonal, the same at the origin and at UTM coordinates:
        /// - box: 1e-9, or the world floor of 1024 ulp;
        /// - needle: 3.2e-6;
        /// - star: 5.6e-6;
        /// - thin star: 1.8e-5 (1e-5 at UTM).
        /// </remarks>
        internal static double rounding_degenerate_area(double dWork, double diagWork)
        {
            if (!(diagWork > 0) || !MathUtil.IsFinite(diagWork))
                return CleanDegenerateArea;
            double r = dWork / diagWork;
            return Math.Min(CleanDegenerateArea, SmallOffsetDegenerateAreaFactor * r * r);
        }

        /// <summary> The degenerate area of <see cref="MeshRobustRepair.NotCleanReason"/> and the default of <see cref="MeshRoundingRepair.DegenerateArea"/>. </summary>
        const double CleanDegenerateArea = 1e-12;

        /// <summary> The factor c of <see cref="rounding_degenerate_area"/> (#2145). </summary>
        internal const double SmallOffsetDegenerateAreaFactor = 1e-4;

        sealed class SegmentBvh
        {
            struct Node
            {
                public AxisAlignedBox3d Bounds;
                public int Left, Right, Start, Count;
            }

            readonly (Vector3d a, Vector3d b)[] segs;
            readonly List<Node> nodes;

            public SegmentBvh(List<(Vector3d a, Vector3d b)> segments)
            {
                segs = segments.ToArray();
                nodes = new List<Node>(Math.Max(1, segs.Length * 2));
                if (segs.Length > 0)
                    build(0, segs.Length);
            }

            int build(int start, int count)
            {
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                for (int i = start; i < start + count; ++i) {
                    box.Contain(segs[i].a);
                    box.Contain(segs[i].b);
                }
                int idx = nodes.Count;
                nodes.Add(new Node { Bounds = box, Left = -1, Right = -1, Start = start, Count = count });
                if (count <= 8)
                    return idx;

                int axis = 0;
                double wx = box.Width, wy = box.Height, wz = box.Depth;
                if (wy > wx && wy >= wz) axis = 1;
                else if (wz > wx && wz > wy) axis = 2;

                Array.Sort(segs, start, count, Comparer<(Vector3d a, Vector3d b)>.Create((s1, s2) => {
                    double m1 = axis == 0 ? s1.a.x + s1.b.x : (axis == 1 ? s1.a.y + s1.b.y : s1.a.z + s1.b.z);
                    double m2 = axis == 0 ? s2.a.x + s2.b.x : (axis == 1 ? s2.a.y + s2.b.y : s2.a.z + s2.b.z);
                    int cmp = m1.CompareTo(m2);
                    if (cmp != 0) return cmp;
                    cmp = s1.a.x.CompareTo(s2.a.x); if (cmp != 0) return cmp;
                    cmp = s1.a.y.CompareTo(s2.a.y); if (cmp != 0) return cmp;
                    cmp = s1.a.z.CompareTo(s2.a.z); if (cmp != 0) return cmp;
                    cmp = s1.b.x.CompareTo(s2.b.x); if (cmp != 0) return cmp;
                    cmp = s1.b.y.CompareTo(s2.b.y); if (cmp != 0) return cmp;
                    return s1.b.z.CompareTo(s2.b.z);
                }));
                int mid = count / 2;
                int left = build(start, mid);
                int right = build(start + mid, count - mid);
                nodes[idx] = new Node { Bounds = box, Left = left, Right = right, Start = start, Count = 0 };
                return idx;
            }

            public double MinDistanceSquared(Vector3d p)
            {
                if (nodes.Count == 0)
                    return double.PositiveInfinity;
                double best = double.PositiveInfinity;
                query(0, p, ref best);
                return best;
            }

            void query(int nodeIdx, Vector3d p, ref double best)
            {
                Node n = nodes[nodeIdx];
                if (box_dist_sq(n.Bounds, p) >= best)
                    return;
                if (n.Count > 0) {
                    for (int i = n.Start; i < n.Start + n.Count; ++i) {
                        double d2 = seg_dist_sq(segs[i].a, segs[i].b, p);
                        if (d2 < best) best = d2;
                    }
                    return;
                }
                double dL = box_dist_sq(nodes[n.Left].Bounds, p);
                double dR = box_dist_sq(nodes[n.Right].Bounds, p);
                if (dL <= dR) {
                    if (dL < best) query(n.Left, p, ref best);
                    if (dR < best) query(n.Right, p, ref best);
                } else {
                    if (dR < best) query(n.Right, p, ref best);
                    if (dL < best) query(n.Left, p, ref best);
                }
            }

            static double box_dist_sq(AxisAlignedBox3d b, Vector3d p)
            {
                double dx = p.x < b.Min.x ? b.Min.x - p.x : (p.x > b.Max.x ? p.x - b.Max.x : 0.0);
                double dy = p.y < b.Min.y ? b.Min.y - p.y : (p.y > b.Max.y ? p.y - b.Max.y : 0.0);
                double dz = p.z < b.Min.z ? b.Min.z - p.z : (p.z > b.Max.z ? p.z - b.Max.z : 0.0);
                return dx * dx + dy * dy + dz * dz;
            }

            static double seg_dist_sq(Vector3d a, Vector3d b, Vector3d p)
            {
                Vector3d ab = b - a;
                double ab2 = ab.LengthSquared;
                if (!(ab2 > 0))
                    return (p - a).LengthSquared;
                double t = MathUtil.Clamp((p - a).Dot(ab) / ab2, 0.0, 1.0);
                Vector3d proj = a + t * ab;
                return (p - proj).LengthSquared;
            }
        }

        static int count_contacts(DMesh3 mesh)
        {
            var seen = new Dictionary<Vector3d, int>(mesh.VertexCount);
            int contacts = 0;
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = canon_pos(mesh.GetVertex(vid));
                if (seen.TryGetValue(p, out int c)) {
                    if (c == 1) contacts++;
                    seen[p] = c + 1;
                } else {
                    seen[p] = 1;
                }
            }
            return contacts;
        }

        /// <summary> (#3278) true if the closed mesh is a solid with winding number 0 or 1 everywhere: no overlapping, nested or inside-out shell </summary>
        bool is_clean_solid(DMesh3 mesh)
        {
            var check = new ExactMeshBoolean(mesh, DMesh3.WithoutNormals(), ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                SafeRounding = false,
                AllowOpenMeshes = false,
                CountInsideOutCells = true,
                RetainClassification = true,
                SkipMeshOutput = true,
                MaxPieces = MaxPieces,
                CellGraphMinMeshes = CellGraphMinMeshes,
                CellGraphMinPatches = CellGraphMinPatches,
                Cancellation = Cancellation
            };
            return check.Compute()
                && !(check.InsideOutCellsOfInput != null && check.InsideOutCellsOfInput[0] > 0) && check.InsideOutUndecided == 0
                && !(check.WindingOutsideZeroOneOfInput != null && check.WindingOutsideZeroOneOfInput[0]);
        }
    }
}
