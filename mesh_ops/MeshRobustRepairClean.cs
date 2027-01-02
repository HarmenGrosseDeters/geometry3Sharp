// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Globalization;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

// MeshRobustRepair: orientation, slivers, necks and the test whether a mesh is clean (NotCleanReason)
namespace gs
{
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// Compacted copy of mesh with inside-out parts flipped (WindingContouring.OrientedCopy), then each
        /// closed component oriented by the solid of reference (where its generalized winding number is
        /// > 0.5), sampled just off both sides of its triangles: reversed if the reference has its solid on
        /// the outer side and none on the inner (OrientedCopy guesses a cavity or an inverted part from the
        /// nesting alone, eg makes a part nested in another one a cavity), and turned outwards if the
        /// reference is solid on both sides (an inner shell of a solid, not a cavity). Where both are solid because another part covers the wall of a cavity there, the side with the higher winding number
        /// counts as the solid one, if the uncovered rest says the same (#4576). Where neither side is solid 1 % of the
        /// triangle size away, or the component is not much thicker than that, the sides nearer to the surface count (down to 0.01 %), if the surface is that of the reference there.
        /// </summary>
        public static DMesh3 OrientedByReference(DMesh3 mesh, DMesh3 reference)
        {
            int flipped;
            return oriented_by_reference(mesh, reference, out flipped);
        }
        // flipped: components reversed against WindingContouring.OrientedCopy
        static DMesh3 oriented_by_reference(DMesh3 mesh, DMesh3 reference, out int flipped)
        {
            return oriented_by_reference(mesh, reference, null, null, out flipped);
        }

        DMesh3 oriented_by_reference_cached(DMesh3 mesh, DMesh3 reference, out int flipped)
        {
            if (applyCache == null)
                return oriented_by_reference(mesh, reference, out flipped);
            Func<DMesh3, DMesh3> copyOriented = (src) => new DMesh3(oriented_copy(src));
            Func<DMesh3, DMeshAABBTree3> refTree = (r) => {
                DMesh3 orientedRef = oriented_copy(r);
                if (inputSolid != null && ReferenceEquals(inputSolidOf, r) && ReferenceEquals(inputSolid.Mesh, orientedRef) && inputSolid.Tree != null)
                    return inputSolid.Tree;
                return unoriented_solid(orientedRef).Tree;
            };
            return oriented_by_reference(mesh, reference, copyOriented, refTree, out flipped);
        }

        static DMesh3 oriented_by_reference(DMesh3 mesh, DMesh3 reference, Func<DMesh3, DMesh3> mutableOrientedCopyF,
            Func<DMesh3, DMeshAABBTree3> referenceTreeF, out int flipped)
        {
            flipped = 0;
            DMesh3 m = mutableOrientedCopyF != null ? mutableOrientedCopyF(mesh) : WindingContouring.OrientedCopy(mesh);
            if (reference == null || reference.TriangleCount == 0)
                return m;
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            var closedComps = comps.Components.Select(c => c.Indices).Where(tris => tris.All(t => {
                Index3i te = m.GetTriEdges(t);
                return !m.IsBoundaryEdge(te.a) && !m.IsBoundaryEdge(te.b) && !m.IsBoundaryEdge(te.c);
            })).ToList();
            if (closedComps.Count == 0)
                return m;
            DMeshAABBTree3 tree;
            if (referenceTreeF != null) {
                tree = referenceTreeF(reference);
            } else {
                tree = new DMeshAABBTree3(WindingContouring.OrientedCopy(reference), true);
                tree.FastWindingNumber(Vector3d.Zero);     // cache before parallel use
            }
            // up to 200 samples per component, at most about 50000 in all (assemblies with many parts), at least 8
            int perComp = Math.Max(8, Math.Min(200, 50000 / closedComps.Count));
            bool[] flip = new bool[closedComps.Count];
            // (the reference with every part as it is stored. Rarely needed)
            var asStored = new Lazy<DMeshAABBTree3>(() => {
                var stored = new DMeshAABBTree3(reference, true);
                stored.FastWindingNumber(Vector3d.Zero);
                return stored;
            });
            // (the parts of m by themselves, each when first needed: with many hollow spaces one part is asked for all of them)
            var boxes = new Lazy<AxisAlignedBox3d[]>(() => comps.Components.Select(c => MeshRobustRepairHollows.bounds(m, c.Indices)).ToArray());
            Lazy<DMeshAABBTree3>[] alone = MeshRobustRepairHollows.trees_of(m, comps);
            gParallel.ForEach(Interval1i.Range(closedComps.Count), (ci) => {
                int[] tris = closedComps[ci];
                // area of the sampled triangles with the reference solid only on the inner side, only on the
                // outer side, on both
                double inner = 0, outer = 0, both = 0, total = 0;
                // of both: where the winding number of the reference is higher on the outer side of its surface
                double outerOfBoth = 0;
                var covered = new List<(Vector3d At, Vector3d Normal, double Area)>();
                // (a sample further inside than the body is thick is beyond it, eg in the solid that a thin plate lies on or in the empty space behind the plate. Of a slab this is the thickness)
                Vector2d volumeArea = MeshMeasurements.VolumeArea(m, tris, m.GetVertex);
                double thickness = 2 * Math.Abs(volumeArea.x) / volumeArea.y;
                int samples = Math.Min(perComp, tris.Length);
                for (int k = 0; k < samples; ++k) {
                    int tid = tris[(int)((long)k * tris.Length / samples)];
                    Vector3d n, c;
                    double area;
                    m.GetTriInfo(tid, out n, out area, out c);
                    if (area <= 0 || n.IsNormalized == false)
                        continue;
                    bool sIn = false, sOut = false;
                    double fromReference = -1;
                    double first = 0.01;
                    while (first > 5e-4 && first * Math.Sqrt(area) > 0.25 * thickness)
                        first *= 0.1;
                    if (first < 0.01) {
                        // (so near only where the surface is that of the reference)
                        tree.FindNearestTriangle(c, out double distSqr);
                        fromReference = Math.Sqrt(distSqr);
                        if (!(fromReference < 0.1 * first * Math.Sqrt(area)))
                            first = 0.01;
                    }
                    for (double eps = first; eps > 5e-5 && !sIn && !sOut; eps *= 0.1) {
                        double far = eps * Math.Sqrt(area);
                        if (eps < 0.01) {
                            // beside or inside the thin wall of the reference its sides say nothing about this surface
                            if (fromReference < 0) {
                                tree.FindNearestTriangle(c, out double distSqr);
                                fromReference = Math.Sqrt(distSqr);
                            }
                            if (!(fromReference < 0.1 * far))
                                break;
                        }
                        sIn = tree.FastWindingFor(c - far * n, 0.5) > 0.5; sOut = tree.FastWindingFor(c + far * n, 0.5) > 0.5;
                    }
                    total += area;
                    if (sIn && sOut) {
                        both += area;
                        if (winding_beside(tree, c, n, area, 1) - winding_beside(tree, c, n, area, -1) > 0.5) {
                            outerOfBoth += area;
                            covered.Add((c, n, area));
                        }
                    }
                    else if (sIn) inner += area;
                    else if (sOut) outer += area;
                }
                // (less than a twentieth uncovered is a triangle or two: a body stored inside out in two others that overlap has them too. If it is a hollow space, the check of the result sees it)
                bool mostlyCovered = outer > inner && outer <= 0.5 * total && outer > 0.05 * total && outer + outerOfBoth > 0.5 * total;
                // (a body in one that is stored inside out reads like a hollow space, too. But then the part that covers the wall is stored like the body, not the other way round)
                if (mostlyCovered)
                    mostlyCovered = outer + covered.Where(s => Math.Abs(winding_beside(asStored.Value, s.At, s.Normal, s.Area, 1)) - Math.Abs(winding_beside(asStored.Value, s.At, s.Normal, s.Area, -1)) > 0.5).Sum(s => s.Area) > 0.5 * total
                        // (and a hollow space lies in one body; a body inside out can lie in several together)
                        && Enumerable.Range(0, alone.Length).Any(i => comps[i].Indices != tris && lies_in(m, tris, boxes.Value[i], alone[i]));
                if ((outer > inner && outer > 0.5 * total) || mostlyCovered)
                    flip[ci] = true;
                else if (both > 0.5 * total && inner < 0.25 * total && outer < 0.25 * total)
                    flip[ci] = volumeArea.x < 0;
            });
            var turned = new HashSet<int>();        // vertices of turned parts: their normals turn with them
            for (int ci = 0; ci < closedComps.Count; ++ci) {
                if (flip[ci] == false)
                    continue;
                foreach (int tid in closedComps[ci]) {
                    m.ReverseTriOrientation(tid);
                    foreach (int v in m.GetTriangle(tid).array)
                        if (m.HasVertexNormals && turned.Add(v))
                            m.SetVertexNormal(v, -m.GetVertexNormal(v));
                }
                flipped++;
            }
            return m;
        }

        // are up to 64 vertices of these triangles of m all in the part with this box and tree?
        static bool lies_in(DMesh3 m, int[] tris, AxisAlignedBox3d box, Lazy<DMeshAABBTree3> other)
        {
            int n = Math.Min(64, tris.Length);
            for (int k = 0; k < n; ++k) {
                Vector3d p = m.GetVertex(m.GetTriangle(tris[(int)((long)k * tris.Length / n)])[k % 3]);
                if (box.Contains(p) == false || Math.Abs(other.Value.FastWindingNumber(p)) <= 0.5)
                    return false;
            }
            return true;
        }

        // the winding number of tree right beside the centre c of a triangle with this normal and area, on the side of the normal (1) or the other one (-1)
        static double winding_beside(DMeshAABBTree3 tree, Vector3d c, Vector3d n, double area, int side)
        {
            return tree.FastWindingNumber(c + side * 1e-4 * Math.Sqrt(area) * n);
        }

        /// <summary>
        /// Collapses the triangles below the degenerate area of NotCleanReason (1e-12 * diagonal^2): for each, its
        /// shortest edge that is shorter than maxCollapse * diagonal and whose collapse keeps the mesh valid (link
        /// condition), the vertices moved to the midpoint; where the surface has a neck of three edges that short there (and of a degenerate area), it is
        /// cut and both rims are closed; otherwise an edge flipped, the longest first (caps).
        /// Closed components with a sliver and a total area below 1e-8 * diagonal^2 are removed (also a small but
        /// real separate part, about 1e-4 * diagonal across). Unlike MeshPostRepairCleanup it does not avoid
        /// distorting or folding the neighbours: they are tiny (the slivers come from intersection points that
        /// nearly coincide), so the caller has to check for (and resolve) self-intersections afterwards.
        /// Returns the triangles collapsed, flipped or removed.
        /// </summary>
        public static int CollapseSlivers(DMesh3 mesh, double maxCollapse = 1e-4, int maxPasses = 5)
        {
            return collapse_slivers(mesh, maxCollapse, maxPasses, double.NaN, double.NaN);
        }

        // CollapseSlivers relative to the diagonal diag (MeshRobustRepair: that of the largest connected component; NaN: that of
        // the bounds of the triangles, taken after the scaling below, as the diagonal itself overflows above about 1e154)
        // moveDiag: the diagonal of maxCollapse and of the tiny components removed, if below diag (NaN: diag)
        internal static int collapse_slivers(DMesh3 mesh, double maxCollapse, int maxPasses, double diag, double moveDiag)
        {
            // outside an extent of [2^-100, 2^100] the squares of the lengths and areas overflow or underflow: work on
            // the mesh scaled by a power of two to an extent of about 1 (exact) and scale it back
            double s = MeshRepairMetrics.unit_scale_for_mesh(mesh);
            if (s == 1)
                return collapse_slivers_unit(mesh, maxCollapse, maxPasses, double.IsNaN(diag) ? MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength : diag, moveDiag);
            MeshRepairMetrics.ScaleVertices(mesh, s);
            try {
                return collapse_slivers_unit(mesh, maxCollapse, maxPasses, double.IsNaN(diag) ? MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength : s * diag, s * moveDiag);
            } finally {
                MeshRepairMetrics.ScaleVertices(mesh, 1 / s);
            }
        }

        static int collapse_slivers_unit(DMesh3 mesh, double maxCollapse, int maxPasses, double diag, double moveDiag)
        {
            if (!(moveDiag > 0 && moveDiag < diag))
                moveDiag = diag;
            double areaEps = 1e-12 * diag * diag, maxLength = maxCollapse * moveDiag, tinyArea = 1e4 * (1e-12 * moveDiag * moveDiag);
            int fixedCount = 0;
            for (int pass = 0; pass < maxPasses; ++pass) {
                int n = 0;
                foreach (int tid in mesh.TriangleIndices().ToArray()) {
                    if (mesh.IsTriangle(tid) == false || mesh.GetTriArea(tid) >= areaEps)
                        continue;
                    Index3i tv = mesh.GetTriangle(tid);
                    Index3i te = mesh.GetTriEdges(tid);
                    int[] order = { 0, 1, 2 };
                    double[] len = new double[3];
                    for (int k = 0; k < 3; ++k)
                        len[k] = mesh.GetVertex(tv[k]).Distance(mesh.GetVertex(tv[(k + 1) % 3]));
                    Array.Sort((double[])len.Clone(), order);
                    bool done = false;
                    foreach (int k in order) {
                        if (len[k] >= maxLength)
                            break;
                        Index2i ev = mesh.GetEdgeV(te[k]);
                        Vector3d mid = 0.5 * (mesh.GetVertex(ev.a) + mesh.GetVertex(ev.b));
                        DMesh3.EdgeCollapseInfo info;
                        if (mesh.CollapseEdge(ev.a, ev.b, out info) == MeshResult.Ok) {
                            mesh.SetVertex(info.vKept, mid);
                            done = true;
                            break;
                        }
                        if (cut_neck(mesh, ev, maxLength, areaEps)) {
                            done = true;
                            break;
                        }
                    }
                    // otherwise flip an edge (longest first): caps, and needles whose ends have more than two common
                    // neighbours (the collapse would not be manifold) until the next pass
                    for (int j = 2; j >= 0 && done == false; --j) {
                        DMesh3.EdgeFlipInfo flip;
                        done = mesh.FlipEdge(te[order[j]], out flip) == MeshResult.Ok;
                    }
                    if (done)
                        n++;
                }
                // tiny closed components with slivers (eg a flat tetrahedron where intersection points nearly
                // coincide): removed, they enclose no volume to speak of
                n += remove_tiny_components(mesh, areaEps, tinyArea);
                fixedCount += n;
                if (n == 0)
                    break;
            }
            return fixedCount;
        }

        // A short edge whose ends have a third neighbour close by in common: the surface has a neck there, a ring of three edges
        // that is no triangle, and no edge of the ring can be collapsed. Cut along the ring, the two rims closed with a triangle each: the
        // surface stays where it is, and the needles beside the ring can be collapsed on both sides. The caller separates the parts, which touch there
        internal static bool cut_neck(DMesh3 mesh, Index2i ends, double maxLength, double areaEps)
        {
            int eid = mesh.FindEdge(ends.a, ends.b);
            if (eid == DMesh3.InvalidID || mesh.IsBoundaryEdge(eid))
                return false;
            Index2i opposite = mesh.GetEdgeOpposingV(eid);
            Vector3d a = mesh.GetVertex(ends.a), b = mesh.GetVertex(ends.b);
            foreach (int w in mesh.VtxVerticesItr(ends.a).OrderBy(v => v).ToArray()) {
                if (w == opposite.a || w == opposite.b || mesh.FindEdge(ends.b, w) == DMesh3.InvalidID)
                    continue;
                Vector3d c = mesh.GetVertex(w);
                if (a.Distance(c) < maxLength && b.Distance(c) < maxLength && MathUtil.Area(a, b, c) < areaEps && cut_ring(mesh, new Index3i(ends.a, ends.b, w)))
                    return true;
            }
            return false;
        }

        static bool cut_ring(DMesh3 mesh, Index3i ring)
        {
            for (int k = 0; k < 3; ++k)
                if (mesh.IsBoundaryVertex(ring[k]) || mesh.IsBowtieVertex(ring[k]))
                    return false;
            // the triangles at the ring on the side of those that run along it in its direction
            var side = new HashSet<int>();
            for (int k = 0; k < 3; ++k) {
                int v = ring[k], before = ring[(k + 2) % 3], after = ring[(k + 1) % 3];
                for (int far = after; far != before;) {
                    int tid = triangle_along(mesh, v, far);
                    if (tid == DMesh3.InvalidID)
                        return false;
                    side.Add(tid);
                    Index3i t = mesh.GetTriangle(tid);
                    far = t.a == v ? t.c : t.b == v ? t.a : t.b;
                }
            }
            var triangles = side.OrderBy(t => t).Select(t => new KeyValuePair<Index3i, int>(mesh.GetTriangle(t), mesh.GetTriangleGroup(t))).ToArray();
            foreach (int tid in side)
                mesh.RemoveTriangle(tid, false, false);
            int[] copy = { mesh.AppendVertex(mesh, ring.a), mesh.AppendVertex(mesh, ring.b), mesh.AppendVertex(mesh, ring.c) };
            int of(int v) => v == ring.a ? copy[0] : v == ring.b ? copy[1] : v == ring.c ? copy[2] : v;
            foreach (var t in triangles)
                mesh.AppendTriangle(new Index3i(of(t.Key.a), of(t.Key.b), of(t.Key.c)), t.Value);
            // (each lid with the triangle group of its own side)
            int other = mesh.FindEdge(ring.a, ring.b);
            mesh.AppendTriangle(ring, mesh.GetTriangleGroup(other == DMesh3.InvalidID ? DMesh3.InvalidID : mesh.GetEdgeT(other).a));
            mesh.AppendTriangle(new Index3i(copy[2], copy[1], copy[0]), triangles[0].Value);
            return true;
        }

        // the triangle that has the edge from a to b in this direction
        static int triangle_along(DMesh3 mesh, int a, int b)
        {
            int eid = mesh.FindEdge(a, b);
            if (eid == DMesh3.InvalidID)
                return DMesh3.InvalidID;
            Index2i et = mesh.GetEdgeT(eid);
            foreach (int tid in new[] { et.a, et.b }) {
                if (tid == DMesh3.InvalidID)
                    continue;
                Index3i t = mesh.GetTriangle(tid);
                if ((t.a == a && t.b == b) || (t.b == a && t.c == b) || (t.c == a && t.a == b))
                    return tid;
            }
            return DMesh3.InvalidID;
        }

        static int remove_tiny_components(DMesh3 mesh, double areaEps, double tinyArea)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            int removed = 0;
            foreach (var comp in comps.Components) {
                // closed, a sliver, and in all below tinyArea (1e-8 * diagonal^2 of the largest part); an open
                // component is kept: it may close the rest by position (sheets that touch with their own vertices)
                if (comp.Indices.Any(tid => mesh.GetTriArea(tid) < areaEps) == false || comp.Indices.Sum(tid => mesh.GetTriArea(tid)) >= tinyArea)
                    continue;
                if (comp.Indices.Any(tid => { Index3i te = mesh.GetTriEdges(tid); return mesh.IsBoundaryEdge(te.a) || mesh.IsBoundaryEdge(te.b) || mesh.IsBoundaryEdge(te.c); }))
                    continue;
                foreach (int tid in comp.Indices)
                    mesh.RemoveTriangle(tid, true, false);
                removed += comp.Indices.Length;
            }
            return removed;
        }

        /// <summary>
        /// Vertices at the same position (eg from splitting a non-manifold vertex or edge into manifold sheets)
        /// make their sheets touch there. Each is moved by fraction of the way towards the centroid of its
        /// neighbours, so the sheets separate. Returns the number of vertices moved.
        /// </summary>
        public static int SeparateTouchingVertices(DMesh3 mesh, double fraction)
        {
            return SeparateTouchingVertices(mesh, fraction, null, null);
        }

        /// <summary> as SeparateTouchingVertices(mesh, fraction), and adds the vertices moved to moved (if not null) </summary>
        public static int SeparateTouchingVertices(DMesh3 mesh, double fraction, List<int> moved)
        {
            return SeparateTouchingVertices(mesh, fraction, moved, null);
        }

        // (each move from -> to is told to onMove, if not null)
        static int SeparateTouchingVertices(DMesh3 mesh, double fraction, List<int> moved, Action<Vector3d, Vector3d> onMove)
        {
            var at = new Dictionary<Vector3d, List<int>>();
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                List<int> list;
                if (at.TryGetValue(v, out list) == false)
                    at[v] = list = new List<int>();
                list.Add(vid);
            }
            var moves = new List<KeyValuePair<int, Vector3d>>();
            foreach (var kv in at) {
                if (kv.Value.Count < 2)
                    continue;
                foreach (int vid in kv.Value) {
                    Vector3d c = Vector3d.Zero;
                    int n = 0;
                    foreach (int nb in mesh.VtxVerticesItr(vid)) {
                        c += mesh.GetVertex(nb);
                        n++;
                    }
                    if (n > 0)
                        moves.Add(new KeyValuePair<int, Vector3d>(vid, kv.Key + fraction * (c / n - kv.Key)));
                }
            }
            foreach (var m in moves) {
                onMove?.Invoke(mesh.GetVertex(m.Key), m.Value);
                mesh.SetVertex(m.Key, m.Value);
                moved?.Add(m.Key);
            }
            return moves.Count;
        }

        /// <summary>
        /// "" if the mesh is clean (see class comment), otherwise the first problem found, one of "empty",
        /// "not closed", "bowties", "degenerate triangles" (area &lt; 1e-12 * diagonal^2, of the bounds of the triangles),
        /// "inconsistent orientation" (an interior edge whose two triangles run the same way), "inside-out components" (by the nonzero rule: not an outward shell inside an outward one),
        /// "self-intersections" (exact; pairs of triangles that only touch count, also at positions where vertices coincide: a boolean result
        /// that touches itself, ExactMeshBoolean.Contacts &gt; 0, gets this reason although ExactMeshBoolean.RoundingClean is true, which
        /// exempts the contacts of the exact result; SolidBooleanPipeline.Report.OnlyContacts tells such a result from one with a crossing).
        /// Useful as a test assertion: NotCleanReason(mesh) == "".
        /// Stops at the first problem, which can hide the others (eg degenerate triangles hide self-intersections):
        /// NotCleanReasons / FindDefects report all of them.
        /// </summary>
        public static string NotCleanReason(DMesh3 mesh, bool checkSelfIntersections = true)
        {
            return not_clean_reason_cached(mesh, checkSelfIntersections, null);
        }

        internal static string NotCleanReasonCancellable(DMesh3 mesh, bool checkSelfIntersections, Func<bool> cancelF, System.Threading.CancellationToken cancellation = default(System.Threading.CancellationToken))
        {
            return not_clean_reason_cached(mesh, checkSelfIntersections, null, cancelF, cancellation);
        }

        static bool is_cancelled(Func<bool> cancelF, System.Threading.CancellationToken cancellation)
        {
            return cancellation.IsCancellationRequested || (cancelF != null && cancelF());
        }

        static string not_clean_reason_cached(DMesh3 mesh, bool checkSelfIntersections, MeshPostRepairCleanup.InvertedComponentsCache cache, Func<bool> cancelF = null, System.Threading.CancellationToken cancellation = default(System.Threading.CancellationToken))
        {
            int hit = 0;
            bool canCancel = cancelF != null || cancellation.CanBeCanceled;
            Func<bool> latched = canCancel ? (Func<bool>)(() => {
                if (System.Threading.Volatile.Read(ref hit) != 0) return true;
                if (cancellation.IsCancellationRequested || (cancelF != null && cancelF())) {
                    System.Threading.Volatile.Write(ref hit, 1);
                    return true;
                }
                return false;
            }) : null;
            if (latched != null && latched()) return "cancelled";
            string early = not_clean_before_orientation(mesh);
            if (early != "") return early;
            if (latched != null && latched()) return "cancelled";
            if (MeshRepairMetrics.InconsistentlyOrientedEdges(mesh) > 0) return "inconsistent orientation";
            if (latched != null && latched()) return "cancelled";
            bool flips = cache == null
                ? MeshPostRepairCleanup.HasOrientationFlips(mesh, latched)
                : MeshPostRepairCleanup.OrientationFlips(mesh, cache).Count > 0;
            if (latched != null && latched()) return "cancelled";
            if (flips) return "inside-out components";
            if (checkSelfIntersections) {
                if (latched == null) {
                    if (MeshRepairMetrics.HasSelfIntersections(mesh)) return "self-intersections";
                } else {
                    List<Index2i> pairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(mesh, 0, cancellation, latched, out bool siCancelled);
                    if (siCancelled || System.Threading.Volatile.Read(ref hit) != 0) return "cancelled";
                    if (pairs.Count > 0) return "self-intersections";
                }
            }
            return "";
        }

        // the first four checks of NotCleanReason (empty, not closed, bowties, degenerate triangles): used where a caller
        // only checks whether the mesh has degenerate triangles before running orientation or self-intersection checks
        static string not_clean_before_orientation(DMesh3 mesh)
        {
            if (mesh.TriangleCount == 0) return "empty";
            if (mesh.IsClosed() == false) return "not closed";
            if (any_bowtie_vertex(mesh)) return "bowties";
            if (has_degenerate_triangles(mesh)) return "degenerate triangles";
            return "";
        }

        /// <summary> the checks of NotCleanReason, as flags (FindDefects) </summary>
        [Flags]
        public enum Defects
        {
            None = 0,
            Empty = 1,
            NotClosed = 2,
            Bowties = 4,
            DegenerateTriangles = 8,
            InconsistentOrientation = 16,
            InsideOutComponents = 32,
            SelfIntersections = 64
        }

        /// <summary>
        /// every failed check of NotCleanReason (None if the mesh is clean). An empty mesh is Empty only. Every other
        /// check runs whatever the earlier ones found: inside-out components are searched among the closed
        /// components, self-intersections ignore exactly degenerate triangles. A defect can follow from another one
        /// (the volume of a component with inconsistent orientation, and so inside-out, is not meaningful). Costs
        /// as much as NotCleanReason on a clean mesh; on an unclean one all checks run (with
        /// checkSelfIntersections also the expensive one).
        /// </summary>
        public static Defects FindDefects(DMesh3 mesh, bool checkSelfIntersections = true)
        {
            if (mesh.TriangleCount == 0) return Defects.Empty;
            Defects d = Defects.None;
            if (mesh.IsClosed() == false) d |= Defects.NotClosed;
            if (any_bowtie_vertex(mesh)) d |= Defects.Bowties;
            if (has_degenerate_triangles(mesh)) d |= Defects.DegenerateTriangles;
            if (MeshRepairMetrics.InconsistentlyOrientedEdges(mesh) > 0) d |= Defects.InconsistentOrientation;
            if (MeshPostRepairCleanup.HasOrientationFlips(mesh)) d |= Defects.InsideOutComponents;
            if (checkSelfIntersections && MeshRepairMetrics.HasSelfIntersections(mesh)) d |= Defects.SelfIntersections;
            return d;
        }

        /// <summary>
        /// the reasons of NotCleanReason for the defects, in its order, separated by ", " ("" for None; bits that are
        /// no Defects value are ignored): the first one is what NotCleanReason returns
        /// </summary>
        public static string DescribeDefects(Defects defects)
        {
            var reasons = new List<string>();
            foreach (var kv in defect_reasons)
                if ((defects & kv.Key) != 0)
                    reasons.Add(kv.Value);
            return string.Join(", ", reasons);
        }

        /// <summary>
        /// all reasons why the mesh is not clean, eg "degenerate triangles, inside-out components" ("" if it is clean):
        /// DescribeDefects(FindDefects(mesh, checkSelfIntersections)). Starts with NotCleanReason(mesh, checkSelfIntersections).
        /// For a report: to decide on a single reason, compare NotCleanReason (or test the flags of FindDefects),
        /// not this string, which names more than one reason when there are several defects.
        /// </summary>
        public static string NotCleanReasons(DMesh3 mesh, bool checkSelfIntersections = true)
        {
            return DescribeDefects(FindDefects(mesh, checkSelfIntersections));
        }

        // the last Apply(): whether the exact resolve ran once more relative to the largest component, and the share of
        // global_scale_share that decided it (benchmarks)
        internal bool ScaleRetry;
        internal double MaxScaleErosionShare;
        // the mesh whose exact resolve found it not closed by the winding number in the last Apply() (null: none); its
        // retry would fail the same way
        DMesh3 notClosedFrom;

        // the largest share, over the connected components, of a component's area in triangles below the degenerate
        // area of NotCleanReason (0 with fewer than two components)
        static double global_scale_share(DMesh3 mesh)
        {
            double diag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
            double areaEps = 1e-12 * diag * diag;
            int[] componentOf;
            List<AxisAlignedBox3d> boxes = MeshRepairMetrics.ComponentBoxes(mesh, out componentOf);
            if (boxes.Count < 2)
                return 0;
            var total = new double[boxes.Count];
            var below = new double[boxes.Count];
            foreach (int t in mesh.TriangleIndices()) {
                int c = componentOf[mesh.GetTriangle(t).a];
                double a = mesh.GetTriArea(t);
                total[c] += a;
                if (a < areaEps)
                    below[c] += a;
            }
            double share = 0;
            for (int c = 0; c < boxes.Count; ++c)
                if (below[c] > 0)
                    share = Math.Max(share, below[c] / total[c]);
            return share;
        }

        // NotCleanReason without self-intersections, the degenerate area relative to the diagonal of the largest
        // connected component (MeshRepairMetrics.LargestComponentDiagonal), NotCleanReason's if that is not finite
        static string not_clean_reason_at_scale(DMesh3 mesh, MeshPostRepairCleanup.InvertedComponentsCache cache = null)
        {
            string reason = not_clean_reason_cached(mesh, false, cache);
            if (reason != "degenerate triangles")
                return reason;
            double scale = MeshRepairMetrics.LargestComponentDiagonal(mesh);
            if (!(scale > 0 && scale < double.PositiveInfinity))
                return reason;
            double areaEps = 1e-12 * scale * scale;
            if (mesh.TriangleIndices().Any(t => mesh.GetTriArea(t) < areaEps)) return "degenerate triangles";
            if (MeshRepairMetrics.InconsistentlyOrientedEdges(mesh) > 0) return "inconsistent orientation";
            if (cache == null ? MeshPostRepairCleanup.HasOrientationFlips(mesh) : MeshPostRepairCleanup.OrientationFlips(mesh, cache).Count > 0) return "inside-out components";
            return "";
        }

        // MeshIterators.BowtieVertices(mesh).Any(), the vertex ranges in parallel (reads only; the answer is a bool, so
        // it does not depend on the threads)
        static bool any_bowtie_vertex(DMesh3 mesh)
        {
            return any_in_blocks(mesh.MaxVertexID, (i) => mesh.IsVertex(i) && mesh.IsBowtieVertex(i));
        }

        // mesh.TriangleIndices().Any(f), the triangle id ranges in parallel (f must only read the mesh)
        static bool any_triangle(DMesh3 mesh, Func<int, bool> f)
        {
            return any_in_blocks(mesh.MaxTriangleID, (t) => mesh.IsTriangle(t) && f(t));
        }

        // is f(i) true for some i in [0, n)? Blocks of ids in parallel for large n, stopping once one is found
        static bool any_in_blocks(int n, Func<int, bool> f)
        {
            const int Block = 8192;
            if (n <= 2 * Block) {
                for (int i = 0; i < n; ++i)
                    if (f(i)) return true;
                return false;
            }
            int blocks = (n + Block - 1) / Block;
            int found = 0;
            gParallel.ForRange(blocks, () => 0, (b, unused) => {
                if (System.Threading.Volatile.Read(ref found) != 0) return;
                for (int i = b * Block, e = Math.Min(n, i + Block); i < e; ++i)
                    if (f(i)) { System.Threading.Volatile.Write(ref found, 1); return; }
            });
            return found != 0;
        }

        // a triangle with area below 1e-12 * diagonal^2 (of the bounds of the triangles). Outside an extent of
        // [2^-100, 2^100] the test runs on coordinate differences scaled by a power of two to an extent of about 1
        // (exact, MeshRepairMetrics.unit_scale): the area (the length of a cross product, a fourth power of the edges
        // inside) underflowed below edges of about 2^-255, so well-shaped triangles were degenerate; below a diagonal
        // of about 2^-517 the threshold underflowed to 0 and no triangle was, not even an exactly flat one. Differences,
        // not coordinates: a tiny extent far from the origin would overflow when its coordinates are scaled up. 2^k
        // scales give the same answer
        /// <summary> true if a triangle is below the degenerate area of NotCleanReason (1e-12 of the squared diagonal of the mesh's own bounds) </summary>
        internal static bool HasDegenerateTriangles(DMesh3 mesh) { return has_degenerate_triangles(mesh); }

        static bool has_degenerate_triangles(DMesh3 mesh)
        {
            return has_degenerate_triangles(mesh, MeshRepairMetrics.TriangleBounds(mesh));
        }

        // a triangle below the degenerate area of NotCleanReason relative to the diagonal of box (the mesh's own bounds, or those of a whole scene)
        static bool has_degenerate_triangles(DMesh3 mesh, AxisAlignedBox3d box)
        {
            double s = MeshRepairMetrics.unit_scale(box, -100, 100);
            if (s == 1) {
                double diag = box.DiagonalLength;
                double areaEps = 1e-12 * diag * diag;
                return any_triangle(mesh, t => mesh.GetTriArea(t) < areaEps);
            }
            double d = scaled_difference(box.Max, box.Min, s).Length, eps = 1e-12 * d * d;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int t in mesh.TriangleIndices()) {
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                if (0.5 * scaled_difference(b, a, s).Cross(scaled_difference(c, a, s)).Length < eps)
                    return true;
            }
            return false;
        }

        // s * (p - q), exact for a power of two s unless subnormal: the difference first (it cannot overflow where the
        // scaled coordinates would, a tiny extent far from the origin), or, where the difference overflows (an extent
        // above 2^1024), the difference of the scaled coordinates
        internal static Vector3d scaled_difference(Vector3d p, Vector3d q, double s)
        {
            Vector3d d = p - q;
            if (Math.Abs(d.x) <= double.MaxValue && Math.Abs(d.y) <= double.MaxValue && Math.Abs(d.z) <= double.MaxValue)
                return s * d;
            return s * p - s * q;
        }
    }
}
