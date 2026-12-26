// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using g3.CoreMathPort;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Collections.Generic;
using g3;

// Quad remesher: repair of faces that leave the surface or cross each other
namespace gs
{
    public partial class QuadRemesher
    {
        // The angle at p of the direction towards q along the surface of mesh: the triangles of a shortest triangle path (by centroid
        // distances) from the triangle nearest p to the one nearest q are unfolded into the plane of the first, counter-clockwise about its
        // normal; NaN if there is no path within the bounds. Unlike the tangent plane of one vertex normal this is the same for both ends of a link
        // at a fold, so the rotation systems of the vertices agree there (the cause of the figure-8 loops of 1689).

        internal static double SurfaceAngle(DMesh3 mesh, DMeshAABBTree3 tree, int tp, Vector3d p, Vector3d q, int maxTris = SurfaceMaxTriangles)
        {
            Vector2d dv = SurfaceVector(mesh, tree, tp, p, q, maxTris);
            if (double.IsNaN(dv.x) || dv.LengthSquared == 0) return double.NaN;
            return CoreMath.Atan2(dv.y, dv.x);
        }

        /// <summary> the vector from p to q in the chart of the unfolded strip (see SurfaceAngle); NaN components if there is none </summary>
        internal static Vector2d SurfaceVector(DMesh3 mesh, DMeshAABBTree3 tree, int tp, Vector3d p, Vector3d q, int maxTris = SurfaceMaxTriangles)
        {
            Vector2d none = new Vector2d(double.NaN, double.NaN);
            int tq = tree.FindNearestTriangle(q);
            if (tp < 0 || tq < 0) return none;
            var prev = new Dictionary<int, int>(); var dist = new Dictionary<int, double>(); var done = new HashSet<int>();
            var open = new MeshChartSegmentation.GrowHeap(64); dist[tp] = 0; open.Push(0, tp, 0); prev[tp] = -1;   // (ordered by (distance, triangle), as the SortedSet<(double, int)> it replaces)
            int expanded = 0;
            double d; int tc, unusedChart;
            while (open.Pop(out d, out tc, out unusedChart)) {
                if (!done.Add(tc)) continue;
                if (tc == tq) break;
                if (++expanded > SurfaceMaxExpanded) return none;
                Vector3d ct = mesh.GetTriCentroid(tc);
                Index3i nbs = mesh.GetTriNeighbourTris(tc);
                for (int i = 0; i < 3; ++i) {
                    int nb = nbs[i];
                    if (nb < 0 || done.Contains(nb)) continue;
                    double nd = d + (mesh.GetTriCentroid(nb) - ct).Length;
                    double od;
                    if (!dist.TryGetValue(nb, out od) || nd < od) { dist[nb] = nd; prev[nb] = tc; open.Push(nd, nb, 0); }
                }
            }
            if (!done.Contains(tq)) return none;
            var path = new List<int>(); for (int t = tq; t >= 0; t = prev[t]) path.Add(t); path.Reverse();
            if (path.Count > maxTris) return none;
            var pos2 = new Dictionary<int, Vector2d>();
            Index3i t0 = mesh.GetTriangle(path[0]);
            Vector3d a3 = mesh.GetVertex(t0.a), b3 = mesh.GetVertex(t0.b), c3 = mesh.GetVertex(t0.c);
            // (Normalize(0), not Normalized: the cross product scales with length squared, and Normalized zeroes a vector shorter than 2.2e-16)
            Vector3d e1 = b3 - a3, n = (b3 - a3).Cross(c3 - a3);
            e1.Normalize(0); n.Normalize(0);
            Vector3d e2 = n.Cross(e1);
            pos2[t0.a] = Vector2d.Zero; pos2[t0.b] = new Vector2d((b3 - a3).Dot(e1), (b3 - a3).Dot(e2)); pos2[t0.c] = new Vector2d((c3 - a3).Dot(e1), (c3 - a3).Dot(e2));
            Vector2d p2 = Bary(path[0], p);        // (before the other triangles are placed: a vertex of the first triangle can be placed again)
            for (int k = 1; k < path.Count; ++k) {
                Index3i tprev = mesh.GetTriangle(path[k - 1]), tcur = mesh.GetTriangle(path[k]);
                int pv = -1, qv = -1, rv = -1, sv = -1;
                for (int i = 0; i < 3; ++i) { if (tcur[i] == tprev.a || tcur[i] == tprev.b || tcur[i] == tprev.c) { if (pv < 0) pv = tcur[i]; else qv = tcur[i]; } else rv = tcur[i]; }
                for (int i = 0; i < 3; ++i) if (tprev[i] != pv && tprev[i] != qv) sv = tprev[i];
                if (pv < 0 || qv < 0 || rv < 0 || sv < 0) return none;
                Vector2d P = pos2[pv], Q = pos2[qv], S = pos2[sv];
                double lpr = (mesh.GetVertex(pv) - mesh.GetVertex(rv)).Length, lqr = (mesh.GetVertex(qv) - mesh.GetVertex(rv)).Length;
                Vector2d pq = Q - P; double dd = pq.Length; if (dd == 0) return none;
                double x = (lpr * lpr - lqr * lqr + dd * dd) / (2 * dd); double y2 = lpr * lpr - x * x; double y = y2 > 0 ? Math.Sqrt(y2) : 0;
                Vector2d ex = pq / dd, ey = new Vector2d(-ex.y, ex.x);
                double side = Math.Sign(ex.x * (S - P).y - ex.y * (S - P).x);
                if (side == 0) return none;                  // a degenerate triangle: no side to unfold to
                pos2[rv] = P + x * ex + (side > 0 ? -y : y) * ey;
            }
            Vector2d Bary(int tid, Vector3d pt)
            {
                var dq = MeshQueries.TriangleDistance(mesh, tid, pt); Vector3d bc = dq.TriangleBaryCoords; Index3i tt = mesh.GetTriangle(tid);
                return bc.x * pos2[tt.a] + bc.y * pos2[tt.b] + bc.z * pos2[tt.c];
            }
            Vector2d q2 = Bary(path[path.Count - 1], q);
            return q2 - p2;
        }

        // Rebuilds the faces of g with the neighbour order from surface directions at the vertices of the loops that BuildFaces drops for
        // their length (up to SurfaceMaxLoop) or a repeated vertex, and keeps the result only if it drops strictly fewer faces, has no more boundary
        // edges and no face with a repeated vertex (one pass: more rounds changed none of the default configurations of the tests); nothing is
        // changed if no face is dropped, or if a vertex has a neighbour that cannot be reached within the bounds (its order stays).
        internal static DPolyMesh SurfaceRotationRepair(PolyGraph g, DMesh3 mesh, int maxSides, DPolyMesh current, ref int dropped)
        {
            if (dropped <= 0) return current;
            HashSet<int> bad = BadLoopVertices(CopyGraph(g), maxSides, null, SurfaceMaxLoop);
            if (!SurfaceRepairApplies(bad.Count)) return current;
            var tree = new DMeshAABBTree3(mesh, true);
            Dictionary<int, int[]> rot = SurfaceRotations(g, mesh, bad, tree);
            if (rot.Count == 0) return current;
            int originalBoundary = BoundaryEdgeCount(current);
            DPolyMesh best = current; int bestDropped = dropped;
            int d; DPolyMesh r = BuildFaces(CopyGraph(g), maxSides, out d, rot, SurfaceRescue(g, mesh, tree));
            if (SurfaceRebuildAccepted(r, d, bestDropped, originalBoundary)) { best = r; bestDropped = d; }
            if (bestDropped > 0) {
                // loops that are still bad with the surface orders: two links of them that cross each other on the surface (not in space: they may pass a fold apart)
                var removed = SurfaceCrossings(g, mesh, tree, StillBadVertices(g, maxSides, rot));
                if (removed.Count > 0) {
                    DPolyMesh r2 = RebuildWithoutLinks(g, removed, mesh, tree, maxSides, rot, out d);
                    if (SurfaceRebuildAccepted(r2, d, bestDropped, originalBoundary)) { best = r2; bestDropped = d; }
                }
            }
            dropped = bestDropped;
            return best;
        }

        /// <summary> the rescue of BuildFaces for the faces of the graph: a loop whose surface angles say that it is a face </summary>
        static Func<int[], bool> SurfaceRescue(PolyGraph g, DMesh3 mesh, DMeshAABBTree3 tree)
        {
            return loop => SurfaceFaceDeviation(g, mesh, tree, loop) <= SurfaceSliverTolerance;
        }

        /// <summary> a rebuild is kept if it drops strictly fewer faces than the best so far, has no face with a repeated vertex and no more boundary edges than the result the repair started from </summary>
        internal static bool SurfaceRebuildAccepted(DPolyMesh rebuilt, int rebuiltDropped, int bestDropped, int originalBoundary)
        {
            return rebuiltDropped < bestDropped && HasNoRepeatedVertex(rebuilt) && BoundaryEdgeCount(rebuilt) <= originalBoundary;
        }

        /// <summary> the vertices of the loops that are still bad when the neighbours of the vertices with an entry in rot are ordered by it </summary>
        internal static HashSet<int> StillBadVertices(PolyGraph g, int maxSides, Dictionary<int, int[]> rot)
        {
            return BadLoopVertices(CopyGraph(g), maxSides, rot, SurfaceMaxLoop);
        }

        /// <summary>
        /// The faces of a copy of g without the links, with the surface orders of rot where the vertex kept its neighbours and recomputed ones (an entry of rot for an end of a removed
        /// link would not fit its new neighbours: it is removed, and the vertex gets none if a direction cannot be found), and the rescue of the surface repair.
        /// </summary>
        internal static DPolyMesh RebuildWithoutLinks(PolyGraph g, IList<Tuple<int, int>> links, DMesh3 mesh, DMeshAABBTree3 tree, int maxSides, Dictionary<int, int[]> rot, out int dropped)
        {
            PolyGraph c = CopyGraph(g);
            foreach (var e in links) c.Unlink(e.Item1, e.Item2);
            var ends = links.SelectMany(e => new[] { e.Item1, e.Item2 }).Distinct().OrderBy(x => x).ToList();
            var rot2 = RotationsAfterRemoval(c, ends, mesh, tree, rot);
            return BuildFaces(CopyGraph(c), maxSides, out dropped, rot2, SurfaceRescue(c, mesh, tree));
        }

        /// <summary> rot without the entries of the vertices (the ends of removed links) and with the surface orders of their remaining neighbours in g </summary>
        internal static Dictionary<int, int[]> RotationsAfterRemoval(PolyGraph g, IList<int> ends, DMesh3 mesh, DMeshAABBTree3 tree, Dictionary<int, int[]> rot)
        {
            var rot2 = new Dictionary<int, int[]>(rot);
            foreach (int v in ends) rot2.Remove(v);
            foreach (var kv in SurfaceRotations(g, mesh, ends, tree)) rot2[kv.Key] = kv.Value;
            return rot2;
        }

        /// <summary>
        /// The links among those at the vertices that cross another one on the surface: both are drawn in the chart of the strip of triangles from the first end of one (the
        /// vertices with the lower number), and cross there properly. The pairs are taken longest link first: the longer link of a pair goes (the one with the lower numbers on a tie), none that
        /// joins two boundary or crease vertices (a chain link, as in RemoveCrossings), and a pair of which a link is gone already is not looked at again. At most SurfaceMaxCrossingVertices
        /// vertices are looked at.
        /// </summary>
        internal static List<Tuple<int, int>> SurfaceCrossings(PolyGraph g, DMesh3 mesh, DMeshAABBTree3 tree, IEnumerable<int> vertices)
        {
            var result = new List<Tuple<int, int>>();
            var vs = vertices.Distinct().OrderBy(x => x).ToList();
            if (vs.Count == 0 || vs.Count > SurfaceMaxCrossingVertices) return result;
            var edges = new List<Tuple<int, int>>(); var seen = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (int v in vs) foreach (int w in g.Adj[v]) { int a = Math.Min(v, w), b = Math.Max(v, w); if (seen.Add(((long)a << 32) | (uint)b)) edges.Add(Tuple.Create(a, b)); }
            var len = edges.Select(e => (g.Pos[e.Item1] - g.Pos[e.Item2]).Length).ToList();
            var chart = new Dictionary<long, Vector2d>(EdgeKeyComparer.Instance);      // (a, x) -> the vector from a to x in the chart of a
            var start = new Dictionary<int, int>();
            Vector2d Vec(int a, int x)
            {
                long key = ((long)a << 32) | (uint)x; Vector2d v;
                if (chart.TryGetValue(key, out v)) return v;
                int tp; if (!start.TryGetValue(a, out tp)) { tp = tree.FindNearestTriangle(g.Pos[a]); start[a] = tp; }
                return chart[key] = SurfaceVector(mesh, tree, tp, g.Pos[a], g.Pos[x]);
            }
            var pairs = new List<int[]>();
            for (int i = 0; i < edges.Count; ++i)
                for (int j = i + 1; j < edges.Count; ++j) {
                    int a = edges[i].Item1, b = edges[i].Item2, c = edges[j].Item1, d = edges[j].Item2;
                    if (a == c || a == d || b == c || b == d) continue;
                    // (chord distance: the links of one patch of the surface are close)
                    if ((g.Pos[a] - g.Pos[c]).Length > 3 * Math.Max(len[i], len[j])) continue;
                    Vector2d vb = Vec(a, b), vc = Vec(a, c), vd = Vec(a, d);
                    if (double.IsNaN(vb.x) || double.IsNaN(vc.x) || double.IsNaN(vd.x)) continue;
                    if (ChartSegmentsCross(Vector2d.Zero, vb, vc, vd)) pairs.Add(new[] { i, j });
                }
            // the longest first (of a pair its longer link), ties by the numbers
            pairs.Sort((p, q) => {
                double lp = Math.Max(len[p[0]], len[p[1]]), lq = Math.Max(len[q[0]], len[q[1]]);
                int c = lq.CompareTo(lp); if (c != 0) return c;
                c = p[0].CompareTo(q[0]); return c != 0 ? c : p[1].CompareTo(q[1]);
            });
            var gone = new HashSet<int>();
            foreach (var pr in pairs) {
                int i = pr[0], j = pr[1];
                if (gone.Contains(i) || gone.Contains(j)) continue;
                int drop = len[i] > len[j] ? i : len[j] > len[i] ? j : i, keep = drop == i ? j : i;     // the longer; on a tie the first (lower numbers)
                if (IsChainLink(g, edges[drop].Item1, edges[drop].Item2)) { if (IsChainLink(g, edges[keep].Item1, edges[keep].Item2)) continue; drop = keep; }
                gone.Add(drop); result.Add(edges[drop]);
            }
            return result;
        }

        static bool ChartSegmentsCross(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            double o1 = Cross2(b - a, c - a), o2 = Cross2(b - a, d - a), o3 = Cross2(d - c, a - c), o4 = Cross2(d - c, b - c);
            return (o1 > 0 && o2 < 0 || o1 < 0 && o2 > 0) && (o3 > 0 && o4 < 0 || o3 < 0 && o4 > 0);
        }

        static double Cross2(Vector2d u, Vector2d v) { return u.x * v.y - u.y * v.x; }

        /// <summary> the neighbours of each of the vertices ordered by their direction along the surface; a vertex with a neighbour out of reach has no entry </summary>
        internal static Dictionary<int, int[]> SurfaceRotations(PolyGraph g, DMesh3 mesh, IEnumerable<int> vertices, DMeshAABBTree3 tree = null)
        {
            if (tree == null) tree = new DMeshAABBTree3(mesh, true);
            var rot = new Dictionary<int, int[]>();
            foreach (int v in vertices) {
                var nb = g.Adj[v]; var keys = new double[nb.Count]; var ids = nb.ToArray(); bool ok = true;
                int tp = tree.FindNearestTriangle(g.Pos[v]);
                for (int i = 0; i < ids.Length; ++i) { keys[i] = SurfaceAngle(mesh, tree, tp, g.Pos[v], g.Pos[ids[i]]); if (double.IsNaN(keys[i])) { ok = false; break; } }
                if (!ok) continue;
                Array.Sort(keys, ids); rot[v] = ids;
            }
            return rot;
        }

        /// <summary>
        /// The surface angle sum of a rescued face may be this far (radians) from (k - 2) pi. The sums of the 5 slivers of the 72 default configurations of the tests (gear 14, 16, 27,
        /// l-profile 35, 60) are 0 or about 1e-13 degrees from it (the faces are flat enough at their size); a sum across the cone of a corner is off by its angle defect (tens of
        /// degrees) and an inverted loop by 4 pi, so 1 degree is a margin of more than 1e12 against the data and well below any corner.
        /// </summary>
        internal const double SurfaceSliverTolerance = Math.PI / 180;

        /// <summary>
        /// How far the loop is from a face of the surface: the interior angles on its left (the side of a face of the traced loops), each from the surface directions to its
        /// previous and next vertex, add up to (k - 2) pi for a face and to (k + 2) pi for the same loop traced the other way round (the outer loop of a patch, an inverted face);
        /// this is the difference to (k - 2) pi (the turning number of the loop: it does not tell an embedded loop from one that winds twice). Two checks of the embedding come with it:
        /// no vertex twice and no two sides that cross properly in the chart (<see cref="IsSimpleInChart"/>: touching sides or a vertex on a side are not looked at), and no other link of a
        /// corner vertex strictly inside the wedge of its interior angle (a link of another vertex into the face is not looked at).
        /// Infinity if it is not, or if a direction cannot be found.
        /// </summary>
        internal static double SurfaceFaceDeviation(PolyGraph g, DMesh3 mesh, DMeshAABBTree3 tree, int[] loop)
        {
            int k = loop.Length;
            if (k < 3) return double.PositiveInfinity;
            for (int i = 0; i < k; ++i) for (int j = i + 1; j < k; ++j) if (loop[i] == loop[j]) return double.PositiveInfinity;
            if (!IsSimpleInChart(g, mesh, tree, loop)) return double.PositiveInfinity;
            double sum = 0;
            for (int i = 0; i < k; ++i) {
                int v = loop[i], prev = loop[(i + k - 1) % k], next = loop[(i + 1) % k];
                int tp = tree.FindNearestTriangle(g.Pos[v]);
                double an = SurfaceAngle(mesh, tree, tp, g.Pos[v], g.Pos[next]), ap = SurfaceAngle(mesh, tree, tp, g.Pos[v], g.Pos[prev]);
                if (double.IsNaN(an) || double.IsNaN(ap)) return double.PositiveInfinity;
                double ia = (ap - an) % (2 * Math.PI); if (ia < 0) ia += 2 * Math.PI;
                sum += ia;
                // a link of the vertex inside the wedge of the face (strictly between the sides to next and to prev) would run through the face
                foreach (int w in g.Adj[v]) {
                    if (w == prev || w == next) continue;
                    double aw = SurfaceAngle(mesh, tree, tp, g.Pos[v], g.Pos[w]);
                    if (double.IsNaN(aw)) continue;
                    double rel = (aw - an) % (2 * Math.PI); if (rel < 0) rel += 2 * Math.PI;
                    if (rel > 1e-9 && rel < ia - 1e-9) return double.PositiveInfinity;
                }
            }
            return Math.Abs(sum - (k - 2) * Math.PI);
        }

        /// <summary>
        /// The loop drawn in the chart of the strips of triangles from its first vertex (the vector to each of the others, see SurfaceVector) has no two sides that cross; false if a
        /// vertex is out of reach. A triangle is always simple.
        /// </summary>
        internal static bool IsSimpleInChart(PolyGraph g, DMesh3 mesh, DMeshAABBTree3 tree, int[] loop)
        {
            int k = loop.Length;
            if (k <= 3) return true;
            int tp = tree.FindNearestTriangle(g.Pos[loop[0]]);
            var pos = new Vector2d[k]; pos[0] = Vector2d.Zero;
            for (int i = 1; i < k; ++i) { pos[i] = SurfaceVector(mesh, tree, tp, g.Pos[loop[0]], g.Pos[loop[i]]); if (double.IsNaN(pos[i].x)) return false; }
            for (int i = 0; i < k; ++i) for (int j = i + 2; j < k; ++j) {
                if (i == 0 && j == k - 1) continue;
                if (ChartSegmentsCross(pos[i], pos[(i + 1) % k], pos[j], pos[(j + 1) % k])) return false;
            }
            return true;
        }

        /// <summary> the repair works on some bad vertices, but not on more than SurfaceMaxVertices (an input with many folds: the cost stays bounded) </summary>
        internal static bool SurfaceRepairApplies(int badVertices) { return badVertices > 0 && badVertices <= SurfaceMaxVertices; }

        internal static bool HasNoRepeatedVertex(DPolyMesh m)
        {
            for (int f = 0; f < m.FaceCount; ++f) {
                int a = m.FaceOffsets[f], b = m.FaceOffsets[f + 1];
                for (int i = a; i < b; ++i) for (int j = i + 1; j < b; ++j) if (m.FaceIndices[i] == m.FaceIndices[j]) return false;
            }
            return true;
        }

        /// <summary> the number of edges that belong to one face only </summary>
        internal static int BoundaryEdgeCount(DPolyMesh m)
        {
            var count = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            for (int f = 0; f < m.FaceCount; ++f) {
                int a = m.FaceOffsets[f], b = m.FaceOffsets[f + 1];
                for (int i = a; i < b; ++i) {
                    int u = m.FaceIndices[i], v = m.FaceIndices[i + 1 < b ? i + 1 : a];
                    long key = u < v ? ((long)u << 32) | (uint)v : ((long)v << 32) | (uint)u;
                    int c; count.TryGetValue(key, out c); count[key] = c + 1;
                }
            }
            return count.Values.Count(c => c == 1);
        }

        /// <summary>
        /// The vertices of the loops that BuildFaces drops for their length (more than maxSides, up to maxLoop) or because they visit a vertex twice, traced with the neighbour
        /// orders of the tangent planes (those of rot instead, where it has an entry). A long loop without a repeated vertex whose
        /// vertices all lie on the boundary of the input or on a crease (Kind above 0: the outer loop of an open input, a hole) is no figure of eight and is left out, so the repair of an open input does not
        /// run for its boundary; a loop with a repeated vertex is a figure of eight wherever it is.
        /// </summary>
        internal static HashSet<int> BadLoopVertices(PolyGraph g, int maxSides, Dictionary<int, int[]> rot, int maxLoop = int.MaxValue)
        {
            PruneDangling(g);
            int nv = g.Pos.Count; var order = new int[nv][];
            for (int k = 0; k < nv; ++k) {
                List<int> nb = g.Adj[k];
                if (nb.Count == 0) { order[k] = new int[0]; continue; }
                Vector3d nk = g.Nrm[k];
                Vector3d d0 = g.Pos[nb[0]] - g.Pos[k]; Vector3d e = d0 - d0.Dot(nk) * nk; double el = e.Length; if (el > 0) e /= el;
                Vector3d b = nk.Cross(e); var keys = new double[nb.Count]; var ids = nb.ToArray();
                for (int u = 0; u < ids.Length; ++u) { Vector3d d = g.Pos[ids[u]] - g.Pos[k]; keys[u] = CoreMath.Atan2(d.Dot(b), d.Dot(e)); }
                Array.Sort(keys, ids); order[k] = ids;
            }
            if (rot != null) foreach (var kv in rot) if (kv.Key < nv && kv.Value.Length == order[kv.Key].Length) order[kv.Key] = kv.Value;
            var res = new HashSet<int>();
            var used = new bool[nv][]; for (int k = 0; k < nv; ++k) used[k] = new bool[order[k].Length];
            for (int u = 0; u < nv; ++u)
                for (int s0 = 0; s0 < order[u].Length; ++s0) {
                    if (used[u][s0]) continue;
                    var face = new List<int>(); int a = u, sa = s0;
                    while (!used[a][sa]) { used[a][sa] = true; face.Add(a); int bb = order[a][sa]; int r = Array.IndexOf(order[bb], a); int sb = (r - 1 + order[bb].Length) % order[bb].Length; a = bb; sa = sb; if (face.Count > 4 * maxSides + 64) break; }
                    if (a != u || sa != s0 || face.Count > maxLoop) continue;
                    bool repeated = new HashSet<int>(face).Count < face.Count, longLoop = face.Count > maxSides;
                    if (longLoop && !repeated && face.All(v => g.Kind[v] >= 1)) continue;       // (the outer loop of an open input, a hole)
                    if (longLoop || repeated) foreach (int v in face) res.Add(v);
                }
            return res;
        }

        internal static DPolyMesh BuildWithCreaseRepair(PolyGraph g, CreaseIndex creases, int maxSides, out int droppedFaces, double splitBudget = CreaseSplitBudget, bool planarize = true)
        {
            PolyGraph plainGraph = CopyGraph(g);
            creases.Snap(g);
            creases.RepairLinks(g);
            int droppedRepaired, droppedPlain;
            DPolyMesh repaired = BuildFaces(g, maxSides, out droppedRepaired);
            DPolyMesh plain = BuildFaces(plainGraph, maxSides, out droppedPlain);
            DPolyMesh result; PolyGraph resultGraph;
            // (the graphs the faces were built from, for the repair of crossing edges below: BuildFaces only prunes dangling edges from them; the repaired graph is copied before the splits change it, if it dropped a face)
            PolyGraph repairedGraph = null;
            if (droppedRepaired > droppedPlain) { droppedFaces = droppedPlain; result = plain; resultGraph = plainGraph; }
            else {
                droppedFaces = droppedRepaired; result = repaired; resultGraph = repairedGraph = droppedRepaired > 0 && planarize ? CopyGraph(g) : g;
                if (creases.SplitLongEdges(g, (int)(splitBudget * repaired.FaceCount))) {
                    int droppedRefined;
                    DPolyMesh refined = BuildFaces(g, maxSides, out droppedRefined);
                    if (droppedRefined <= droppedRepaired) { droppedFaces = droppedRefined; result = refined; resultGraph = g; }
                }
            }
            // an input without a hole must not get one: edges that cross each other make the faces of the extraction fold (issue #1674)
            if (planarize && droppedFaces > 0) {
                // the chosen graph first, then the graphs of the other results, if they are not the one tried (the splits changed g after the repaired result was built)
                result = TryPlanarize(CandidateGraphs(resultGraph, repairedGraph, g, plainGraph), maxSides, result, ref droppedFaces);
            }
            return result;
        }

        /// <summary>
        /// The graphs whose crossing edges are repaired, in order: the one the result was built from, then the repaired graph (null: it was not copied;
        /// the same as the graph the splits changed, g: it is not the state the repaired result was built from) and the plain graph, each if it is not one
        /// of those before it.
        /// </summary>
        internal static List<PolyGraph> CandidateGraphs(PolyGraph resultGraph, PolyGraph repairedGraph, PolyGraph splitGraph, PolyGraph plainGraph)
        {
            var graphs = new List<PolyGraph> { resultGraph };
            if (repairedGraph != null && repairedGraph != resultGraph && repairedGraph != splitGraph) graphs.Add(repairedGraph);
            if (plainGraph != resultGraph) graphs.Add(plainGraph);
            return graphs;
        }

        /// <summary> TryPlanarize of each graph in turn until no face is dropped (each improvement is the result the next is compared with) </summary>
        internal static DPolyMesh TryPlanarize(IList<PolyGraph> graphs, int maxSides, DPolyMesh current, ref int dropped)
        {
            foreach (PolyGraph graph in graphs) {
                if (dropped == 0) break;
                current = TryPlanarize(graph, maxSides, current, ref dropped);
            }
            return current;
        }

        /// <summary>
        /// The faces of a copy of the graph without its crossing edges (RemoveCrossings), kept only if fewer faces are dropped than in the
        /// result so far (current, with dropped faces); else current.
        /// </summary>
        internal static DPolyMesh TryPlanarize(PolyGraph graph, int maxSides, DPolyMesh current, ref int dropped)
        {
            PolyGraph used;
            return TryPlanarize(graph, maxSides, current, ref dropped, out used);
        }

        /// <summary> as above; used is the graph the returned faces were built from: the planarized copy if it was kept, else graph </summary>
        internal static DPolyMesh TryPlanarize(PolyGraph graph, int maxSides, DPolyMesh current, ref int dropped, out PolyGraph used)
        {
            used = graph;
            PolyGraph c = CopyGraph(graph);
            if (RemoveCrossings(c) == 0) return current;
            int d;
            DPolyMesh r = BuildFaces(c, maxSides, out d);
            if (d >= dropped) return current;
            dropped = d;
            used = c;
            return r;
        }

        /// <summary>
        /// Unlinks the longer edge of every pair of graph edges that cross each other (no common vertex, the segments cross properly in the plane of
        /// the mean normal of their ends, and are no farther apart than a fifth of the shorter one): the lattice extraction can link two
        /// vertices over a valence-3 vertex of another patch that lies on or next to the link, whose own third link then crosses it. The
        /// faces are traced from the order of the neighbours around each vertex, which such a crossing breaks (a loop that visits vertices twice
        /// is dropped and the surface opens). The edges of a pair are compared by length, then by their vertex numbers, and all are
        /// removed at the end, so the result does not depend on the order of the search. An edge between two crease or boundary vertices (Kind above 0)
        /// is a link of a chain: if that is the longer one, the other goes instead, and if both are, neither (the chain stays connected).
        /// Returns the number of edges removed.
        /// </summary>
        internal static int RemoveCrossings(PolyGraph g)
        {
            int nv = g.Pos.Count;
            var ea = new List<int>(); var eb = new List<int>();
            double sumLen = 0;
            for (int i = 0; i < nv; ++i) foreach (int j in g.Adj[i]) if (i < j) { ea.Add(i); eb.Add(j); sumLen += (g.Pos[i] - g.Pos[j]).Length; }
            int ne = ea.Count;
            if (ne < 2 || !(sumLen > 0)) return 0;
            double cell = 2 * sumLen / ne;
            var cells = new Dictionary<long, List<int>>(EdgeKeyComparer.Instance);
            for (int e = 0; e < ne; ++e) {
                Vector3d p = g.Pos[ea[e]], q = g.Pos[eb[e]];
                double pad = CrossingDistance * (p - q).Length;       // the other edge's crossing point can be that far from this one (EdgesCross), in any direction
                long x0 = (long)Math.Floor((Math.Min(p.x, q.x) - pad) / cell), x1 = (long)Math.Floor((Math.Max(p.x, q.x) + pad) / cell);
                long y0 = (long)Math.Floor((Math.Min(p.y, q.y) - pad) / cell), y1 = (long)Math.Floor((Math.Max(p.y, q.y) + pad) / cell);
                long z0 = (long)Math.Floor((Math.Min(p.z, q.z) - pad) / cell), z1 = (long)Math.Floor((Math.Max(p.z, q.z) + pad) / cell);
                if ((x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1) > 4096) continue;       // an edge that long is no lattice edge
                for (long x = x0; x <= x1; ++x) for (long y = y0; y <= y1; ++y) for (long z = z0; z <= z1; ++z) {
                    long key = (x & 0x1FFFFF) | ((y & 0x1FFFFF) << 21) | ((z & 0x1FFFFF) << 42);
                    List<int> l; if (!cells.TryGetValue(key, out l)) { l = new List<int>(); cells[key] = l; }
                    l.Add(e);
                }
            }
            var remove = new HashSet<int>();
            var tested = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (var kv in cells) {
                List<int> l = kv.Value;
                for (int i = 0; i < l.Count; ++i)
                    for (int j = i + 1; j < l.Count; ++j) {
                        int e = Math.Min(l[i], l[j]), f = Math.Max(l[i], l[j]);
                        if (!tested.Add((long)e * ne + f)) continue;
                        int a = ea[e], b = eb[e], c = ea[f], d = eb[f];
                        if (a == c || a == d || b == c || b == d) continue;
                        if (EdgesCross(g, a, b, c, d)) {
                            int drop = LongerEdge(g, ea, eb, e, f), keep = drop == e ? f : e;
                            // a link between two boundary / crease vertices is part of a chain: the other edge goes (neither if both are links)
                            if (IsChainLink(g, ea[drop], eb[drop])) { if (IsChainLink(g, ea[keep], eb[keep])) continue; drop = keep; }
                            remove.Add(drop);
                        }
                    }
            }
            foreach (int e in remove.OrderBy(x => x)) g.Unlink(ea[e], eb[e]);
            return remove.Count;
        }

        static bool IsChainLink(PolyGraph g, int a, int b) { return g.Kind[a] >= 1 && g.Kind[b] >= 1; }

        static int LongerEdge(PolyGraph g, List<int> ea, List<int> eb, int e, int f)
        {
            double le = (g.Pos[ea[e]] - g.Pos[eb[e]]).LengthSquared, lf = (g.Pos[ea[f]] - g.Pos[eb[f]]).LengthSquared;
            return le > lf ? e : lf > le ? f : Math.Min(e, f);
        }

        /// <summary> two edges cross only if their crossing points are no farther apart than this part of the shorter edge </summary>
        const double CrossingDistance = 0.2;

        static bool EdgesCross(PolyGraph g, int a, int b, int c, int d)
        {
            Vector3d n = g.Nrm[a] + g.Nrm[b] + g.Nrm[c] + g.Nrm[d];
            double nl = n.Length;
            if (!(nl > 1.0)) return false;           // the normals of the ends do not agree (a sharp edge or two sheets): no plane to project on
            n /= nl;
            Vector3d pa = g.Pos[a], pb = g.Pos[b], pc = g.Pos[c], pd = g.Pos[d];
            Vector3d ab = pb - pa, cd = pd - pc;
            double o1 = n.Dot(ab.Cross(pc - pa)), o2 = n.Dot(ab.Cross(pd - pa)), o3 = n.Dot(cd.Cross(pa - pc)), o4 = n.Dot(cd.Cross(pb - pc));
            if (!((o1 > 0 && o2 < 0 || o1 < 0 && o2 > 0) && (o3 > 0 && o4 < 0 || o3 < 0 && o4 > 0))) return false;      // (signs, not products: no underflow)
            // the point of the crossing on each, along the segment: their distance in the direction of the normal
            double u = o1 / (o1 - o2);        // on (c, d)
            Vector3d x = pa + (o3 / (o3 - o4)) * ab, y = pc + u * cd;
            double near = CrossingDistance * Math.Min(ab.Length, cd.Length);
            return (x - y).Length <= near;
        }
    }
}
