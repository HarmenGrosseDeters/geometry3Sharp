// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Globalization;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

// MeshRobustRepair: the input's solid, welded and oriented per component
namespace gs
{
    public partial class MeshRobustRepair
    {
        // (full: every triangle is kept, see apply_reported)
        internal static DMesh3 OrientedReference(DMesh3 input, bool full = false)
        {
            DMesh3 welded = WeldedOriented(input, null, full, false, out _);
            return welded == null ? null : WindingContouring.OrientedCopy(welded);
        }

        // OrientedReference(input), and per triangle id of the result the id of the triangle of input it comes from (null with a null result)
        internal static DMesh3 OrientedReference(DMesh3 input, out int[] triangleIds)
        {
            var ids = new List<int>();
            DMesh3 welded = WeldedOriented(input, null, false, false, out _, ids);
            triangleIds = welded == null ? null : ids.ToArray();
            // (welded has no unused triangle ids, so its oriented, compacted copy keeps them)
            return welded == null ? null : WindingContouring.OrientedCopy(welded);
        }

        DMesh3 oriented_reading(DMesh3 input)
        {
            DMesh3 welded = welded_reading(input, null, false, out _);
            return welded == null ? null : WindingContouring.OrientedCopy(welded);
        }

        // the welded, per component consistently oriented mesh of OrientedReference (before the nesting and the global orientation), null for a welded,
        // consistently oriented input
        // touching: three or more triangles meet at an edge after the weld. repeats: triangles were stored twice; then open components that are inside out are turned too
        // triangleIds (not with full): gets per triangle id of the result the id of the input's triangle
        static DMesh3 WeldedOriented(DMesh3 input, Func<bool> cancelF, bool full, bool repeats, out bool touching, List<int> triangleIds = null)
        {
            touching = false;
            if (input.TriangleCount == 0)
                return null;
            int maxV = input.MaxVertexID;
            var onBoundary = new bool[maxV];
            bool conflict = false;
            foreach (int eid in input.EdgeIndices()) {
                Index2i et = input.GetEdgeT(eid);
                Index2i ev = input.GetEdgeV(eid);
                if (et.b == DMesh3.InvalidID) {
                    onBoundary[ev.a] = onBoundary[ev.b] = true;
                } else if (conflict == false) {
                    Index3i ta = input.GetTriangle(et.a), tb = input.GetTriangle(et.b);
                    conflict = (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref ta) != DMesh3.InvalidID)
                        == (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref tb) != DMesh3.InvalidID);
                }
            }
            // (a closed mesh has nothing to weld: the scan above is its gate)
            bool anyBoundary = false;
            foreach (bool b in onBoundary)
                anyBoundary |= b;
            if (anyBoundary == false && conflict == false)
                return null;
            // the shortest edge at each vertex: a vertex is welded to another only within a hundredth of it, and of the median of those (the weld
            // distance of MeshAutoRepair is 1e-8 of the diagonal, capped by a hundredth of the median edge; here the hundredth only, so that a soup with
            // noise on its corners is welded too, and local, so that a small part far from the others keeps its vertices)
            var shortest = new double[maxV];
            for (int i = 0; i < maxV; ++i)
                shortest[i] = double.PositiveInfinity;
            foreach (int eid in input.EdgeIndices()) {
                Index2i ev = input.GetEdgeV(eid);
                double len = input.GetVertex(ev.a).Distance(input.GetVertex(ev.b));
                if (len < shortest[ev.a]) shortest[ev.a] = len;
                if (len < shortest[ev.b]) shortest[ev.b] = len;
            }
            var finite = new List<double>();
            for (int i = 0; i < maxV; ++i)
                if (shortest[i] < double.PositiveInfinity)
                    finite.Add(shortest[i]);
            finite.Sort();
            double tol = finite.Count > 0 ? 0.01 * finite[finite.Count / 2] : 0;
            if (!(tol > 0 && tol < double.PositiveInfinity))
                return null;
            // the vertices on boundary edges. First those that lie on each other (as MeshAutoRepair welds them); then only what is still open there, farther and farther up to the hundredth. At once, the two walls
            // of a hollow space or of a thin solid that are nearer than that became one wall in a file of loose triangles, and what the repair filled between them was not seen (#4680)
            var rep = new int[maxV];
            foreach (int vid in input.VertexIndices())
                rep[vid] = vid;
            bool welded = false;
            double limit = SamePlace * MeshRepairMetrics.TriangleBounds(input).DiagonalLength;
            do {
                limit = limit > 0 && limit < tol ? limit : tol;
                if (weld_vertices(input, onBoundary, shortest, limit, rep, ref welded) == false)
                    return null;
                limit *= WeldSteps;
            } while (limit < WeldSteps * tol && still_open(input, rep, onBoundary));
            if (welded == false && conflict == false)
                return null;
            var tris = new List<Index3i>(input.TriangleCount);
            foreach (int tid in input.TriangleIndices()) {
                Index3i t = input.GetTriangle(tid);
                t = new Index3i(rep[t.a], rep[t.b], rep[t.c]);
                if (t.a != t.b && t.b != t.c && t.a != t.c) {
                    tris.Add(t);
                    if (triangleIds != null) triangleIds.Add(tid);
                }
            }
            DMesh3 m = welded_copy(input, rep, tris, null);
            touching = m == null;
            if (touching && without_repeats(input, ref tris, triangleIds))
                m = welded_copy(input, rep, tris, null);
            if (m == null && full == false)
                m = welded_copy(input, rep, tris, null, true, triangleIds);
            else if (m == null) {
                // an edge of three or more triangles (eg solids that touch along a face or an edge): how many each edge has decides which of them share it
                var count = new Dictionary<Index2i, int>();
                foreach (Index3i t in tris)
                    for (int j = 0; j < 3; ++j) {
                        Index2i e = MeshRobustRepairPatches.Edge(t, j);
                        count.TryGetValue(e, out int n);
                        count[e] = n + 1;
                    }
                MeshRobustRepairPatches.Orient(input, tris, count, cancelF);
                m = welded_copy(input, rep, tris, count);
            }
            if (m.TriangleCount == 0)
                return null;
            new MeshRepairOrientation(m).OrientComponents();
            if (repeats)
                MeshRobustRepairPatches.TurnOpenInsideOut(m, cancelF);
            return m;
        }

        // for WeldedOriented: the welded triangles that are stored more than once, eg a rounding apart, as MeshRobustRepairRepeats has them (which drops those of equal corners before). A copy would take the place of
        // another triangle at its edges
        static bool without_repeats(DMesh3 input, ref List<Index3i> tris, List<int> triangleIds)
        {
            var loose = new DMesh3(false, false, false);
            foreach (Index3i t in tris)
                loose.AppendTriangle(loose.AppendVertex(input.GetVertex(t.a)), loose.AppendVertex(input.GetVertex(t.b)), loose.AppendVertex(input.GetVertex(t.c)));
            if (MeshRobustRepairRepeats.Drop(loose) == 0)
                return false;
            var kept = new List<Index3i>(loose.TriangleCount);
            var ids = new List<int>(loose.TriangleCount);
            for (int i = 0; i < tris.Count; ++i)
                if (loose.IsTriangle(i)) {
                    kept.Add(tris[i]);
                    if (triangleIds != null) ids.Add(triangleIds[i]);
                }
            tris = kept;
            if (triangleIds != null) {
                triangleIds.Clear();
                triangleIds.AddRange(ids);
            }
            return true;
        }

        // for WeldedOriented: corners this near, as a share of the diagonal, are the same corner (MeshAutoRepair.RelativeRepairTolerance)
        const double SamePlace = 1e-8;
        const double WeldSteps = 100;

        // each vertex of among that represents itself gets the first one within limit and a hundredth of the shortest edges at both, by the cells of limit. false: cells that a long cannot index, or a vertex that is not finite
        static bool weld_vertices(DMesh3 input, bool[] among, double[] shortest, double limit, int[] rep, ref bool welded)
        {
            var cells = new Dictionary<Tuple<long, long, long>, List<int>>();
            foreach (int vid in input.VertexIndices()) {
                if (among[vid] == false || rep[vid] != vid)
                    continue;
                Vector3d p = input.GetVertex(vid);
                if (!(Math.Abs(p.x) < double.PositiveInfinity && Math.Abs(p.y) < double.PositiveInfinity && Math.Abs(p.z) < double.PositiveInfinity))
                    return false;
                if (Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))) / limit > 1e18)
                    return false;
                long cx = (long)Math.Floor(p.x / limit), cy = (long)Math.Floor(p.y / limit), cz = (long)Math.Floor(p.z / limit);
                int found = -1;
                for (long dx = -1; dx <= 1 && found < 0; ++dx)
                    for (long dy = -1; dy <= 1 && found < 0; ++dy)
                        for (long dz = -1; dz <= 1 && found < 0; ++dz) {
                            List<int> list;
                            if (cells.TryGetValue(Tuple.Create(cx + dx, cy + dy, cz + dz), out list))
                                foreach (int r in list) {
                                    double d = input.GetVertex(r).Distance(p);
                                    if (d <= limit && d <= 0.01 * Math.Min(shortest[r], shortest[vid])) {
                                        found = r;
                                        break;
                                    }
                                }
                        }
                if (found >= 0) {
                    rep[vid] = found;
                    welded = true;
                } else {
                    List<int> list;
                    var key = Tuple.Create(cx, cy, cz);
                    if (cells.TryGetValue(key, out list) == false)
                        cells[key] = list = new List<int>();
                    list.Add(vid);
                }
            }
            foreach (int vid in input.VertexIndices())
                rep[vid] = rep[rep[vid]];
            return true;
        }

        // open: the vertices at edges with one triangle once those of one representative are one; false if there are none
        static bool still_open(DMesh3 input, int[] rep, bool[] open)
        {
            var once = new HashSet<Index2i>();
            var more = new HashSet<Index2i>();
            foreach (int tid in input.TriangleIndices()) {
                Index3i t = input.GetTriangle(tid);
                t = new Index3i(rep[t.a], rep[t.b], rep[t.c]);
                if (t.a == t.b || t.b == t.c || t.a == t.c)
                    continue;
                for (int j = 0; j < 3; ++j) {
                    Index2i e = MeshRobustRepairPatches.Edge(t, j);
                    if (more.Contains(e) == false && once.Add(e) == false) {
                        once.Remove(e);
                        more.Add(e);
                    }
                }
            }
            Array.Clear(open, 0, open.Length);
            foreach (Index2i e in once)
                open[e.a] = open[e.b] = true;
            return once.Count > 0;
        }

        // the mesh of tris, triangles of representatives (rep) of the input's vertices, for WeldedOriented. Without edgeCount: null if an edge would get
        // three triangles (leaveOut: such a triangle is left out). With it (the triangles per edge) every triangle is kept: at an edge of three or more only two that agree in orientation share
        // it, and a triangle that cannot be attached keeps corners of its own. Left out, the solid would have a hole there
        // ids (one per triangle of tris): the ids of those left out are removed
        static DMesh3 welded_copy(DMesh3 input, int[] rep, List<Index3i> tris, Dictionary<Index2i, int> edgeCount, bool leaveOut = false, List<int> ids = null)
        {
            var m = new DMesh3(false, false, false);
            var newId = new int[input.MaxVertexID];
            foreach (int vid in input.VertexIndices())
                if (rep[vid] == vid)
                    newId[vid] = m.AppendVertex(input.GetVertex(vid));
            int kept = 0;
            for (int i = 0; i < tris.Count; ++i) {
                Index3i t = tris[i];
                int a = newId[t.a], b = newId[t.b], c = newId[t.c];
                bool attach = edgeCount == null
                    || (may_share(m, a, b) && may_share(m, b, c) && may_share(m, c, a));
                if (attach && m.AppendTriangle(a, b, c) >= 0) {
                    if (ids != null) ids[kept++] = ids[i];
                    continue;
                }
                if (leaveOut)
                    continue;
                if (edgeCount == null)
                    return null;
                m.AppendTriangle(m.AppendVertex(m.GetVertex(a)), m.AppendVertex(m.GetVertex(b)), m.AppendVertex(m.GetVertex(c)));
            }
            if (ids != null) ids.RemoveRange(kept, ids.Count - kept);
            return m;
        }

        // may a new triangle that runs from a to b share this edge: not with one that runs the same way
        static bool may_share(DMesh3 m, int a, int b)
        {
            int eid = m.FindEdge(a, b);
            if (eid == DMesh3.InvalidID)
                return true;
            Index3i other = m.GetTriangle(m.GetEdgeT(eid).a);
            return IndexUtil.find_tri_ordered_edge(a, b, ref other) == DMesh3.InvalidID;
        }
    }
}
