using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
	public partial class Reducer
	{
        void ensure_vertex_pairs()
        {
            pairTwin = null; pairCanon = null;
            if (PairCoincidentVertices == false)
                return;
            if (constraints != null)
                throw new InvalidOperationException("Reducer.PairCoincidentVertices does not support edge constraints");
            if (two_sided_active)
                throw new InvalidOperationException("Reducer.PairCoincidentVertices does not support MaxDeviationTwoSided");
            if (KeepClearOf != null)
                throw new InvalidOperationException("Reducer.PairCoincidentVertices does not support KeepClearOf");
            int n = mesh.MaxVertexID;
            var twin = new int[n]; var canon = new int[n]; var count = new int[n]; var second = new int[n];
            var first = new Dictionary<(double, double, double), int>();
            foreach (int v in mesh.VertexIndices()) {
                twin[v] = -1; canon[v] = v; count[v] = 1; second[v] = -1;
                Vector3d p = mesh.GetVertex(v);
                if (p.IsFinite == false)
                    continue;
                var key = (p.x == 0 ? 0 : p.x, p.y == 0 ? 0 : p.y, p.z == 0 ? 0 : p.z);
                int f;
                if (first.TryGetValue(key, out f) == false) {
                    first[key] = v;
                    continue;
                }
                canon[v] = f;
                if (++count[f] == 2) second[f] = v;
            }
            foreach (int v in mesh.VertexIndices()) {
                int c = canon[v];
                if (count[c] == 1)
                    continue;
                // (two vertices of one position that are the ends of an edge: a zero-length edge, left alone)
                bool pinned = count[c] > 2 || mesh.FindEdge(c, second[c]) != DMesh3.InvalidID;
                twin[v] = pinned ? -2 : (v == c ? second[c] : c);
            }
            pairTwin = twin; pairCanon = canon;
        }

        // the ids of a triangle as the self-intersection check sees them (the vertices of one position are one)
        Index3i pair_ids(Index3i t)
        {
            if (pairCanon == null)
                return t;
            return new Index3i(pairCanon[t.a], pairCanon[t.b], pairCanon[t.c]);
        }

        // the edge between the twins of the ends of edge (a, b), or -1 (only with pairTwin set: edge_quadric checks it)
        int twin_edge(int a, int b)
        {
            int ta = pairTwin[a], tb = pairTwin[b];
            if (ta < 0 || tb < 0)
                return -1;
            int e = mesh.FindEdge(ta, tb);
            return e == DMesh3.InvalidID ? -1 : e;
        }

        // the quadric of an edge: its ends' quadrics, and with PairCoincidentVertices those of its twin edge
        QuadricError edge_quadric(int a, int b)
        {
            QuadricError q = new QuadricError(ref vertQuadrics[a], ref vertQuadrics[b]);
            if (pairTwin == null)
                return q;
            int e2 = twin_edge(a, b);
            if (e2 < 0)
                return q;
            Index2i ev2 = mesh.GetEdgeV(e2);
            QuadricError q2 = new QuadricError(ref vertQuadrics[ev2.a], ref vertQuadrics[ev2.b]);
            return new QuadricError(ref q, ref q2);
        }

        /// <summary>
        /// would DMesh3.CollapseEdge(vKeep, vRemove) succeed? Its tests of the neighbourhood, on the mesh as it is, without the edit
        /// (the tests in the order of DMesh3.CollapseEdge; compared with it on every edge of several meshes in the tests)
        /// </summary>
        internal static bool MeshAcceptsCollapse(DMesh3 mesh, int vKeep, int vRemove)
        {
            if (mesh.IsVertex(vKeep) == false || mesh.IsVertex(vRemove) == false)
                return false;
            int b = vKeep, a = vRemove;
            int eab = mesh.FindEdge(a, b);
            if (eab == DMesh3.InvalidID)
                return false;
            Index2i et = mesh.GetEdgeT(eab);
            if (et.a == DMesh3.InvalidID)
                return false;
            int c = IndexUtil.find_tri_other_vtx(a, b, mesh.GetTriangle(et.a));
            int d = DMesh3.InvalidID;
            bool boundaryEdge = et.b == DMesh3.InvalidID;
            if (boundaryEdge == false) {
                d = IndexUtil.find_tri_other_vtx(a, b, mesh.GetTriangle(et.b));
                if (c == d)
                    return false;
            }
            int edgesA = 0;
            foreach (int eid in mesh.VtxEdgesFast(a)) {
                edgesA++;
                Index2i ev = mesh.GetEdgeV(eid);
                int vax = ev.a == a ? ev.b : ev.a;
                if (vax == c || vax == d || vax == b)
                    continue;
                foreach (int eidB in mesh.VtxEdgesFast(b)) {
                    Index2i evb = mesh.GetEdgeV(eidB);
                    if ((evb.a == b ? evb.b : evb.a) == vax)
                        return false;
                }
            }
            if (edgesA == 3 && boundaryEdge == false) {
                int edc = mesh.FindEdge(d, c);
                if (edc != DMesh3.InvalidID) {
                    Index2i dt = mesh.GetEdgeT(edc);
                    if (dt.b != DMesh3.InvalidID) {
                        Index3i t0 = mesh.GetTriangle(dt.a), t1 = mesh.GetTriangle(dt.b);
                        bool t0a = t0.a == a || t0.b == a || t0.c == a, t0b = t0.a == b || t0.b == b || t0.c == b;
                        bool t1a = t1.a == a || t1.b == a || t1.c == a, t1b = t1.a == b || t1.b == b || t1.c == b;
                        if ((t0a && t1b) || (t0b && t1a))
                            return false;
                    }
                }
            } else if (boundaryEdge && mesh.IsBoundaryEdge(mesh.FindEdge(a, c))) {
                int ebc = mesh.FindEdgeFromTri(b, c, et.a);
                if (mesh.IsBoundaryEdge(ebc))
                    return false;
            }
            if (boundaryEdge == false && mesh.IsBoundaryVertex(a) && mesh.IsBoundaryVertex(b))
                return false;
            return true;
        }

        void init_localized_masks()
        {
            localSiVerts = null;
            localDevVerts = null;
            triInGrid = null;
            localSiBoxes = null;
            localSiUnion = AxisAlignedBox3d.Empty;
            localSiPad = 0;
            localSiFullFallback = false;
            LocalSiGridExpansions = 0;

            if (PreventSelfIntersections && LocalizedSelfIntersectionVertices != null) {
                int n = mesh.MaxVertexID;
                localSiVerts = new bool[n];
                int copyLen = Math.Min(n, LocalizedSelfIntersectionVertices.Length);
                if (copyLen > 0)
                    Array.Copy(LocalizedSelfIntersectionVertices, localSiVerts, copyLen);
                // the collapses that were left out are done again beside the marked region: a crossing can come back there too
                if (replayRest != null) for (int v = 0; v < n && v < replayRest.Length; ++v) localSiVerts[v] |= replayRest[v];
            }
            if (LocalizedDeviationVertices != null) {
                int n = mesh.MaxVertexID;
                localDevVerts = new bool[n];
                int copyLen = Math.Min(n, LocalizedDeviationVertices.Length);
                if (copyLen > 0)
                    Array.Copy(LocalizedDeviationVertices, localDevVerts, copyLen);
            }
        }

        static bool is_marked(bool[] mask, int a, int b, int ta, int tb)
        {
            int len = mask.Length;
            if ((uint)a < (uint)len && mask[a]) return true;
            if ((uint)b < (uint)len && mask[b]) return true;
            if (ta >= 0 && (uint)ta < (uint)len && mask[ta]) return true;
            if (tb >= 0 && (uint)tb < (uint)len && mask[tb]) return true;
            return false;
        }

        static AxisAlignedBox3d expand_box(ref AxisAlignedBox3d b, double pad)
        {
            if (pad <= 0 || !MathUtil.IsFinite(pad)) return b;
            return new AxisAlignedBox3d(
                new Vector3d(b.Min.x - pad, b.Min.y - pad, b.Min.z - pad),
                new Vector3d(b.Max.x + pad, b.Max.y + pad, b.Max.z + pad));
        }

        static double safe_edge_bound(Vector3d a, Vector3d b)
        {
            double dx = Math.Abs(a.x - b.x), dy = Math.Abs(a.y - b.y), dz = Math.Abs(a.z - b.z);
            double m = Math.Max(dx, Math.Max(dy, dz));
            if (!(m > 0)) return 0;
            if (!MathUtil.IsFinite(m)) {
                double sx = Math.Abs(a.x * 0.5 - b.x * 0.5), sy = Math.Abs(a.y * 0.5 - b.y * 0.5), sz = Math.Abs(a.z * 0.5 - b.z * 0.5);
                double sm = Math.Max(sx, Math.Max(sy, sz));
                return MathUtil.IsFinite(sm) ? sm * 2.0 : double.MaxValue * 0.125;
            }
            double r = m * 1.7320508075688772;
            return MathUtil.IsFinite(r) ? r : m;
        }

        bool box_touches_local_si(ref AxisAlignedBox3d box)
        {
            if (localSiFullFallback) return true;
            if (localSiBoxes == null || localSiBoxes.Count == 0) return false;
            if (!BoxesTouch(box, localSiUnion)) return false;
            for (int i = 0; i < localSiBoxes.Count; ++i)
                if (BoxesTouch(box, localSiBoxes[i])) return true;
            return false;
        }

        bool boxes_contain_union(ref AxisAlignedBox3d union)
        {
            if (localSiFullFallback) return true;
            if (localSiBoxes == null) return false;
            for (int i = 0; i < localSiBoxes.Count; ++i)
                if (localSiBoxes[i].Contains(ref union)) return true;
            return false;
        }

        void ensure_local_si_covers(ref AxisAlignedBox3d union)
        {
            if (boxes_contain_union(ref union)) return;
            LocalSiGridExpansions++;
            // Bound total scan work to O(T) and box checks to O(1): after MaxLocalSiGridExpansions or 64 boxes,
            // populate all remaining mesh triangles once and switch to full-grid tracking.
            if (LocalSiGridExpansions > MaxLocalSiGridExpansions || localSiBoxes.Count >= 64) {
                localSiFullFallback = true;
                localSiBoxes = null;
                foreach (int tid in mesh.TriangleIndices()) {
                    if ((uint)tid < (uint)triInGrid.Length && triInGrid[tid]) continue;
                    triangleGrid.Insert(tid, tri_box(tid));
                    if ((uint)tid < (uint)triInGrid.Length) triInGrid[tid] = true;
                }
                return;
            }
            AxisAlignedBox3d extra = expand_box(ref union, localSiPad);
            localSiBoxes.Add(extra);
            if (localSiBoxes.Count == 1) localSiUnion = extra; else localSiUnion.Contain(extra);
            foreach (int tid in mesh.TriangleIndices()) {
                if ((uint)tid < (uint)triInGrid.Length && triInGrid[tid]) continue;
                AxisAlignedBox3d tb = tri_box(tid);
                if (BoxesTouch(tb, extra)) {
                    triangleGrid.Insert(tid, tb);
                    if ((uint)tid < (uint)triInGrid.Length) triInGrid[tid] = true;
                }
            }
        }

        bool ring_touches_local_si(int a, int b, ref Vector3d vNewPos, int ta, int tb)
        {
            if (localSiFullFallback) return true;
            AxisAlignedBox3d rb = mesh.GetVtxOneRingBounds(a);
            rb.Contain(mesh.GetVtxOneRingBounds(b));
            rb.Contain(vNewPos);
            if (ta >= 0) {
                rb.Contain(mesh.GetVtxOneRingBounds(ta));
                rb.Contain(mesh.GetVtxOneRingBounds(tb));
            }
            return box_touches_local_si(ref rb);
        }

        protected void ensure_triangle_grid()
        {
            candVersion = new int[0]; candState = new byte[0];      // (a new grid counts its versions from 0 again)
            if (PreventSelfIntersections == false) {
                triangleGrid = null;
                return;
            }
            if (localSiVerts != null) {
                // Build connected marked-vertex clusters into tight padded boxes so distant SI clusters do not span the whole mesh.
                int NV = mesh.MaxVertexID;
                var visited = new bool[NV];
                var queue = new List<int>();
                localSiBoxes = new List<AxisAlignedBox3d>();
                double edgeSum = 0; int edgeCount = 0; double maxMarkedEdge = 0;
                for (int v = 0; v < NV; ++v) {
                    if (!localSiVerts[v] || visited[v] || !mesh.IsVertex(v)) continue;
                    visited[v] = true;
                    queue.Clear(); queue.Add(v);
                    AxisAlignedBox3d cb = mesh.GetVtxOneRingBounds(v);
                    int head = 0;
                    while (head < queue.Count) {
                        int cur = queue[head++];
                        Vector3d pCur = mesh.GetVertex(cur);
                        foreach (int nb in mesh.VtxVerticesFast(cur)) {
                            double len = safe_edge_bound(pCur, mesh.GetVertex(nb));
                            if (MathUtil.IsFinite(edgeSum + len)) { edgeSum += len; edgeCount++; }
                            if (len > maxMarkedEdge) maxMarkedEdge = len;
                            if ((uint)nb < (uint)NV && localSiVerts[nb] && !visited[nb]) {
                                visited[nb] = true;
                                queue.Add(nb);
                                cb.Contain(mesh.GetVtxOneRingBounds(nb));
                            }
                        }
                    }
                    localSiBoxes.Add(cb);
                }
                if (localSiBoxes.Count == 0) {
                    // Empty marked mask: no triangle grid needed (KeepClearOf still runs if configured).
                    triangleGrid = null;
                    return;
                }
                double meanEdge = edgeCount > 0 ? edgeSum / edgeCount : 0;
                // Dimensionally consistent length scale: unweighted quadrics have units length^2, area-weighted length^4.
                double qTol = (ReduceMode == TargetModes.MaxQuadricError && MaxQuadricError > 0 && MathUtil.IsFinite(MaxQuadricError))
                    ? (AreaWeightedQuadrics ? Math.Sqrt(Math.Sqrt(MaxQuadricError)) : Math.Sqrt(MaxQuadricError)) : 0;
                localSiPad = Math.Max(Math.Max(4.0 * maxMarkedEdge, 4.0 * qTol), 4.0 * meanEdge);
                if (!(localSiPad > 0 && MathUtil.IsFinite(localSiPad))) {
                    AxisAlignedBox3d rawUnion = localSiBoxes[0];
                    for (int i = 1; i < localSiBoxes.Count; ++i) rawUnion.Contain(localSiBoxes[i]);
                    double uDiag = safe_edge_bound(rawUnion.Min, rawUnion.Max);
                    double mDiag = safe_edge_bound(mesh.CachedBounds.Min, mesh.CachedBounds.Max);
                    localSiPad = uDiag > 0 ? 0.01 * uDiag : Math.Max(1e-6 * mDiag, MathUtil.ZeroTolerance);
                }
                for (int i = 0; i < localSiBoxes.Count; ++i) {
                    AxisAlignedBox3d eb = localSiBoxes[i];
                    eb = expand_box(ref eb, localSiPad);
                    localSiBoxes[i] = eb;
                    if (i == 0) localSiUnion = eb; else localSiUnion.Contain(eb);
                }
                // Collapse to union box if there are many tiny clusters so box_touches_local_si stays O(1).
                if (localSiBoxes.Count > 64) {
                    localSiBoxes.Clear();
                    localSiBoxes.Add(localSiUnion);
                }
                double cellBase = meanEdge > 0 ? meanEdge : (localSiPad * 0.25);
                triangleGrid = new TriangleHashGrid(localSiUnion.Min, Math.Max(GridCellEdgeLengths * cellBase, MathUtil.ZeroTolerance));
                triInGrid = new bool[mesh.MaxTriangleID];
                foreach (int tid in mesh.TriangleIndices()) {
                    AxisAlignedBox3d tb = tri_box(tid);
                    if (box_touches_local_si(ref tb)) {
                        triangleGrid.Insert(tid, tb);
                        triInGrid[tid] = true;
                    }
                }
                return;
            }
            double sum = 0; int n = 0;
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i ev = mesh.GetEdgeV(eid);
                sum += mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b)); n++;
            }
            triangleGrid = new TriangleHashGrid(mesh.CachedBounds.Min, Math.Max(GridCellEdgeLengths * sum / Math.Max(1, n), MathUtil.ZeroTolerance));
            foreach (int tid in mesh.TriangleIndices())
                triangleGrid.Insert(tid, tri_box(tid));
        }

        AxisAlignedBox3d tri_box(int tid)
        {
            Vector3d p0 = Vector3d.Zero, p1 = Vector3d.Zero, p2 = Vector3d.Zero;
            mesh.GetTriVertices(tid, ref p0, ref p1, ref p2);
            var box = new AxisAlignedBox3d(p0); box.Contain(p1); box.Contain(p2);
            return box;
        }
	}
}
