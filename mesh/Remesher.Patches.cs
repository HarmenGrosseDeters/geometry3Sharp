// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading.Tasks;

namespace g3
{
    // PROTOTYPE: a pass on patches of the mesh, in parallel. The vertices on the seams between patches stay for this pass; the next pass cuts elsewhere.
    public partial class Remesher
    {
        // (a pass on a patch) the vertices below this id lie on a seam: no operation may join two of them, another patch could do the same
        int seamVertices = 0;
        bool skipEdges = false, visitNewEdges = false;

        bool collapse_joins_seam(int keep, int gone)
        {
            if (keep >= seamVertices)
                return false;
            foreach (int v in mesh.VtxVerticesFast(gone))
                if (v < seamVertices && v != keep && mesh.FindEdge(v, keep) == DMesh3.InvalidID)
                    return true;
            return false;
        }

        internal static bool SplitSeams = true, SplitAll = true; internal static double CutS, PatchS, StitchS, SmoothS; internal static int LastPatches, LastSeam; internal static double SeamShare;
        internal static double sec(ref long t) { long n = Stopwatch.GetTimestamp(); double d = (n - t) / (double)Stopwatch.Frequency; t = n; return d; }

        // the triangles in groups of at most size, by cuts across the longest axis at the share cut of the centroids
        internal static int cut(DMesh3 m, int size, double share, int[] owner, int threads)
        {
            int nt = m.MaxTriangleID, n = 0;
            var tid = new int[m.TriangleCount]; var c = new Vector3f[nt];
            foreach (int t in m.TriangleIndices()) tid[n++] = t;
            void centers(int a, int b) { for (int i = a; i < b; ++i) c[tid[i]] = (Vector3f)m.GetTriCentroid(tid[i]); }
            if (threads == 1) centers(0, n); else Parallel.For(0, 64, k => centers((int)((long)n * k / 64), (int)((long)n * (k + 1) / 64)));
            var level = new List<(int a, int b)> { (0, n) }; var done = new List<(int a, int b)>();
            while (level.Count > 0) {
                var next = new (int a, int mid, int b)[level.Count];
                void split(int k) {
                    var (a, b) = level[k];
                    Vector3f lo = c[tid[a]], hi = lo;
                    for (int i = a + 1; i < b; ++i) { Vector3f p = c[tid[i]]; for (int d = 0; d < 3; ++d) { if (p[d] < lo[d]) lo[d] = p[d]; if (p[d] > hi[d]) hi[d] = p[d]; } }
                    int ax = 0; for (int d = 1; d < 3; ++d) if (hi[d] - lo[d] > hi[ax] - lo[ax]) ax = d;
                    int step = Math.Max(1, (b - a) / 512); var s = new List<float>();
                    for (int i = a; i < b; i += step) s.Add(c[tid[i]][ax]);
                    s.Sort(); float at = s[(int)(share * (s.Count - 1))];
                    int l = a, h = b - 1;
                    while (l <= h) { if (c[tid[l]][ax] < at) ++l; else { int x = tid[l]; tid[l] = tid[h]; tid[h] = x; --h; } }
                    next[k] = (a, l, b);
                }
                if (threads == 1 || level.Count == 1) for (int k = 0; k < level.Count; ++k) split(k); else Parallel.For(0, level.Count, split);
                level = new List<(int a, int b)>();
                foreach (var (a, mid, b) in next) {
                    if (mid == a || mid == b) { done.Add((a, b)); continue; }
                    foreach (var (x, y) in new[] { (a, mid), (mid, b) }) if (y - x > size) level.Add((x, y)); else done.Add((x, y));
                }
            }
            for (int k = 0; k < done.Count; ++k) for (int i = done[k].a; i < done[k].b; ++i) owner[tid[i]] = k;
            return done.Count;
        }

        /// <summary> PROTOTYPE one pass in patches. m and its constraints are replaced. wholePass: smoothing and projection in the patches too, else on the whole mesh </summary>
        internal static void PatchedPass(DMesh3 m, MeshConstraints cons, Func<DMesh3, Remesher> make, int pass, int size, bool wholePass, int threads)
        {
            long t = Stopwatch.GetTimestamp();
            var owner = new int[m.MaxTriangleID];
            double[] shares = { 0.5, 0.37, 0.62, 0.44, 0.56, 0.4, 0.6 };
            int K = cut(m, size, shares[pass % shares.Length], owner, threads); LastPatches = K;
            var opt = new ParallelOptions(); if (threads > 0) opt.MaxDegreeOfParallelism = threads;
            void each(int n, Action<int> f) { if (threads == 1) for (int i = 0; i < n; ++i) f(i); else Parallel.For(0, n, opt, f); }
            if (SplitSeams) {
                // long edges on a seam are split first, on one thread: in the patches they are fixed
                Remesher r0 = make(m); r0.SetExternalConstraints(cons); r0.sweepOperations = Operations.Split;
                var longSeam = new List<int>();
                foreach (int e in m.EdgeIndices()) { Index2i et = m.GetEdgeT(e); if (et.b != DMesh3.InvalidID && owner[et.a] != owner[et.b]) { Index2i ev = m.GetEdgeV(e); if (m.GetVertex(ev.a).DistanceSquared(m.GetVertex(ev.b)) > r0.MaxEdgeLength * r0.MaxEdgeLength) longSeam.Add(e); } }
                for (int li = 0, first = longSeam.Count; li < longSeam.Count; ++li) {
                    int e = longSeam[li];
                    { Index2i ev = m.GetEdgeV(e); if (!(m.GetVertex(ev.a).DistanceSquared(m.GetVertex(ev.b)) > (li < first ? 1 : VisitAgainFrom * VisitAgainFrom) * r0.MaxEdgeLength * r0.MaxEdgeLength)) continue; }
                    Index2i et = m.GetEdgeT(e); int oa = owner[et.a], ob = owner[et.b]; int before = m.MaxTriangleID;
                    var old = m.TriangleCount;
                    if (r0.ProcessEdge(e) != ProcessResult.Ok_Split) continue;
                    if (m.MaxTriangleID > owner.Length) Array.Resize(ref owner, 2 * m.MaxTriangleID);
                    // (the new triangles are those around the new vertex that are not the two old ones: beside an old one, so of its patch)
                    Index2i en = m.GetEdgeV(e); int vn = en.a; if (m.GetVtxEdgeCount(en.b) == 4 && en.b > en.a) vn = en.b;
                    foreach (int x in m.VtxTrianglesFast(vn)) if (x != et.a && x != et.b) { Index3i nb = m.GetTriNeighbourTris(x); if (nb.a == et.a || nb.b == et.a || nb.c == et.a) owner[x] = oa; else if (nb.a == et.b || nb.b == et.b || nb.c == et.b) owner[x] = ob; }
                    if (SplitAll && li < first) { longSeam.Add(e); foreach (int e2 in m.VtxEdgesFast(vn)) { Index2i e2t = m.GetEdgeT(e2); if (e2 != e && e2t.b != DMesh3.InvalidID && owner[e2t.a] != owner[e2t.b]) longSeam.Add(e2); } }
                }
            }
            // seam vertices, numbered
            var tris = new List<int>[K]; for (int k = 0; k < K; ++k) tris[k] = new List<int>(size);
            foreach (int tid in m.TriangleIndices()) tris[owner[tid]].Add(tid);
            var seam = new bool[m.MaxVertexID];
            each(64, q => { for (int v = (int)((long)m.MaxVertexID * q / 64), e = (int)((long)m.MaxVertexID * (q + 1) / 64); v < e; ++v) { if (!m.IsVertex(v)) continue; int o = -1; foreach (int x in m.VtxTrianglesFast(v)) { if (o < 0) o = owner[x]; else if (owner[x] != o) { seam[v] = true; break; } } } });
            CutS += sec(ref t);
            var sub = new DMesh3[K]; var back = new List<int>[K]; var subCons = new MeshConstraints[K];
            each(K, k => {
                var s = DMesh3.WithoutNormals(); var map = new Dictionary<int, int>(); var b = new List<int>();
                foreach (int tid in tris[k]) { Index3i q = m.GetTriangle(tid); for (int j = 0; j < 3; ++j) if (seam[q[j]] && !map.ContainsKey(q[j])) { map[q[j]] = s.AppendVertex(m.GetVertex(q[j])); b.Add(q[j]); } }
                int nSeam = b.Count;
                foreach (int tid in tris[k]) { Index3i q = m.GetTriangle(tid); for (int j = 0; j < 3; ++j) { if (!map.TryGetValue(q[j], out int sv)) { sv = map[q[j]] = s.AppendVertex(m.GetVertex(q[j])); b.Add(q[j]); } q[j] = sv; } if (s.AppendTriangle(q) < 0) throw new Exception("patch triangle refused"); }
                Remesher r = make(s);
                var c = r.Constraints ?? new MeshConstraints();
                for (int v = 0; v < b.Count; ++v) {
                    VertexConstraint vc = cons.GetVertexConstraint(b[v]);
                    if (v < nSeam) vc.Fixed = true;
                    if (vc.Fixed || vc.Target != null) c.SetOrUpdateVertexConstraint(v, vc);
                }
                foreach (int e in s.EdgeIndices()) {
                    Index2i ev = s.GetEdgeV(e);
                    if (ev.a < nSeam && ev.b < nSeam && s.IsBoundaryEdge(e)) { c.SetOrUpdateEdgeConstraint(e, EdgeConstraint.FullyConstrained); continue; }
                    EdgeConstraint ec = cons.GetEdgeConstraint(m.FindEdge(b[ev.a], b[ev.b]));
                    if (!ec.IsUnconstrained) c.SetOrUpdateEdgeConstraint(e, ev.a < nSeam && ev.b < nSeam ? EdgeConstraint.FullyConstrained : ec);
                }
                r.SetExternalConstraints(c);
                r.seamVertices = nSeam;
                r.visitNewEdges = SplitAll;
                r.EnableParallelSmooth = r.EnableParallelProjection = false;
                if (!wholePass) { r.EnableSmoothing = false; r.ProjectionMode = TargetProjectionMode.NoProjection; }
                r.BasicRemeshPass();
                b.RemoveRange(nSeam, b.Count - nSeam);
                sub[k] = s; back[k] = b; subCons[k] = c;
            });
            PatchS += sec(ref t);
            // together again
            var res = DMesh3.WithoutNormals(); var rc = new MeshConstraints(); var of = new int[m.MaxVertexID]; for (int i = 0; i < of.Length; ++i) of[i] = -1;
            var oldOf = new List<int>(); int nSeamAll = 0;
            for (int k = 0; k < K; ++k) foreach (int g in back[k]) if (of[g] < 0) { of[g] = res.AppendVertex(m.GetVertex(g)); oldOf.Add(g); nSeamAll++; VertexConstraint vc = cons.GetVertexConstraint(g); if (vc.Fixed || vc.Target != null) rc.SetOrUpdateVertexConstraint(of[g], vc); }
            LastSeam = nSeamAll;
            SeamShare = nSeamAll / (double)m.VertexCount;
            for (int k = 0; k < K; ++k) {
                DMesh3 s = sub[k]; int ns = back[k].Count; var map = new int[s.MaxVertexID];
                foreach (int v in s.VertexIndices()) {
                    if (v < ns) { map[v] = of[back[k][v]]; continue; }
                    map[v] = res.AppendVertex(s.GetVertex(v));
                    VertexConstraint vc = subCons[k].GetVertexConstraint(v); if (vc.Fixed || vc.Target != null) rc.SetOrUpdateVertexConstraint(map[v], vc);
                }
                foreach (int x in s.TriangleIndices()) { Index3i q = s.GetTriangle(x); if (res.AppendTriangle(map[q.a], map[q.b], map[q.c]) < 0) throw new Exception("stitch triangle refused"); }
                foreach (int e in s.EdgeIndices()) {
                    EdgeConstraint ec = subCons[k].GetEdgeConstraint(e); if (ec.IsUnconstrained) continue;
                    Index2i ev = s.GetEdgeV(e);
                    if (ev.a < ns && ev.b < ns) ec = cons.GetEdgeConstraint(m.FindEdge(back[k][ev.a], back[k][ev.b]));
                    if (!ec.IsUnconstrained) rc.SetOrUpdateEdgeConstraint(res.FindEdge(map[ev.a], map[ev.b]), ec);
                }
            }
            m.Copy(res); cons.CopyFrom(rc);
            StitchS += sec(ref t);
            if (!wholePass) { Remesher g = make(m); g.SetExternalConstraints(cons); g.skipEdges = true; if (threads == 1) g.EnableParallelSmooth = g.EnableParallelProjection = false; g.BasicRemeshPass(); SmoothS += sec(ref t); }
        }
    }
}
