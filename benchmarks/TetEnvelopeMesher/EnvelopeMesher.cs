using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

namespace TetEnvelopeMesher
{
    /// <summary> tets of a surface within a tolerance of it, without a wrap (#2964, registration 8071201479). Prototype; see README.md for the steps </summary>
    public sealed class EnvelopeMesher
    {
        /// <summary> of the diagonal: how far the border of the tets may be from the input, and the edge length aimed at </summary>
        public double Tolerance = 1e-3, EdgeLength = 0.05;
        public bool Simplify = true, Improve = true, Diagnose = false;
        public Action<string> Log = _ => { };
        /// <summary> the simplified surface that was inserted, in the frame of the input (after Compute) </summary>
        public DMesh3 Inserted { get; private set; }
        public int NeverInserted { get; private set; }

        TetComplex M; DMesh3 input, S, Plain; double diagonal, eps; int exponent;
        readonly Stopwatch clock = new Stopwatch(); double last;        // (for the log only)
        void step(string s) { double now = clock.Elapsed.TotalSeconds; Log($"  {now - last,7:F2} s  {s}"); last = now; }

        public TetMesh3 Compute(DMesh3 given)
        {
            clock.Restart(); last = 0;
            prepare(given);
            step($"input {input.TriangleCount} triangles, surface {S.TriangleCount} after its long edges were halved");
            int[] sv = background();
            step($"background {M.NV} vertices, {M.Count} tets");
            var ins = new SurfaceInserter(M, S, sv) { Delta = 1e-3 * eps, MinVol6 = 1e-24, Log = Diagnose ? Log : null };
            AxisAlignedBox3d box = S.GetBounds();
            ins.InsertAll(S.TriangleIndices().OrderBy(t => Morton(S.GetTriCentroid(t), box)).ThenBy(t => t));
            ins.InsertRims();
            NeverInserted = ins.NeverInserted.Count;
            int tracked = ins.DropFins();
            step($"inserted {ins.Inserted}, cuts moved for {ins.Moved}, refused at first {ins.Refused}, never {NeverInserted}, degenerate {ins.Degenerate}; edge splits {ins.EdgeSplits}, at rims {ins.RimSplits}; {M.Count} tets, {tracked} covering faces");
            label();
            if (Improve) improve();
            return extract();
        }

        void prepare(DMesh3 given)
        {
            diagonal = given.GetBounds().DiagonalLength;
            // in the frame where the diagonal is in [1, 2): the same steps at every scale by a power of 2
            exponent = Math.ILogB(diagonal);
            var m = new DMesh3(given, true);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, scaled(m.GetVertex(v), -exponent));
            new MergeCoincidentEdges(m) { MergeDistance = 0 }.Apply();
            input = new DMesh3(m, true);
            diagonal = input.GetBounds().DiagonalLength; eps = Tolerance * diagonal;
            S = input;
            if (Simplify) {
                var s = new DMesh3(input, true);
                new Reducer(s) { EdgeFlipTolerance = -1, MaxDeviation = 0.8 * eps, MaxDeviationTwoSided = true, PreventSelfIntersections = true }.ReduceToTriangleCount(4);
                s = new DMesh3(s, true);
                if (shells_and_euler(s) == shells_and_euler(input)) S = s; else Log("  simplified surface dropped: other parts or holes");
            }
            Plain = S; halve_long_edges(EdgeLength * diagonal);
            Inserted = new DMesh3(S, true);
            foreach (int v in Inserted.VertexIndices()) Inserted.SetVertex(v, scaled(Inserted.GetVertex(v), exponent));
        }
        // the planes of long triangles side by side cut each other's tets again and again (91340: 5,806 triangles gave 6.8 million tets). With points on their edges the Delaunay mesh
        // already nearly holds them and every triangle cuts only what is next to it. The longest edge first; new edges are never longer than the longest
        void halve_long_edges(double limit)
        {
            if (ReferenceEquals(S, input)) S = new DMesh3(input, true);
            var queue = new PriorityQueue<int, (double, int)>();
            double len(int e) { Index2i v = S.GetEdgeV(e); return S.GetVertex(v.a).Distance(S.GetVertex(v.b)); }
            void push(int e) { double l = len(e); if (l > limit) queue.Enqueue(e, (-l, e)); }
            foreach (int e in S.EdgeIndices()) push(e);
            while (queue.TryDequeue(out int e, out var key)) {
                if (!S.IsEdge(e) || len(e) != -key.Item1) continue;
                if (S.SplitEdge(e, out DMesh3.EdgeSplitInfo info) != MeshResult.Ok) continue;
                push(e); push(info.eNewBN); push(info.eNewCN); if (info.eNewDN != DMesh3.InvalidID) push(info.eNewDN);
            }
            S = new DMesh3(S, true);
        }
        static Vector3d scaled(Vector3d p, int e) => new Vector3d(Math.ScaleB(p.x, e), Math.ScaleB(p.y, e), Math.ScaleB(p.z, e));
        static (int, int) shells_and_euler(DMesh3 m)
        {
            var cc = new MeshConnectedComponents(m); cc.FindConnectedT();
            return (cc.Count, m.VertexCount - m.EdgeCount + m.TriangleCount);
        }

        int[] background()
        {
            double h = EdgeLength * diagonal;
            AxisAlignedBox3d sb = S.GetBounds(), box = sb; box.Expand(h);
            var tree = new DMeshAABBTree3(S, true);
            var dl = new Delaunay3(box); var added = new List<int>(); int hint = 0;
            int insert(Vector3d p)
            {
                added.Clear();
                if (dl.Insert(p, dl.IsCell(hint) ? hint : 0, 0, out int v, null, added) != Delaunay3.InsertResult.Inserted) return -1;
                if (added.Count > 0) hint = added[added.Count - 1];
                return v;
            }
            var sv = new int[S.MaxVertexID]; Array.Fill(sv, -1);
            var at = new Dictionary<Vector3d, int>();
            foreach (int v in S.VertexIndices().OrderBy(v => Morton(S.GetVertex(v), sb)).ThenBy(v => v)) {
                Vector3d p = S.GetVertex(v) + Vector3d.Zero;                  // (no negative zero)
                if (!at.TryGetValue(p, out int mv)) { mv = insert(p); if (mv < 0) throw new Exception("a surface vertex was not inserted"); at[p] = mv; }
                sv[v] = mv;
            }
            int nx = Math.Max(1, (int)(box.Width / h)), ny = Math.Max(1, (int)(box.Height / h)), nz = Math.Max(1, (int)(box.Depth / h));
            var grid = new List<Vector3d>();
            for (int k = 0; k < nz; ++k) for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
                var p = new Vector3d(box.Min.x + (i + 0.5) * box.Width / nx, box.Min.y + (j + 0.5) * box.Height / ny, box.Min.z + (k + 0.5) * box.Depth / nz);
                if (tree.FindNearestTriangle(p, out _, eps) == DMesh3.InvalidID) grid.Add(p);
            }
            foreach (Vector3d p in grid.OrderBy(p => Morton(p, box)).ThenBy(p => p.x).ThenBy(p => p.y).ThenBy(p => p.z)) insert(p);
            M = new TetComplex();
            for (int v = 0; v < dl.VertexCount; ++v) M.AddVertex(dl.GetVertex(v), v < 8);
            foreach (int c in dl.CellIndices()) { Index4i t = dl.GetCell(c); M.AddTet(t.a, t.b, t.c, t.d, 0); }
            return sv;
        }

        internal static ulong Morton(Vector3d p, AxisAlignedBox3d b)
        {
            ulong q(double x, double lo, double hi) => hi > lo ? (ulong)Math.Clamp((long)((x - lo) / (hi - lo) * 2097151.0), 0, 2097151) : 0;
            ulong spread(ulong x)
            {
                x &= 0x1fffff; x = (x | x << 32) & 0x1f00000000ffff; x = (x | x << 16) & 0x1f0000ff0000ff; x = (x | x << 8) & 0x100f00f00f00f00f;
                x = (x | x << 4) & 0x10c30c30c30c30c3; return (x | x << 2) & 0x1249249249249249;
            }
            return spread(q(p.x, b.Min.x, b.Max.x)) | spread(q(p.y, b.Min.y, b.Max.y)) << 1 | spread(q(p.z, b.Min.z, b.Max.z)) << 2;
        }

        // inside or outside. A tet whose centroid is clearly off the surface takes the side the winding number gives there. The others are slivers about as thin as the insertion's snapping
        // distance: they take the side of the neighbour behind their largest face that is not covered, then of the next largest (a flood that uses the widest way first), so
        // that a gap between two covers, which is never wider than that distance, does not let the sides mix
        void label()
        {
            var tree = new DMeshAABBTree3(Plain, true); tree.FastWindingNumber(Vector3d.Zero); double sure = 2e-3 * eps;
            var known = new bool[M.NT]; var queue = new PriorityQueue<int, (double, int)>(); int slivers = 0; int order = 0; double narrow = double.MaxValue;
            void push(int t) {
                for (int f = 0; f < 4; ++f) {
                    int nb = M.Neighbour(t, f); if (nb < 0 || known[nb]) continue;
                    int o = 4 * t; Vector3d a = M.P[M.V[o + TetComplex.F[3 * f]]], b = M.P[M.V[o + TetComplex.F[3 * f + 1]]], c = M.P[M.V[o + TetComplex.F[3 * f + 2]]];
                    double area = (b - a).Cross(c - a).Length;
                    queue.Enqueue(4 * t + f, (M.Tag[o + f] != 0 ? 1 / Math.Max(area, 1e-300) : -area, order++));       // (covered faces only when nothing else is left, the smallest first)
                }
            }
            System.Threading.Tasks.Parallel.For(0, M.NT, t => {        // (every tet by itself: the same answers on any number of threads)
                if (!M.Alive(t)) return;
                Vector3d c = M.Centroid(t);
                if (tree.FindNearestTriangle(c, out _, sure) != DMesh3.InvalidID) return;
                known[t] = true; M.Label[t] = (byte)(tree.FastWindingNumber(c) > 0.5 ? 1 : 0);
            });
            for (int t = 0; t < M.NT; ++t) if (known[t]) push(t); else if (M.Alive(t)) slivers++;
            while (queue.TryDequeue(out int face, out var key)) {
                int t = face / 4, nb = M.Neighbour(t, face % 4);
                if (nb < 0 || known[nb]) continue;
                known[nb] = true; M.Label[nb] = M.Label[t]; if (key.Item1 < 0) narrow = Math.Min(narrow, -key.Item1);
                push(nb);
            }
            int gaps = 0; double gapArea = 0, widest = 0;
            for (int t = 0; t < M.NT; ++t) if (M.Alive(t) && M.Label[t] == 1) for (int f = 0; f < 4; ++f) {
                int nb = M.Neighbour(t, f); if (nb < 0 || M.Label[nb] == 1 || M.Tag[4 * t + f] != 0) continue;
                int o = 4 * t; double area = (M.P[M.V[o + TetComplex.F[3 * f + 1]]] - M.P[M.V[o + TetComplex.F[3 * f]]]).Cross(M.P[M.V[o + TetComplex.F[3 * f + 2]]] - M.P[M.V[o + TetComplex.F[3 * f]]]).Length / 2;
                gaps++; gapArea += area; widest = Math.Max(widest, area);
            }
            if (Diagnose) for (int t = 0; t < M.NT; ++t) if (M.Alive(t) && M.Label[t] == 1) for (int f = 0; f < 4; ++f) {
                int nb = M.Neighbour(t, f); if (nb < 0 || M.Label[nb] == 1 || M.Tag[4 * t + f] != 0) continue;
                int a = M.V[4 * t + TetComplex.F[3 * f]], b = M.V[4 * t + TetComplex.F[3 * f + 1]], c = M.V[4 * t + TetComplex.F[3 * f + 2]];
                Vector3d g = (M.P[a] + M.P[b] + M.P[c]) / 3; int nt = tree.FindNearestTriangle(g, out double dd); var tr = new Triangle3d(); S.GetTriVertices(nt, ref tr.V0, ref tr.V1, ref tr.V2);
                var bc = tr.BarycentricCoords(g); double delta = 1e-3 * eps;
                Log($"    gap: face {a} {b} {c} edges {M.P[a].Distance(M.P[b]) / delta:G3} {M.P[b].Distance(M.P[c]) / delta:G3} {M.P[c].Distance(M.P[a]) / delta:G3} delta, {Math.Sqrt(dd) / delta:G3} delta from triangle {nt} at ({bc.x:F4} {bc.y:F4} {bc.z:F4}), heights {M.Vol6(t) / (2 * new Triangle3d(M.P[a], M.P[b], M.P[c]).Area) / delta:G3} {M.Vol6(nb) / (2 * new Triangle3d(M.P[a], M.P[b], M.P[c]).Area) / delta:G3}, w {tree.FastWindingNumber(M.Centroid(t)):F2} {tree.FastWindingNumber(M.Centroid(nb)):F2}");
            }
            step($"slivers at the surface {slivers}; border faces that nothing covers {gaps}, together {gapArea / (eps * eps):G3} eps^2, largest {widest / (eps * eps):G3}");
        }

        void improve()
        {
            var imp = new Improver(M, input, eps, EdgeLength * diagonal) { Log = Log }; int cured = imp.Repair(0.2 * eps); if (cured > 0) step($"places where the border was not a surface: {cured}"); imp.Run(); Rounds = imp.Rounds;
            step($"improved in {imp.Rounds} rounds");
        }
        public int Rounds { get; private set; }

        TetMesh3 extract()
        {
            var res = new TetMesh3(); var map = new Dictionary<int, int>();
            int id(int v) { if (!map.TryGetValue(v, out int m)) { map[v] = m = res.Vertices.Count; res.Vertices.Add(scaled(M.P[v], exponent)); } return m; }
            for (int t = 0; t < M.NT; ++t) {
                if (!M.Alive(t) || M.Label[t] == 0) continue;
                int o = 4 * t; res.Tets.Add(new Index4i(id(M.V[o]), id(M.V[o + 1]), id(M.V[o + 2]), id(M.V[o + 3])));
                for (int f = 0; f < 4; ++f) {
                    int nb = M.Neighbour(t, f); if (nb >= 0 && M.Label[nb] == 1) continue;
                    res.BoundaryTriangles.Add(new Index3i(id(M.V[o + TetComplex.F[3 * f]]), id(M.V[o + TetComplex.F[3 * f + 1]]), id(M.V[o + TetComplex.F[3 * f + 2]])));
                }
            }
            return res;
        }
        internal string CheckMesh() => M.Check();
    }
}
