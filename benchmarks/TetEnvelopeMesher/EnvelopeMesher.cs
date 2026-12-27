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
        public bool Simplify = true, Improve = true, Diagnose = false, CountFlat = false, KeepThin = true;
        /// <summary> points on the rims of thin walls that the result does not come near (after Compute) </summary>
        public int LostThin { get; private set; }
        public Action<string> Log = _ => { };
        /// <summary> the simplified surface that was inserted, in the frame of the input (after Compute) </summary>
        public DMesh3 Inserted { get; private set; }
        public int NeverInserted { get; private set; }

        TetComplex M; DMesh3 input, S, Plain; double diagonal, eps; int exponent;
        readonly Stopwatch clock = new Stopwatch(); double last;        // (for the log only)
        void step(string s) { double now = clock.Elapsed.TotalSeconds; Log($"  {now - last,7:F2} s  {s}{(Bits && M != null ? " | bits " + M.Bits() : "")}"); last = now; }
        /// <summary> the log gets a hash of the mesh after every step and round: where two machines part </summary>
        public bool Bits = false;

        /// <summary> tries it once more with half the tolerance if the first result is refused for its shape (thin walls: a deviation far below the tolerance is already a large part of their volume) </summary>
        public bool Retry = true;
        public TetMesh3 Compute(DMesh3 given)
        {
            clock.Restart(); last = 0; tolerance = Tolerance; TetMesh3 r = compute(given); UsedTolerance = tolerance;
            if (!Retry || !shapeRefused) return r;
            string first = Refused; int rounds = Rounds; tolerance = Tolerance / 2; TetMesh3 finer = compute(given); Rounds += rounds;
            if (Refused == null) { UsedTolerance = tolerance; return finer; }
            Refused = first; return r;
        }
        /// <summary> the tolerance of the result (after Compute) </summary>
        public double UsedTolerance { get; private set; }
        double tolerance; bool shapeRefused;

        /// <summary>
        /// refused as soon as there are more tets (a fifth of it while they are improved, or three times as many as at its start). Needle-shaped triangles cut each other's tets again and again, and places that cannot be improved are split without end; such a run
        /// would take hours. On 121 real models the most was 2.2 million
        /// </summary>
        public int MaxTets = 5000000;
        internal sealed class TooManyTets : Exception { public TooManyTets(string where) : base(where) { } }

        TetMesh3 compute(DMesh3 given)
        {
            try { return compute_all(given); }
            catch (TooManyTets e) { shapeRefused = false; Refused = $"too many tets while {e.Message}"; step("refused: " + Refused); return new TetMesh3(); }
        }
        TetMesh3 compute_all(DMesh3 given)
        {
            M = null; shapeRefused = false; Refused = null; Rounds = 0; LostThin = 0;
            prepare(given);
            if (Bits) Log("  bits of the surface " + TetComplex.Hash(S.Vertices().SelectMany(p => new[] { p.x, p.y, p.z }), S.Triangles().SelectMany(t => new[] { t.a, t.b, t.c })));
            step($"input {input.TriangleCount} triangles, surface {S.TriangleCount} after its long edges were halved");
            int[] sv = background();
            step($"background {M.NV} vertices, {M.Count} tets");
            var ins = new SurfaceInserter(M, S, sv) { Delta = 1e-3 * eps, MinVol6 = 1e-24, MaxTets = MaxTets, Log = Diagnose ? Log : null };
            AxisAlignedBox3d box = S.GetBounds();
            ins.InsertAll(S.TriangleIndices().OrderBy(t => Morton(S.GetTriCentroid(t), box)).ThenBy(t => t));
            ins.InsertRims();
            NeverInserted = ins.NeverInserted.Count;
            int tracked = ins.DropFins();
            step($"inserted {ins.Inserted}, cuts moved for {ins.Moved}, refused at first {ins.Refused}, never {NeverInserted}, degenerate {ins.Degenerate}; edge splits {ins.EdgeSplits}, at rims {ins.RimSplits}; {M.Count} tets, {tracked} covering faces");
            label(); volume("labelled");
            if (Improve) improve();
            TetMesh3 result = extract(); if (Improve) { Refused = why_not(result, given); step(Refused == null ? "accepted" : "refused: " + Refused); }
            return result;
        }

        void prepare(DMesh3 given)
        {
            diagonal = given.GetBounds().DiagonalLength;
            // in the frame where the diagonal is in [1, 2): the same steps at every scale by a power of 2
            exponent = Math.ILogB(diagonal);
            var m = new DMesh3(given, true);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, scaled(m.GetVertex(v), -exponent));
            new MergeCoincidentEdges(m) { MergeDistance = 0 }.Apply();
            if (Orient) m = oriented(m);
            input = new DMesh3(m, true);
            diagonal = input.GetBounds().DiagonalLength; eps = tolerance * diagonal;
            S = input;
            if (Simplify) {
                // where parts of the input cross or lie on each other, hardly any collapse passes the check for new crossings, and the fine strips that stay cut each other's tets again and again (226679: 12,616
                // triangles with it, 714 without). The insertion does not mind crossings; what counts is that the solid keeps its parts and holes
                DMesh3 s = null;
                if (Uncrossed && MeshRepairMetrics.HasSelfIntersections(input) && TetMeshFidelity.SolidOf(input, null, out DMesh3 solid, out _) && solid != null) {      // (an open input has no solid to compare with)
                    s = simplified(false); if (!same_solid(solid, s)) { s = null; step("simplified with new crossings: another solid, not used"); } else step($"simplified with new crossings: {s.TriangleCount} triangles, the same solid");
                }
                s = s ?? simplified(true);
                if (shells_and_euler(s) == shells_and_euler(input)) S = s; else Log("  simplified surface dropped: other parts or holes");
            }
            Plain = new DMesh3(S, true); halve_long_edges(EdgeLength * diagonal);
            Inserted = new DMesh3(S, true);
            foreach (int v in Inserted.VertexIndices()) Inserted.SetVertex(v, scaled(Inserted.GetVertex(v), exponent));
        }
        // a closed shell with some triangles turned the other way has no inside: the winding number is a fraction all around them, and the labels leak (81262: 2.7 times the volume, 75275: 1.4 times). Every
        // component gets one orientation, that of the larger part of its area, as the exact boolean reads it (OrientationModes.AreaMajority). Open inputs stay as they are: where more than two faces meet the pairs
        // are a guess, and 32 of 78 edges of 180694 still disagreed afterwards, with three times the border that nothing covers
        internal static DMesh3 Oriented(DMesh3 given) { var c = new DMesh3(given); new MergeCoincidentEdges(c) { MergeDistance = 0 }.Apply(); return new EnvelopeMesher().oriented(c); }       // (for SideCheck: its winding sums need one orientation per component)
        DMesh3 oriented(DMesh3 given)
        {
            int before = MeshRepairMetrics.InconsistentlyOrientedEdges(given); if (before == 0 || !given.IsClosed()) return given;
            var m = new DMesh3(given, true); m.CompactInPlace(); var was = new DMesh3(m, true); new MeshRepairOrientation(m).OrientComponents();
            bool same(int t) => m.GetTriNormal(t).Dot(was.GetTriNormal(t)) >= 0;
            var parts = new MeshConnectedComponents(m); parts.FindConnectedT();
            foreach (var part in parts.Components) {
                double kept = 0, other = 0; foreach (int t in part.Indices) if (same(t)) kept += was.GetTriArea(t); else other += was.GetTriArea(t);
                if (other > kept) foreach (int t in part.Indices) m.ReverseTriOrientation(t);
            }
            int after = MeshRepairMetrics.InconsistentlyOrientedEdges(m), turned = m.TriangleIndices().Count(t => !same(t));
            step($"triangles turned the other way within their closed shell: {turned}; edges whose two sides disagree: {before}, then {after}{(after > 0 ? ": input left as it is" : "")}");
            return after > 0 ? given : m;
        }
        internal bool Orient = true, NearOnly = false, Uncrossed = true, CheckFirstStage = true, GrowAtOnce = false;       // (to measure what they do)
        DMesh3 simplified(bool noNewCrossings)
        {
            var s = new DMesh3(input, true); double rest = 0.8;
            // a large input in two stages: first by quadrics, which cost little, then the rest with the certificate
            if (input.TriangleCount > 20000) { DMesh3 first = first_stage(noNewCrossings, out string how); step("first stage: " + how); if (first != null) { s = first; rest = 0.6; } }
            new Reducer(s) { EdgeFlipTolerance = -1, MaxDeviation = rest * eps, MaxDeviationTwoSided = true, PreventSelfIntersections = noNewCrossings }.ReduceToTriangleCount(4);
            return new DMesh3(s, true);
        }
        // s has the parts, through holes and hollow spaces of a, the input's solid
        bool same_solid(DMesh3 a, DMesh3 s)
        {
            TetMeshFidelity.SolidOf(s, null, out DMesh3 b, out _); if (b == null) return false;
            TetMeshFidelity.Shells x = TetMeshFidelity.count_shells(a, diagonal), y = TetMeshFidelity.count_shells(b, diagonal); if (x.Parts != y.Parts || x.Hollows != y.Hollows) return false;
            if (x.Holes == y.Holes) return true;
            TetMeshFidelity.Shells least = x, most = x; TetMeshFidelity.counts_if_moved(input, diagonal, null, ref least, ref most); return y.Holes >= least.Holes && y.Holes <= most.Holes;
        }
        // quadrics have no certificate: at the rims of thin walls the surface moved by 8.7 envelopes (331745). Where the two surfaces are more than 0.2 envelopes apart the input's vertices are fixed and the
        // stage runs again. null: places are left after three more runs
        DMesh3 first_stage(bool noNewCrossings, out string how)
        {
            var fixedAt = new HashSet<int>(); double most = 0;
            for (int run = 0; run < 4; ++run) {
                var s = new DMesh3(input, true); var r = new Reducer(s) { EdgeFlipTolerance = -1, AreaWeightedQuadrics = false, PreventSelfIntersections = noNewCrossings };
                if (fixedAt.Count > 0) { var c = new MeshConstraints(); foreach (int v in fixedAt) c.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned); r.SetExternalConstraints(c); }
                r.ReduceToMaxQuadricError(0.04 * eps * eps); s = new DMesh3(s, true);
                how = $"{s.TriangleCount} triangles, vertices fixed {fixedAt.Count}"; if (!CheckFirstStage) return s;
                var far = new HashSet<int>(); most = Math.Max(far_triangles(input, s, far, false), far_triangles(s, input, far, true)); how += $", at most {most / eps:F2} envelopes away"; if (far.Count == 0) return s;
                foreach (int t in far) { Index3i i = input.GetTriangle(t); for (int k = 0; k < 3; ++k) { fixedAt.Add(i[k]); foreach (int v in input.VtxVerticesItr(i[k])) fixedAt.Add(v); } }
            }
            how = $"left out, still {most / eps:F2} envelopes away with {fixedAt.Count} vertices fixed"; return null;
        }
        // the triangles of from (or those of to next to them) where from is more than 0.2 envelopes from to, at its corners, the middles of its edges and its own middle; the largest distance
        double far_triangles(DMesh3 from, DMesh3 to, HashSet<int> far, bool ofTo)
        {
            var tree = new DMeshAABBTree3(to, true); int[] all = from.TriangleIndices().ToArray(); var most = new double[all.Length]; var at = new int[all.Length];
            System.Threading.Tasks.Parallel.For(0, all.Length, x => {
                Vector3d a = Vector3d.Zero, b = a, c = a; from.GetTriVertices(all[x], ref a, ref b, ref c);
                foreach (Vector3d p in new[] { a, b, c, (a + b) / 2, (b + c) / 2, (c + a) / 2, (a + b + c) / 3 }) { int t = tree.FindNearestTriangle(p, out double d2); if (d2 > most[x]) { most[x] = d2; at[x] = t; } }
            });
            double largest = 0;
            for (int x = 0; x < all.Length; ++x) { largest = Math.Max(largest, most[x]); if (most[x] > 0.04 * eps * eps) far.Add(ofTo ? at[x] : all[x]); }
            return Math.Sqrt(largest);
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
            // the pieces of one background tet that hang together away from the surface have one answer, which the largest of them gives (1772294: 1.9 million tets). With a closed input the winding number is
            // the same in all of them, with an open one it hardly changes over so short a way
            var clear = new bool[M.NT]; var group = new int[M.NT]; var asks = new List<int>();
            System.Threading.Tasks.Parallel.For(0, M.NT, t => { if (M.Alive(t)) clear[t] = tree.FindNearestTriangle(M.Centroid(t), out _, sure) == DMesh3.InvalidID; });      // (every tet by itself: the same answers on any number of threads)
            var apart = new bool[4 * M.NT];
            System.Threading.Tasks.Parallel.For(0, M.NT, t => {
                if (!clear[t]) return;
                for (int f = 0; f < 4; ++f) { int o = 4 * t; apart[o + f] = M.Tag[o + f] != 0 || tree.FindNearestTriangle((M.P[M.V[o + TetComplex.F[3 * f]]] + M.P[M.V[o + TetComplex.F[3 * f + 1]]] + M.P[M.V[o + TetComplex.F[3 * f + 2]]]) / 3, out _, sure) != DMesh3.InvalidID; }
            });
            Array.Fill(group, -1); var todo = new Stack<int>();
            for (int s = 0; s < M.NT; ++s) {
                if (!clear[s] || group[s] >= 0) continue;
                int largest = s; todo.Push(s); group[s] = asks.Count;
                while (todo.Count > 0) {
                    int t = todo.Pop(); if (M.Vol6(t) > M.Vol6(largest)) largest = t;
                    for (int f = 0; f < 4; ++f) { if (apart[4 * t + f]) continue; int nb = M.Neighbour(t, f); if (nb >= 0 && clear[nb] && group[nb] < 0 && M.Parent[nb] == M.Parent[t]) { group[nb] = group[s]; todo.Push(nb); } }
                }
                asks.Add(largest);
            }
            var inside = new bool[asks.Count]; System.Threading.Tasks.Parallel.For(0, asks.Count, g => inside[g] = Math.Abs(tree.FastWindingNumber(M.Centroid(asks[g]))) > 0.5);
            System.Threading.Tasks.Parallel.For(0, M.NT, t => {
                if (!clear[t]) return;
                known[t] = true; M.Label[t] = (byte)(inside[group[t]] ? 1 : 0);      // (parts inside out too, as the library reads them)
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
            step($"inside asked for {asks.Count} groups; slivers at the surface {slivers}; border faces that nothing covers {gaps}, together {gapArea / (eps * eps):G3} eps^2, largest {widest / (eps * eps):G3}");
        }

        // where the input is open the border crosses the opening, away from the input: every step there would leave the envelope and the tets stayed as they came (an open box: 0.1 degrees). These border
        // faces as they are now count as input in the improvement
        DMesh3 with_covers_of_openings()
        {
            if (!input.EdgeIndices().Any(e => input.IsBoundaryEdge(e))) return input;
            var bounds = new TriangleDeviationBounds(input) { PatchBound = true }; var tree = new DMeshAABBTree3(input, true); DMesh3 all = null; var map = new Dictionary<int, int>(); int n = 0;
            int id(int v) { if (!map.TryGetValue(v, out int m)) map[v] = m = all.AppendVertex(M.P[v]); return m; }
            for (int t = 0; t < M.NT; ++t) if (M.Alive(t) && M.Label[t] == 1) for (int f = 0; f < 4; ++f) {
                int nb = M.Neighbour(t, f); if (nb >= 0 && M.Label[nb] == 1) continue;
                int a = M.V[4 * t + TetComplex.F[3 * f]], b = M.V[4 * t + TetComplex.F[3 * f + 1]], c = M.V[4 * t + TetComplex.F[3 * f + 2]];
                if (M.Tag[4 * t + f] != 0 || bounds.IsWithin(tree, M.P[a], M.P[b], M.P[c], eps)) continue;
                all = all ?? new DMesh3(input, true); if (all.AppendTriangle(id(a), id(b), id(c)) < 0) { var x = all.AppendVertex(M.P[a]); all.AppendTriangle(x, all.AppendVertex(M.P[b]), all.AppendVertex(M.P[c])); } n++;
            }
            if (n > 0) step($"border faces across openings of the input: {n}");
            return all ?? input;
        }

        void volume(string when) { double v = 0; for (int t = 0; t < M.NT; ++t) if (M.Alive(t) && M.Label[t] == 1) v += M.Vol6(t) / 6; step($"volume {when}: {v / TetMeshFidelity.SignedVolume(input):F5} of the input's, simplified surface {TetMeshFidelity.SignedVolume(Plain) / TetMeshFidelity.SignedVolume(input):F5}"); }

        void improve()
        {
            var imp = new Improver(M, with_covers_of_openings(), eps, EdgeLength * diagonal) { Log = Log, Bits = Bits, Diagnose = Diagnose || CountFlat, MaxTets = MaxTets / 5, NearOnlyBelow = NearOnly ? 0.001 : 0 }; if (!GrowAtOnce) { imp.GrowAtOnce = false; imp.TargetEnergy = 10; imp.KeepBelow = 7; } if (KeepThin) { imp.Guard = new ThinGuard(M, input, new DMeshAABBTree3(input, true), eps); step($"points on rims of thin walls and gaps: {imp.Guard.Count}"); }
            int cured = imp.Repair(0.2 * eps); if (cured > 0) step($"places where the border was not a surface: {cured}"); if (KeepThin) step($"thin places at the start: farthest {imp.Guard.Farthest / eps:F2} of the envelope, lost {imp.Guard.Lost}"); volume("repaired"); imp.Run(); Rounds = imp.Rounds; volume("improved");
            if (KeepThin) { long refused = imp.Guard.Refused; imp.Guard.Attach(3 * eps); LostThin = imp.Guard.Lost; step($"thin places at the end: farthest {imp.Guard.Farthest / eps:F2} of the envelope, lost {LostThin}, steps refused {refused}"); }
            step($"improved in {imp.Rounds} rounds, {imp.NearRounds} of them only near bad tets; {imp.Times()}");
        }
        public int Rounds { get; private set; }

        /// <summary> why the result is no tet mesh of the input; null if it is one (after Compute with Improve). A caller must not use a refused result </summary>
        public string Refused { get; private set; }
        // how far the input surface is from the border of the result, without the places that are buried in the solid
        double lost_distance(TetMesh3 r)
        {
            var border = new DMeshAABBTree3(r.ToSurfaceMesh(), true); var own = new DMeshAABBTree3(Plain, true); own.FastWindingNumber(Vector3d.Zero); int[] all = S.TriangleIndices().ToArray(); var most = new double[all.Length];      // (S lies on Plain, which has few triangles)
            System.Threading.Tasks.Parallel.For(0, all.Length, x => {
                Vector3d a = Vector3d.Zero, b = a, c = a; S.GetTriVertices(all[x], ref a, ref b, ref c); Vector3d m = (a + b + c) / 3, n = 0.05 * eps * S.GetTriNormal(all[x]);
                double distance(in Vector3d p) { border.FindNearestTriangle(scaled(p, exponent), out double d2); return Math.ScaleB(Math.Sqrt(d2), -exponent); }
                double dm = distance(m), reach = Math.Max(m.Distance(a), Math.Max(m.Distance(b), m.Distance(c))); if (dm + reach <= 0.01 * diagonal) return;
                // (points 0.5 % of the diagonal apart, only where a point of the triangle can be more than 1 % away: a corner of 117682 was 2.4 % away and its middle was not)
                int k = Math.Clamp((int)Math.Ceiling(2 * reach / (0.005 * diagonal)), 1, 100);
                for (int i = 0; i <= k; ++i) for (int j = 0; i + j <= k; ++j) {
                    Vector3d p = a + (i / (double)k) * (b - a) + (j / (double)k) * (c - a); double d = distance(p);
                    if (d > Math.Max(most[x], 0.01 * diagonal) && !(Math.Abs(own.FastWindingNumber(p + n)) >= 0.5 && Math.Abs(own.FastWindingNumber(p - n)) >= 0.5)) most[x] = d;
                }
            });
            return most.Max();
        }
        // the library's own checks (MeshTetrahedralization), and what only this method can know
        string why_not(TetMesh3 r, DMesh3 given)
        {
            if (r.Tets.Count == 0) return "the input encloses no volume";
            string invalid = TetMeshQuality.NotValidReason(r); if (invalid != null) return "not valid: " + invalid;
            var why = new List<string>(); TetQualityStatistics q = TetMeshQuality.Measure(r);
            if (!(q.MinDihedral.Worst >= 1) || !(q.MinDihedral.Worst1Percent >= 5)) why.Add($"flat tets: smallest angle {q.MinDihedral.Worst:F2}, 1st percentile {q.MinDihedral.Worst1Percent:F2} degrees");
            double far = lost_distance(r); step("checked for lost parts"); if (far > 0.02 * diagonal) why.Add($"a part of the input is {100 * far / diagonal:F1} % of the diagonal away from the result: lost, or a sheet that encloses nothing");
            int flat = why.Count;       // (what comes now is about the shape: a smaller tolerance may cure it)
            if (LostThin > 0) why.Add($"the rim of a thin wall or gap lost at {LostThin} places");
            var solid = new DMesh3(given, true); new MergeCoincidentEdges(solid) { MergeDistance = 0 }.Apply(); solid = new DMesh3(solid, true);
            var shared = new TetInputStructures(); TetMeshFidelity f = TetMeshFidelity.Measure(r, solid, shared); f.Judge(r, solid, shared); step("volume sampled");
            // (exact for a closed input, as the library does for its own tolerance option; more and more samples took a minute on 83852)
            double off = f.VolumeError; var exact = new TetMeshFidelity(); if (solid.IsClosed() && exact.MeasureVolumesExactly(r, solid, null) && !double.IsNaN(exact.VolumeError)) off = exact.VolumeError; else if (f.VolumeInDoubt(0.05)) { f.SampleVolume(r, solid, shared, 4); off = f.VolumeError; }
            if (!(off <= 0.05)) why.Add($"volume {100 * off:F1} % off");
            // (parts that cross have no topology to compare, their exact solid has)
            f.CompareSolid(r, solid, false, shared, null); if (f.SolidTopology == TetMeshFidelity.TopologyResult.Different) why.Add("other parts or through holes than the input: " + f.ShapeNote); else if (f.ShapeNote != null) step("parts and through holes not certain: " + f.ShapeNote);
            shapeRefused = why.Count > flat; return why.Count == 0 ? null : string.Join("; ", why);
        }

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
