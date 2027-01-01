// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;

// the steps before the improvement: the simplified surface, the background mesh, inside and outside, and the tets that come out
namespace gs
{
    public sealed partial class MeshEnvelopeTetrahedralization
    {
        // in the frame where the diagonal is in [1, 2): the same steps at every scale by a power of 2. Not null: why the input is refused
        string Prepare()
        {
            diagonal = Mesh.GetBounds().DiagonalLength; exponent = MeshTetrahedralization.Pow2Exp(diagonal);
            var m = new DMesh3(Mesh, true);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, scaled(m.GetVertex(v), -exponent));
            new MergeCoincidentEdges(m) { MergeDistance = 0 }.Apply();
            int open = 0; foreach (int e in m.EdgeIndices()) if (m.IsBoundaryEdge(e)) open++;
            if (open > 0) return "the surface is open (" + open + " edges with one triangle): what is inside is a guess there. Close it first, eg with MeshRobustRepair";
            DMesh3 oriented = OrientClosedShells(m, out long turned, out string orientRefusal);
            if (orientRefusal != null) { nestedOrientationRefused = true; return orientRefusal; }
            if (turned > 0) counts["triangles_turned"] = turned;
            input = new DMesh3(oriented, true); work.Ask();
            diagonal = input.GetBounds().DiagonalLength; eps = tolerance * diagonal;
            // where parts of the input cross or lie on each other, hardly any collapse passes the check for new crossings, and the fine strips that stay cut each other's tets again and again (226679: 12,616
            // triangles with it, 714 without). The insertion does not mind crossings; what counts is that the solid keeps its parts and holes
            DMesh3 s = null, copy = several ? new DMesh3(input) : null; double within = eps;
            askedBeside = several ? Beside(_ => new EnvelopeInput(copy, within)) : null;
            bool crosses = MeshRepairMetrics.HasSelfIntersections(input); StartSolids(crosses || !OnePart(input));
            if (crosses && several) {
                var own = new DMesh3(input); var solidOf = Beside(stopped => TetMeshFidelity.SolidOf(own, stopped, out DMesh3 x, out _) ? x : null); s = Simplified(false);
                if (!solidOf.Wait(Cancel, out DMesh3 inside)) throw new EnvelopeStop(true, "cancelled");
                if (inside == null || !SameSolid(inside, s)) s = null;
            } else if (crosses) {
                if (!TetMeshFidelity.SolidOf(input, Cancel, out DMesh3 inside, out _)) throw new EnvelopeStop(true, "cancelled");
                if (inside != null) { s = Simplified(false); if (!SameSolid(inside, s)) s = null; }
            }
            s = s ?? Simplified(true);
            S = ShellsAndEuler(s) == ShellsAndEuler(input) ? s : input;
            SimplifiedForTest?.Invoke(input, S, eps); Plain = new DMesh3(S, true); HalveLongEdges(EdgeLength * diagonal); work.Ask();
            return null;
        }
        Func<bool> Cancel { get { return CancelF == NeverCancel ? null : CancelF; } }
        ParallelOptions Threads { get { return new ParallelOptions { MaxDegreeOfParallelism = MaxThreads > 0 ? MaxThreads : -1 }; } }
        static Vector3d scaled(Vector3d p, int e) => new Vector3d(ExactPoint3.ScaleB(p.x, e), ExactPoint3.ScaleB(p.y, e), ExactPoint3.ScaleB(p.z, e));

        // a closed shell with some triangles turned the other way has no inside: the winding number is a fraction all around them, and the labels leak (81262: 2.7 times the volume, 75275: 1.4 times).
        // 1. A shell that is consistent in given is never turned (so an inside-out hollow body stays intact).
        // 2. A shell with two directions takes that of the larger share of its area.
        // 3. If the smaller share is above one third and the shell lies inside, contains or crosses another nonzero-volume shell, refusedReason is set (InputNotSupported).
        // Consistently oriented inputs return given untouched (bit-identical); non-orientable inputs (after > 0) return given.
        internal static DMesh3 OrientClosedShells(DMesh3 given, out long turned, out string refusedReason)
        {
            turned = 0; refusedReason = null;
            int before = MeshRepairMetrics.InconsistentlyOrientedEdges(given);
            if (before == 0) return given;
            var m = new DMesh3(given, true); m.CompactInPlace(); var was = new DMesh3(m, true);
            new MeshRepairOrientation(m).OrientComponents();
            int after = MeshRepairMetrics.InconsistentlyOrientedEdges(m);
            if (after > 0) return given;
            bool same(int t)
            {
                Index3i a = m.GetTriangle(t), b = was.GetTriangle(t);
                return (a.a == b.a && a.b == b.b && a.c == b.c)
                    || (a.a == b.b && a.b == b.c && a.c == b.a)
                    || (a.a == b.c && a.b == b.a && a.c == b.b);
            }
            var parts = new MeshConnectedComponents(m); parts.FindConnectedT();
            int count = parts.Count;
            var compOf = new int[was.MaxTriangleID];
            for (int i = 0; i < count; ++i)
                foreach (int t in parts.Components[i].Indices)
                    compOf[t] = i;
            var compInc = new int[count];
            foreach (int eid in was.EdgeIndices()) {
                Index2i et = was.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID) continue;
                int ci = compOf[et.a];
                if (ci != compOf[et.b]) continue;
                Index2i ev = was.GetEdgeV(eid);
                Index3i ta = was.GetTriangle(et.a), tb = was.GetTriangle(et.b);
                if ((IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref ta) != DMesh3.InvalidID)
                    == (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref tb) != DMesh3.InvalidID))
                    compInc[ci]++;
            }
            double maxDim = m.GetBounds().MaxDim;
            int exp = (maxDim > 0 && !double.IsInfinity(maxDim)) ? MeshTetrahedralization.Pow2Exp(maxDim) : 0;
            Vector3d sv(Vector3d p) => exp == 0 ? p : scaled(p, -exp);
            double triArea2(int t)
            {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                was.GetTriVertices(t, ref a, ref b, ref c);
                return (sv(b) - sv(a)).Cross(sv(c) - sv(a)).Length;
            }
            var ambiguous = new List<(int comp, double smaller, double total)>();
            for (int i = 0; i < count; ++i) {
                if (compInc[i] == 0) continue;
                int[] tris = parts.Components[i].Indices;
                double kept = 0, other = 0;
                foreach (int t in tris) {
                    if (same(t)) kept += triArea2(t);
                    else other += triArea2(t);
                }
                if (other > kept)
                    foreach (int t in tris)
                        m.ReverseTriOrientation(t);
                double smaller = Math.Min(kept, other);
                double total = kept + other;
                if (count > 1 && total > 0 && 3.0 * smaller > total)
                    ambiguous.Add((i, smaller, total));
            }
            if (ambiguous.Count > 0) {
                DMesh3 w = exp == 0 ? m : new DMesh3(m, true);
                if (exp != 0)
                    foreach (int v in w.VertexIndices()) w.SetVertex(v, scaled(w.GetVertex(v), -exp));
                var boxes = new List<AxisAlignedBox3d>(count);
                var signs = new int[count];
                for (int k = 0; k < count; ++k) {
                    int[] tris = parts.Components[k].Indices;
                    var box = AxisAlignedBox3d.Empty;
                    foreach (int t in tris) box.Contain(w.GetTriBounds(t));
                    boxes.Add(box);
                    signs[k] = MeshPostRepairCleanup.volume_sign(w, tris);
                }
                var subs = new DSubmesh3[count];
                var trees = new DMeshAABBTree3[count];
                void ensureSub(int k)
                {
                    if (trees[k] == null) {
                        subs[k] = new DSubmesh3(w, parts.Components[k].Indices);
                        trees[k] = new DMeshAABBTree3(subs[k].SubMesh, true);
                    }
                }
                Vector3d samplePoint(int k)
                {
                    int[] tris = parts.Components[k].Indices;
                    Vector3d a = Vector3d.Zero, b = a, c = a;
                    foreach (int t in tris) {
                        w.GetTriVertices(t, ref a, ref b, ref c);
                        if ((b - a).Cross(c - a).Length > 0)
                            return (a + b + c) / 3.0;
                    }
                    w.GetTriVertices(tris[0], ref a, ref b, ref c);
                    return (a + b + c) / 3.0;
                }
                foreach (var (i, smaller, total) in ambiguous) {
                    if (signs[i] == 0) continue;
                    int[] trisI = parts.Components[i].Indices;
                    for (int j = 0; j < count; ++j) {
                        if (j == i || signs[j] == 0 || !boxes[i].Intersects(boxes[j])) continue;
                        ensureSub(j);
                        bool crosses = MeshPostRepairCleanup.surfaces_meet(w, trisI, subs[j], trees[j]);
                        bool iInJ = false, jInI = false;
                        if (!crosses) {
                            iInJ = boxes[j].Contains(boxes[i]) && Math.Abs(trees[j].FastWindingNumber(samplePoint(i))) > 0.5;
                            if (!iInJ && boxes[i].Contains(boxes[j])) {
                                ensureSub(i);
                                jInI = Math.Abs(trees[i].FastWindingNumber(samplePoint(j))) > 0.5;
                            }
                        }
                        if (crosses || iInJ || jInI) {
                            string relation = crosses ? "crosses" : (iInJ ? "lies inside" : "contains");
                            string share = (100.0 * smaller / total).ToString("0.#", System.Globalization.CultureInfo.InvariantCulture) + " %";
                            refusedReason = "a closed shell (" + trisI.Length + " triangles, " + compInc[i] + " inconsistently oriented edges, smaller orientation share " + share + ") "
                                + relation + " another shell (" + parts.Components[j].Indices.Length
                                + " triangles): whether it is a solid or a cavity cannot be decided without guessing. Orient its triangles consistently first, eg with MeshRepairOrientation, then check the direction: a solid faces outward, the wall of a hollow space inward";
                            return null;
                        }
                    }
                }
            }
            turned = m.TriangleIndices().Count(t => !same(t));
            return m;
        }
        DMesh3 Simplified(bool noNewCrossings)
        {
            var s = new DMesh3(input, true); double rest = 0.8;
            // a large input in two stages: first by quadrics, which cost little, then the rest with the certificate
            if (input.TriangleCount > 20000) { DMesh3 first = FirstStage(noNewCrossings); if (first != null) { s = first; rest = 0.6; } }
            new Reducer(s) { EdgeFlipTolerance = -1, MaxDeviation = rest * eps, MaxDeviationTwoSided = true, KeepShape = false, PreventSelfIntersections = noNewCrossings, CheckSelfIntersections = false, Progress = new ProgressCancel(CancelF) }.ReduceToTriangleCount(4); work.Ask();
            return new DMesh3(s, true);
        }
        // s has the parts, through holes and hollow spaces of a, the input's solid
        bool SameSolid(DMesh3 a, DMesh3 s)
        {
            if (!TetMeshFidelity.SolidOf(s, Cancel, out DMesh3 b, out _)) throw new EnvelopeStop(true, "cancelled"); if (b == null) return false;
            TetMeshFidelity.Shells x = TetMeshFidelity.count_shells(a, diagonal), y = TetMeshFidelity.count_shells(b, diagonal); if (x.Parts != y.Parts || x.Hollows != y.Hollows) return false;
            if (x.Holes == y.Holes) return true;
            TetMeshFidelity.Shells least = x, most = x; if (!TetMeshFidelity.counts_if_moved(input, diagonal, Cancel, ref least, ref most)) throw new EnvelopeStop(true, "cancelled"); return y.Holes >= least.Holes && y.Holes <= most.Holes;
        }
        // quadrics have no certificate: at the rims of thin walls the surface moved by 8.7 envelopes (331745). Where the two surfaces are more than 0.2 envelopes apart the input's vertices are fixed and the
        // stage runs again. null: places are left after three more runs
        DMesh3 FirstStage(bool noNewCrossings)
        {
            var fixedAt = new HashSet<int>(); var ofInput = new DMeshAABBTree3(input, true);
            for (int run = 0; run < 4; ++run) {
                var s = new DMesh3(input, true); var r = new Reducer(s) { EdgeFlipTolerance = -1, AreaWeightedQuadrics = false, KeepShape = false, PreventSelfIntersections = noNewCrossings, CheckSelfIntersections = false, PatchMode = ReducerPatchMode.Off, Progress = new ProgressCancel(CancelF) };
                if (fixedAt.Count > 0) { var c = new MeshConstraints(); foreach (int v in fixedAt) c.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned); r.SetExternalConstraints(c); }
                r.ReduceToMaxQuadricError(0.04 * eps * eps); work.Ask(); s = new DMesh3(s, true); QuadricsForTest?.Invoke(s, eps);
                var far = new HashSet<int>(); FarTriangles(input, new DMeshAABBTree3(s, true), far, false); FarTriangles(s, ofInput, far, true); if (far.Count == 0) return s;
                foreach (int t in far) { Index3i i = input.GetTriangle(t); for (int k = 0; k < 3; ++k) { fixedAt.Add(i[k]); foreach (int v in input.VtxVerticesItr(i[k])) fixedAt.Add(v); } }
            }
            return null;
        }
        // the triangles of from (or those of to next to them) where from is more than 0.2 envelopes from to, at its corners, the middles of its edges and its own middle. Nearly all are near everywhere, and whether a
        // point is that near is a small question that neighbours share; only for the others is the distance asked, and the farthest point
        void FarTriangles(DMesh3 from, DMeshAABBTree3 to, HashSet<int> far, bool ofTo) => far_triangles(from, to, eps, Threads, far, ofTo);
        internal static void far_triangles(DMesh3 from, DMeshAABBTree3 to, double eps, ParallelOptions threads, HashSet<int> far, bool ofTo)
        {
            // (a little less than 0.2, so that rounding makes no near point of a far one)
            double close = 0.2 * eps * (1 - 1e-12); bool near(Vector3d p) => to.FindNearestTriangle(p, out _, close) != DMesh3.InvalidID;
            var nearV = new bool[from.MaxVertexID]; Parallel.For(0, nearV.Length, threads, v => { if (from.IsVertex(v)) nearV[v] = near(from.GetVertex(v)); });
            var nearE = new bool[from.MaxEdgeID]; Parallel.For(0, nearE.Length, threads, e => { if (!from.IsEdge(e)) return; Index2i v = from.GetEdgeV(e); nearE[e] = nearV[v.a] && nearV[v.b] && near((from.GetVertex(v.a) + from.GetVertex(v.b)) / 2); });
            int[] all = from.TriangleIndices().ToArray(); var most = new double[all.Length]; var at = new int[all.Length];
            Parallel.For(0, all.Length, threads, x => {
                Vector3d a = Vector3d.Zero, b = a, c = a; from.GetTriVertices(all[x], ref a, ref b, ref c); Index3i e = from.GetTriEdges(all[x]);
                if (nearE[e.a] && nearE[e.b] && nearE[e.c] && near((a + b + c) / 3)) return;
                foreach (Vector3d p in new[] { a, b, c, (a + b) / 2, (b + c) / 2, (c + a) / 2, (a + b + c) / 3 }) { int t = to.FindNearestTriangle(p, out double d2); if (d2 > most[x]) { most[x] = d2; at[x] = t; } }
            });
            for (int x = 0; x < all.Length; ++x) if (most[x] > 0.04 * eps * eps) far.Add(ofTo ? at[x] : all[x]);
        }
        // the planes of long triangles side by side cut each other's tets again and again (91340: 5,806 triangles gave 6.8 million tets). With points on their edges the Delaunay mesh
        // already nearly holds them and every triangle cuts only what is next to it. The longest edge first; new edges are never longer than the longest
        void HalveLongEdges(double limit)
        {
            if (ReferenceEquals(S, input)) S = new DMesh3(input, true);
            var queue = new EnvelopeQueue();
            double len(int e) { Index2i v = S.GetEdgeV(e); return S.GetVertex(v.a).Distance(S.GetVertex(v.b)); }
            void push(int e) { double l = len(e); if (l > limit) queue.Enqueue(e, -l, e); }
            foreach (int e in S.EdgeIndices()) push(e);
            while (queue.TryDequeue(out int e, out double key)) {
                if (!S.IsEdge(e) || len(e) != -key) continue;
                if (S.SplitEdge(e, out DMesh3.EdgeSplitInfo info) != MeshResult.Ok) continue;
                push(e); push(info.eNewBN); push(info.eNewCN); if (info.eNewDN != DMesh3.InvalidID) push(info.eNewDN);
            }
            S = new DMesh3(S, true);
        }
        static bool OnePart(DMesh3 m) { var cc = new MeshConnectedComponents(m); cc.FindConnectedT(); return cc.Count == 1; }
        static (int, int) ShellsAndEuler(DMesh3 m)
        {
            var cc = new MeshConnectedComponents(m); cc.FindConnectedT();
            return (cc.Count, m.VertexCount - m.EdgeCount + m.TriangleCount);
        }


        int[] Background()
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
            var sv = new int[S.MaxVertexID]; for (int i = 0; i < sv.Length; ++i) sv[i] = -1;
            var at = new Dictionary<Vector3d, int>();
            foreach (int v in S.VertexIndices().OrderBy(v => Morton(S.GetVertex(v), sb)).ThenBy(v => v)) {
                Vector3d p = S.GetVertex(v) + Vector3d.Zero;                  // (no negative zero)
                if (!at.TryGetValue(p, out int mv)) { mv = insert(p); if (mv < 0) throw new InvalidOperationException("MeshEnvelopeTetrahedralization: a surface vertex was not inserted"); at[p] = mv; work.Add(20, "the background mesh was made"); }
                sv[v] = mv;
            }
            int nx = Math.Max(1, (int)(box.Width / h)), ny = Math.Max(1, (int)(box.Height / h)), nz = Math.Max(1, (int)(box.Depth / h));
            var grid = new List<Vector3d>();
            for (int k = 0; k < nz; ++k) for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
                var p = new Vector3d(box.Min.x + (i + 0.5) * box.Width / nx, box.Min.y + (j + 0.5) * box.Height / ny, box.Min.z + (k + 0.5) * box.Depth / nz);
                if (tree.FindNearestTriangle(p, out _, eps) == DMesh3.InvalidID) grid.Add(p);
            }
            foreach (Vector3d p in grid.OrderBy(p => Morton(p, box)).ThenBy(p => p.x).ThenBy(p => p.y).ThenBy(p => p.z)) { insert(p); work.Add(20, "the background mesh was made"); }
            M = new EnvelopeTetComplex();
            for (int v = 0; v < dl.VertexCount; ++v) M.AddVertex(dl.GetVertex(v), v < 8);
            foreach (int c in dl.CellIndices()) { Index4i t = dl.GetCell(c); M.AddTet(t.a, t.b, t.c, t.d, 0); }
            return sv;
        }

        static ulong Morton(Vector3d p, AxisAlignedBox3d b)
        {
            ulong q(double x, double lo, double hi) => hi > lo ? (ulong)Math.Max(0, Math.Min(2097151, (long)((x - lo) / (hi - lo) * 2097151.0))) : 0;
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
        void Label()
        {
            var tree = new DMeshAABBTree3(Plain, true); tree.FastWindingNumber(Vector3d.Zero); double sure = 2e-3 * eps;
            var known = new bool[M.NT]; var queue = new EnvelopeQueue(); int order = 0;
            void push(int t) {
                for (int f = 0; f < 4; ++f) {
                    int nb = M.Neighbour(t, f); if (nb < 0 || known[nb]) continue;
                    int o = 4 * t; Vector3d a = M.P[M.V[o + EnvelopeTetComplex.F[3 * f]]], b = M.P[M.V[o + EnvelopeTetComplex.F[3 * f + 1]]], c = M.P[M.V[o + EnvelopeTetComplex.F[3 * f + 2]]];
                    double area = (b - a).Cross(c - a).Length;
                    queue.Enqueue(4 * t + f, M.Tag[o + f] != 0 ? 1 / Math.Max(area, 1e-300) : -area, order++);       // (covered faces only when nothing else is left, the smallest first)
                }
            }
            // the pieces of one background tet that hang together away from the surface have one answer, which the largest of them gives (1772294: 1.9 million tets). The winding number of a
            // closed input is the same in all of them
            var clear = new bool[M.NT]; var group = new int[M.NT]; var asks = new List<int>();
            Parallel.For(0, M.NT, Threads, t => { if (M.Alive(t)) clear[t] = tree.FindNearestTriangle(M.Centroid(t), out _, sure) == DMesh3.InvalidID; });      // (every tet by itself: the same answers on any number of threads)
            var apart = new bool[4 * M.NT];
            Parallel.For(0, M.NT, Threads, t => {
                if (!clear[t]) return;
                for (int f = 0; f < 4; ++f) { int o = 4 * t; apart[o + f] = M.Tag[o + f] != 0 || tree.FindNearestTriangle((M.P[M.V[o + EnvelopeTetComplex.F[3 * f]]] + M.P[M.V[o + EnvelopeTetComplex.F[3 * f + 1]]] + M.P[M.V[o + EnvelopeTetComplex.F[3 * f + 2]]]) / 3, out _, sure) != DMesh3.InvalidID; }
            });
            for (int t = 0; t < group.Length; ++t) group[t] = -1; var todo = new Stack<int>();
            for (int s = 0; s < M.NT; ++s) {
                if (!clear[s] || group[s] >= 0) continue;
                int largest = s; todo.Push(s); group[s] = asks.Count;
                while (todo.Count > 0) {
                    int t = todo.Pop(); if (M.Vol6(t) > M.Vol6(largest)) largest = t;
                    for (int f = 0; f < 4; ++f) { if (apart[4 * t + f]) continue; int nb = M.Neighbour(t, f); if (nb >= 0 && clear[nb] && group[nb] < 0 && M.Parent[nb] == M.Parent[t]) { group[nb] = group[s]; todo.Push(nb); } }
                }
                asks.Add(largest);
            }
            var inside = new bool[asks.Count]; work.Ask(); Parallel.For(0, asks.Count, Threads, g => inside[g] = Math.Abs(tree.FastWindingNumber(M.Centroid(asks[g]))) > 0.5);
            Parallel.For(0, M.NT, Threads, t => {
                if (!clear[t]) return;
                known[t] = true; M.Label[t] = (byte)(inside[group[t]] ? 1 : 0);      // (parts inside out too, as the library reads them)
            });
            for (int t = 0; t < M.NT; ++t) if (known[t]) push(t);
            while (queue.TryDequeue(out int face, out _)) {
                int t = face / 4, nb = M.Neighbour(t, face % 4);
                if (nb < 0 || known[nb]) continue;
                known[nb] = true; M.Label[nb] = M.Label[t];
                push(nb);
            }
        }

        TetMesh3 Extract()
        {
            var res = new TetMesh3(); var map = new Dictionary<int, int>();
            int id(int v) { if (!map.TryGetValue(v, out int m)) { map[v] = m = res.Vertices.Count; res.Vertices.Add(scaled(M.P[v], exponent)); } return m; }
            for (int t = 0; t < M.NT; ++t) {
                if (!M.Alive(t) || M.Label[t] == 0) continue;
                int o = 4 * t; res.Tets.Add(new Index4i(id(M.V[o]), id(M.V[o + 1]), id(M.V[o + 2]), id(M.V[o + 3])));
                for (int f = 0; f < 4; ++f) {
                    int nb = M.Neighbour(t, f); if (nb >= 0 && M.Label[nb] == 1) continue;
                    res.BoundaryTriangles.Add(new Index3i(id(M.V[o + EnvelopeTetComplex.F[3 * f]]), id(M.V[o + EnvelopeTetComplex.F[3 * f + 1]]), id(M.V[o + EnvelopeTetComplex.F[3 * f + 2]])));
                }
            }
            return res;
        }
    }
}
