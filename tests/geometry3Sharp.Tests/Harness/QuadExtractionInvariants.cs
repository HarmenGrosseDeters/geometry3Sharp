using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.CoreMathPort;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The checker of the extraction invariants I1-I4 of docs/internal/design/QUAD_EXTRACTION_GUARANTEE.md (#2338 R2, owner 2026-12-07: option A, first
    /// step: a test oracle, no change of the extraction). It reads one QuadRemesher run through the internal hook QuadRemesher.ExtractionProbe.
    ///
    /// - I1, embedded (on the graph as linked, before the cleanup): every level 0 vertex has its lattice frame; a zero-offset slot joins two
    ///   vertices in one cluster (a graph vertex) and the frame of the neighbour maps to the frame of the vertex by a quarter turn (PositionField's
    ///   Bq is bitwise one of +-q, +-t of the neighbour's frame), a unit slot links two clusters in one of 4 lattice directions. In the chart of a
    ///   cluster (the frame of its first member, the rotations composed along its zero slots) the checker counts: a chart whose rotations do not
    ///   close up (ChartInconsistent: a cluster around a singularity, or a frame the quarter turns do not explain), a neighbour reached in two
    ///   directions (TwoDirections), two neighbours in one direction (Collisions), and a vertex whose neighbour order in the extraction (the
    ///   counter-clockwise order of BuildFaces in the tangent plane) is not the cyclic lattice order E, N, W, S (OrderMismatches). Integer
    ///   offsets only, no tolerance; the slots are the extraction's own (its mismatch filter, its zero and unit offsets).
    /// - I2, small faces, and I3, oriented (on the graph the faces are traced from, after the cleanup and before the repairs): the faces traced
    ///   by the rotation system (BuildFaces' rule: the neighbours sorted counter-clockwise about the vertex normal, every directed edge to the face
    ///   on its left, the winding turned by the majority vote of the faces against the normals); a face of more than maxSides sides (or fewer
    ///   than 3) breaks I2, a face whose loop does not face the normals breaks I3 (BuildFaces' measure: the fan's cross products against the sum
    ///   of the vertex normals). Those are the faces BuildFaces drops before the crossing and surface repairs.
    /// - I4, triangulable (on the result): a face that DPolyMesh.ToDMesh3 skips, or whose triangles have a cut on an edge of another face.
    ///
    /// The failure modes of #2338: M1 (an oversize face) is I2, M2 (a folded face) is I3, M3 (a closed polygon mesh that does not triangulate
    /// closed) is I4; I1 is the candidate cause of I2 and I3 (FacesAtI1Vertices: the I2 and I3 faces with a vertex where I1 breaks)
    /// </summary>
    internal static class QuadExtractionInvariants
    {
        /// <summary> a slot of the extraction: from member I to member J; Zero (the same lattice point) or a unit offset Dir (0 E, 1 N, 2 W, 3 S, in
        /// the frame of I); Rot: the quarter turns that map the frame of J to the frame of I (-1: none of them) </summary>
        internal struct Slot
        {
            public int I, J, Dir, Rot;
            public bool Zero;
        }

        internal sealed class I1Result
        {
            public int ChartInconsistent, TwoDirections, Collisions, OrderMismatches;
            /// <summary> the clusters with at least one link (the graph vertices the check sees) </summary>
            public int Clusters;
            public HashSet<int> BadVertices = new HashSet<int>();
            public int Total => ChartInconsistent + TwoDirections + Collisions + OrderMismatches;
        }

        internal sealed class Report
        {
            public QuadRemeshStatus Status;
            public int RefinementSplits;
            public I1Result I1;
            public int I2, I3, I4;
            /// <summary> I2 and I3 faces with a vertex where I1 breaks </summary>
            public int FacesAtI1Vertices;
            public bool ClosedResult;
            /// <summary> the Euler characteristic of the result equals the input's (a closed result of another topology is closed but wrong) </summary>
            public bool EulerMatches;
            /// <summary> the faces BuildFaces itself drops on the traced graph (size or facing): equals I2 + I3, the guard against drift of TraceFaces </summary>
            public int BuildFacesDropped;
            /// <summary> on the result (#2338 option A: the fallback's faces included): faces above maxSides, faces whose Newell normal points away
            /// from the input surface nearest to their centroid; and the faces the fallback made </summary>
            public int ResultI2, ResultI3, FallbackFaces;
            /// <summary> I3 among the faces the fallback made (the faces of the result that the run without the fallback does not have) </summary>
            public int FallbackI3;
            public override string ToString() =>
                Status + " splits " + RefinementSplits + " | I1 " + I1.Total + " (chart " + I1.ChartInconsistent + ", two dirs " + I1.TwoDirections
                + ", collisions " + I1.Collisions + ", order " + I1.OrderMismatches + ") | I2 " + I2 + " | I3 " + I3 + " | I4 " + I4
                + " | I2/I3 faces at I1 vertices " + FacesAtI1Vertices + " | I1 vertices " + I1.BadVertices.Count + " of " + I1.Clusters
                + (ClosedResult ? " | closed" : " | open") + (EulerMatches ? "" : " | Euler differs")
                + " | result I2 " + ResultI2 + " I3 " + ResultI3 + (FallbackFaces > 0 ? " | fallback faces " + FallbackFaces + " I3 " + FallbackI3 : "");
        }

        // ------------------------------------------------------------------------------------------------ I1 (pure: hand-built tests call it)

        /// <summary> the direction index of a unit offset (E 0, N 1, W 2, S 3), -1 for any other offset </summary>
        internal static int DirOf(int dq, int dt)
        {
            if (dq == 1 && dt == 0) return 0;
            if (dq == 0 && dt == 1) return 1;
            if (dq == -1 && dt == 0) return 2;
            if (dq == 0 && dt == -1) return 3;
            return -1;
        }

        /// <summary>
        /// I1 over members 0..n-1 in clusters clusterOf (graph vertices), the zero and unit slots of the extraction (a unit slot links I and J
        /// once; its direction at J follows from the rotation), and orderOf(v): the graph vertex v's neighbours in the extraction's
        /// counter-clockwise order (null: not checked)
        /// </summary>
        internal static I1Result CheckI1(int n, int[] clusterOf, IList<Slot> slots, Func<int, int[]> orderOf)
        {
            var r = new I1Result();
            int nc = 0; for (int i = 0; i < n; ++i) nc = Math.Max(nc, clusterOf[i] + 1);
            // the chart of every cluster: the quarter turns c[i] from the frame of member i to the frame of the cluster's first member
            var zeroAdj = new List<Slot>[n];
            foreach (Slot s in slots) if (s.Zero) { (zeroAdj[s.I] ??= new List<Slot>()).Add(s); }
            var c = new int[n]; for (int i = 0; i < n; ++i) c[i] = -1;
            var badChart = new bool[nc];
            for (int root = 0; root < n; ++root) {
                if (c[root] >= 0) continue;
                c[root] = 0;
                var stack = new Stack<int>(); stack.Push(root);
                while (stack.Count > 0) {
                    int i = stack.Pop();
                    if (zeroAdj[i] == null) continue;
                    foreach (Slot s in zeroAdj[i]) {
                        if (s.Rot < 0) { badChart[clusterOf[i]] = true; continue; }
                        int cj = (c[i] + s.Rot) & 3;      // frame of J -> frame of I -> chart
                        if (c[s.J] < 0) { c[s.J] = cj; stack.Push(s.J); }
                        else if (c[s.J] != cj) badChart[clusterOf[i]] = true;
                    }
                }
            }
            for (int a = 0; a < nc; ++a) if (badChart[a]) { r.ChartInconsistent++; r.BadVertices.Add(a); }
            // the directions of every link in the charts of its two clusters
            var dirs = new Dictionary<int, HashSet<int>>[nc];
            void AddDir(int a, int b, int d) { var m = dirs[a] ??= new Dictionary<int, HashSet<int>>(); if (!m.TryGetValue(b, out var set)) m[b] = set = new HashSet<int>(); set.Add(d); }
            foreach (Slot s in slots) {
                if (s.Zero) continue;
                int a = clusterOf[s.I], b = clusterOf[s.J];
                if (a == b || s.Rot < 0 || s.Dir < 0) continue;
                // in the frame of I, then in the chart (a quarter turn of the frame of I by c[I] turns a direction by -c[I])
                AddDir(a, b, (s.Dir - c[s.I]) & 3);
                // at J: the direction in the frame of J is +Rot, reversed; then into the chart of J's cluster
                AddDir(b, a, (s.Dir + s.Rot + 2 - c[s.J]) & 3);
            }
            for (int a = 0; a < nc; ++a) if (dirs[a] != null) r.Clusters++;
            for (int a = 0; a < nc; ++a) {
                if (dirs[a] == null || badChart[a]) continue;
                bool bad = false;
                var byDir = new int[4]; var dirOf = new Dictionary<int, int>();
                foreach (var kv in dirs[a]) {
                    if (kv.Value.Count > 1) { r.TwoDirections++; bad = true; continue; }
                    int d = kv.Value.First(); byDir[d]++; dirOf[kv.Key] = d;
                }
                for (int d = 0; d < 4; ++d) if (byDir[d] > 1) { r.Collisions++; bad = true; }
                if (bad) { r.BadVertices.Add(a); continue; }
                if (orderOf == null || dirOf.Count < 3) continue;
                int[] order = orderOf(a);
                if (order == null || order.Length != dirOf.Count || !order.All(dirOf.ContainsKey)) continue;
                if (!SameCycle(order.Select(v => dirOf[v]).ToArray())) { r.OrderMismatches++; r.BadVertices.Add(a); }
            }
            return r;
        }

        /// <summary> whether the directions, read in the extraction's counter-clockwise order, run through E, N, W, S cyclically (strictly increasing
        /// after one rotation of the sequence) </summary>
        internal static bool SameCycle(int[] d)
        {
            int k = Array.IndexOf(d, d.Min());
            for (int i = 1; i < d.Length; ++i)
                if (d[(k + i) % d.Length] <= d[(k + i - 1) % d.Length]) return false;
            return true;
        }

        // ------------------------------------------------------------------------------------------------ I2, I3 (BuildFaces' tracing)

        /// <summary> the neighbours of v counter-clockwise about its normal, from its first neighbour (BuildFaces' order) </summary>
        internal static int[] Order(QuadRemesher.PolyGraph g, int k)
        {
            List<int> nb = g.Adj[k];
            if (nb.Count == 0) return new int[0];
            Vector3d nk = g.Nrm[k];
            Vector3d d0 = g.Pos[nb[0]] - g.Pos[k]; Vector3d e = d0 - d0.Dot(nk) * nk;
            double el = e.Length; if (el > 0) e /= el;
            Vector3d b = nk.Cross(e);
            var keys = new double[nb.Count]; var ids = nb.ToArray();
            for (int u = 0; u < ids.Length; ++u) { Vector3d d = g.Pos[ids[u]] - g.Pos[k]; keys[u] = CoreMath.Atan2(d.Dot(b), d.Dot(e)); }
            Array.Sort(keys, ids);
            return ids;
        }

        /// <summary>
        /// the faces traced by the rotation system, each with its sign against the normals after the majority vote (true: faces them). As in
        /// BuildFaces, a walk longer than 4 maxSides + 64 is given up: it is no face and not counted (the slots it marked stay used, so the rest
        /// of its loop is no face either), which keeps I2 + I3 equal to BuildFaces' dropped count by construction
        /// </summary>
        internal static List<(int[] Loop, bool Facing)> TraceFaces(QuadRemesher.PolyGraph g, int maxSides = 1000)
        {
            int nv = g.Pos.Count;
            var order = new int[nv][];
            for (int k = 0; k < nv; ++k) order[k] = Order(g, k);
            var used = new bool[nv][];
            for (int k = 0; k < nv; ++k) used[k] = new bool[order[k].Length];
            var faces = new List<int[]>();
            for (int u = 0; u < nv; ++u)
                for (int s0 = 0; s0 < order[u].Length; ++s0) {
                    if (used[u][s0]) continue;
                    var face = new List<int>();
                    int a = u, sa = s0; bool closed = true;
                    while (!used[a][sa]) {
                        used[a][sa] = true; face.Add(a);
                        int b = order[a][sa];
                        int rr = Array.IndexOf(order[b], a);
                        int sb = (rr - 1 + order[b].Length) % order[b].Length;
                        a = b; sa = sb;
                        if (face.Count > 4 * maxSides + 64) { closed = false; break; }
                    }
                    if (closed && a == u && sa == s0) faces.Add(face.ToArray());
                }
            var area = new double[faces.Count]; double agree = 0;
            for (int f = 0; f < faces.Count; ++f) {
                Vector3d nw = Vector3d.Zero, nsum = Vector3d.Zero; int[] fv = faces[f];
                Vector3d p0 = g.Pos[fv[0]];
                for (int k = 1; k + 1 < fv.Length; ++k) nw += (g.Pos[fv[k]] - p0).Cross(g.Pos[fv[k + 1]] - p0);
                foreach (int v in fv) nsum += g.Nrm[v];
                area[f] = nw.Dot(nsum);
                agree += Math.Sign(area[f]);
            }
            bool flip = agree < 0;
            return faces.Select((fv, f) => (fv, (flip ? -area[f] : area[f]) > 0)).ToList();
        }

        /// <summary> I2 and I3 of the traced faces, and the faces among them with a vertex in i1Bad </summary>
        internal static void CheckI2I3(QuadRemesher.PolyGraph g, int maxSides, HashSet<int> i1Bad, out int i2, out int i3, out int atI1)
        {
            QuadRemesher.PolyGraph c = QuadRemesher.CopyGraph(g);
            PruneDangling(c);
            i2 = i3 = atI1 = 0;
            foreach (var (loop, facing) in TraceFaces(c, maxSides)) {
                bool bad = false;
                if (loop.Length < 3 || loop.Length > maxSides) { i2++; bad = true; }
                else if (!facing) { i3++; bad = true; }
                if (bad && i1Bad != null && loop.Any(i1Bad.Contains)) atI1++;
            }
        }

        // BuildFaces prunes dangling edges first (vertices of one link, repeatedly)
        static void PruneDangling(QuadRemesher.PolyGraph g)
        {
            bool any = true;
            while (any) {
                any = false;
                for (int v = 0; v < g.Pos.Count; ++v)
                    if (g.Adj[v].Count == 1) { g.Unlink(v, g.Adj[v][0]); any = true; }
            }
        }

        // ------------------------------------------------------------------------------------------------ I4

        /// <summary>
        /// the faces that ToDMesh3 skips, or whose triangles cut along an edge of the polygon mesh. Conservative in two ways: the edges are those
        /// of every face, including faces that ToDMesh3 treats as invalid (a cut on such an edge counts); and two cuts of two faces on one new
        /// edge (an edge that is no polygon edge) are not flagged here (ToDMesh3 passes over the second where it can, and a third triangle on
        /// the edge is refused, which shows as a skipped face)
        /// </summary>
        internal static int CheckI4(DPolyMesh r)
        {
            if (r == null) return 0;
            var edges = new HashSet<long>();
            long Key(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
            int[] offs = r.FaceOffsets.ToArray(), idx = r.FaceIndices.ToArray();
            for (int f = 0; f + 1 < offs.Length; ++f)
                for (int k = offs[f]; k < offs[f + 1]; ++k) edges.Add(Key(idx[k], idx[k + 1 < offs[f + 1] ? k + 1 : offs[f]]));
            var skipped = new List<int>();
            DMesh3 t = r.ToDMesh3(out int[] map, skipped);
            var bad = new HashSet<int>(skipped);
            for (int tid = 0; tid < map.Length; ++tid) {
                if (!t.IsTriangle(tid)) continue;
                int f = map[tid];
                var own = new HashSet<long>();
                for (int k = offs[f]; k < offs[f + 1]; ++k) own.Add(Key(idx[k], idx[k + 1 < offs[f + 1] ? k + 1 : offs[f]]));
                Index3i tri = t.GetTriangle(tid);
                foreach (long e in new[] { Key(tri.a, tri.b), Key(tri.b, tri.c), Key(tri.c, tri.a) })
                    if (!own.Contains(e) && edges.Contains(e)) bad.Add(f);
            }
            return bad.Count;
        }

        /// <summary>
        /// I2 and I3 on a result: faces of more than maxSides sides, and faces that face away from the input: the normal of the face's fan from its
        /// first vertex against the sum of the normals of the input triangles nearest to its vertices (a quarter of the way to its centroid). (A fan triangle by fan triangle test, each
        /// against the input nearest to its centroid, flags faces of the extraction's own closed outputs at sharp creases, and so cannot judge
        /// there; measured on the baseline, 2026-12-07)
        /// </summary>
        internal static void CheckResult(DPolyMesh r, DMesh3 surface, int maxSides, out int i2, out int i3, HashSet<string> only = null)
        {
            i2 = i3 = 0;
            if (r == null) return;
            var tree = new DMeshAABBTree3(surface, true);
            int[] offs = r.FaceOffsets.ToArray(), idx = r.FaceIndices.ToArray();
            for (int f = 0; f + 1 < offs.Length; ++f) {
                int n = offs[f + 1] - offs[f];
                if (only != null && !only.Contains(FaceKey(r, idx, offs[f], offs[f + 1]))) continue;
                if (n > maxSides) i2++;
                Vector3d p0 = r.GetVertex(idx[offs[f]]), fan = Vector3d.Zero, near = Vector3d.Zero;
                for (int k = offs[f] + 1; k + 1 < offs[f + 1]; ++k) fan += (r.GetVertex(idx[k]) - p0).Cross(r.GetVertex(idx[k + 1]) - p0);
                Vector3d c = Vector3d.Zero;
                for (int k = offs[f]; k < offs[f + 1]; ++k) c += r.GetVertex(idx[k]);
                c /= n;
                for (int k = offs[f]; k < offs[f + 1]; ++k) { int tid = tree.FindNearestTriangle(0.75 * r.GetVertex(idx[k]) + 0.25 * c); if (tid >= 0) near += surface.GetTriNormal(tid); }
                if (!(fan.Dot(near) > 0)) i3++;
            }
        }

        // a face by the positions of its vertices (the result's vertex ids differ between runs with and without the fallback after the scaling)
        static string FaceKey(DPolyMesh r, int[] idx, int a, int b) =>
            string.Join(";", Enumerable.Range(a, b - a).Select(k => r.GetVertex(idx[k])).Select(p => p.x.ToString("R") + "," + p.y.ToString("R") + "," + p.z.ToString("R")));

        static HashSet<string> FaceKeys(DPolyMesh r)
        {
            var s = new HashSet<string>();
            if (r == null) return s;
            int[] offs = r.FaceOffsets.ToArray(), idx = r.FaceIndices.ToArray();
            for (int f = 0; f + 1 < offs.Length; ++f) s.Add(FaceKey(r, idx, offs[f], offs[f + 1]));
            return s;
        }

        // ------------------------------------------------------------------------------------------------ a whole run

        /// <summary> the slots of the extraction from its position field (its mismatch filter; Rot from Bq, exactly) </summary>
        internal static List<Slot> SlotsOf(PositionField pf, double mismatchLimit)
        {
            PositionField.Level L = pf.L0;
            var slots = new List<Slot>();
            for (int i = 0; i < L.N; ++i)
                for (int k = L.AS[i]; k < L.AS[i + 1]; ++k) {
                    int j = L.AJ[k];
                    if (j < i) continue;
                    pf.SlotOffset(i, k, out int dq, out int dt, out double mismatch);
                    if (mismatch > mismatchLimit) continue;
                    int rot = RotOf(L, k, j);
                    if (dq == 0 && dt == 0) {
                        slots.Add(new Slot { I = i, J = j, Zero = true, Rot = rot });
                        // and back: the frame of I in the frame of J (the inverse quarter turn)
                        slots.Add(new Slot { I = j, J = i, Zero = true, Rot = rot < 0 ? -1 : (4 - rot) & 3 });
                    } else if (Math.Abs(dq) + Math.Abs(dt) == 1)
                        slots.Add(new Slot { I = i, J = j, Dir = DirOf(dq, dt), Rot = rot });
                }
            return slots;
        }

        // the quarter turns from the frame of j to the frame of i for slot k (i -> j): Bq[k] is the axis of j's cross that stands for q_i
        static int RotOf(PositionField.Level L, int k, int j)
        {
            Vector3d b = L.Bq[k], q = L.Q[j], t = L.T[j];
            if (b == q) return 0;
            if (b == t) return 1;
            if (b == -q) return 2;
            if (b == -t) return 3;
            return -1;
        }

        /// <summary>
        /// runs qr (its settings) on its mesh with the probe and checks the run whose result Compute reports (the refined run if it was taken)
        /// </summary>
        internal static Report Run(QuadRemesher qr)
        {
            var runs = new List<(I1Result I1, QuadRemesher.PolyGraph Traced)>();
            I1Result current = null;
            qr.ExtractionProbe = (stage, g, pf, clusterOf) => {
                if (stage == "linked") {
                    List<Slot> slots = SlotsOf(pf, qr.MismatchLimit);
                    QuadRemesher.PolyGraph copy = QuadRemesher.CopyGraph(g);
                    current = CheckI1(pf.L0.N, clusterOf, slots, v => Order(copy, v));
                } else runs.Add((current, QuadRemesher.CopyGraph(g)));
            };
            try { qr.Compute(); } finally { qr.ExtractionProbe = null; }
            var rep = new Report { Status = qr.Status, RefinementSplits = qr.RefinementSplits };
            if (runs.Count == 0) { rep.I1 = new I1Result(); return rep; }
            var run = qr.RefinementSplits > 0 ? runs[runs.Count - 1] : runs[0];
            rep.I1 = run.I1;
            CheckI2I3(run.Traced, qr.MaxFaceSides, run.I1.BadVertices, out rep.I2, out rep.I3, out rep.FacesAtI1Vertices);
            QuadRemesher.BuildFaces(QuadRemesher.CopyGraph(run.Traced), qr.MaxFaceSides, out rep.BuildFacesDropped);
            rep.I4 = CheckI4(qr.Result);
            rep.FallbackFaces = qr.FallbackFaces;
            CheckResult(qr.Result, qr.Mesh, qr.MaxFaceSides, out rep.ResultI2, out rep.ResultI3);
            // (closed and Euler on the result Compute reports, the fallback's where it ran)
            DMesh3 input = qr.Mesh;
            rep.EulerMatches = qr.Result != null && PolyMeshMetrics.Compute(qr.Result).EulerCharacteristic == input.VertexCount - input.EdgeCount + input.TriangleCount;
            rep.ClosedResult = qr.Result != null && PolyMeshMetrics.Compute(qr.Result).BoundaryVertices == 0 && QuadBooleanScenarioShapes.TriangulatesClosed(qr.Result);
            if (qr.FallbackFaces > 0) {
                // (the run without the fallback, on the same settings: its faces are the extraction's; qr's results are restored after it)
                DPolyMesh result = qr.Result;
                QuadRemeshStatus status = qr.Status; string error = qr.Error; int fallbackFaces = qr.FallbackFaces;
                qr.HoleFallback = false;
                try { qr.Compute(); } finally { qr.HoleFallback = true; }
                var made = FaceKeys(result); made.ExceptWith(FaceKeys(qr.Result));
                CheckResult(result, qr.Mesh, qr.MaxFaceSides, out int _, out rep.FallbackI3, made);
                qr.Result = result; qr.Status = status; qr.Error = error; qr.FallbackFaces = fallbackFaces;
            }
            return rep;
        }
    }
}
