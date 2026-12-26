using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;

namespace geometry3Sharp.Tests.BugHuntG6.WaveB
{
    /// <summary>
    /// 100% independent checker for Wave B (cancellation, low public limits, input preservation,
    /// refusal reasons, cancel latency, and instance reuse determinism).
    /// Shares ZERO predicates, metrics, or spatial code with geometry3Sharp: reads only raw
    /// vertex coordinates and triangle triples from DMesh3 / TetMesh3.
    /// </summary>
    public static class WaveBIndependentChecker
    {
        public const double MaxAllowedCancelLagSeconds = 5.0;

        public readonly struct V3
        {
            public readonly double X, Y, Z;
            public V3(double x, double y, double z) { X = x; Y = y; Z = z; }
            public static V3 operator -(V3 a, V3 b) => new V3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public static double Dot(V3 a, V3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
            public static V3 Cross(V3 a, V3 b) => new V3(
                a.Y * b.Z - a.Z * b.Y,
                a.Z * b.X - a.X * b.Z,
                a.X * b.Y - a.Y * b.X);
            public double Len => Math.Sqrt(X * X + Y * Y + Z * Z);
            public bool IsFinite => double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);
        }

        public sealed class MeshSnapshot
        {
            public int VertexCount;
            public int TriangleCount;
            public (int Id, long Bx, long By, long Bz)[] Verts = Array.Empty<(int, long, long, long)>();
            public (int Id, int A, int B, int C)[] Tris = Array.Empty<(int, int, int, int)>();
            public bool AllFinite = true;
            public bool ValidIndices = true;
            public int BoundaryEdges;
            public int NonManifoldEdges;
            public int InconsistentEdges;
            public int DuplicateTriangles;
            public double SignedVolume;
            public double TotalArea;
            public ulong ExactHash;
            public ulong GeometryHash;
        }

        public static MeshSnapshot Capture(DMesh3 mesh)
        {
            var snap = new MeshSnapshot();
            if (mesh == null) return snap;

            var vList = new List<(int, long, long, long)>(mesh.VertexCount);
            var vPos = new Dictionary<int, V3>(mesh.VertexCount);
            double mnX = double.PositiveInfinity, mnY = double.PositiveInfinity, mnZ = double.PositiveInfinity;
            double mxX = double.NegativeInfinity, mxY = double.NegativeInfinity, mxZ = double.NegativeInfinity;

            foreach (int vid in mesh.VertexIndices())
            {
                Vector3d p = mesh.GetVertex(vid);
                var v = new V3(p.x, p.y, p.z);
                if (!v.IsFinite) snap.AllFinite = false;
                else
                {
                    if (v.X < mnX) mnX = v.X; if (v.X > mxX) mxX = v.X;
                    if (v.Y < mnY) mnY = v.Y; if (v.Y > mxY) mxY = v.Y;
                    if (v.Z < mnZ) mnZ = v.Z; if (v.Z > mxZ) mxZ = v.Z;
                }
                vPos[vid] = v;
                vList.Add((vid, BitConverter.DoubleToInt64Bits(p.x), BitConverter.DoubleToInt64Bits(p.y), BitConverter.DoubleToInt64Bits(p.z)));
            }
            vList.Sort((a, b) => a.Item1.CompareTo(b.Item1));
            snap.Verts = vList.ToArray();
            snap.VertexCount = snap.Verts.Length;

            var tList = new List<(int, int, int, int)>(mesh.TriangleCount);
            var dirEdges = new Dictionary<(int, int), int>(mesh.TriangleCount * 3);
            var undirCount = new Dictionary<(int, int), int>(mesh.TriangleCount * 2);
            var seenTris = new HashSet<(int, int, int)>(mesh.TriangleCount);

            V3 center = (snap.VertexCount > 0 && snap.AllFinite)
                ? new V3(0.5 * (mnX + mxX), 0.5 * (mnY + mxY), 0.5 * (mnZ + mxZ))
                : new V3(0, 0, 0);

            double volSum = 0, areaSum = 0;
            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i t = mesh.GetTriangle(tid);
                tList.Add((tid, t.a, t.b, t.c));
                if (!vPos.TryGetValue(t.a, out V3 va) || !vPos.TryGetValue(t.b, out V3 vb) || !vPos.TryGetValue(t.c, out V3 vc))
                {
                    snap.ValidIndices = false;
                    continue;
                }
                int s0 = t.a, s1 = t.b, s2 = t.c;
                if (s0 > s1) (s0, s1) = (s1, s0);
                if (s1 > s2) (s1, s2) = (s2, s1);
                if (s0 > s1) (s0, s1) = (s1, s0);
                if (!seenTris.Add((s0, s1, s2))) snap.DuplicateTriangles++;

                AddEdge(t.a, t.b); AddEdge(t.b, t.c); AddEdge(t.c, t.a);

                if (snap.AllFinite)
                {
                    V3 da = va - center, db = vb - center, dc = vc - center;
                    volSum += V3.Dot(da, V3.Cross(db, dc));
                    areaSum += 0.5 * V3.Cross(vb - va, vc - va).Len;
                }
            }

            void AddEdge(int u, int v)
            {
                dirEdges.TryGetValue((u, v), out int dc);
                dirEdges[(u, v)] = dc + 1;
                var key = u < v ? (u, v) : (v, u);
                undirCount.TryGetValue(key, out int uc);
                undirCount[key] = uc + 1;
            }

            foreach (var kv in undirCount)
            {
                int u = kv.Key.Item1, v = kv.Key.Item2;
                if (kv.Value == 1) snap.BoundaryEdges++;
                else if (kv.Value > 2) snap.NonManifoldEdges++;
                else
                {
                    dirEdges.TryGetValue((u, v), out int fwd);
                    dirEdges.TryGetValue((v, u), out int rev);
                    if (fwd != 1 || rev != 1) snap.InconsistentEdges++;
                }
            }

            tList.Sort((a, b) => a.Item1.CompareTo(b.Item1));
            snap.Tris = tList.ToArray();
            snap.TriangleCount = snap.Tris.Length;
            snap.SignedVolume = volSum / 6.0;
            snap.TotalArea = areaSum;

            // Bit-exact FNV-1a hash
            ulong h = 14695981039346656037UL;
            void Mix(ulong x) { h ^= x; h *= 1099511628211UL; }
            Mix((ulong)snap.VertexCount);
            Mix((ulong)snap.TriangleCount);
            for (int i = 0; i < snap.Verts.Length; ++i)
            {
                var vv = snap.Verts[i];
                Mix((ulong)vv.Id); Mix((ulong)vv.Bx); Mix((ulong)vv.By); Mix((ulong)vv.Bz);
            }
            for (int i = 0; i < snap.Tris.Length; ++i)
            {
                var tt = snap.Tris[i];
                Mix((ulong)tt.Id); Mix((ulong)tt.A); Mix((ulong)tt.B); Mix((ulong)tt.C);
            }
            snap.ExactHash = h;

            // Geometry summary hash (detects 0.1% volume or 1-triangle changes even if IDs differ)
            ulong gh = 14695981039346656037UL;
            void MixG(ulong x) { gh ^= x; gh *= 1099511628211UL; }
            MixG((ulong)snap.VertexCount);
            MixG((ulong)snap.TriangleCount);
            MixG((ulong)snap.BoundaryEdges);
            MixG((ulong)snap.NonManifoldEdges);
            MixG((ulong)snap.InconsistentEdges);
            MixG((ulong)BitConverter.DoubleToInt64Bits(Math.Round(snap.SignedVolume, 9)));
            MixG((ulong)BitConverter.DoubleToInt64Bits(Math.Round(snap.TotalArea, 9)));
            snap.GeometryHash = gh;

            return snap;
        }

        public static string CompareExactInputUnchanged(MeshSnapshot before, DMesh3 afterMesh, string label = "input")
        {
            var after = Capture(afterMesh);
            if (before.ExactHash == after.ExactHash &&
                before.VertexCount == after.VertexCount &&
                before.TriangleCount == after.TriangleCount)
                return "";
            return $"{label} mutated: V {before.VertexCount}->{after.VertexCount}, T {before.TriangleCount}->{after.TriangleCount}, vol {before.SignedVolume:G6}->{after.SignedVolume:G6}, bdry {before.BoundaryEdges}->{after.BoundaryEdges}";
        }

        public static string CheckMeshIntactAfterCancel(MeshSnapshot before, DMesh3 afterMesh, bool allowInPlacePartial)
        {
            var after = Capture(afterMesh);
            if (!after.AllFinite) return "mesh has non-finite vertices after cancel";
            if (!after.ValidIndices) return "mesh has invalid triangle vertex indices after cancel";
            if (!allowInPlacePartial)
                return CompareExactInputUnchanged(before, afterMesh, "read-only input");

            // In-place mutating operation: must not corrupt a valid closed manifold mesh into broken topology/NaN/empty/inverted
            if (before.TriangleCount > 0 && after.TriangleCount == 0)
                return "in-place mesh emptied after cancel";
            if (before.BoundaryEdges == 0 && after.BoundaryEdges > 0)
                return $"in-place closed mesh opened by cancel ({after.BoundaryEdges} boundary edges)";
            if (before.NonManifoldEdges == 0 && after.NonManifoldEdges > 0)
                return $"in-place manifold mesh made non-manifold by cancel ({after.NonManifoldEdges} non-manifold edges)";
            if (before.InconsistentEdges == 0 && after.InconsistentEdges > 0)
                return $"in-place oriented mesh has inconsistent edges after cancel ({after.InconsistentEdges})";
            if (before.SignedVolume > 0 && after.SignedVolume <= 0)
                return $"in-place solid inverted by cancel (vol {before.SignedVolume:G6}->{after.SignedVolume:G6})";
            return "";
        }

        public static string CheckCancelOutcome(
            bool reportedComplete,
            bool cancelWasRequested,
            double elapsedAfterCancelSec,
            string statusOrReason,
            bool requireNonEmptyReason = true)
        {
            var errs = new List<string>();
            if (cancelWasRequested && reportedComplete)
                errs.Add($"partial/cancelled run reported as complete (status/reason='{statusOrReason}')");
            if (cancelWasRequested && elapsedAfterCancelSec > MaxAllowedCancelLagSeconds)
                errs.Add($"cancel lag {elapsedAfterCancelSec:F2}s > {MaxAllowedCancelLagSeconds:F1}s");
            if (cancelWasRequested && !reportedComplete && requireNonEmptyReason && string.IsNullOrWhiteSpace(statusOrReason))
                errs.Add("missing reason/status on cancel");
            return string.Join("; ", errs);
        }

        public static string CheckLimitOutcome(
            bool reportedComplete,
            bool outputLooksPartialOrIncomplete,
            string statusOrReason,
            bool requireNonEmptyReason = true)
        {
            var errs = new List<string>();
            if (reportedComplete && outputLooksPartialOrIncomplete)
                errs.Add($"limit-stopped partial result reported as complete (status/reason='{statusOrReason}')");
            if (!reportedComplete && requireNonEmptyReason && string.IsNullOrWhiteSpace(statusOrReason))
                errs.Add("missing reason when limit reached");
            return string.Join("; ", errs);
        }

        public sealed class RunSignature
        {
            public bool Ok;
            public string Status = "";
            public string Reason = "";
            public MeshSnapshot OutputSnap;
            public ulong ExtraHash;
            public double ScalarMetric;

            public ulong CombinedHash()
            {
                ulong h = 14695981039346656037UL;
                void Mix(ulong x) { h ^= x; h *= 1099511628211UL; }
                Mix(Ok ? 1UL : 0UL);
                foreach (char c in Status ?? "") Mix(c);
                Mix(0xFFUL);
                foreach (char c in Reason ?? "") Mix(c);
                Mix(OutputSnap?.ExactHash ?? 0UL);
                Mix(ExtraHash);
                Mix((ulong)BitConverter.DoubleToInt64Bits(Math.Round(ScalarMetric, 9)));
                return h;
            }
        }

        public static string CompareReuseVsFresh(RunSignature reused, RunSignature fresh, double relVolTol = 0.0005)
        {
            var diffs = new List<string>();
            if (reused.Ok != fresh.Ok)
                diffs.Add($"Ok differs: reused={reused.Ok} vs fresh={fresh.Ok}");
            if (!string.Equals(reused.Status, fresh.Status, StringComparison.Ordinal))
                diffs.Add($"Status differs: reused='{reused.Status}' vs fresh='{fresh.Status}'");
            if (!string.Equals(reused.Reason, fresh.Reason, StringComparison.Ordinal))
                diffs.Add($"Reason differs: reused='{reused.Reason}' vs fresh='{fresh.Reason}'");
            if (reused.ExtraHash != fresh.ExtraHash)
                diffs.Add($"Extra state hash differs: reused={reused.ExtraHash:X16} vs fresh={fresh.ExtraHash:X16}");
            if (double.IsFinite(fresh.ScalarMetric) && double.IsFinite(reused.ScalarMetric))
            {
                double denom = Math.Max(Math.Abs(fresh.ScalarMetric), 1e-12);
                if (Math.Abs(reused.ScalarMetric - fresh.ScalarMetric) / denom > relVolTol)
                    diffs.Add($"Scalar differs: reused={reused.ScalarMetric:G8} vs fresh={fresh.ScalarMetric:G8}");
            }
            else if (double.IsNaN(fresh.ScalarMetric) != double.IsNaN(reused.ScalarMetric))
            {
                diffs.Add($"Scalar NaN mismatch: reused={reused.ScalarMetric} vs fresh={fresh.ScalarMetric}");
            }

            if ((reused.OutputSnap == null) != (fresh.OutputSnap == null))
            {
                diffs.Add($"Output nullness differs: reused={(reused.OutputSnap == null ? "null" : "mesh")} vs fresh={(fresh.OutputSnap == null ? "null" : "mesh")}");
            }
            else if (reused.OutputSnap != null && fresh.OutputSnap != null)
            {
                var r = reused.OutputSnap;
                var f = fresh.OutputSnap;
                if (r.TriangleCount != f.TriangleCount || r.VertexCount != f.VertexCount)
                    diffs.Add($"Mesh counts differ: reused(V={r.VertexCount},T={r.TriangleCount}) vs fresh(V={f.VertexCount},T={f.TriangleCount})");
                else if (Math.Abs(r.SignedVolume - f.SignedVolume) / Math.Max(Math.Abs(f.SignedVolume), 1e-12) > relVolTol)
                    diffs.Add($"Volume differs: reused={r.SignedVolume:G8} vs fresh={f.SignedVolume:G8}");
                else if (r.BoundaryEdges != f.BoundaryEdges)
                    diffs.Add($"Boundary edges differ: reused={r.BoundaryEdges} vs fresh={f.BoundaryEdges}");
                else if (r.ExactHash != f.ExactHash)
                    diffs.Add($"Bit-exact mesh hash differs: reused={r.ExactHash:X16} vs fresh={f.ExactHash:X16}");
            }
            return string.Join("; ", diffs);
        }

        // =========================================================================
        // Procedural Clean Mesh Builders (independent, deterministic)
        // =========================================================================
        public static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, int n = 3)
        {
            var m = new DMesh3();
            var vmap = new Dictionary<(int, int, int), int>();
            int V(int ix, int iy, int iz)
            {
                if (vmap.TryGetValue((ix, iy, iz), out int id)) return id;
                id = m.AppendVertex(new Vector3d(
                    x0 + (x1 - x0) * ix / n,
                    y0 + (y1 - y0) * iy / n,
                    z0 + (z1 - z0) * iz / n));
                vmap[(ix, iy, iz)] = id;
                return id;
            }
            void Quad(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j)
                {
                    Quad(V(0, i, j), V(0, i, j + 1), V(0, i + 1, j + 1), V(0, i + 1, j));
                    Quad(V(n, i, j), V(n, i + 1, j), V(n, i + 1, j + 1), V(n, i, j + 1));
                    Quad(V(i, 0, j), V(i + 1, 0, j), V(i + 1, 0, j + 1), V(i, 0, j + 1));
                    Quad(V(i, n, j), V(i, n, j + 1), V(i + 1, n, j + 1), V(i + 1, n, j));
                    Quad(V(i, j, 0), V(i, j + 1, 0), V(i + 1, j + 1, 0), V(i + 1, j, 0));
                    Quad(V(i, j, n), V(i + 1, j, n), V(i + 1, j + 1, n), V(i, j + 1, n));
                }
            return m;
        }

        public static DMesh3 MakeLShape(double s = 1.0, int n = 2)
        {
            // Clean closed non-convex L-shaped prism: [0,2s]x[0,s]x[0,s] U [0,s]x[0,2s]x[0,s]
            int nx = 2 * n, ny = 2 * n, nz = n;
            bool[,,] occ = new bool[nx, ny, nz];
            for (int iz = 0; iz < nz; ++iz)
                for (int iy = 0; iy < ny; ++iy)
                    for (int ix = 0; ix < nx; ++ix)
                        occ[ix, iy, iz] = (ix < n || iy < n);

            var m = new DMesh3();
            var vmap = new Dictionary<(int, int, int), int>();
            int V(int ix, int iy, int iz)
            {
                if (vmap.TryGetValue((ix, iy, iz), out int id)) return id;
                id = m.AppendVertex(new Vector3d(ix * s / n, iy * s / n, iz * s / n));
                vmap[(ix, iy, iz)] = id;
                return id;
            }
            void Quad(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            bool In(int ix, int iy, int iz) => ix >= 0 && ix < nx && iy >= 0 && iy < ny && iz >= 0 && iz < nz && occ[ix, iy, iz];
            for (int iz = 0; iz < nz; ++iz)
                for (int iy = 0; iy < ny; ++iy)
                    for (int ix = 0; ix < nx; ++ix)
                    {
                        if (!occ[ix, iy, iz]) continue;
                        if (!In(ix - 1, iy, iz)) Quad(V(ix, iy, iz), V(ix, iy, iz + 1), V(ix, iy + 1, iz + 1), V(ix, iy + 1, iz));
                        if (!In(ix + 1, iy, iz)) Quad(V(ix + 1, iy, iz), V(ix + 1, iy + 1, iz), V(ix + 1, iy + 1, iz + 1), V(ix + 1, iy, iz + 1));
                        if (!In(ix, iy - 1, iz)) Quad(V(ix, iy, iz), V(ix + 1, iy, iz), V(ix + 1, iy, iz + 1), V(ix, iy, iz + 1));
                        if (!In(ix, iy + 1, iz)) Quad(V(ix, iy + 1, iz), V(ix, iy + 1, iz + 1), V(ix + 1, iy + 1, iz + 1), V(ix + 1, iy + 1, iz));
                        if (!In(ix, iy, iz - 1)) Quad(V(ix, iy, iz), V(ix, iy + 1, iz), V(ix + 1, iy + 1, iz), V(ix + 1, iy, iz));
                        if (!In(ix, iy, iz + 1)) Quad(V(ix, iy, iz + 1), V(ix + 1, iy, iz + 1), V(ix + 1, iy + 1, iz + 1), V(ix, iy + 1, iz + 1));
                    }
            return m;
        }

        public static DMesh3 MakeBoxWithHole(double s = 2.0, int n = 3)
        {
            var m = MakeBox(0, 0, 0, s, s, s, n);
            // Remove 2 adjacent interior triangles on top face (z = s) to leave a clean 4-vertex hole
            var toDel = new List<int>();
            foreach (int tid in m.TriangleIndices())
            {
                Index3i t = m.GetTriangle(tid);
                Vector3d c = (m.GetVertex(t.a) + m.GetVertex(t.b) + m.GetVertex(t.c)) / 3.0;
                if (c.z > s - 1e-6 && c.x > s / n && c.x < 2 * s / n && c.y > s / n && c.y < 2 * s / n)
                    toDel.Add(tid);
            }
            foreach (int tid in toDel) m.RemoveTriangle(tid, false, false);
            return new DMesh3(m, true);
        }
    }
}
