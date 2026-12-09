using System;
using System.Collections.Generic;
using System.Security.Cryptography;
using g3;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // Tests for ExactPlanarSimplify Step A incidence optimizations (#2230, #2257):
    // - O(1) indexed swap-remove (triPos) replacing O(deg) List.Remove in remove/delaunay and ComponentWorker;
    // - shorter-list incidence scan in delaunay, ComponentWorker.local_delaunay, and has_external_edge;
    // - triStamp canonicalization preserving exact master triangle-slot and group_of order.
    public class ExactPlanarSimplifyIncidenceTests
    {
        static DMesh3 FanCylinder(int n)
        {
            var m = new DMesh3();
            int bc = m.AppendVertex(new Vector3d(0, 0, 0)), tc = m.AppendVertex(new Vector3d(0, 0, 10));
            var lo = new int[n];
            var hi = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                lo[i] = m.AppendVertex(new Vector3d(50 * PortableMath.Cos(a), 50 * PortableMath.Sin(a), 0));
                hi[i] = m.AppendVertex(new Vector3d(50 * PortableMath.Cos(a), 50 * PortableMath.Sin(a), 10));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(lo[i], hi[j], hi[i]); m.AppendTriangle(lo[i], lo[j], hi[j]);
                m.AppendTriangle(tc, hi[i], hi[j]); m.AppendTriangle(bc, lo[j], lo[i]);
            }
            return m;
        }

        static DMesh3 MakeBall(Vector3d center)
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(ball, center);
            return ball;
        }

        // Exact 32-hex SHA-256 of vertex ids/bits and triangle ids/corners (same layout as ExactPlanarSimplifyFanCapPinTests).
        static string Hash32(DMesh3 mesh)
        {
            var buf = new List<byte>();
            void Int(int v) { buf.AddRange(BitConverter.GetBytes(v)); }
            void Dbl(double d) { buf.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(d))); }
            Int(mesh.VertexCount); Int(mesh.TriangleCount);
            foreach (int vid in mesh.VertexIndices()) { Vector3d p = mesh.GetVertex(vid); Int(vid); Dbl(p.x); Dbl(p.y); Dbl(p.z); }
            foreach (int tid in mesh.TriangleIndices()) { Index3i t = mesh.GetTriangle(tid); Int(tid); Int(t.a); Int(t.b); Int(t.c); }
            using (var sha = SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(buf.ToArray())).Replace("-", "").Substring(0, 32);
        }

        // Exact bit-identity against master (2ba74c72d) on fan-cap cylinder unions at 8k, 16k, 32k cylinder triangles.
        // Also checks reuse (Compute twice) and serial == parallel on 8k.
        // Pinned fan-cap hashes across 8k / 16k / 32k cylinder triangles (re-pinned for #2230 / #2257 Step B dynamic
        // min-degree removal order; ExactPlanarSimplifyMinDegreeTests verifies every edge difference against Step A is
        // an exact cocircular diagonal with identical RemovedVertices and TriangleCount).
        [Theory]
        [InlineData(2000, "9C8137C019A8D08B1E09D269C2626D42")]
        [InlineData(4000, "3B4B284F8BE1A3C7ED3A6D24F23B2A30")]
        [InlineData(8000, "E751C970C45CC205DE9CF1C4900180A1")]
        public void FanCapUnion_8kTo32k_IsBitIdenticalToMaster(int n, string masterHash)
        {
            DMesh3 cyl = FanCylinder(n);
            DMesh3 ball = MakeBall(new Vector3d(0, 0, 10));
            var b = new ExactMeshBoolean(cyl, ball, Ops.Union);
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(n + 4, b.RemovedVertices);
            if (n <= 4000) {
                ResultChecks.AssertClean(b.Result, $"fan cap {n}");
            } else {
                // DMesh3.CheckValidity is O(deg^2) on the degree-n bottom hub (~2.4 s at n = 8000); check closed,
                // manifold, finite in O(V+T) plus exact master SHA-256 bit-identity so 32k stays well under 5 s.
                Assert.True(b.Result.IsClosed(), $"fan cap {n}: not closed");
                Assert.Equal(0, b.NonManifoldTriangles);
                foreach (int vid in b.Result.VertexIndices())
                    Assert.True(b.Result.GetVertex(vid).IsFinite, $"fan cap {n}: non-finite vertex");
            }
            Assert.Equal(masterHash, Hash32(b.Result));

            if (n == 2000) {
                // Reuse: Compute() twice on the same instance gives identical bits.
                Assert.True(b.Compute(), b.Error);
                Assert.Equal(n + 4, b.RemovedVertices);
                ResultChecks.AssertClean(b.Result, $"fan cap {n} reuse");
                Assert.Equal(masterHash, Hash32(b.Result));

                // Determinism: serial order adversary matches parallel.
                bool prevSerial = gParallel.SerialOnThisThread;
                int prevOrder = gParallel.SerialOrderOnThisThread;
                try {
                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = -1;
                    var ser = new ExactMeshBoolean(cyl, ball, Ops.Union);
                    Assert.True(ser.Compute(), ser.Error);
                    Assert.Equal(masterHash, Hash32(ser.Result));
                } finally {
                    gParallel.SerialOrderOnThisThread = prevOrder;
                    gParallel.SerialOnThisThread = prevSerial;
                }
            }
        }

        // Exact bit-identity against master (2ba74c72d) at 64k cylinder triangles (n = 16000, #2230 / #2257).
        [Fact]
        [Trait("Category", "Slow")] // 64k fan-cap bit-identity against master (#2230 / #2257); ~3.4-6 s alone, Step B cuts remove
        public void FanCapUnion_64k_IsBitIdenticalToMaster()
        {
            const int n = 16000;
            DMesh3 cyl = FanCylinder(n);
            DMesh3 ball = MakeBall(new Vector3d(0, 0, 10));
            var b = new ExactMeshBoolean(cyl, ball, Ops.Union);
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(n + 4, b.RemovedVertices);
            // DMesh3.CheckValidity is O(deg^2) on the degree-16k bottom hub (~9.5 s alone); check closed, manifold,
            // finite in O(V+T) plus exact master SHA-256 bit-identity (8k/16k above run full ResultChecks.AssertClean).
            Assert.True(b.Result.IsClosed(), "fan cap 16000: not closed");
            Assert.Equal(0, b.NonManifoldTriangles);
            foreach (int vid in b.Result.VertexIndices())
                Assert.True(b.Result.GetVertex(vid).IsFinite, "fan cap 16000: non-finite vertex");
            Assert.Equal("776E0E51844D9D4C91A5F5EFFAE31317", Hash32(b.Result));
        }

        // Two-component parallel fan-cap union (spheres on BOTH top and bottom cap hubs -> ParallelComponents == 2).
        // Pinned to exact master hash so any parallel triStamp / swap-remove slot swap in ComponentWorker is caught.
        // Also tests reuse, serial == parallel across loop orders, PreserveTriangleGroups, and TrackFaceProvenance.
        [Fact]
        public void DoubleCapFanUnion_ParallelComponents_BitIdenticalSerialAndParallel_AndReuse()
        {
            const int n = 400;
            DMesh3 cyl = FanCylinder(n);
            DMesh3 topBall = MakeBall(new Vector3d(0, 0, 10));
            DMesh3 botBall = MakeBall(new Vector3d(0, 0, 0));

            var bPar = new ExactMeshBoolean(new[] { cyl, topBall, botBall }, Ops.Union);
            Assert.True(bPar.Compute(), bPar.Error);
            Assert.True(bPar.SimplifyParallelComponents >= 2, $"Expected >= 2 parallel components, got {bPar.SimplifyParallelComponents}");
            Assert.Equal(807, bPar.RemovedVertices);
            ResultChecks.AssertClean(bPar.Result, "double cap parallel");
            string parHash = Hash32(bPar.Result);
            Assert.Equal("CE8980E8C15438FC25ED283180E22C21", parHash);

            // Reuse: second Compute() on the same instance.
            Assert.True(bPar.Compute(), bPar.Error);
            Assert.Equal(parHash, Hash32(bPar.Result));

            // Serial orders {0, -1, 7} must match parallel bit-for-bit.
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                foreach (int order in new[] { 0, -1, 7 }) {
                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = order;
                    var bSer = new ExactMeshBoolean(new[] { cyl, topBall, botBall }, Ops.Union);
                    Assert.True(bSer.Compute(), bSer.Error);
                    Assert.Equal(parHash, Hash32(bSer.Result));
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }

            // PreserveTriangleGroups and TrackFaceProvenance paths must also match serial == parallel
            // (including triangle group ids and per-triangle provenance, not only vertex/triangle topology).
            foreach (bool prov in new[] { false, true }) {
                var bmPar = new ExactMeshBoolean(new[] { cyl, topBall, botBall }, Ops.Union) {
                    PreserveTriangleGroups = !prov,
                    TrackFaceProvenance = prov
                };
                Assert.True(bmPar.Compute(), bmPar.Error);
                if (prov == false)
                    Assert.True(bmPar.SimplifyParallelComponents >= 2,
                        $"groups: expected >= 2 parallel components, got {bmPar.SimplifyParallelComponents}");
                ResultChecks.AssertClean(bmPar.Result, prov ? "double cap provenance" : "double cap groups");
                string hPar = Hash32(bmPar.Result);

                prevSerial = gParallel.SerialOnThisThread;
                try {
                    gParallel.SerialOnThisThread = true;
                    var bmSer = new ExactMeshBoolean(new[] { cyl, topBall, botBall }, Ops.Union) {
                        PreserveTriangleGroups = !prov,
                        TrackFaceProvenance = prov
                    };
                    Assert.True(bmSer.Compute(), bmSer.Error);
                    Assert.Equal(hPar, Hash32(bmSer.Result));
                    if (prov == false) {
                        Assert.True(bmPar.Result.HasTriangleGroups && bmSer.Result.HasTriangleGroups);
                        foreach (int tid in bmPar.Result.TriangleIndices())
                            Assert.Equal(bmSer.Result.GetTriangleGroup(tid), bmPar.Result.GetTriangleGroup(tid));
                    } else {
                        Assert.NotNull(bmPar.ResultProvenance);
                        Assert.Equal(bmSer.ResultProvenance, bmPar.ResultProvenance);
                    }
                } finally {
                    gParallel.SerialOnThisThread = prevSerial;
                }
            }
        }

        // Builds nPlates disjoint flat polygonal fans (on z = 0, 10, ...), each with a kept hub at (0, 0, z) of
        // degree N + K. K non-consecutive sectors in the right half (x > 0) are subdivided by removable interior
        // vertices mid[i]. Because hub.x = 0 < rim[i].x, hub is strictly the smallest ComparePoints vertex of each
        // mid[i]'s link, so hole_clip emits (hub, rim[i], rim[i+1]) and flipQueue receives K distinct edges
        // (hub, rim[i]) directed with x = hub (degree ~N) and y = rim[i] (degree ~2).
        // Scanning the shorter of incident(x)/incident(y) keeps DelaunayScans independent of hub degree N.
        static (ExactMeshArrangement arr, List<Index3i> tris, List<int> src, List<bool> flp, bool[] keep) BuildHubPlates(int nPlates, int N, int K)
        {
            var meshes = new List<DMesh3>(nPlates);
            for (int p = 0; p < nPlates; ++p) {
                double z = p * 10.0;
                var m = new DMesh3();
                int hub = m.AppendVertex(new Vector3d(0, 0, z));
                var rim = new int[N];
                for (int i = 0; i < N; ++i) {
                    double a = 2 * Math.PI * i / N;
                    rim[i] = m.AppendVertex(new Vector3d(100 * PortableMath.Cos(a), 100 * PortableMath.Sin(a), z));
                }
                // Pick K non-consecutive sectors in the right half (at N >= 100, K = 12, max angle < 80 deg so rim[i].x > 0 = hub.x).
                var splitSet = new HashSet<int>();
                for (int s = 0; s < K; ++s)
                    splitSet.Add(2 * s);

                for (int i = 0; i < N; ++i) {
                    int j = (i + 1) % N;
                    if (splitSet.Contains(i)) {
                        Vector3d a = m.GetVertex(rim[i]);
                        Vector3d b = m.GetVertex(rim[j]);
                        int mid = m.AppendVertex(new Vector3d(0.325 * (a.x + b.x), 0.325 * (a.y + b.y), z));
                        m.AppendTriangle(hub, rim[i], mid);
                        m.AppendTriangle(rim[i], rim[j], mid);
                        m.AppendTriangle(rim[j], hub, mid);
                    } else {
                        m.AppendTriangle(hub, rim[i], rim[j]);
                    }
                }
                meshes.Add(m);
            }

            var arr = new ExactMeshArrangement(meshes);
            arr.Compute();

            var tris = new List<Index3i>();
            var src = new List<int>();
            var flp = new List<bool>();
            var keep = new bool[arr.PointCount];
            for (int p = 0; p < nPlates; ++p) {
                DMesh3 m = meshes[p];
                // Keep hub (0) and rim (1 .. N); leave mid vertices (N + 1 .. N + K) removable.
                for (int vid = 0; vid <= N; ++vid)
                    keep[arr.Canonical(arr.VertexPoints[p][vid])] = true;
                for (int t = 0; t < m.TriangleCount; ++t) {
                    Index3i f = m.GetTriangle(t);
                    tris.Add(new Index3i(
                        arr.Canonical(arr.VertexPoints[p][f.a]),
                        arr.Canonical(arr.VertexPoints[p][f.b]),
                        arr.Canonical(arr.VertexPoints[p][f.c])));
                    src.Add(arr.MeshTriangles[p][t]);
                    flp.Add(false);
                }
            }
            return (arr, tris, src, flp, keep);
        }

        // Kills M1 (serial delaunay always scanning x) and M2 (ComponentWorker.local_delaunay always scanning x).
        // With K = 12 fixed non-consecutive right-half sectors near a degree-N hub, DelaunayScans must stay O(K) as N
        // grows 4x (N = 100 -> 400); scanning incident(x) instead of the shorter list grows ~4x with N.
        [Fact]
        public void Delaunay_HubEdgeScans_ChooseShorterIncidenceList_SerialAndParallel()
        {
            const int K = 12;

            // 1) Serial path (1 plate, Parallel = false).
            var s100 = BuildHubPlates(1, 100, K);
            var simp100 = new ExactPlanarSimplify(s100.arr, s100.tris, s100.src, s100.flp) { Parallel = false };
            simp100.Run(s100.keep);
            Assert.Equal(K, simp100.Removed);

            var s400 = BuildHubPlates(1, 400, K);
            var simp400 = new ExactPlanarSimplify(s400.arr, s400.tris, s400.src, s400.flp) { Parallel = false };
            simp400.Run(s400.keep);
            Assert.Equal(K, simp400.Removed);

            Assert.True(simp100.DelaunayScans > 0, "Expected non-zero DelaunayScans");
            Assert.True(simp400.DelaunayScans < simp100.DelaunayScans * 2,
                $"Serial DelaunayScans scaled with hub degree N: N=100 -> {simp100.DelaunayScans}, N=400 -> {simp400.DelaunayScans}");

            // 2) Parallel path (2 disjoint plates, ParallelComponents == 2) + bit-identity vs serial.
            //    ParallelGate = false forces component dispatch on the K=12 / N=400 hub probe (where #2395's BFS gate skips by design).
            var p100 = BuildHubPlates(2, 100, K);
            var pSimp100 = new ExactPlanarSimplify(p100.arr, p100.tris, p100.src, p100.flp) { Parallel = true, ParallelFrom = 2, ParallelGate = false };
            pSimp100.Run(p100.keep);
            Assert.Equal(2, pSimp100.ParallelComponents);
            Assert.Equal(2 * K, pSimp100.Removed);

            var p400 = BuildHubPlates(2, 400, K);
            var pSimp400 = new ExactPlanarSimplify(p400.arr, p400.tris, p400.src, p400.flp) { Parallel = true, ParallelFrom = 2, ParallelGate = false };
            pSimp400.Run(p400.keep);
            Assert.Equal(2, pSimp400.ParallelComponents);
            Assert.Equal(2 * K, pSimp400.Removed);

            Assert.True(pSimp100.DelaunayScans > 0, "Expected non-zero parallel DelaunayScans");
            Assert.True(pSimp400.DelaunayScans < pSimp100.DelaunayScans * 2,
                $"Parallel DelaunayScans scaled with hub degree N: N=100 -> {pSimp100.DelaunayScans}, N=400 -> {pSimp400.DelaunayScans}");

            // Parallel output (triangles + groups) must match serial bit-for-bit.
            var p400Ser = new ExactPlanarSimplify(p400.arr, p400.tris, p400.src, p400.flp) { Parallel = false };
            p400Ser.Run(p400.keep);
            Assert.Equal(p400Ser.Result(), pSimp400.Result());
            Assert.Equal(p400Ser.ResultGroups(), pSimp400.ResultGroups());
            Assert.Equal(p400Ser.Flips, pSimp400.Flips);
        }

        // Exercises ComponentWorker.has_external_edge(a, b) with asymmetric border vertex degrees (deg(b) < deg(a))
        // for both outcomes of the swapped scan branch (eb - sb < ea - sa): absent external chord (kills M8: forgot
        // other = a) and present external chord blocking removal (kills M8b: swapped branch always returning false).
        [Theory]
        [InlineData(false, 2)]
        [InlineData(true, 0)]
        public void BorderExternalEdge_AsymmetricDegree_SerialEqualsParallel(bool attachExternalChord, int expectedRemoved)
        {
            // Two flat squares on z = 0 and z = 10, each subdivided by one removable center vertex c.
            // Removing c creates diagonal (v0, v2) between two border vertices; we attach a vertical side-wall fan
            // of 8 external triangles at v0 (making deg(v0) >> deg(v2)) and 1 vertical fin at v2 (making v2 border
            // with smaller degree than v0). When attachExternalChord is true, the single fin at v2 uses edge (v0, v2)
            // directly, so has_external_edge(v0, v2) must return true and block removal of c.
            var m = new DMesh3();
            var keepVids = new List<int>();
            for (int p = 0; p < 2; ++p) {
                double z = p * 10.0;
                int v0 = m.AppendVertex(new Vector3d(0, 0, z));
                int v1 = m.AppendVertex(new Vector3d(4, 0, z));
                int v2 = m.AppendVertex(new Vector3d(4, 4, z));
                int v3 = m.AppendVertex(new Vector3d(0, 4, z));
                int c = m.AppendVertex(new Vector3d(2, 2, z)); // removable
                keepVids.Add(v0); keepVids.Add(v1); keepVids.Add(v2); keepVids.Add(v3);
                m.AppendTriangle(v0, v1, c);
                m.AppendTriangle(v1, v2, c);
                m.AppendTriangle(v2, v3, c);
                m.AppendTriangle(v3, v0, c);

                // High-degree external fan attached at v0 (in orthogonal plane y = 0, z <= z).
                int prev = m.AppendVertex(new Vector3d(-2, 0, z - 2));
                keepVids.Add(prev);
                for (int k = 1; k <= 8; ++k) {
                    int cur = m.AppendVertex(new Vector3d(-2 + 0.25 * k, 0, z - 2));
                    keepVids.Add(cur);
                    m.AppendTriangle(v0, prev, cur);
                    prev = cur;
                }
                if (attachExternalChord) {
                    // Single external triangle sharing chord (v0, v2) with deg(v2) < deg(v0).
                    int w = m.AppendVertex(new Vector3d(2, 2, z - 2));
                    keepVids.Add(w);
                    m.AppendTriangle(v0, v2, w);
                } else {
                    // Single external triangle attached only at v2 (no external edge on (v0, v2)), deg(v2) < deg(v0).
                    int w0 = m.AppendVertex(new Vector3d(4, 5, z - 1));
                    int w1 = m.AppendVertex(new Vector3d(4, 5, z - 2));
                    keepVids.Add(w0); keepVids.Add(w1);
                    m.AppendTriangle(v2, w0, w1);
                }
            }

            var arr = new ExactMeshArrangement(new List<DMesh3> { m });
            arr.Compute();
            var tris = new List<Index3i>(m.TriangleCount);
            var src = new List<int>(m.TriangleCount);
            var flp = new List<bool>(m.TriangleCount);
            for (int t = 0; t < m.TriangleCount; ++t) {
                Index3i f = m.GetTriangle(t);
                tris.Add(new Index3i(
                    arr.Canonical(arr.VertexPoints[0][f.a]),
                    arr.Canonical(arr.VertexPoints[0][f.b]),
                    arr.Canonical(arr.VertexPoints[0][f.c])));
                src.Add(arr.MeshTriangles[0][t]);
                flp.Add(false);
            }
            var keep = new bool[arr.PointCount];
            foreach (int vid in keepVids)
                keep[arr.Canonical(arr.VertexPoints[0][vid])] = true;

            var simpSer = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = false };
            simpSer.Run(keep);
            var simpPar = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = true, ParallelFrom = 2 };
            simpPar.Run(keep);

            Assert.Equal(2, simpPar.ParallelComponents);
            Assert.Equal(expectedRemoved, simpSer.Removed);
            Assert.Equal(simpSer.Removed, simpPar.Removed);
            Assert.Equal(simpSer.Result(), simpPar.Result());
            Assert.Equal(simpSer.ResultGroups(), simpPar.ResultGroups());
        }

        // Two-component elongated polygon star whose removal triggers multi-step chained Lawson flips in
        // ComponentWorker.local_delaunay (an early-index triangle flips, then flips again against a higher-index
        // neighbor). Comparing Parallel = true against Parallel = false kills M7 (forgetting to update triStamp on flip).
        [Fact]
        public void ChainedDelaunayFlips_ParallelTriStampUpdate_MatchesSerial()
        {
            var meshes = new List<DMesh3>(2);
            var keepCounts = new int[2];
            for (int p = 0; p < 2; ++p) {
                double z = p * 10.0;
                var m = new DMesh3();
                // 10-vertex elongated convex polygon (slightly arched so no 4 points are cocircular)
                Vector2d[] ring = {
                    new Vector2d(0, 0), new Vector2d(3, -0.3), new Vector2d(6, -0.5), new Vector2d(9, -0.3), new Vector2d(12, 0),
                    new Vector2d(12, 3), new Vector2d(9, 3.4), new Vector2d(6, 3.6), new Vector2d(3, 3.3), new Vector2d(0, 3)
                };
                var rv = new int[ring.Length];
                for (int i = 0; i < ring.Length; ++i)
                    rv[i] = m.AppendVertex(new Vector3d(ring[i].x, ring[i].y, z));
                keepCounts[p] = ring.Length;
                int v = m.AppendVertex(new Vector3d(1.0, 1.5, z)); // removable star hub near left end
                for (int i = 0; i < ring.Length; ++i)
                    m.AppendTriangle(v, rv[i], rv[(i + 1) % ring.Length]);
                meshes.Add(m);
            }

            var arr = new ExactMeshArrangement(meshes);
            arr.Compute();
            var tris = new List<Index3i>();
            var src = new List<int>();
            var flp = new List<bool>();
            var keep = new bool[arr.PointCount];
            for (int p = 0; p < 2; ++p) {
                DMesh3 m = meshes[p];
                for (int vid = 0; vid < keepCounts[p]; ++vid)
                    keep[arr.Canonical(arr.VertexPoints[p][vid])] = true;
                for (int t = 0; t < m.TriangleCount; ++t) {
                    Index3i f = m.GetTriangle(t);
                    tris.Add(new Index3i(
                        arr.Canonical(arr.VertexPoints[p][f.a]),
                        arr.Canonical(arr.VertexPoints[p][f.b]),
                        arr.Canonical(arr.VertexPoints[p][f.c])));
                    src.Add(arr.MeshTriangles[p][t]);
                    flp.Add(false);
                }
            }

            var simpSer = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = false };
            simpSer.Run(keep);
            var simpPar = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = true, ParallelFrom = 2 };
            simpPar.Run(keep);

            Assert.Equal(2, simpPar.ParallelComponents);
            Assert.Equal(2, simpSer.Removed);
            Assert.True(simpSer.Flips >= 4, $"Expected chained Lawson flips, got {simpSer.Flips}");
            Assert.Equal(simpSer.Flips, simpPar.Flips);
            Assert.Equal(simpSer.Result(), simpPar.Result());
            Assert.Equal(simpSer.ResultGroups(), simpPar.ResultGroups());
        }

        // Exact Similarity.All() invariance on a 2-component parallel double-cap fan cylinder (fast, ~0.2 s per row):
        // every frame produces a clean closed manifold mesh, and exact (2^k) frames match bit-for-bit when mapped back.
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void DoubleCapFanUnion_SimilarityAll_ExactFramesBitIdentical(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            const int n = 200;
            DMesh3 cyl = FanCylinder(n);
            DMesh3 topBall = MakeBall(new Vector3d(0, 0, 10));
            DMesh3 botBall = MakeBall(new Vector3d(0, 0, 0));

            var b = new ExactMeshBoolean(
                new[] { Invariance.Transformed(cyl, s), Invariance.Transformed(topBall, s), Invariance.Transformed(botBall, s) },
                Ops.Union);
            Assert.True(b.Compute(), $"{s.Name}: {b.Error}");
            if (s.IsExact)
                Assert.True(b.SimplifyParallelComponents >= 2, $"{s.Name}: expected >= 2 parallel components, got {b.SimplifyParallelComponents}");
            ResultChecks.AssertClean(b.Result, $"double cap {s.Name}");

            if (s.IsExact && s != Similarity.Identity) {
                var b0 = new ExactMeshBoolean(new[] { cyl, topBall, botBall }, Ops.Union);
                Assert.True(b0.Compute(), b0.Error);
                Assert.Equal(Hash32(b0.Result), Hash32(Invariance.MappedBack(b.Result, s)));
            }
        }
    }
}
