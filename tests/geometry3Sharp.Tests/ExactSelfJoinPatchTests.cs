using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Certified patches of the self-join (#2311, docs/design/SELF_JOIN_PATCH_CERTIFICATE.md): the patches are sound (no two
    /// triangles of a patch meet beyond their shared corners), refuse the shapes that the exact checks exist for, and
    /// leave the self-join's pair list and the arrangement bit for bit as they were.
    /// </summary>
    [Collection("SelfJoinPatchStatics")]
    public class ExactSelfJoinPatchTests
    {
        static void Soup(DMesh3 m, out Index3i[] corners, out int[] ids, out Vector3d[] coords)
        {
            var cl = new List<Index3i>();
            foreach (int t in m.TriangleIndices())
                cl.Add(m.GetTriangle(t));
            corners = cl.ToArray();
            ids = Enumerable.Range(0, corners.Length).ToArray();
            coords = new Vector3d[m.MaxVertexID];
            foreach (int v in m.VertexIndices())
                coords[v] = m.GetVertex(v);
        }

        // brute force: patch id per triangle; every pair inside one patch must meet at most in shared corners (exact test)
        static int CheckSound(Index3i[] corners, Vector3d[] coords, int[] patchOf)
        {
            int inPatch = 0;
            foreach (var grp in Enumerable.Range(0, corners.Length).Where(i => patchOf[i] >= 0).GroupBy(i => patchOf[i])) {
                int[] g = grp.ToArray();
                inPatch += g.Length;
                for (int x = 0; x < g.Length; ++x)
                    for (int y = x + 1; y < g.Length; ++y) {
                        Index3i ia = corners[g[x]], ib = corners[g[y]];
                        var A = new Triangle3d(coords[ia.a], coords[ia.b], coords[ia.c]);
                        var B = new Triangle3d(coords[ib.a], coords[ib.b], coords[ib.c]);
                        Assert.False(ExactTriangleIntersection.IntersectsBeyondShared(ia, ref A, ib, ref B), $"triangles {g[x]} and {g[y]} of patch {grp.Key} meet beyond their shared corners");
                    }
            }
            return inPatch;
        }

        static DMesh3 Grid(int n, Func<double, double, Vector3d> f)
        {
            var m = new DMesh3();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    m.AppendVertex(f(i / (double)n, j / (double)n));
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i, b = a + 1, c = a + n + 1, d = c + 1;
                    m.AppendTriangle(a, b, d);
                    m.AppendTriangle(a, d, c);
                }
            return m;
        }

        static DMesh3 NoisySphere(int edgeVertices, double amp, int seed)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            var rnd = new Random(seed);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, p + amp * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5));
            }
            return m;
        }

        [Fact]
        public void FlatGrid_IsOnePatch()
        {
            DMesh3 m = Grid(20, (u, v) => new Vector3d(u, v, 0));
            Soup(m, out var corners, out var ids, out var coords);
            int[] patchOf = SelfJoinPatches.Build(corners, ids, coords, SelfJoinPatches.DefaultMaxPatch, out int count, out int tris);
            Assert.Equal(1, count);
            Assert.Equal(corners.Length, tris);
            Assert.All(patchOf, p => Assert.Equal(0, p));
        }

        [Theory]
        [InlineData(0.0, 1000000)]
        [InlineData(0.0, 50)]
        [InlineData(0.03, 1000000)]
        [InlineData(0.03, 37)]
        [InlineData(0.3, 1000000)]
        [InlineData(0.3, 9)]
        [InlineData(0.8, 1000000)]
        [InlineData(0.8, 100)]
        public void Patches_AreSound_OnNoisySpheres(double amp, int maxPatch)
        {
            for (int seed = 1; seed <= 3; ++seed) {
                DMesh3 m = NoisySphere(12, amp, seed);
                Soup(m, out var corners, out var ids, out var coords);
                int[] patchOf = SelfJoinPatches.Build(corners, ids, coords, maxPatch, out int count, out int tris);
                Assert.Equal(patchOf.Count(p => p >= 0), tris);
                int inPatch = CheckSound(corners, coords, patchOf);
                Assert.Equal(tris, inPatch);
                if (amp <= 0.03)
                    Assert.True(tris > corners.Length / 2, $"only {tris} of {corners.Length} triangles certified");
            }
        }

        [Fact]
        public void Patches_AreSound_OnFoldedHeightGrids()
        {
            for (int seed = 1; seed <= 6; ++seed) {
                var rnd = new Random(seed);
                // xy jitter of up to 1.2 cells: triangles flip and overlap in projection, a fold in the surface
                DMesh3 m = Grid(14, (u, v) => new Vector3d(u + 1.2 / 14 * (rnd.NextDouble() - 0.5) * 2, v + 1.2 / 14 * (rnd.NextDouble() - 0.5) * 2, 0.3 * rnd.NextDouble()));
                Soup(m, out var corners, out var ids, out var coords);
                foreach (int maxPatch in new[] { 1000000, 40, 8 }) {
                    int[] patchOf = SelfJoinPatches.Build(corners, ids, coords, maxPatch, out int count, out int tris);
                    Assert.Equal(tris, CheckSound(corners, coords, patchOf));
                }
            }
        }

        [Fact]
        public void Patches_AreSound_WhenTheGrowthIgnoresTheNormals()
        {
            // the cone is only a heuristic: with every neighbour offered, the exact checks alone must keep the patches sound
            for (int seed = 1; seed <= 8; ++seed) {
                var rnd = new Random(seed);
                DMesh3 m = Grid(10, (u, v) => new Vector3d(u + 1.5 / 10 * (rnd.NextDouble() - 0.5) * 2, v + 1.5 / 10 * (rnd.NextDouble() - 0.5) * 2, 0.3 * rnd.NextDouble()));
                Soup(m, out var corners, out var ids, out var coords);
                int[] patchOf = SelfJoinPatches.Build(corners, ids, coords, 1000000, out int count, out int tris, acceptAll: true);
                Assert.Equal(tris, CheckSound(corners, coords, patchOf));
            }
            for (int seed = 1; seed <= 3; ++seed) {
                DMesh3 m = NoisySphere(8, 0.5, seed);
                Soup(m, out var corners, out var ids, out var coords);
                foreach (int maxPatch in new[] { 1000000, 30 }) {
                    int[] patchOf = SelfJoinPatches.Build(corners, ids, coords, maxPatch, out int count, out int tris, acceptAll: true);
                    Assert.Equal(tris, CheckSound(corners, coords, patchOf));
                }
            }
        }

        [Fact]
        public void SegmentsMeet_IsExactAndClosed()
        {
            Func<double, double, Vector2d> P = (x, y) => new Vector2d(x, y);
            var a = P(0, 0); var b = P(4, 0);
            // endpoint of either segment on the interior of the other, in every role
            Assert.True(SelfJoinPatches.segments_meet(a, b, P(2, 0), P(2, 3)));
            Assert.True(SelfJoinPatches.segments_meet(a, b, P(2, 3), P(2, 0)));
            Assert.True(SelfJoinPatches.segments_meet(P(2, 0), P(2, 3), a, b));
            Assert.True(SelfJoinPatches.segments_meet(P(2, 3), P(2, 0), a, b));
            // shared endpoint, collinear overlap, collinear touch, crossing
            Assert.True(SelfJoinPatches.segments_meet(a, b, b, P(5, 5)));
            Assert.True(SelfJoinPatches.segments_meet(a, b, P(3, 0), P(9, 0)));
            Assert.True(SelfJoinPatches.segments_meet(a, b, P(4, 0), P(9, 0)));
            Assert.True(SelfJoinPatches.segments_meet(a, b, P(2, -1), P(2, 1)));
            // apart: collinear gap, parallel, a line through the other that stops short, nearly touching by one ulp
            Assert.False(SelfJoinPatches.segments_meet(a, b, P(5, 0), P(9, 0)));
            Assert.False(SelfJoinPatches.segments_meet(a, b, P(0, 1), P(4, 1)));
            Assert.False(SelfJoinPatches.segments_meet(a, b, P(2, 1), P(2, 3)));
            Assert.False(SelfJoinPatches.segments_meet(a, b, P(2, Math.BitIncrement(0.0)), P(2, 3)));
            Assert.False(SelfJoinPatches.segments_meet(P(0, 0), P(1e16, 1e16 + 2), P(1e8, 1e8 + 1), P(2e8, 2e8 + 1)));   // a filter-defeating near-collinear pair
        }

        [Fact]
        public void FoldBackFan_AtABoundaryVertex_IsNotOnePatch()
        {
            // apex 0 with four triangles of 90 degrees each: the fan turns by a full turn and its last boundary edge lies over the first;
            // the outer vertices have different heights. The far end (2,0) and the near end (0.5,0) are tried (the longer segment can be either).
            foreach (double reach in new[] { 2.0, 0.5 }) {
                var m = new DMesh3();
                m.AppendVertex(new Vector3d(0, 0, 0));
                m.AppendVertex(new Vector3d(1, 0, 0));
                m.AppendVertex(new Vector3d(0, 1, 0.1));
                m.AppendVertex(new Vector3d(-1, 0, 0.2));
                m.AppendVertex(new Vector3d(0, -1, 0.3));
                m.AppendVertex(new Vector3d(reach, 0, 0.4));
                m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3); m.AppendTriangle(0, 3, 4); m.AppendTriangle(0, 4, 5);
                Soup(m, out var corners, out var ids, out var coords);
                int[] patchOf = SelfJoinPatches.Build(corners, ids, coords, SelfJoinPatches.DefaultMaxPatch, out int count, out int tris);
                Assert.False(patchOf[0] >= 0 && patchOf[0] == patchOf[3], $"reach {reach}");
                Assert.Equal(tris, CheckSound(corners, coords, patchOf));
            }
        }

        [Fact]
        public void SliverWhoseFloatingPointNormalHasTheWrongSign_IsNotCertified()
        {
            // a, b, c: the floating-point cross product is positive (1.8e-15), the exact one is negative (-5.1e-16)
            var coords = new[] {
                new Vector3d(1.130253653088427, 2.609674562217436, 0), new Vector3d(2.288832488007061, 6.085411066973339, 0),
                new Vector3d(4.60599015784433, 13.036884076485144, 0), new Vector3d(5, 6, 0) };
            Assert.True(ExactPredicates.Orient2d(new Vector2d(coords[0].x, coords[0].y), new Vector2d(coords[1].x, coords[1].y), new Vector2d(coords[2].x, coords[2].y)) < 0);
            // the neighbour across b -> c, positive in the projection
            Index3i[] corners = { new Index3i(0, 1, 2), new Index3i(2, 1, 3) };
            Assert.True(ExactPredicates.Orient2d(new Vector2d(coords[2].x, coords[2].y), new Vector2d(coords[1].x, coords[1].y), new Vector2d(coords[3].x, coords[3].y)) > 0);
            int[] patchOf = SelfJoinPatches.Build(corners, new[] { 0, 1 }, coords, SelfJoinPatches.DefaultMaxPatch, out int count, out int tris);
            Assert.Equal(0, tris);
        }

        [Fact]
        public void ThreeTrianglesOnOneEdge_AreNotOnePatch()
        {
            // 0 -> 1 runs in two triangles above it (they overlap) and 1 -> 0 in one below: the duplicated directed edge must not pair with its reverse
            var coords = new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0.5, 1, 0), new Vector3d(0.5, -1, 0), new Vector3d(0.3, 2, 0.1) };
            Index3i[] corners = { new Index3i(0, 1, 2), new Index3i(1, 0, 3), new Index3i(0, 1, 4) };
            int[] patchOf = SelfJoinPatches.Build(corners, new[] { 0, 1, 2 }, coords, SelfJoinPatches.DefaultMaxPatch, out int count, out int tris);
            Assert.Equal(tris, CheckSound(corners, coords, patchOf));
            Assert.False(patchOf[0] >= 0 && patchOf[0] == patchOf[2]);
        }

        // a 3 x 3 block of unit cells (vertices (i, j), 0 <= i, j <= 3) without the listed cells; vertex moves by id
        static DMesh3 CellBlock(int[][] cells, Func<int, int, Vector3d> pos)
        {
            var m = new DMesh3();
            for (int j = 0; j <= 3; ++j)
                for (int i = 0; i <= 3; ++i)
                    m.AppendVertex(pos(i, j));
            foreach (int[] c in cells) {
                int a = c[1] * 4 + c[0], b = a + 1, d = a + 5, e = a + 4;
                m.AppendTriangle(a, b, d);
                m.AppendTriangle(a, d, e);
            }
            return m;
        }

        [Fact]
        public void BoundaryVertexOnAnotherBoundarySegment_IsNotOnePatch()
        {
            // a C of 7 cells whose upper tip vertex (2, 2) is moved onto the lower tip's top edge (between (2, 1) and (3, 1)): a T contact in the
            // projection (only the exact collinear test with a segment end sees it)
            var cells = new List<int[]>();
            for (int j = 0; j < 3; ++j)
                for (int i = 0; i < 3; ++i)
                    if ((i != 1 || j != 1) && (i != 2 || j != 1))
                        cells.Add(new[] { i, j });
            DMesh3 m = CellBlock(cells.ToArray(), (i, j) => i == 2 && j == 2 ? new Vector3d(2.5, 1, 0) : new Vector3d(i, j, 0));
            Soup(m, out var corners, out var ids, out var coords);
            int[] patchOf = SelfJoinPatches.Build(corners, ids, coords, SelfJoinPatches.DefaultMaxPatch, out int count, out int tris);
            Assert.Equal(tris, CheckSound(corners, coords, patchOf));
            Assert.True(patchOf.Distinct().Count(p => p >= 0) > 1 || patchOf.Any(p => p < 0), "the whole C must not be one patch");
        }

        [Fact]
        public void HoleWhoseBoundaryTouchesItself_IsNotOnePatch()
        {
            // a 3 x 3 block with the centre cell missing, the hole's corner (1, 1) moved onto the hole's opposite edge: two boundary cycles,
            // the inner one touching itself. (Only a check of every boundary cycle sees it.)
            var cells = new List<int[]>();
            for (int j = 0; j < 3; ++j)
                for (int i = 0; i < 3; ++i)
                    if (i != 1 || j != 1)
                        cells.Add(new[] { i, j });
            DMesh3 m = CellBlock(cells.ToArray(), (i, j) => i == 1 && j == 1 ? new Vector3d(2, 1.5, 0) : new Vector3d(i, j, 0));
            Soup(m, out var corners, out var ids, out var coords);
            int[] patchOf = SelfJoinPatches.Build(corners, ids, coords, SelfJoinPatches.DefaultMaxPatch, out int count, out int tris);
            Assert.Equal(tris, CheckSound(corners, coords, patchOf));
            Assert.True(patchOf.Any(p => p < 0) || patchOf.Distinct().Count() > 1, "the whole block must not be one patch");
        }

        [Fact]
        public void Helix_WhoseEndOverlapsItsStart_IsNotOnePatch()
        {
            // a strip of quads that goes round 1.2 turns at rising height: its projection along the axis overlaps itself
            int n = 60;
            var m = new DMesh3();
            for (int i = 0; i <= n; ++i) {
                double a = 1.2 * 2 * Math.PI * i / n;
                m.AppendVertex(new Vector3d(Math.Cos(a), Math.Sin(a), 0.01 * i));
                m.AppendVertex(new Vector3d(1.5 * Math.Cos(a), 1.5 * Math.Sin(a), 0.01 * i));
            }
            for (int i = 0; i < n; ++i) {
                int a = 2 * i, b = a + 1, c = a + 2, d = a + 3;
                m.AppendTriangle(a, c, b); m.AppendTriangle(b, c, d);
            }
            Soup(m, out var corners, out var ids, out var coords);
            int[] patchOf = SelfJoinPatches.Build(corners, ids, coords, SelfJoinPatches.DefaultMaxPatch, out int count, out int tris);
            Assert.Equal(tris, CheckSound(corners, coords, patchOf));
            int last = corners.Length - 1;
            Assert.False(patchOf[0] >= 0 && patchOf[0] == patchOf[last]);
        }

        [Fact]
        public void DuplicateDirectedEdge_AndNonManifoldEdge_StayOutOfOnePatch()
        {
            // two triangles that both run the edge 1 -> 2 (inconsistent orientation) are not paired; three triangles on one edge likewise
            var m = new DMesh3(false, false, false, true);
            m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(0, 1, 0)); m.AppendVertex(new Vector3d(1, 1, 0));
            Index3i[] corners = { new Index3i(0, 1, 2), new Index3i(1, 3, 2) };
            // second triangle reversed: (1,2) in both
            corners[1] = new Index3i(1, 2, 3);
            var coords = new Vector3d[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(1, 1, 0) };
            int[] patchOf = SelfJoinPatches.Build(corners, new[] { 0, 1 }, coords, SelfJoinPatches.DefaultMaxPatch, out int count, out int tris);
            Assert.Equal(0, tris);      // opposite projected orientation: neither joins the other
        }

        static List<long> Pairs(DMesh3 m, bool patches, out int patchTriangles, bool serial = false)
        {
            int min = SelfJoinPatches_MinOld();
            bool on = ExactMeshArrangement.SelfJoinPatchesEnabled;
            ExactMeshArrangement.SelfJoinPatchMinTriangles = 1;
            ExactMeshArrangement.SelfJoinPatchesEnabled = patches;
            try {
                var arr = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(m) }) { SelfIntersections = true, SelfJoin = true, KeepCandidatePairs = true };
                if (serial) gParallel.SerialOnThisThread = true;
                try { arr.Compute(); } finally { gParallel.SerialOnThisThread = false; }
                patchTriangles = arr.SelfJoinPatchTriangles;
                return new List<long>(arr.CandidatePairList);
            } finally {
                ExactMeshArrangement.SelfJoinPatchMinTriangles = min;
                ExactMeshArrangement.SelfJoinPatchesEnabled = on;
            }
        }
        static int SelfJoinPatches_MinOld() { return ExactMeshArrangement.SelfJoinPatchMinTriangles; }

        [Theory]
        [InlineData(0.0)]
        [InlineData(0.04)]
        [InlineData(0.25)]
        public void SelfJoin_PairList_IsUnchangedByPatches(double amp)
        {
            DMesh3 m = NoisySphere(16, amp, 5);
            List<long> off = Pairs(m, false, out int offTris);
            List<long> on = Pairs(m, true, out int onTris);
            Assert.Equal(0, offTris);
            Assert.True(onTris > 0, "no patch certified");
            Assert.Equal(off, on);
            if (amp >= 0.25)
                Assert.NotEmpty(on);                // the noisy sphere has self-intersections that must survive
        }

        [Fact]
        public void SelfJoin_PatchesAreDeterministic_ReuseAndSerial()
        {
            DMesh3 m = NoisySphere(16, 0.04, 9);
            List<long> a = Pairs(m, true, out int t1), b = Pairs(m, true, out int t2, serial: true);
            Assert.Equal(a, b);
            Assert.Equal(t1, t2);
            // reuse: Compute twice on one instance
            ExactMeshArrangement.SelfJoinPatchMinTriangles = 1;
            try {
                var arr = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(m) }) { SelfIntersections = true, SelfJoin = true, KeepCandidatePairs = true };
                arr.Compute();
                var first = new List<long>(arr.CandidatePairList);
                int n1 = arr.SelfJoinPatchTriangles;
                arr.Compute();
                Assert.Equal(first, arr.CandidatePairList);
                Assert.Equal(n1, arr.SelfJoinPatchTriangles);
                Assert.Equal(a, first);
            } finally {
                ExactMeshArrangement.SelfJoinPatchMinTriangles = 4096;
            }
        }

        [Fact]
        public void SelfJoin_PairList_IsTheSame_InEveryExactFrame()
        {
            DMesh3 m = NoisySphere(14, 0.05, 3);
            List<long> reference = Pairs(m, true, out _);
            foreach (Similarity s in Similarity.All().Where(x => x.IsExact)) {
                List<long> got = Pairs(Invariance.Transformed(m, s), true, out int tris);
                Assert.True(tris > 0, s.Name);
                Assert.Equal(reference, got);
            }
        }

        [Fact]
        public void Boolean_Result_IsUnchangedByPatches()
        {
            // two overlapping noisy spheres: the union through the whole pipeline, with and without patches
            DMesh3 a = NoisySphere(40, 0.0, 1), b = NoisySphere(40, 0.0, 2);
            MeshTransforms.Translate(b, new Vector3d(0.7, 0.2, 0.1));
            string Run(bool patches)
            {
                bool on = ExactMeshArrangement.SelfJoinPatchesEnabled;
                ExactMeshArrangement.SelfJoinPatchesEnabled = patches;
                try {
                    var op = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), ExactMeshBoolean.Operations.Union);
                    Assert.True(op.Compute(), op.Error);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
                    return op.Result.TriangleCount + ":" + MeshHash(op.Result);
                } finally { ExactMeshArrangement.SelfJoinPatchesEnabled = on; }
            }
            Assert.Equal(Run(false), Run(true));
        }

        static string MeshHash(DMesh3 m)
        {
            ulong h = 1469598103934665603UL;
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(p.x)) * 1099511628211UL;
                h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(p.y)) * 1099511628211UL;
                h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(p.z)) * 1099511628211UL;
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i tr = m.GetTriangle(t);
                h = (h ^ (ulong)tr.a) * 1099511628211UL; h = (h ^ (ulong)tr.b) * 1099511628211UL; h = (h ^ (ulong)tr.c) * 1099511628211UL;
            }
            return h.ToString("x");
        }
    }
}
