using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Lever R1 of docs/design/BOOLEAN_ROUNDING_SPEED.md (issue #2751): the boolean's first pair search of SafeRounding stays local also
    /// where the non-exact triangles are more than a sixteenth of the result (the cap of #2621 made the full search run there, on half of
    /// the Thingi10K results), with the separating axes of the non-exact triangles; the full search is kept where a star of a hub has
    /// many non-exact triangles. The pair list, and so every result, must be the same bit for bit as with the old cap.
    /// </summary>
    public class RoundingUncappedLocalSearchTests
    {
        static string Hash(DMesh3 m)
        {
            using (var sha = SHA256.Create())
            using (var ms = new MemoryStream())
            using (var bw = new BinaryWriter(ms)) {
                bw.Write(m.VertexCount); bw.Write(m.TriangleCount);
                foreach (int vid in m.VertexIndices()) {
                    Vector3d v = m.GetVertex(vid);
                    bw.Write(vid); bw.Write(BitConverter.DoubleToInt64Bits(v.x)); bw.Write(BitConverter.DoubleToInt64Bits(v.y)); bw.Write(BitConverter.DoubleToInt64Bits(v.z));
                }
                foreach (int tid in m.TriangleIndices()) {
                    Index3i t = m.GetTriangle(tid);
                    bw.Write(tid); bw.Write(t.a); bw.Write(t.b); bw.Write(t.c);
                }
                bw.Flush();
                return Convert.ToBase64String(sha.ComputeHash(ms.ToArray()));
            }
        }

        // two coarse spheres of about equal size, the second shifted (not dyadic): the intersection curve crosses a large share of the
        // triangles, so the non-exact triangles are well above a sixteenth of every result
        static (DMesh3 a, DMesh3 b) Pair()
        {
            DMesh3 a = CurvedSolids.Sphere(1.0, Vector3d.Zero, 12);
            DMesh3 b = CurvedSolids.Sphere(0.9, new Vector3d(0.71, 0.13, -0.07), 12);
            return (a, b);
        }

        sealed class Outcome
        {
            public string Hash;
            public bool Local, Clean;
            public int Pairs, Degenerate, NonExact, Triangles;
        }

        static Outcome Run(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op, bool cap, bool check = false)
        {
            bool prevCap = MeshRoundingRepair.LocalScanRatioCapOnThisThread, prevCheck = MeshRoundingRepair.CheckOnThisThread;
            MeshRoundingRepair.LocalScanRatioCapOnThisThread = cap;
            MeshRoundingRepair.CheckOnThisThread = check;
            try {
                var boolean = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) { SafeRounding = true };
                Assert.True(boolean.Compute());
                DMesh3 r = boolean.Result;
                return new Outcome {
                    Hash = Hash(r), Local = boolean.Rounding.UsedLocalNonExactScan, Clean = boolean.RoundingClean,
                    Pairs = boolean.Rounding.InitialIntersections, Degenerate = boolean.Rounding.InitialDegenerate,
                    NonExact = (int)(r.TriangleCount - boolean.Rounding.SkippedExactQueries), Triangles = r.TriangleCount
                };
            } finally {
                MeshRoundingRepair.LocalScanRatioCapOnThisThread = prevCap;
                MeshRoundingRepair.CheckOnThisThread = prevCheck;
            }
        }

        [Theory]
        [InlineData(ExactMeshBoolean.Operations.Union)]
        [InlineData(ExactMeshBoolean.Operations.Intersection)]
        [InlineData(ExactMeshBoolean.Operations.Difference)]
        public void AboveTheOldCap_TheLocalSearchRuns_AndTheResultIsTheSame(ExactMeshBoolean.Operations op)
        {
            var (a, b) = Pair();
            Outcome now = Run(a, b, op, cap: false);
            Outcome old = Run(a, b, op, cap: true);
            Assert.True(now.Local, "R1: the local first search runs above a sixteenth");
            Assert.False(old.Local, "the old cap: the full search ran here");
            Assert.True(16 * now.NonExact > now.Triangles, "the case is above the old cap: " + now.NonExact + " of " + now.Triangles);
            Assert.Equal(old.Hash, now.Hash);
            Assert.Equal(old.Pairs, now.Pairs);
            Assert.Equal(old.Degenerate, now.Degenerate);
            Assert.True(now.Clean);
            Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(Run2Result(a, b, op)));
        }

        static DMesh3 Run2Result(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op)
        {
            var boolean = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) { SafeRounding = true };
            Assert.True(boolean.Compute());
            return boolean.Result;
        }

        [Fact]
        public void AboveTheOldCap_LocalPairsEqualTheCheckOfEveryPair()
        {
            // CheckOnThisThread: the local pairs are compared with a full search that tests every pair, and every pair the axes drop is
            // tested (both throw on a difference)
            var (a, b) = Pair();
            foreach (var op in new[] { ExactMeshBoolean.Operations.Union, ExactMeshBoolean.Operations.Intersection, ExactMeshBoolean.Operations.Difference })
                Assert.True(Run(a, b, op, cap: false, check: true).Local);
        }

        [Fact]
        public void WithRealDefects_AboveTheOldCap_LocalEqualsFull()
        {
            // a third of the vertices "non-exact", two of them moved across the solid: the first search has pairs to find, the axes must
            // not drop one (CheckOnThisThread tests the dropped ones), and the result equals the full search's
            DMesh3 baseMesh = CurvedSolids.Sphere(1.0, Vector3d.Zero, 10);
            int v1 = baseMesh.VertexIndices().OrderBy(v => baseMesh.GetVertex(v).Distance(new Vector3d(1, 0, 0))).First();
            int v2 = baseMesh.VertexIndices().OrderBy(v => baseMesh.GetVertex(v).Distance(new Vector3d(0, 1, 0))).First();
            baseMesh.SetVertex(v1, new Vector3d(-1.4, 0.05, 0.02));
            baseMesh.SetVertex(v2, new Vector3d(0.03, -1.3, 0.04));
            Func<int, bool> exact = v => v != v1 && v != v2 && v % 3 != 0;
            var hashes = new List<string>();
            var counts = new List<int>();
            var local = new List<bool>();
            foreach (bool cap in new[] { true, false }) {
                foreach (bool check in new[] { false, true }) {
                    bool prevCap = MeshRoundingRepair.LocalScanRatioCapOnThisThread, prevCheck = MeshRoundingRepair.CheckOnThisThread;
                    MeshRoundingRepair.LocalScanRatioCapOnThisThread = cap;
                    MeshRoundingRepair.CheckOnThisThread = check;
                    try {
                        DMesh3 m = new DMesh3(baseMesh);
                        var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, ExactVertexF = exact };
                        r.Apply();
                        local.Add(r.UsedLocalNonExactScan);
                        hashes.Add(Hash(m));
                        counts.Add(r.InitialIntersections);
                    } finally {
                        MeshRoundingRepair.LocalScanRatioCapOnThisThread = prevCap;
                        MeshRoundingRepair.CheckOnThisThread = prevCheck;
                    }
                }
            }
            Assert.Equal(new[] { false, false, true, true }, local.ToArray());
            Assert.True(counts[0] > 4, "the defects make pairs: " + counts[0]);
            Assert.All(counts, c => Assert.Equal(counts[0], c));
            Assert.All(hashes, h => Assert.Equal(hashes[0], h));
        }

        [Fact]
        public void HubStarWithManyNonExactTriangles_TakesTheFullSearch()
        {
            // a cone fan of 600 slices (one apex of degree 600 + the rim), every vertex but the base centre non-exact: the star of the
            // apex has 600 non-exact triangles, 600 x 600 star pairs > the triangle count, so the full search with its hub-star
            // decomposition runs; with a fan of 40 slices the star is cheap and the local search runs
            foreach (int slices in new[] { 600, 40 }) {
                DMesh3 m = new ConeGenerator() { Slices = slices, BaseRadius = 1.0f, Height = 1.0f, NoSharedVertices = false }.Generate().MakeDMesh();
                int baseCentre = m.VertexIndices().OrderBy(v => m.GetVertex(v).Distance(Vector3d.Zero)).First();
                var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, ExactVertexF = v => v == baseCentre };
                r.Apply();
                Assert.Equal(slices < 64, r.UsedLocalNonExactScan);
                Assert.True(r.IsClean);
            }
        }

        [Fact]
        public void ReuseOfOneInstance_SerialRun_AndRepeatedRuns_GiveTheSameResult()
        {
            var (a, b) = Pair();
            Outcome first = Run(a, b, ExactMeshBoolean.Operations.Union, cap: false);
            bool prevSerial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                Assert.Equal(first.Hash, Run(a, b, ExactMeshBoolean.Operations.Union, cap: false).Hash);
            } finally { gParallel.SerialOnThisThread = prevSerial; }
            for (int i = 0; i < 3; ++i)
                Assert.Equal(first.Hash, Run(a, b, ExactMeshBoolean.Operations.Union, cap: false).Hash);
            var boolean = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), ExactMeshBoolean.Operations.Union) { SafeRounding = true };
            Assert.True(boolean.Compute());
            string h1 = Hash(boolean.Result);
            Assert.True(boolean.Compute());
            Assert.Equal(h1, Hash(boolean.Result));
            Assert.Equal(first.Hash, h1);
        }

        [Fact]
        public void InvarianceOverSimilarityAll_UncappedEqualsCapped_AndPow2FramesAreScaledCopies()
        {
            var (a0, b0) = Pair();
            string baseHash = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 a = Invariance.Transformed(a0, s), b = Invariance.Transformed(b0, s);
                Outcome now = Run(a, b, ExactMeshBoolean.Operations.Difference, cap: false);
                Outcome old = Run(a, b, ExactMeshBoolean.Operations.Difference, cap: true);
                Assert.True(now.Hash == old.Hash, "uncapped and capped first search differ in frame " + s);
                Assert.True(now.Clean, "not clean in frame " + s);
                if (s == Similarity.Identity) baseHash = now.Hash;
            }
            Assert.NotNull(baseHash);
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                DMesh3 a = Invariance.Transformed(a0, s), b = Invariance.Transformed(b0, s);
                var boolean = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference) { SafeRounding = true };
                Assert.True(boolean.Compute());
                DMesh3 back = Invariance.Transformed(boolean.Result, new Similarity("back", 1.0 / s.Scale, Matrix3d.Identity, Vector3d.Zero));
                Assert.Equal(baseHash, Hash(back));
            }
        }
            [Fact]
        public void TipOfAnExactTriangleThroughANonExactOne_IsFoundByTheLocalSearch()
        {
            // (review of PR 3162) the corner of a non-exact triangle 1e-5 below an exact one: the pair is found by both searches, so an axis
            // test on a slightly wrong triangle (a shrunk or shifted corner) drops it
            foreach (bool noLocal in new[] { false, true }) {
                var m = new DMesh3();
                int a0 = m.AppendVertex(new Vector3d(-1, -1, 0)), a1 = m.AppendVertex(new Vector3d(1, -1, 0)), a2 = m.AppendVertex(new Vector3d(0, 1, 0));
                int b0 = m.AppendVertex(new Vector3d(0.1, 0.05, -1e-5)), b1 = m.AppendVertex(new Vector3d(0.3, 0.1, 1)), b2 = m.AppendVertex(new Vector3d(-0.2, 0.2, 1));
                m.AppendTriangle(a0, a1, a2); m.AppendTriangle(b0, b1, b2);
                bool prev = MeshRoundingRepair.NoLocalFirstSearchOnThisThread;
                MeshRoundingRepair.NoLocalFirstSearchOnThisThread = noLocal;
                try {
                    var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, ExactVertexF = v => v >= b0, MaxPasses = 0 };
                    r.Apply();
                    Assert.Equal(noLocal == false, r.UsedLocalNonExactScan);
                    Assert.Equal(1, r.InitialIntersections);
                } finally { MeshRoundingRepair.NoLocalFirstSearchOnThisThread = prev; }
            }
        }

        [Fact]
        public void CleanUntouchedPath_KeepsItsRatioCap()
        {
            // (review of PR 3162) R1 lifts the cap of the boolean's ExactVertexF path only: with CleanUntouchedVertexF (#2431) half the vertices
            // non-exact is above min(4096, n / 16), so the full search runs; one non-exact vertex is local
            DMesh3 m = CurvedSolids.Sphere(1.0, Vector3d.Zero, 14);
            foreach (bool many in new[] { true, false }) {
                int one = 0;
                Func<int, bool> clean = many ? (v => v % 2 != 0) : (Func<int, bool>)(v => v != one);
                var r = new MeshRoundingRepair(new DMesh3(m)) { SharedPositionsTouch = true, CleanUntouchedVertexF = clean };
                r.Apply();
                Assert.Equal(many == false, r.UsedLocalNonExactScan);
                Assert.True(r.IsClean);
            }
        }

        [Fact]
        public void ThinTriangles_TheLocalSearchCountsThePairsItsAxesTake()
        {
            // AxisApartPairs counts the pairs the axes of the non-exact triangles take in the local search (summed per block); with the old cap
            // the same boolean takes the full search, whose axes count too, and the results are the same
            var (a, b) = Pair();
            bool prevCap = MeshRoundingRepair.LocalScanRatioCapOnThisThread;
            try {
                long[] apart = new long[2];
                string[] hash = new string[2];
                for (int i = 0; i < 2; ++i) {
                    MeshRoundingRepair.LocalScanRatioCapOnThisThread = i == 1;
                    var boolean = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), ExactMeshBoolean.Operations.Union) { SafeRounding = true };
                    Assert.True(boolean.Compute());
                    Assert.Equal(i == 0, boolean.Rounding.UsedLocalNonExactScan);
                    apart[i] = boolean.Rounding.AxisApartPairs;
                    hash[i] = Hash(boolean.Result);
                }
                Assert.True(apart[0] > 0, "the local search's axes took no pair");
                Assert.Equal(hash[1], hash[0]);
            } finally { MeshRoundingRepair.LocalScanRatioCapOnThisThread = prevCap; }
        }
    }
}
