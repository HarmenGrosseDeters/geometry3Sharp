using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The first pair search of the boolean's SafeRounding without a tree of all triangles: the local search over the
    /// non-exact triangles (MeshRoundingRepair.intersecting_pairs_local), which the boolean path now takes too. It must find
    /// the same pairs, so every result is the same bit for bit, with it and without it, in every frame of Similarity.All().
    /// </summary>
    public class RoundingLocalFirstSearchTests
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

        // two spheres, the second one rotated and shifted (not dyadic: the arrangement's points are rounded)
        static (DMesh3 a, DMesh3 b) Pair(int edgeVertices, double shift)
        {
            // (a small sphere through the surface of a large one: few non-exact triangles along the curve, many exact ones elsewhere,
            // the shape of a real result; the local search takes at most max(4096, n / 16) of them)
            DMesh3 a = CurvedSolids.Sphere(1.0, Vector3d.Zero, edgeVertices);
            DMesh3 b = CurvedSolids.Sphere(0.3, new Vector3d(shift, 0.13, -0.07), 10);
            return (a, b);
        }

        static (string hash, bool local, int pairs, bool clean) Run(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op, bool noLocal, bool check = false)
        {
            bool prev = MeshRoundingRepair.NoLocalFirstSearchOnThisThread, prevCheck = MeshRoundingRepair.CheckOnThisThread;
            MeshRoundingRepair.NoLocalFirstSearchOnThisThread = noLocal;
            MeshRoundingRepair.CheckOnThisThread = check;
            try {
                var boolean = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) { SafeRounding = true };
                Assert.True(boolean.Compute());
                return (Hash(boolean.Result), boolean.Rounding.UsedLocalNonExactScan, boolean.Rounding.InitialIntersections, boolean.RoundingClean);
            } finally {
                MeshRoundingRepair.NoLocalFirstSearchOnThisThread = prev;
                MeshRoundingRepair.CheckOnThisThread = prevCheck;
            }
        }

        [Theory]
        [InlineData(ExactMeshBoolean.Operations.Union)]
        [InlineData(ExactMeshBoolean.Operations.Intersection)]
        [InlineData(ExactMeshBoolean.Operations.Difference)]
        public void BooleanPath_UsesTheLocalSearch_AndGivesTheSameResult(ExactMeshBoolean.Operations op)
        {
            var (a, b) = Pair(40, 0.95);
            var on = Run(a, b, op, noLocal: false);
            var off = Run(a, b, op, noLocal: true);
            // (an intersection is a small result: its non-exact triangles are more than a sixteenth of it, so the full search runs)
            if (op != ExactMeshBoolean.Operations.Intersection)
                Assert.True(on.local, "the boolean's rounding takes the local first search");
            else
                Assert.False(on.local, "the intersection's non-exact triangles are above a sixteenth: the full search runs");
            Assert.False(off.local);
            Assert.Equal(off.hash, on.hash);
            Assert.Equal(off.pairs, on.pairs);
            Assert.True(on.clean);
        }

        [Fact]
        public void ExactVertexPath_WithRealDefects_LocalPairsEqualTheFullSearchPairs()
        {
            // two vertices moved across the solid: their triangles intersect each other and the exact triangles of the far side,
            // so the first search has pairs to find (the boolean path's own rounding finds none on a clean pair)
            DMesh3 baseMesh = CurvedSolids.Sphere(1.0, Vector3d.Zero, 10);
            int v1 = baseMesh.VertexIndices().OrderBy(v => baseMesh.GetVertex(v).Distance(new Vector3d(1, 0, 0))).First();
            int v2 = baseMesh.VertexIndices().OrderBy(v => baseMesh.GetVertex(v).Distance(new Vector3d(0, 1, 0))).First();
            baseMesh.SetVertex(v1, new Vector3d(-1.4, 0.05, 0.02));
            baseMesh.SetVertex(v2, new Vector3d(0.03, -1.3, 0.04));
            var hashes = new List<string>();
            var pairCounts = new List<int>();
            foreach (bool noLocal in new[] { true, false }) {
                foreach (bool check in new[] { false, true }) {
                    bool prev = MeshRoundingRepair.NoLocalFirstSearchOnThisThread, prevCheck = MeshRoundingRepair.CheckOnThisThread;
                    MeshRoundingRepair.NoLocalFirstSearchOnThisThread = noLocal;
                    MeshRoundingRepair.CheckOnThisThread = check;
                    try {
                        DMesh3 m = new DMesh3(baseMesh);
                        var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, ExactVertexF = v => v != v1 && v != v2 };
                        r.Apply();
                        Assert.Equal(noLocal == false, r.UsedLocalNonExactScan);
                        hashes.Add(Hash(m));
                        pairCounts.Add(r.InitialIntersections);
                    } finally {
                        MeshRoundingRepair.NoLocalFirstSearchOnThisThread = prev;
                        MeshRoundingRepair.CheckOnThisThread = prevCheck;
                    }
                }
            }
            Assert.True(pairCounts[0] > 4, "the defects make pairs: " + pairCounts[0]);
            Assert.All(pairCounts, c => Assert.Equal(pairCounts[0], c));
            Assert.All(hashes, h => Assert.Equal(hashes[0], h));
        }

        [Fact]
        public void ExactlyDegenerateTriangles_MovedAndExact_AreSkippedLikeInTheFullSearch()
        {
            // a moved triangle and an exact triangle that are exactly degenerate (three collinear dyadic points), both within the
            // boxes of the moved spikes: the full search skips them (no pair), so the local search must too (CheckOnThisThread compares)
            DMesh3 baseMesh = CurvedSolids.Sphere(1.0, Vector3d.Zero, 10);
            int v1 = baseMesh.VertexIndices().OrderBy(v => baseMesh.GetVertex(v).Distance(new Vector3d(1, 0, 0))).First();
            int v2 = baseMesh.VertexIndices().OrderBy(v => baseMesh.GetVertex(v).Distance(new Vector3d(0, 1, 0))).First();
            baseMesh.SetVertex(v1, new Vector3d(-1.5, 0, 0));
            baseMesh.SetVertex(v2, new Vector3d(0.03, -1.3, 0.04));
            // (a) the moved degenerate triangle: v1 with two neighbours on the x axis
            int tm = baseMesh.VtxTrianglesItr(v1).First();
            Index3i tmv = baseMesh.GetTriangle(tm);
            int[] others = new[] { tmv.a, tmv.b, tmv.c }.Where(v => v != v1).ToArray();
            baseMesh.SetVertex(others[0], new Vector3d(-1.0, 0, 0));
            baseMesh.SetVertex(others[1], new Vector3d(-0.5, 0, 0));
            // (b) an exact degenerate triangle of its own inside the solid (three collinear dyadic points, all exact; it meets no exact
            // triangle), within the boxes of the spikes
            int e0 = baseMesh.AppendVertex(new Vector3d(-0.25, 0.0625, 0)), e1 = baseMesh.AppendVertex(new Vector3d(-0.125, 0.0625, 0)), e2 = baseMesh.AppendVertex(new Vector3d(0, 0.0625, 0));
            baseMesh.AppendTriangle(e0, e1, e2);
            var moved = new HashSet<int>(new[] { v1, v2, others[0], others[1] });
            var counts = new List<int>();
            var hashes = new List<string>();
            foreach (bool noLocal in new[] { true, false }) {
                bool prev = MeshRoundingRepair.NoLocalFirstSearchOnThisThread, prevCheck = MeshRoundingRepair.CheckOnThisThread;
                MeshRoundingRepair.NoLocalFirstSearchOnThisThread = noLocal;
                MeshRoundingRepair.CheckOnThisThread = true;
                try {
                    DMesh3 m = new DMesh3(baseMesh);
                    var r = new MeshRoundingRepair(m) { MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true, ExactVertexF = v => moved.Contains(v) == false };
                    r.Apply();
                    Assert.Equal(noLocal == false, r.UsedLocalNonExactScan);
                    counts.Add(r.InitialIntersections);
                    hashes.Add(Hash(m));
                } finally {
                    MeshRoundingRepair.NoLocalFirstSearchOnThisThread = prev;
                    MeshRoundingRepair.CheckOnThisThread = prevCheck;
                }
            }
            Assert.True(counts[0] > 0);
            Assert.Equal(counts[0], counts[1]);
            Assert.Equal(hashes[0], hashes[1]);
        }

        [Fact]
        public void LocalSearch_AgreesWithTheFullSearchOfTheCheck()
        {
            // CheckOnThisThread: the local pairs are compared with a full search that tests every pair (throws on a difference)
            var (a, b) = Pair(36, 0.93);
            foreach (var op in new[] { ExactMeshBoolean.Operations.Union, ExactMeshBoolean.Operations.Difference }) {
                var on = Run(a, b, op, noLocal: false, check: true);
                Assert.True(on.local);
            }
        }

        [Fact]
        public void ReuseOfOneInstance_AndSerialRun_GiveTheSameResult()
        {
            var (a, b) = Pair(36, 0.96);
            var first = Run(a, b, ExactMeshBoolean.Operations.Union, noLocal: false);
            bool prevSerial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                var serial = Run(a, b, ExactMeshBoolean.Operations.Union, noLocal: false);
                Assert.Equal(first.hash, serial.hash);
            } finally { gParallel.SerialOnThisThread = prevSerial; }
            // the same boolean twice on one instance
            var boolean = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), ExactMeshBoolean.Operations.Union) { SafeRounding = true };
            Assert.True(boolean.Compute());
            string h1 = Hash(boolean.Result);
            Assert.True(boolean.Compute());
            Assert.Equal(h1, Hash(boolean.Result));
            Assert.Equal(first.hash, h1);
        }

        [Fact]
        public void InvarianceOverSimilarityAll_LocalEqualsFull_AndPow2FramesAreScaledCopies()
        {
            var (a0, b0) = Pair(34, 0.94);
            string baseHash = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 a = Similarity_Transformed(a0, s), b = Similarity_Transformed(b0, s);
                var on = Run(a, b, ExactMeshBoolean.Operations.Union, noLocal: false);
                var off = Run(a, b, ExactMeshBoolean.Operations.Union, noLocal: true);
                Assert.True(on.hash == off.hash, "local and full first search differ in frame " + s);
                if (s == Similarity.Identity) baseHash = on.hash;
            }
            Assert.NotNull(baseHash);
            // the 2^k frames: the scaled result is the same bit for bit (compared as a mesh scaled back)
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                DMesh3 a = Similarity_Transformed(a0, s), b = Similarity_Transformed(b0, s);
                var boolean = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { SafeRounding = true };
                Assert.True(boolean.Compute());
                DMesh3 back = Similarity_Transformed(boolean.Result, new Similarity("back", 1.0 / s.Scale, Matrix3d.Identity, Vector3d.Zero));
                Assert.Equal(baseHash, Hash(back));
            }
        }

        static DMesh3 Similarity_Transformed(DMesh3 m, Similarity s) => Invariance.Transformed(m, s);
    }
}
