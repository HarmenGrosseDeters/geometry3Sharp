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
    /// The setup scans of MeshRoundingRepair.Apply in parallel blocks (the box of all triangles, the exact flags with the list of
    /// the non-exact triangles, the volume sums from two blocks): every result is that of one serial scan, bit for bit.
    /// </summary>
    public class RoundingParallelScansTests : IDisposable
    {
        // (lever R1, docs/design/BOOLEAN_ROUNDING_SPEED.md section 5: the boolean's first search is local above a sixteenth too; these tests pin the block-wise non-exact list against the 1/16 cap and its fallback to the full search,
        // so they keep the cap, the behaviour before R1; RoundingUncappedLocalSearchTests covers the uncapped path. xUnit runs the
        // constructor, the test and Dispose on one thread)
        readonly bool prevCap = MeshRoundingRepair.LocalScanRatioCapOnThisThread;
        public RoundingParallelScansTests() { MeshRoundingRepair.LocalScanRatioCapOnThisThread = true; }
        public void Dispose() { MeshRoundingRepair.LocalScanRatioCapOnThisThread = prevCap; }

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

        static DMesh3 WithGaps(int edgeVertices)
        {
            DMesh3 m = CurvedSolids.Sphere(1.0, new Vector3d(0.25, -0.5, 0.125), edgeVertices);
            for (int t = 3; t < m.MaxTriangleID; t += 1009)
                m.RemoveTriangle(t);
            return m;
        }

        [Fact]
        public void TriangleBounds_ParallelBlocks_EqualTheSerialScan_AlsoWithGapsInTheIds()
        {
            DMesh3 m = WithGaps(48);        // 13,824 triangle ids: 4 blocks
            Assert.True(m.MaxTriangleID > 3 * 4096);
            var r = new MeshRoundingRepair(m);
            AxisAlignedBox3d serial = gs.MeshRepairMetrics.TriangleBounds(m), parallel = r.triangle_bounds();
            Assert.Equal(serial.Min, parallel.Min);
            Assert.Equal(serial.Max, parallel.Max);
            // a far outlier in the last block and in the first
            int last = m.TriangleIndices().Last(), first = m.TriangleIndices().First();
            m.SetVertex(m.GetTriangle(last).a, new Vector3d(7, -9, 11));
            m.SetVertex(m.GetTriangle(first).b, new Vector3d(-13, 2, -5));
            serial = gs.MeshRepairMetrics.TriangleBounds(m); parallel = r.triangle_bounds();
            Assert.Equal(serial.Min, parallel.Min);
            Assert.Equal(serial.Max, parallel.Max);
            // an empty mesh and a one-block mesh
            Assert.Equal(gs.MeshRepairMetrics.TriangleBounds(new DMesh3()).Min, new MeshRoundingRepair(new DMesh3()).triangle_bounds().Min);
            DMesh3 small = CurvedSolids.Sphere(1.0, Vector3d.Zero, 8);
            Assert.Equal(gs.MeshRepairMetrics.TriangleBounds(small).Max, new MeshRoundingRepair(small).triangle_bounds().Max);
        }

        [Theory]
        [InlineData(4095)]
        [InlineData(4096)]
        [InlineData(8191)]
        [InlineData(-1)]
        public void TriangleBounds_ATriangleOfItsOwnVertices_AtABlockEdgeAndAtTheLastId_IsInTheBox(int id)
        {
            // the far triangle shares no vertex with another, so only the scan of its own id can see it (-1: the highest id)
            DMesh3 m = CurvedSolids.Sphere(1.0, Vector3d.Zero, 48);
            Assert.True(m.MaxTriangleID > 3 * 4096);
            if (id < 0) id = m.MaxTriangleID - 1;
            m.RemoveTriangle(id);
            int a = m.AppendVertex(new Vector3d(7, -9, 11)), b = m.AppendVertex(new Vector3d(7.5, -9, 11)), c = m.AppendVertex(new Vector3d(7, -8.5, 11));
            Assert.Equal(id, m.AppendTriangle(a, b, c));
            AxisAlignedBox3d serial = gs.MeshRepairMetrics.TriangleBounds(m), parallel = new MeshRoundingRepair(m).triangle_bounds();
            Assert.Equal(7.5, serial.Max.x);
            Assert.Equal(serial.Min, parallel.Min);
            Assert.Equal(serial.Max, parallel.Max);
        }

        [Fact]
        public void VolumeBitsAtTheNewDefault_EqualTheSerialSum()
        {
            DMesh3 input = WithGaps(48);
            double[] vol = new double[2];
            foreach (int from in new[] { MeshRoundingRepair.DefaultVolumeParallelFrom, int.MaxValue }) {
                var m = new DMesh3(input);
                var r = new MeshRoundingRepair(m) { VolumeParallelFrom = from };
                r.Apply();
                if (from == int.MaxValue) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(vol[0]), BitConverter.DoubleToInt64Bits(r.VolumeBefore));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(vol[1]), BitConverter.DoubleToInt64Bits(r.VolumeAfter));
                } else { vol[0] = r.VolumeBefore; vol[1] = r.VolumeAfter; }
            }
        }

        // a small sphere through a large one: few non-exact triangles among many (more than one block of ids)
        static (DMesh3 a, DMesh3 b) Pair() =>
            (CurvedSolids.Sphere(1.0, Vector3d.Zero, 60), CurvedSolids.Sphere(0.3, new Vector3d(0.95, 0.13, -0.07), 10));

        static (string hash, bool local) RunBoolean(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op, bool serial)
        {
            bool prev = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = serial;
            try {
                var boolean = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) { SafeRounding = true };
                Assert.True(boolean.Compute());
                return (Hash(boolean.Result), boolean.Rounding.UsedLocalNonExactScan);
            } finally { gParallel.SerialOnThisThread = prev; }
        }

        [Theory]
        [InlineData(ExactMeshBoolean.Operations.Union)]
        [InlineData(ExactMeshBoolean.Operations.Difference)]
        public void ExactFlagsAndNonExactList_ParallelEqualsSerial_AcrossBlocks(ExactMeshBoolean.Operations op)
        {
            var (a, b) = Pair();
            var par = RunBoolean(a, b, op, serial: false);
            var ser = RunBoolean(a, b, op, serial: true);
            Assert.True(par.local && ser.local, "the local first search runs, so the list of non-exact triangles was built and not over the cap");
            Assert.Equal(ser.hash, par.hash);
        }

        [Fact]
        public void NonExactList_OverTheCap_FallsBackToTheFullSearch_SameResult()
        {
            // two spheres of similar size: the non-exact triangles along the curve are more than a sixteenth of the result
            DMesh3 a = CurvedSolids.Sphere(1.0, Vector3d.Zero, 12), b = CurvedSolids.Sphere(0.9, new Vector3d(0.4, 0.1, 0.05), 14);
            var par = RunBoolean(a, b, ExactMeshBoolean.Operations.Union, serial: false);
            var ser = RunBoolean(a, b, ExactMeshBoolean.Operations.Union, serial: true);
            Assert.False(par.local || ser.local);
            Assert.Equal(ser.hash, par.hash);
        }

        // the non-exact triangles are exactly the stars of an independent set of vertices (their stars share no triangle), as many as asked
        static HashSet<int> VerticesWithStarsOf(DMesh3 m, int triangles)
        {
            var taken = new HashSet<int>();
            var blocked = new HashSet<int>();
            var items = new List<(int v, int size)>();
            foreach (int v in m.VertexIndices()) {
                if (blocked.Contains(v)) continue;
                items.Add((v, m.GetVtxTriangleCount(v)));
                blocked.Add(v);
                foreach (int u in m.VtxVerticesItr(v)) blocked.Add(u);
            }
            // subset sum over the star sizes
            var reach = new int[triangles + 1];
            for (int i = 0; i <= triangles; ++i) reach[i] = -2;
            reach[0] = -1;
            var from = new int[triangles + 1];
            for (int k = 0; k < items.Count; ++k)
                for (int t = triangles; t >= items[k].size; --t)
                    if (reach[t] == -2 && reach[t - items[k].size] != -2 && (reach[t - items[k].size] < k)) { reach[t] = k; from[t] = t - items[k].size; }
            Assert.True(reach[triangles] != -2, "a set of stars of exactly " + triangles + " triangles");
            for (int t = triangles; t > 0; t = from[t])
                taken.Add(items[reach[t]].v);
            return taken;
        }

        [Fact]
        public void NonExactList_AtTheCapIsLocal_OneOverItIsNot()
        {
            DMesh3 m = CurvedSolids.Sphere(1.0, Vector3d.Zero, 14);
            int cap = (m.TriangleCount - 1) / 16;
            foreach (int count in new[] { cap, cap + 1 }) {
                HashSet<int> moved = VerticesWithStarsOf(m, count);
                var r = new MeshRoundingRepair(new DMesh3(m)) { SharedPositionsTouch = true, ExactVertexF = v => moved.Contains(v) == false };
                r.Apply();
                Assert.Equal(count <= cap, r.UsedLocalNonExactScan);
            }
        }

        [Fact]
        public void CrossingOfNonExactTrianglesOfTheLastBlock_IsFoundByTheLocalSearch_LikeByTheFullSearch()
        {
            // a mesh of several blocks; a vertex whose star lies wholly in the last block is pushed through the far side of the sphere,
            // so its (non-exact) triangles cross exact ones: a list that lost the last block would miss the crossing
            DMesh3 m = CurvedSolids.Sphere(1.0, Vector3d.Zero, 40);
            Assert.True(m.MaxTriangleID > 4096 * 2);
            int lastStart = (m.MaxTriangleID - 1) / 4096 * 4096;
            int pick = -1;
            foreach (int v in m.VertexIndices()) {
                bool all = true;
                foreach (int t in m.VtxTrianglesItr(v)) if (t < lastStart) { all = false; break; }
                if (all) { pick = v; break; }
            }
            Assert.True(pick >= 0);
            Vector3d p = m.GetVertex(pick);
            m.SetVertex(pick, -1.5 * p);
            int[] remaining = new int[2]; string[] hash = new string[2]; bool[] local = new bool[2];
            for (int i = 0; i < 2; ++i) {
                var prev = MeshRoundingRepair.NoLocalFirstSearchOnThisThread;
                MeshRoundingRepair.NoLocalFirstSearchOnThisThread = i == 1;
                try {
                    var r = new MeshRoundingRepair(new DMesh3(m)) { SharedPositionsTouch = true, ExactVertexF = v => v != pick, CleanUntouchedVertexF = null };
                    r.Apply();
                    remaining[i] = r.RemainingIntersections;
                    hash[i] = Hash(r.Mesh); local[i] = r.UsedLocalNonExactScan;
                } finally { MeshRoundingRepair.NoLocalFirstSearchOnThisThread = prev; }
            }
            Assert.True(local[0] && !local[1], "the first run uses the local search, the second the full one");
            Assert.True(remaining[1] > 0, "the full search sees the crossing");
            Assert.Equal(remaining[1], remaining[0]);
            Assert.Equal(hash[1], hash[0]);
        }

        // vertices whose whole star lies in the triangle ids [lo, hi), in id order
        static List<int> VerticesInIds(DMesh3 m, int lo, int hi)
        {
            var list = new List<int>();
            foreach (int v in m.VertexIndices()) {
                bool all = true;
                foreach (int t in m.VtxTrianglesItr(v)) if (t < lo || t >= hi) { all = false; break; }
                if (all) list.Add(v);
            }
            return list;
        }

        // Apply with the local first search (true) or the full one (false) on a copy: whether it ran local, and what it counted
        static (bool local, int initial, int remaining) Apply(DMesh3 m, Func<int, bool> exactF, bool local)
        {
            var prev = MeshRoundingRepair.NoLocalFirstSearchOnThisThread;
            MeshRoundingRepair.NoLocalFirstSearchOnThisThread = local == false;
            try {
                var r = new MeshRoundingRepair(new DMesh3(m)) { SharedPositionsTouch = true, ExactVertexF = exactF };
                r.Apply();
                return (r.UsedLocalNonExactScan, r.InitialIntersections, r.RemainingIntersections);
            } finally { MeshRoundingRepair.NoLocalFirstSearchOnThisThread = prev; }
        }

        [Fact]
        public void TwoBlockMesh_ListOfNonExactTriangles_IsParallelAndLocalLikeTheFullSearch()
        {
            DMesh3 m = null;
            for (int n = 20; n < 60 && m == null; ++n) {
                DMesh3 c = CurvedSolids.Sphere(1.0, Vector3d.Zero, n);
                if ((c.MaxTriangleID + 4095) / 4096 == 2) m = c;
            }
            Assert.NotNull(m);
            int pick = VerticesInIds(m, 4096, m.MaxTriangleID)[0];
            m.SetVertex(pick, m.GetVertex(pick) * -1.5);
            var loc = Apply(m, v => v != pick, true);
            var full = Apply(m, v => v != pick, false);
            Assert.True(loc.local && !full.local);
            Assert.True(full.initial > 0);
            Assert.Equal(full.initial, loc.initial);
        }

        [Fact]
        public void ManyBlockMesh_NonExactTrianglesInTheFirstAndTheLastBlock_AreBothInTheList()
        {
            DMesh3 m = CurvedSolids.Sphere(1.0, Vector3d.Zero, 40);
            int lastStart = ((m.MaxTriangleID + 4095) / 4096 - 1) * 4096;
            Assert.True(lastStart >= 2 * 4096, "at least three blocks");
            int e = VerticesInIds(m, 0, 4096)[0];
            int pick = VerticesInIds(m, lastStart, m.MaxTriangleID)[0];
            m.SetVertex(pick, m.GetVertex(pick) * -1.5);
            var loc = Apply(m, v => v != pick && v != e, true);
            var full = Apply(m, v => v != pick && v != e, false);
            Assert.True(loc.local && !full.local);
            Assert.True(full.initial > 0);
            Assert.Equal(full.initial, loc.initial);
        }

        [Fact]
        public void ManyBlockMesh_CountsOfTheBlocksAreAdded_NotTheLastOneAlone()
        {
            // non-exact stars in the first and the last block, each below the cap and together above it: no local search
            DMesh3 m = CurvedSolids.Sphere(1.0, Vector3d.Zero, 40);
            int cap = (m.TriangleCount - 1) / 16;
            int lastStart = ((m.MaxTriangleID + 4095) / 4096 - 1) * 4096;
            Assert.True(lastStart >= 2 * 4096, "at least three blocks");
            var nonExact = new HashSet<int>();
            foreach (var (lo, hi) in new[] { (0, 4096), (lastStart, m.MaxTriangleID) }) {
                var tris = new HashSet<int>();
                var blocked = new HashSet<int>();
                foreach (int v in VerticesInIds(m, lo, hi)) {
                    if (tris.Count >= cap / 2 + 10) break;
                    if (blocked.Contains(v)) continue;
                    nonExact.Add(v);
                    foreach (int t in m.VtxTrianglesItr(v)) tris.Add(t);
                    blocked.Add(v);
                    foreach (int u in m.VtxVerticesItr(v)) blocked.Add(u);
                }
                Assert.InRange(tris.Count, cap / 2 + 10, cap);
            }
            var r = Apply(m, v => nonExact.Contains(v) == false, true);
            Assert.False(r.local, "more than a sixteenth of the triangles are non-exact: the full search");
        }

        [Fact]
        public void TriangleBounds_SkipsRemovedIds()
        {
            DMesh3 m = CurvedSolids.Sphere(1.0, Vector3d.Zero, 48);
            Assert.True(m.MaxTriangleID > 3 * 4096);
            int a = m.AppendVertex(new Vector3d(70, 0, 0)), b = m.AppendVertex(new Vector3d(70, 1, 0)), c = m.AppendVertex(new Vector3d(70, 0, 1));
            int t = m.AppendTriangle(a, b, c);
            m.RemoveTriangle(t, false, false);
            Assert.False(m.IsTriangle(t));
            AxisAlignedBox3d serial = gs.MeshRepairMetrics.TriangleBounds(m), parallel = new MeshRoundingRepair(m).triangle_bounds();
            Assert.True(serial.Max.x < 2);
            Assert.Equal(serial.Min, parallel.Min);
            Assert.Equal(serial.Max, parallel.Max);
        }

        [Fact]
        public void ReuseOfOneInstance_GivesTheSameResult_AndTheListIsNotKeptAcrossApplies()
        {
            var (a, b) = Pair();
            var boolean = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), ExactMeshBoolean.Operations.Union) { SafeRounding = true };
            Assert.True(boolean.Compute());
            string h1 = Hash(boolean.Result);
            Assert.True(boolean.Compute());
            Assert.Equal(h1, Hash(boolean.Result));
        }

        [Fact]
        public void InvarianceOverSimilarityAll_Pow2FramesAreScaledCopies_AndRotatedFramesAgreeWithSerial()
        {
            var (a0, b0) = Pair();
            string baseHash = RunBoolean(a0, b0, ExactMeshBoolean.Operations.Union, serial: false).hash;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 a = Invariance.Transformed(a0, s), b = Invariance.Transformed(b0, s);
                Assert.Equal(RunBoolean(a, b, ExactMeshBoolean.Operations.Union, serial: true).hash, RunBoolean(a, b, ExactMeshBoolean.Operations.Union, serial: false).hash);
            }
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                var boolean = new ExactMeshBoolean(Invariance.Transformed(a0, s), Invariance.Transformed(b0, s), ExactMeshBoolean.Operations.Union) { SafeRounding = true };
                Assert.True(boolean.Compute());
                var back = Invariance.Transformed(boolean.Result, new Similarity("back", 1.0 / s.Scale, Matrix3d.Identity, Vector3d.Zero));
                Assert.Equal(baseHash, Hash(back));
            }
        }
    }
}
