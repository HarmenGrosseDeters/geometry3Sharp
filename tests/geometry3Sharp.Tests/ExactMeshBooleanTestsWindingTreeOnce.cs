// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2371 (PR 1): ExactMeshBoolean.winding_tree builds the lazy fast-winding tree of an Antipodal mesh at most
    /// once per mesh under a per-slot double-checked lock (before: concurrent threads hitting status == 1 raced on
    /// Interlocked.CompareExchange and built and discarded duplicate trees). Output stays bit-identical.
    /// Procedural inputs only.
    /// </summary>
    public class ExactMeshBooleanTestsWindingTreeOnce
    {
        // an open box [min, max] with its top (openTop = true) or bottom (openTop = false) face removed
        static DMesh3 OpenBox(Vector3d min, Vector3d max, int edgeVertices, bool openTop)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(min, max)), EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            double cutZ = openTop ? max.z : min.z;
            foreach (int t in m.TriangleIndices().ToArray()) {
                double cz = m.GetTriCentroid(t).z;
                if (openTop ? cz > cutZ - 1e-9 : cz < cutZ + 1e-9)
                    m.RemoveTriangle(t, true, false);
            }
            return m;
        }

        // 16 disjoint closed boxes placed along all four edges of the open top rim z = 1 of [0, 1]^3, each reaching
        // 1e-15 past the rim so trace_open_winding schedules many parallel clusters that hit status == 1 at once
        static DMesh3 ManyRimBoxes()
        {
            var mesh = new DMesh3();
            double[] centers = { 0.15, 0.38, 0.62, 0.85 };
            double half = 0.06;
            foreach (double c in centers) {
                // +x rim (x = 1, z = 1)
                MeshEditor.Append(mesh, ExactMeshBooleanTestsIssue1587.ClosedBox(
                    new Vector3d(0.75, c - half, 0.75), new Vector3d(1 + 1e-15, c + half, 1.0), 3));
                // -x rim (x = 0, z = 1)
                MeshEditor.Append(mesh, ExactMeshBooleanTestsIssue1587.ClosedBox(
                    new Vector3d(-1e-15, c - half, 0.75), new Vector3d(0.25, c + half, 1.0), 3));
                // +y rim (y = 1, z = 1)
                MeshEditor.Append(mesh, ExactMeshBooleanTestsIssue1587.ClosedBox(
                    new Vector3d(c - half, 0.75, 0.75), new Vector3d(c + half, 1 + 1e-15, 1.0), 3));
                // -y rim (y = 0, z = 1)
                MeshEditor.Append(mesh, ExactMeshBooleanTestsIssue1587.ClosedBox(
                    new Vector3d(c - half, -1e-15, 0.75), new Vector3d(c + half, 0.25, 1.0), 3));
            }
            return mesh;
        }

        static ExactMeshBoolean NewOp(DMesh3 a, DMesh3 b, Ops op = Ops.Intersection)
        {
            return new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) {
                AllowOpenMeshes = true,
                AntipodalMaxBoundarySegments = 20000,
                PerPatchOpenWinding = true,
                TracedOpenWinding = true
            };
        }

        static void AssertValidOpenResult(ExactMeshBoolean r, string what)
        {
            Assert.True(r.Status == ExactMeshBoolean.BooleanStatus.Success, $"{what}: {r.Status} {r.Error}");
            Assert.True(r.Result != null && r.Result.TriangleCount > 0, $"{what}: empty result");
            Assert.True(Invariance.AllFinite(r.Result), $"{what}: non-finite output");
            // Open inputs can yield open results, and 1e-15 rim slivers can fall below the 1e-12*diag^2 area threshold;
            // all topological and geometric integrity checks (bowties, orientation, inside-out, self-intersections) must pass.
            MeshRobustRepair.Defects defects = MeshRobustRepair.FindDefects(r.Result, true);
            MeshRobustRepair.Defects allowed = MeshRobustRepair.Defects.NotClosed | MeshRobustRepair.Defects.DegenerateTriangles;
            Assert.Equal(MeshRobustRepair.Defects.None, defects & ~allowed);
        }

        // Parallel classification with 16 independent rim clusters on a ~9.6k-triangle open mesh: several worker
        // threads hit status == 1 during the ~20-30 ms tree build. With lock(slot), exactly 1 tree is built;
        // without lock(slot) (pre-#2371), multiple concurrent builds occur and this test fails.
        [Fact]
        public void ParallelClassification_BuildsAntipodalWindingTreeOncePerMesh()
        {
            DMesh3 open = OpenBox(Vector3d.Zero, Vector3d.One, 32, openTop: true);
            DMesh3 rims = ManyRimBoxes();
            for (int run = 0; run < 3; ++run) {
                ExactMeshBoolean r = NewOp(open, rims, Ops.Intersection);
                Assert.True(r.Compute(), r.Error);
                AssertValidOpenResult(r, $"run {run}");
                Assert.True(r.Counts["antipodal_fast_winding"] >= 16, $"fast winding {r.Counts["antipodal_fast_winding"]}");
                Assert.Equal(1L, r.AntipodalWindingTreeBuilds(0));
                Assert.Equal(0L, r.AntipodalWindingTreeBuilds(1));
            }
        }

        // Both inputs open, each with 1e-15 rim slivers against the other's open boundary: each mesh gets its own
        // lazy fast-winding tree built exactly once.
        [Fact]
        public void TwoOpenMeshes_EachRimTriggeredTreeBuiltOnce()
        {
            DMesh3 a = OpenBox(new Vector3d(0.0, 0.1 - 1e-15, 0.0), new Vector3d(1.0, 0.9 + 1e-15, 1.0), 16, openTop: true);
            DMesh3 b = OpenBox(new Vector3d(-1e-15, 0.1, 0.0), new Vector3d(1.0 + 1e-15, 0.9, 1.0), 16, openTop: false);
            ExactMeshBoolean r = NewOp(a, b, Ops.Union);
            Assert.True(r.Compute(), r.Error);
            AssertValidOpenResult(r, "two open meshes");
            Assert.Equal(2L, r.Counts["antipodal_meshes"]);
            Assert.True(r.Counts["antipodal_fast_winding"] > 0, "expected rim branch hits on both meshes");
            Assert.Equal(1L, r.AntipodalWindingTreeBuilds(0));
            Assert.Equal(1L, r.AntipodalWindingTreeBuilds(1));
        }

        // No lazy tree is built when Antipodal decides every piece without reaching the rim branch.
        [Fact]
        public void NoRimBranchHits_BuildsZeroLazyTrees()
        {
            DMesh3 a = ExactMeshBooleanTestsIssue1587.OpenUnitBox();
            DMesh3 b = ExactMeshBooleanTestsIssue1587.SmallBox(1e-6);
            ExactMeshBoolean r = NewOp(a, b, Ops.Intersection);
            Assert.True(r.Compute(), r.Error);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, r.Status);
            Assert.True(Invariance.AllFinite(r.Result), "non-finite output");
            Assert.Equal(0L, r.Counts["antipodal_fast_winding"]);
            Assert.Equal(0L, r.AntipodalWindingTreeBuilds(0));
            Assert.Equal(0L, r.AntipodalWindingTreeBuilds(1));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Result, true));
        }

        // Serial (1 thread, plus order-adversary permutations) equals parallel bit-for-bit, repeated runs are
        // bit-identical, and reusing one ExactMeshBoolean instance resets Builds to 1 on each Compute().
        [Fact]
        public void SerialEqualsParallel_Repeated_AndReusedInstance_BitIdentical()
        {
            DMesh3 open = OpenBox(Vector3d.Zero, Vector3d.One, 12, openTop: true);
            DMesh3 rims = ManyRimBoxes();

            ExactMeshBoolean serial = NewOp(open, rims, Ops.Intersection);
            bool savedSerial = gParallel.SerialOnThisThread;
            int savedOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = 0;
                Assert.True(serial.Compute(), serial.Error);
                AssertValidOpenResult(serial, "serial");
                Assert.Equal(1L, serial.AntipodalWindingTreeBuilds(0));
                Assert.True(serial.Counts["antipodal_fast_winding"] >= 16);

                foreach (int seed in new[] { -1, 1, 2 }) {
                    ExactMeshBoolean adv = NewOp(open, rims, Ops.Intersection);
                    gParallel.SerialOrderOnThisThread = seed;
                    Assert.True(adv.Compute(), adv.Error);
                    Assert.Equal("", Invariance.Difference(serial.Result, adv.Result));
                    Assert.Equal(1L, adv.AntipodalWindingTreeBuilds(0));
                }
            } finally {
                gParallel.SerialOrderOnThisThread = savedOrder;
                gParallel.SerialOnThisThread = savedSerial;
            }

            ExactMeshBoolean reused = NewOp(open, rims, Ops.Intersection);
            for (int run = 0; run < 3; ++run) {
                Assert.True(reused.Compute(), reused.Error);
                Assert.Equal("", Invariance.Difference(serial.Result, reused.Result));
                Assert.Equal(serial.Counts["antipodal_fast_winding"], reused.Counts["antipodal_fast_winding"]);
                Assert.Equal(1L, reused.AntipodalWindingTreeBuilds(0));
                Assert.Equal(0L, reused.AntipodalWindingTreeBuilds(1));
            }

            // Reuse transition A -> B: switch the same instance to closed meshes so antipodalWindingTrees must be cleared.
            DMesh3 closedA = ExactMeshBooleanTestsIssue1587.ClosedBox(Vector3d.Zero, Vector3d.One, 3);
            DMesh3 closedB = ExactMeshBooleanTestsIssue1587.ClosedBox(new Vector3d(0.4, 0.4, 0.4), new Vector3d(1.4, 1.4, 1.4), 3);
            ExactMeshBoolean freshClosed = NewOp(closedA, closedB, Ops.Intersection);
            Assert.True(freshClosed.Compute(), freshClosed.Error);

            reused.MeshA = new DMesh3(closedA);
            reused.MeshB = new DMesh3(closedB);
            Assert.True(reused.Compute(), reused.Error);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, reused.Status);
            Assert.True(Invariance.AllFinite(reused.Result), "reused closed: non-finite");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(reused.Result, true));
            Assert.Equal("", Invariance.Difference(freshClosed.Result, reused.Result));
            Assert.Equal(0L, reused.AntipodalWindingTreeBuilds(0));
            Assert.Equal(0L, reused.AntipodalWindingTreeBuilds(1));
        }

        // Invariance over Similarity.All(): every frame yields a valid result with at most one lazy tree build
        // (matching whether the rim branch fired); exact 2^k scales give bit-identical output and one build.
        [Fact]
        public void RimBranch_UnderSimilarityAll_ExactScalesBitIdentical_AndOneBuild()
        {
            DMesh3 a = ExactMeshBooleanTestsIssue1587.OpenUnitBox();
            DMesh3 b = ExactMeshBooleanTestsIssue1587.RimBox(4);
            ExactMeshBoolean plain = NewOp(a, b, Ops.Intersection);
            Assert.True(plain.Compute(), plain.Error);
            AssertValidOpenResult(plain, "identity");
            Assert.Equal(1L, plain.AntipodalWindingTreeBuilds(0));

            int exactFrames = 0;
            foreach (Similarity sim in Similarity.All()) {
                ExactMeshBoolean r = NewOp(Invariance.Transformed(a, sim), Invariance.Transformed(b, sim), Ops.Intersection);
                Assert.True(r.Compute(), $"{sim.Name}: {r.Error}");
                AssertValidOpenResult(r, sim.Name);
                long expectedBuilds = r.Counts["antipodal_fast_winding"] > 0 ? 1L : 0L;
                Assert.Equal(expectedBuilds, r.AntipodalWindingTreeBuilds(0));
                Assert.Equal(0L, r.AntipodalWindingTreeBuilds(1));
                if (sim.IsExact) {
                    exactFrames++;
                    Assert.Equal("", Invariance.Difference(plain.Result, Invariance.MappedBack(r.Result, sim)));
                    Assert.Equal(plain.Counts["antipodal_fast_winding"], r.Counts["antipodal_fast_winding"]);
                    Assert.Equal(1L, r.AntipodalWindingTreeBuilds(0));
                }
            }
            Assert.True(exactFrames >= 3, $"exactFrames {exactFrames}");
        }
    }
}
